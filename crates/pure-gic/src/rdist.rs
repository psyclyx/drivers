//! A GICv3 redistributor: one per PE, owns that PE's SGIs and PPIs.
//!
//! | Here | Linux (`irq-gic-v3.c`) |
//! |------|------------------------|
//! | [`find`] | `gic_iterate_rdists` + `__gic_populate_rdist` |
//! | [`Redistributor::new`] | the `rd_base` `gic_populate_rdist` records |
//! | [`Redistributor::wake`] / [`sleep`](Redistributor::sleep) | `gic_enable_redist(true/false)` |
//! | [`Redistributor::init`] | `gic_cpu_init`'s redistributor half (Group 1, `gic_cpu_config`, RWP) |
//! | [`Redistributor::enable`] ... | `gic_poke_irq` etc. with `gic_data_rdist_sgi_base()` |
//!
//! The value is the PE's: only code running on (or on behalf of) that PE
//! touches it.

use pure_hw::wait::wait_bit;
use pure_hw::{Hal, Mmio, Window, log};

use crate::banks;
use crate::ctrl::Config;
use crate::error::{Error, Invalid, Result, Unsupported, Wait};
use crate::quirks::Quirks;
use crate::regs::{
    GicrCtlr, GicrTyper, GicrWaker, PIDR2_ARCH_GICV3, PIDR2_ARCH_GICV4, PIDR2_ARCH_MASK, bank, gicr,
};
use crate::wire::affinity::typer_affinity;
use crate::wire::intid::{Bank, Range, Trigger, nr_ppis, rdist_has};
use crate::wire::prio::Priorities;

/// `gic_iterate_rdists` with `__gic_populate_rdist` over one redistributor
/// region of `len` bytes: the byte offset of the frame whose
/// `GICR_TYPER.Affinity` is `affinity` (IROUTER layout; see
/// [`cpu_to_affinity`](crate::wire::affinity::cpu_to_affinity)).
///
/// `stride` is the firmware's `redistributor-stride` (`None` steps over
/// `RD_base` + `SGI_base`, plus `VLPI_base` + a reserved page when
/// `GICR_TYPER.VLPIS`); `single` is ACPI's single-redistributor region.
/// The walk stops at `GICR_TYPER.Last` or the end of the region.
pub fn find<M: Mmio>(
    region: &M,
    len: usize,
    stride: Option<usize>,
    single: bool,
    affinity: u64,
) -> Result<usize> {
    let want = typer_affinity(affinity);
    let none = Error::from(Unsupported::NoRedistributor { affinity: want });
    let arch = region.read32(gicr::PIDR2.offset) & PIDR2_ARCH_MASK;
    if arch != PIDR2_ARCH_GICV3 && arch != PIDR2_ARCH_GICV4 {
        return Err(none);
    }
    let mut off = 0usize;
    while off < len {
        let typer = GicrTyper(region.read64(off + gicr::TYPER.offset));
        if typer.get(GicrTyper::AFFINITY) == u64::from(want) {
            return Ok(off);
        }
        if single || typer.is_set(GicrTyper::LAST) {
            break;
        }
        off += match stride {
            Some(s) if s > 0 => s,
            _ if typer.is_set(GicrTyper::VLPIS) => gicr::STRIDE_V4,
            _ => gicr::STRIDE_V3,
        };
    }
    Err(none)
}

/// One PE's redistributor (`RD_base` and `SGI_base`).
#[derive(Debug)]
pub struct Redistributor<M: Mmio> {
    regs: M,
    cfg: Config,
    typer: GicrTyper,
}

impl<M: Mmio> Redistributor<M> {
    /// Attach to the frame at `regs` (its `RD_base`, e.g. a
    /// [`Window`] at the offset [`find`] returned): read `GICR_TYPER`.
    /// Writes nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let typer = GicrTyper(regs.read64(gicr::TYPER.offset));
        if typer.0 == u64::MAX {
            return Err(Error::ControllerGone);
        }
        Ok(Self { regs, cfg, typer })
    }

    /// The `RD_base` region.
    pub fn regs(&self) -> &M {
        &self.regs
    }
    /// `GICR_TYPER`.
    pub fn typer(&self) -> GicrTyper {
        self.typer
    }
    /// `GICR_TYPER.Affinity`.
    pub fn affinity(&self) -> u32 {
        self.typer.get(GicrTyper::AFFINITY) as u32
    }
    /// `GICR_TYPER.Processor_Number`.
    pub fn processor_number(&self) -> u32 {
        self.typer.get(GicrTyper::PROCESSOR_NUMBER) as u32
    }
    /// PPIs including EPPIs (`GICR_TYPER_NR_PPIS`). Linux takes the minimum
    /// over every redistributor (`gic_update_rdist_properties`); a caller
    /// wanting that does the same over its values.
    pub fn nr_ppis(&self) -> u32 {
        nr_ppis(self.typer)
    }

    #[inline(always)]
    fn sgi(&self) -> Window<&M> {
        Window::new(&self.regs, gicr::SGI_BASE)
    }

    /// `gic_redist_wait_for_rwp`.
    pub async fn wait_for_rwp<H: Hal>(&self, hal: &H) -> Result<()> {
        let t = &self.cfg.timeouts;
        wait_bit(
            hal,
            &self.regs,
            gicr::CTLR,
            GicrCtlr::RWP,
            false,
            t.rwp,
            t.rwp_poll,
        )
        .await
        .map(|_| ())
        .map_err(|e| Error::from_wait(Wait::RedistRwp, e))
    }

    /// `gic_enable_redist(true)`: clear `ProcessorSleep`, wait for
    /// `ChildrenAsleep` to clear. A no-op with the MSM8996 quirk.
    pub async fn wake<H: Hal>(&self, hal: &H) -> Result<()> {
        if self.cfg.quirks.contains(Quirks::GICR_WAKER_MSM8996) {
            return Ok(());
        }
        self.regs
            .modify(gicr::WAKER, |w| w.without(GicrWaker::PROCESSOR_SLEEP));
        let t = &self.cfg.timeouts;
        match wait_bit(
            hal,
            &self.regs,
            gicr::WAKER,
            GicrWaker::CHILDREN_ASLEEP,
            false,
            t.waker,
            t.waker_poll,
        )
        .await
        {
            Ok(_) => Ok(()),
            Err(e) => {
                log!(hal, Error, "gic: redistributor failed to wakeup...");
                Err(Error::from_wait(Wait::RedistWake, e))
            }
        }
    }

    /// `gic_enable_redist(false)`: set `ProcessorSleep`; if it sticks, wait
    /// for `ChildrenAsleep`. `Ok(false)` when the bit does not stick ("No
    /// PM support in this redistributor").
    pub async fn sleep<H: Hal>(&self, hal: &H) -> Result<bool> {
        if self.cfg.quirks.contains(Quirks::GICR_WAKER_MSM8996) {
            return Ok(false);
        }
        self.regs
            .modify(gicr::WAKER, |w| w.with(GicrWaker::PROCESSOR_SLEEP, 1));
        if !self
            .regs
            .read(gicr::WAKER)
            .is_set(GicrWaker::PROCESSOR_SLEEP)
        {
            return Ok(false);
        }
        let t = &self.cfg.timeouts;
        match wait_bit(
            hal,
            &self.regs,
            gicr::WAKER,
            GicrWaker::CHILDREN_ASLEEP,
            true,
            t.waker,
            t.waker_poll,
        )
        .await
        {
            Ok(_) => Ok(true),
            Err(e) => {
                log!(hal, Error, "gic: redistributor failed to sleep...");
                Err(Error::from_wait(Wait::RedistSleep, e))
            }
        }
    }

    /// `gic_cpu_init`, the redistributor half: every SGI and PPI
    /// non-secure Group 1, deactivated, disabled, at `prio.irq`; then wait
    /// for `RWP`. Call after [`wake`](Self::wake).
    pub async fn init<H: Hal>(&self, hal: &H, prio: &Priorities) -> Result<()> {
        let nr = self.nr_ppis() + crate::wire::intid::SGI_NR;
        let sgi = self.sgi();
        for i in (0..nr).step_by(32) {
            sgi.write32(bank::IGROUPR + (i / 8) as usize, !0);
        }
        banks::cpu_config(&sgi, nr, prio.irq);
        self.wait_for_rwp(hal).await
    }

    #[inline]
    fn slot(&self, intid: u32) -> Result<(Bank, u32)> {
        match crate::wire::intid::locate(intid) {
            Some(s) if rdist_has(self.typer, intid) => Ok(s),
            _ => Err(Invalid::NotHere { intid }.into()),
        }
    }

    /// Enable an SGI/PPI/EPPI (`gic_unmask_irq`).
    #[inline]
    pub fn enable(&self, intid: u32) -> Result<()> {
        let (b, i) = self.slot(intid)?;
        banks::poke(&self.sgi(), b, bank::ISENABLER, i);
        Ok(())
    }
    /// Clear the enable bit without waiting; see [`mask`](Self::mask).
    #[inline]
    pub fn disable(&self, intid: u32) -> Result<()> {
        let (b, i) = self.slot(intid)?;
        banks::poke(&self.sgi(), b, bank::ICENABLER, i);
        Ok(())
    }
    /// `gic_mask_irq`: disable and wait for `GICR_CTLR.RWP`.
    pub async fn mask<H: Hal>(&self, hal: &H, intid: u32) -> Result<()> {
        self.disable(intid)?;
        self.wait_for_rwp(hal).await
    }
    /// Is it enabled?
    pub fn is_enabled(&self, intid: u32) -> Result<bool> {
        let (b, i) = self.slot(intid)?;
        Ok(banks::peek(&self.sgi(), b, bank::ISENABLER, i))
    }

    /// `gic_set_type` for an SGI/PPI/EPPI. SGIs only take
    /// [`Trigger::Edge`]. `Ok(false)` when a PPI's configuration did not
    /// stick: Linux warns ("PPI INTID%ld is secure or misconfigured") and
    /// carries on.
    pub fn set_trigger(&self, intid: u32, t: Trigger) -> Result<bool> {
        let (b, i) = self.slot(intid)?;
        if Range::of(intid) == Some(Range::Sgi) {
            return if t == Trigger::Edge {
                Ok(true)
            } else {
                Err(Invalid::Trigger { intid }.into())
            };
        }
        Ok(banks::configure(&self.sgi(), b, i, t).is_ok())
    }
    /// The trigger `GICR_ICFGR<n>` holds.
    pub fn trigger(&self, intid: u32) -> Result<Trigger> {
        let (b, i) = self.slot(intid)?;
        Ok(banks::trigger(&self.sgi(), b, i))
    }
    /// `gic_irq_set_prio`.
    pub fn set_priority(&self, intid: u32, prio: u8) -> Result<()> {
        let (b, i) = self.slot(intid)?;
        banks::set_priority(&self.sgi(), b, i, prio);
        Ok(())
    }
    /// The priority byte.
    pub fn priority(&self, intid: u32) -> Result<u8> {
        let (b, i) = self.slot(intid)?;
        Ok(banks::priority(&self.sgi(), b, i))
    }
    /// Set or clear the pending state.
    pub fn set_pending(&self, intid: u32, pending: bool) -> Result<()> {
        let (b, i) = self.slot(intid)?;
        banks::poke(
            &self.sgi(),
            b,
            if pending {
                bank::ISPENDR
            } else {
                bank::ICPENDR
            },
            i,
        );
        Ok(())
    }
    /// Is it pending?
    pub fn is_pending(&self, intid: u32) -> Result<bool> {
        let (b, i) = self.slot(intid)?;
        Ok(banks::peek(&self.sgi(), b, bank::ISPENDR, i))
    }
    /// Set (with read-back) or clear the active state.
    pub fn set_active(&self, intid: u32, active: bool) -> Result<()> {
        let (b, i) = self.slot(intid)?;
        if active {
            banks::poke(&self.sgi(), b, bank::ISACTIVER, i);
            let _ = banks::peek(&self.sgi(), b, bank::ISACTIVER, i);
        } else {
            banks::poke(&self.sgi(), b, bank::ICACTIVER, i);
        }
        Ok(())
    }
    /// Is it active?
    pub fn is_active(&self, intid: u32) -> Result<bool> {
        let (b, i) = self.slot(intid)?;
        Ok(banks::peek(&self.sgi(), b, bank::ISACTIVER, i))
    }

    /// Give the register region back.
    pub fn into_regs(self) -> M {
        self.regs
    }
}
