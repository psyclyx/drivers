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

use hw::{Diag, Mmio, Sleep, Window, wait};

use crate::banks;
use crate::ctrl::{Config, RwpPending};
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
    // `__gic_populate_rdist` reads `GICR_PIDR2` and stops ("No
    // redistributor present") on anything but v3/v4; all ones is the
    // region gone, not a missing redistributor, and so is an all-ones
    // `GICR_TYPER` in the walk (its Last bit would end it quietly).
    let pidr2 = region.read32(gicr::PIDR2.offset);
    if pidr2 == u32::MAX {
        return Err(Error::Gone);
    }
    let arch = pidr2 & PIDR2_ARCH_MASK;
    if arch != PIDR2_ARCH_GICV3 && arch != PIDR2_ARCH_GICV4 {
        return Err(none);
    }
    let mut off = 0usize;
    while off < len {
        let typer = GicrTyper(region.read64(off + gicr::TYPER.offset));
        if typer.0 == u64::MAX {
            return Err(Error::Gone);
        }
        if typer.get(GicrTyper::AFFINITY) == u64::from(want) {
            return Ok(off);
        }
        if single || typer.is_set(GicrTyper::LAST) {
            break;
        }
        off = off.saturating_add(match stride {
            Some(s) if s > 0 => s,
            _ if typer.is_set(GicrTyper::VLPIS) => gicr::STRIDE_V4,
            _ => gicr::STRIDE_V3,
        });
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
            return Err(Error::Gone);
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

    /// `gic_redist_wait_for_rwp`: the write behind `pending` has taken
    /// effect.
    pub async fn wait_rwp<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        pending: RwpPending,
    ) -> Result<()> {
        drop(pending);
        self.rwp(hal).await
    }

    /// `gic_redist_wait_for_rwp` after a write this module made.
    async fn rwp<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let bound = self.cfg.timeouts.rwp;
        wait::bit(
            hal,
            Wait::RedistRwp,
            &self.regs,
            gicr::CTLR,
            GicrCtlr::RWP,
            false,
            bound,
        )
        .await?;
        Ok(())
    }

    fn waker(&self) -> Result<GicrWaker> {
        let value = self.regs.read(gicr::WAKER);
        if value.0 == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(value)
    }

    async fn children<H: Sleep + Diag + ?Sized>(&self, hal: &H, sleep: bool) -> Result<GicrWaker> {
        Ok(wait::bit(
            hal,
            if sleep {
                Wait::RedistSleep
            } else {
                Wait::RedistWake
            },
            &self.regs,
            gicr::WAKER,
            GicrWaker::CHILDREN_ASLEEP,
            sleep,
            self.cfg.timeouts.waker,
        )
        .await?)
    }

    // Arm IHI 0069, GICR_WAKER. On failed powerdown, clearing
    // ProcessorSleep before ChildrenAsleep reaches one is unpredictable.
    // The request and acknowledgement live in hardware, including after a
    // cancelled wait. Finish either direction before reversing it.
    async fn transition<H: Sleep + Diag + ?Sized>(&self, hal: &H, sleep: bool) -> Result<bool> {
        if self.cfg.quirks.contains(Quirks::GICR_WAKER_MSM8996) {
            return Ok(false);
        }
        let mut value = self.waker()?;
        let requested = value.is_set(GicrWaker::PROCESSOR_SLEEP);
        if requested != sleep {
            if value.is_set(GicrWaker::CHILDREN_ASLEEP) != requested {
                value = self.children(hal, requested).await?;
            }
            self.regs.write(
                gicr::WAKER,
                value.with(GicrWaker::PROCESSOR_SLEEP, u32::from(sleep)),
            );
            if sleep && !self.waker()?.is_set(GicrWaker::PROCESSOR_SLEEP) {
                return Ok(false);
            }
        }
        self.children(hal, sleep).await?;
        Ok(true)
    }

    /// `gic_enable_redist(true)`. Finish any interrupted sleep, clear
    /// `ProcessorSleep` and wait for `ChildrenAsleep` to clear. A no-op
    /// with the MSM8996 quirk. Restore the CPU interface only on success.
    pub async fn wake<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        self.transition(hal, false).await?;
        Ok(())
    }

    /// `gic_enable_redist(false)`. Disable CPU-interface interrupt groups
    /// first. Finish any interrupted wake, set `ProcessorSleep` and wait
    /// for `ChildrenAsleep`. `Ok(false)` indicates no writable PM control.
    pub async fn sleep<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<bool> {
        self.transition(hal, true).await
    }

    /// `gic_cpu_init`, the redistributor half: every SGI and PPI
    /// non-secure Group 1, deactivated, disabled, at `prio.irq`; then wait
    /// for `RWP`. Call after [`wake`](Self::wake).
    pub async fn init<H: Sleep + Diag + ?Sized>(&self, hal: &H, prio: &Priorities) -> Result<()> {
        let nr = self.nr_ppis() + crate::wire::intid::SGI_NR;
        let sgi = self.sgi();
        for i in (0..nr).step_by(32) {
            sgi.write32(bank::IGROUPR + (i / 8) as usize, !0);
        }
        banks::cpu_config(&sgi, nr, prio.irq);
        self.rwp(hal).await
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
    /// `gic_mask_irq`'s synchronous half: clear the enable bit and return
    /// at once; the interrupt may still be forwarded until
    /// [`wait_rwp`](Self::wait_rwp) returns.
    #[inline]
    pub fn mask_nowait(&self, intid: u32) -> Result<RwpPending> {
        let (b, i) = self.slot(intid)?;
        banks::poke(&self.sgi(), b, bank::ICENABLER, i);
        Ok(RwpPending::new())
    }
    /// `gic_mask_irq`: [`mask_nowait`](Self::mask_nowait), then
    /// [`wait_rwp`](Self::wait_rwp) on `GICR_CTLR.RWP`.
    pub async fn mask<H: Sleep + Diag + ?Sized>(&self, hal: &H, intid: u32) -> Result<()> {
        let pending = self.mask_nowait(intid)?;
        self.wait_rwp(hal, pending).await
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
        banks::configure(&self.sgi(), b, i, t)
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
