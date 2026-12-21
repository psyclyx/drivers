//! The GICv3 distributor: one per system, owns every SPI's configuration
//! and routing.
//!
//! | Here | Linux (`irq-gic-v3.c`) |
//! |------|------------------------|
//! | [`Distributor::new`] | `gic_validate_dist_version`, `gic_init_bases` (`GICD_TYPER`, quirks, `GICD_TYPER2`) |
//! | [`Distributor::force_security_disabled`] | `gic_prio_init`'s `FLAGS_WORKAROUND_INSECURE` branch |
//! | [`Distributor::init`] | `gic_dist_init` (+ `gic_dist_config`) |
//! | [`Distributor::wait_rwp`] | `gic_dist_wait_for_rwp` |
//! | [`Distributor::enable`] / [`mask_nowait`](Distributor::mask_nowait) / [`mask`](Distributor::mask) | `gic_unmask_irq` / `gic_poke_irq(ICENABLER)` / `gic_mask_irq` |
//! | [`Distributor::set_trigger`] | `gic_set_type` |
//! | [`Distributor::set_priority`] | `gic_irq_set_prio` |
//! | [`Distributor::route`] | `gic_set_affinity` |
//! | [`Distributor::pending_spis`] | exynos_show_wakeup_reason (early wakeup) |
//! | [`Distributor::set_pending`] / [`set_active`](Distributor::set_active) | `gic_irq_set_irqchip_state` |
//!
//! Everything here that changes a register is `&self`: the distributor
//! is shared by every PE and the caller serialises access (Linux's
//! `irq_desc` lock does it there).

use hw::{Diag, Mmio, Sleep, log, wait};

use crate::banks;
use crate::ctrl::{Config, RwpPending};
use crate::error::{Error, Invalid, Result, Unsupported, Wait};
use crate::quirks::Quirks;
use crate::regs::{
    GicdCtlr, GicdTyper, GicdTyper2, Iidr, Irouter, PIDR2_ARCH_GICV3, PIDR2_ARCH_GICV4,
    PIDR2_ARCH_MASK, bank, espi, gicd,
};
use crate::wire::intid::{
    Bank, ESPI_BASE_INTID, Trigger, bit_reg, dist_has, espi_nr, id_nr, line_nr, locate, router_reg,
};
use crate::wire::prio::{Priorities, repeat_byte};

// Before the only await, the destination is unchanged. Reading the
// enable back orders ICENABLER before a compensating ISENABLER even
// on an aborted wait (Arm IHI 0069G section 12.1.3). Only a change to IROUTER
// relies on the disable having propagated to the other GIC components.
struct RestoreEnable<'a, M: Mmio> {
    regs: &'a M,
    offset: usize,
    bit: u32,
    armed: bool,
}

impl<M: Mmio> RestoreEnable<'_, M> {
    fn enabled(&self) -> Result<bool> {
        let word = self.regs.read32(self.offset);
        // Every bit could be set. CTLR has reserved bits.
        if word == u32::MAX && self.regs.read(gicd::CTLR).is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(word & self.bit != 0)
    }

    fn restore(&mut self) -> Result<bool> {
        if core::mem::take(&mut self.armed) && !self.enabled()? {
            self.regs.write32(self.offset, self.bit);
            return self.enabled();
        }
        Ok(true)
    }
}

impl<M: Mmio> Drop for RestoreEnable<'_, M> {
    fn drop(&mut self) {
        let _ = self.restore();
    }
}

// The affinity fields do not select a target in 1-of-N mode.
fn destination(route: u64) -> u64 {
    if Irouter(route).is_set(Irouter::IRM) {
        Irouter::IRM.mask()
    } else {
        crate::wire::affinity::cpu_to_affinity(route, false)
    }
}

/// The distributor.
#[derive(Debug)]
pub struct Distributor<M: Mmio> {
    regs: M,
    cfg: Config,
    typer: GicdTyper,
    typer2: GicdTyper2,
    iidr: Iidr,
    arch: u32,
}

impl<M: Mmio> Distributor<M> {
    /// Attach: check `GICD_PIDR2` names GICv3/v4 (`gic_validate_dist_version`),
    /// read `GICD_TYPER` (with the HIP06/07 fix-up), `GICD_IIDR` and, unless
    /// Cavium 38539 forbids it, `GICD_TYPER2`. Writes nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let pidr2 = regs.read(gicd::PIDR2);
        if pidr2 == u32::MAX {
            return Err(Error::Gone);
        }
        let arch = pidr2 & PIDR2_ARCH_MASK;
        if arch != PIDR2_ARCH_GICV3 && arch != PIDR2_ARCH_GICV4 {
            return Err(Unsupported::NotGicV3 { arch: arch >> 4 }.into());
        }
        let mut typer = regs.read(gicd::TYPER);
        // An all-ones `GICD_TYPER` names 32-bit INTIDs (IDbits 31, outside
        // the architecture's 16..24) and 1020 SPIs: the frame left after
        // `PIDR2` was read. Linux checks only `PIDR2`.
        if typer.is_all_ones() {
            return Err(Error::Gone);
        }
        if cfg.quirks.contains(Quirks::HIP06_07_ESPI) && typer.is_set(GicdTyper::ESPI) {
            // gic_enable_quirk_hip06_07: "Zero both ESPI and the RES0 field next to it".
            typer = GicdTyper(typer.0 & !(0b11 << 8));
        }
        let typer2 = if cfg.quirks.contains(Quirks::CAVIUM_ERRATUM_38539) {
            GicdTyper2(0)
        } else {
            regs.read(gicd::TYPER2)
        };
        // `GICD_TYPER2` has RES0 bits; an all-ones `GICD_IIDR` would be
        // JEP106 bank 16 code 0x7f, which no implementer has.
        let iidr = regs.read(gicd::IIDR);
        if typer2.is_all_ones() || iidr.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(Self {
            iidr,
            regs,
            cfg,
            typer,
            typer2,
            arch: arch >> 4,
        })
    }

    /// The register region.
    pub fn regs(&self) -> &M {
        &self.regs
    }
    /// The configuration.
    pub fn config(&self) -> &Config {
        &self.cfg
    }
    /// The quirks in effect.
    pub fn quirks(&self) -> Quirks {
        self.cfg.quirks
    }
    /// `GICD_TYPER` as the driver uses it (after quirk fix-ups).
    pub fn typer(&self) -> GicdTyper {
        self.typer
    }
    /// `GICD_TYPER2` (zero where Cavium 38539 forbids reading it).
    pub fn typer2(&self) -> GicdTyper2 {
        self.typer2
    }
    /// `GICD_IIDR`.
    pub fn iidr(&self) -> Iidr {
        self.iidr
    }
    /// 3 or 4.
    pub fn arch(&self) -> u32 {
        self.arch
    }
    /// `GIC_LINE_NR`: one past the last SPI.
    pub fn line_nr(&self) -> u32 {
        line_nr(self.typer)
    }
    /// `GIC_ESPI_NR`.
    pub fn espi_nr(&self) -> u32 {
        espi_nr(self.typer)
    }
    /// `GIC_ID_NR`.
    pub fn id_nr(&self) -> u32 {
        id_nr(self.typer)
    }
    /// `GICD_TYPER.RSS` (`gic_data.has_rss`).
    pub fn has_rss(&self) -> bool {
        self.typer.is_set(GicdTyper::RSS)
    }
    /// `GICD_TYPER.LPIS`: an ITS can be used (not by this crate).
    pub fn has_lpis(&self) -> bool {
        self.typer.is_set(GicdTyper::LPIS)
    }
    /// `gic_dist_security_disabled`: `GICD_CTLR.DS`.
    pub fn security_disabled(&self) -> bool {
        self.regs.read(gicd::CTLR).is_set(GicdCtlr::DS)
    }

    /// `gic_dist_wait_for_rwp`: the write behind `pending` has taken
    /// effect.
    pub async fn wait_rwp<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        pending: RwpPending,
    ) -> Result<()> {
        drop(pending);
        self.rwp(hal).await
    }

    /// `gic_dist_wait_for_rwp` after a write this module made.
    async fn rwp<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let bound = self.cfg.timeouts.rwp;
        wait::bit(
            hal,
            Wait::DistRwp,
            &self.regs,
            gicd::CTLR,
            GicdCtlr::RWP,
            false,
            bound,
        )
        .await?;
        Ok(())
    }

    /// The `FLAGS_WORKAROUND_INSECURE` branch of `gic_prio_init`: with the
    /// quirk, Group 0 ours (`group0`) and security still enabled, set
    /// `GICD_CTLR.DS`. Returns `GICD_CTLR.DS` afterwards. Without the quirk
    /// it only reads.
    pub async fn force_security_disabled<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        group0: bool,
    ) -> Result<bool> {
        let ds = self.security_disabled();
        if !self.cfg.quirks.contains(Quirks::INSECURE) || ds {
            return Ok(ds);
        }
        if !group0 {
            log!(hal, Warn, "broken GIC integration, pNMI forbidden");
            return Ok(false);
        }
        self.regs.modify(gicd::CTLR, |c| c.with(GicdCtlr::DS, 1));
        self.rwp(hal).await?;
        let ds = self.security_disabled();
        if ds {
            log!(hal, Warn, "broken GIC integration, security disabled");
        }
        Ok(ds)
    }

    /// `gic_dist_init`: disable, make every SPI and ESPI non-secure Group 1,
    /// level-triggered, at `prio.irq`, inactive and disabled; enable with
    /// affinity routing and Group 1 (and `nASSGIreq` where `GICD_TYPER2`
    /// offers it); route every SPI to `boot_affinity`
    /// ([`cpu_to_affinity`](crate::wire::affinity::cpu_to_affinity) of the
    /// boot PE).
    pub async fn init<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        prio: &Priorities,
        boot_affinity: u64,
    ) -> Result<()> {
        let r = &self.regs;
        let lines = self.line_nr();
        let espis = self.espi_nr();
        log!(hal, Info, "{} SPIs implemented", lines - 32);
        log!(hal, Info, "{espis} Extended SPIs implemented");

        r.write(gicd::CTLR, GicdCtlr(0));
        self.rwp(hal).await?;

        for i in (32..lines).step_by(32) {
            r.write32(bank::IGROUPR + (i / 8) as usize, !0);
        }
        for i in (0..espis).step_by(32) {
            r.write32(espi::ICENABLER + (i / 8) as usize, !0);
            r.write32(espi::ICACTIVER + (i / 8) as usize, !0);
        }
        for i in (0..espis).step_by(32) {
            r.write32(espi::IGROUPR + (i / 8) as usize, !0);
        }
        for i in (0..espis).step_by(16) {
            r.write32(espi::ICFGR + (i / 4) as usize, 0);
        }
        for i in (0..espis).step_by(4) {
            r.write32(espi::IPRIORITYR + i as usize, repeat_byte(prio.irq));
        }
        banks::dist_config(r, lines, prio.irq);

        let mut ctlr = GicdCtlr(0)
            .with(GicdCtlr::ARE_NS, 1)
            .with(GicdCtlr::ENABLE_G1A, 1)
            .with(GicdCtlr::ENABLE_G1, 1);
        if self.typer2.is_set(GicdTyper2::N_ASSGI_CAP) {
            log!(hal, Info, "enabling SGIs without active state");
            ctlr = ctlr.with(GicdCtlr::N_ASSGI_REQ, 1);
        }
        r.write(gicd::CTLR, ctlr);
        self.rwp(hal).await?;

        for i in 32..lines {
            r.write64(router_reg(gicd::IROUTER.offset, i), boot_affinity);
        }
        for i in 0..espis {
            r.write64(router_reg(espi::IROUTER, i), boot_affinity);
        }
        Ok(())
    }

    /// The bank and index of an INTID this distributor holds.
    #[inline]
    fn slot(&self, intid: u32) -> Result<(Bank, u32)> {
        match locate(intid) {
            Some(s) if dist_has(self.typer, intid) => Ok(s),
            _ => Err(Invalid::NotHere { intid }.into()),
        }
    }

    /// `gic_unmask_irq`: set the enable bit.
    #[inline]
    pub fn enable(&self, intid: u32) -> Result<()> {
        let (b, i) = self.slot(intid)?;
        banks::poke(&self.regs, b, bank::ISENABLER, i);
        Ok(())
    }
    /// `gic_mask_irq`'s synchronous half (`gic_poke_irq(ICENABLER)`):
    /// clear the enable bit and return at once. The distributor may still
    /// forward the interrupt until [`wait_rwp`](Self::wait_rwp) returns.
    #[inline]
    pub fn mask_nowait(&self, intid: u32) -> Result<RwpPending> {
        let (b, i) = self.slot(intid)?;
        banks::poke(&self.regs, b, bank::ICENABLER, i);
        Ok(RwpPending::new())
    }
    /// `gic_mask_irq`: [`mask_nowait`](Self::mask_nowait), then
    /// [`wait_rwp`](Self::wait_rwp).
    pub async fn mask<H: Sleep + Diag + ?Sized>(&self, hal: &H, intid: u32) -> Result<()> {
        let pending = self.mask_nowait(intid)?;
        self.wait_rwp(hal, pending).await
    }
    /// Is the interrupt enabled?
    pub fn is_enabled(&self, intid: u32) -> Result<bool> {
        let (b, i) = self.slot(intid)?;
        Ok(banks::peek(&self.regs, b, bank::ISENABLER, i))
    }

    /// `gic_set_type` for an SPI/ESPI (`IRQ_TYPE_LEVEL_HIGH` or
    /// `IRQ_TYPE_EDGE_RISING`); a write that does not stick is an error.
    pub fn set_trigger(&self, intid: u32, t: Trigger) -> Result<()> {
        let (b, i) = self.slot(intid)?;
        if banks::configure(&self.regs, b, i, t)? {
            Ok(())
        } else {
            Err(Invalid::TriggerNotAccepted { intid }.into())
        }
    }
    /// The trigger `GICD_ICFGR` holds.
    pub fn trigger(&self, intid: u32) -> Result<Trigger> {
        let (b, i) = self.slot(intid)?;
        Ok(banks::trigger(&self.regs, b, i))
    }

    /// `gic_irq_set_prio`.
    pub fn set_priority(&self, intid: u32, prio: u8) -> Result<()> {
        let (b, i) = self.slot(intid)?;
        banks::set_priority(&self.regs, b, i, prio);
        Ok(())
    }
    /// The priority byte.
    pub fn priority(&self, intid: u32) -> Result<u8> {
        let (b, i) = self.slot(intid)?;
        Ok(banks::priority(&self.regs, b, i))
    }

    /// `gic_set_affinity`: route the SPI to `affinity` (IROUTER layout,
    /// [`cpu_to_affinity`](crate::wire::affinity::cpu_to_affinity)). An
    /// enabled interrupt is masked around the write, as Linux does.
    /// Wait for `RWP` even after a preceding `mask_nowait`.
    ///
    /// Serialize this INTID through completion or drop. Dropping during the
    /// wait leaves the destination untouched and restores an initial enable
    /// by ordered distributor readback. No CPU-interface quiescence is
    /// implied on abort. Check `is_enabled` after abort on a faulty bus.
    /// A refused route is rolled back before unmasking. Failed rollback
    /// or a refused enable leaves the interrupt masked.
    pub async fn route<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        intid: u32,
        affinity: u64,
    ) -> Result<()> {
        let (b, i) = self.slot(intid)?;
        let (offset, bit) = bit_reg(b.offset(bank::ISENABLER), i);
        let mut restore = RestoreEnable {
            regs: &self.regs,
            offset,
            bit,
            armed: false,
        };
        restore.armed = restore.enabled()?;
        if restore.armed {
            banks::poke(&self.regs, b, bank::ICENABLER, i);
        }
        self.rwp(hal).await?;
        let refused = Invalid::RouteNotAccepted { intid };
        if restore.enabled()? {
            return Err(refused.into());
        }

        let prior = self.routing(intid)?;
        let router = router_reg(b.offset(gicd::IROUTER.offset), i);
        let enabled = core::mem::take(&mut restore.armed);
        self.regs.write64(router, affinity);
        let actual = destination(self.routing(intid)?);
        if actual != destination(affinity) {
            // A split MMIO write may have changed just one half.
            if actual != destination(prior) {
                self.regs.write64(router, prior);
                if destination(self.routing(intid)?) != destination(prior) {
                    return Err(refused.into());
                }
            }
            restore.armed = enabled;
            return Err(refused.into());
        }
        restore.armed = enabled;
        if !restore.restore()? {
            return Err(refused.into());
        }
        Ok(())
    }
    /// The affinity `GICD_IROUTER` holds. All ones (bits 40..63 are RES0)
    /// is `Error::Gone`.
    pub fn routing(&self, intid: u32) -> Result<u64> {
        let (b, i) = self.slot(intid)?;
        match self
            .regs
            .read64(router_reg(b.offset(gicd::IROUTER.offset), i))
        {
            u64::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }

    /// `gic_irq_set_irqchip_state(IRQCHIP_STATE_PENDING)`.
    pub fn set_pending(&self, intid: u32, pending: bool) -> Result<()> {
        let (b, i) = self.slot(intid)?;
        let reg = if pending {
            bank::ISPENDR
        } else {
            bank::ICPENDR
        };
        banks::poke(&self.regs, b, reg, i);
        Ok(())
    }
    /// `gic_irq_get_irqchip_state(IRQCHIP_STATE_PENDING)`.
    pub fn is_pending(&self, intid: u32) -> Result<bool> {
        let (b, i) = self.slot(intid)?;
        Ok(banks::peek(&self.regs, b, bank::ISPENDR, i))
    }

    /// Sample pending ordinary SPIs, including masked lines, on e.g. an
    /// aborted suspend. Word zero of the result is GICD_ISPENDR1 (INTIDs
    /// 32..63). Read each bank once without acknowledging any interrupt.
    ///
    /// Returns the number of words filled, limited by the implemented range
    /// and the caller's buffer. Banks can change between reads. Discard
    /// the result on removal. Private and extended interrupts are excluded.
    pub fn pending_spis(&self, words: &mut [u32]) -> Result<usize> {
        let lines = self.line_nr() - 32;
        let count = words.len().min(lines.div_ceil(32) as usize);
        for (index, word) in words[..count].iter_mut().enumerate() {
            let valid = (lines - index as u32 * 32).min(32);
            *word = self.regs.read(gicd::ISPENDR.at(index + 1, 4)) & (u32::MAX >> (32 - valid));
        }
        // All 32 interrupts in a word can legitimately be pending.
        if count != 0 && self.regs.read(gicd::TYPER).is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(count)
    }
    /// `gic_irq_set_irqchip_state(IRQCHIP_STATE_ACTIVE)`, with the read-back
    /// Linux forces after setting the active state. Clearing it is also the
    /// GIC-700 2941627 deactivation (`gic_eoi_irq`'s `GICD_ICACTIVER` poke).
    pub fn set_active(&self, intid: u32, active: bool) -> Result<()> {
        let (b, i) = self.slot(intid)?;
        if active {
            banks::poke(&self.regs, b, bank::ISACTIVER, i);
            let _ = banks::peek(&self.regs, b, bank::ISACTIVER, i);
        } else {
            banks::poke(&self.regs, b, bank::ICACTIVER, i);
        }
        Ok(())
    }
    /// `gic_irq_get_irqchip_state(IRQCHIP_STATE_ACTIVE)`.
    pub fn is_active(&self, intid: u32) -> Result<bool> {
        let (b, i) = self.slot(intid)?;
        Ok(banks::peek(&self.regs, b, bank::ISACTIVER, i))
    }

    /// Is `intid` an SPI/ESPI this distributor implements?
    pub fn has(&self, intid: u32) -> bool {
        dist_has(self.typer, intid)
    }
    /// The first ESPI INTID (`ESPI_BASE_INTID`).
    pub const ESPI_BASE: u32 = ESPI_BASE_INTID;

    /// Give the register region back.
    pub fn into_regs(self) -> M {
        self.regs
    }
}
