//! GICv2 (`irq-gic.c`): a memory-mapped distributor with the SGI/PPI
//! banks in it (banked per CPU) and a memory-mapped CPU interface. The
//! per-interrupt banks are the GICv3 ones, so this module only adds what
//! differs: `ITARGETSR` routing, `GICD_SGIR`, and `GICC_*`.
//!
//! | Here | Linux (`irq-gic.c`) |
//! |------|---------------------|
//! | [`Distributor::new`] | `gic_init_bases` (`gic_irqs` from `GIC_DIST_CTR`) |
//! | [`Distributor::init`] | `gic_dist_init` |
//! | [`Distributor::cpu_mask`] | `gic_get_cpumask` |
//! | [`Distributor::set_targets`] | `gic_set_affinity` (with `rmw_writeb` for the EMEV2 quirk) |
//! | [`Distributor::send_sgi`] | `gic_ipi_send_mask` |
//! | [`CpuInterface::init`] | `gic_cpu_init` → `gic_cpu_config`, `gic_cpu_if_up` |
//! | [`CpuInterface::ack`] / [`eoi`](CpuInterface::eoi) | `gic_handle_irq` / `gic_eoi_irq`, `gic_eoimode1_eoi_irq` |
//! | [`CpuInterface::stop`] | `gic_cpu_if_down` |

use hw::{Barrier, Fence, Mmio};

use crate::banks;
use crate::ctrl::Config;
use crate::error::{Error, Invalid, Result};
use crate::quirks::Quirks;
use crate::regs::{GiccCtlr, GicdCtlr, GicdTyper, Iidr, bank, gicc, gicv2};
use crate::wire::intid::{Bank, Range, SGI_NR, Trigger, is_special, line_nr};

/// A GICv2 distributor.
#[derive(Debug)]
pub struct Distributor<M: Mmio> {
    regs: M,
    cfg: Config,
    typer: GicdTyper,
    gic_irqs: u32,
}

impl<M: Mmio> Distributor<M> {
    /// Attach: read `GIC_DIST_CTR` for the number of interrupt lines.
    /// Writes nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let typer = regs.read(gicv2::CTR);
        if typer.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(Self {
            gic_irqs: line_nr(typer),
            regs,
            cfg,
            typer,
        })
    }
    /// The register region.
    pub fn regs(&self) -> &M {
        &self.regs
    }
    /// `GIC_DIST_CTR`.
    pub fn typer(&self) -> GicdTyper {
        self.typer
    }
    /// `GIC_DIST_IIDR`.
    pub fn iidr(&self) -> Iidr {
        self.regs.read(gicv2::IIDR)
    }
    /// `gic_irqs`: one past the last INTID.
    pub fn gic_irqs(&self) -> u32 {
        self.gic_irqs
    }
    /// CPU interfaces implemented (`CPUNumber + 1`).
    pub fn cpus(&self) -> u32 {
        self.typer.get(GicdTyper::CPU_NUMBER) + 1
    }

    /// `gic_get_cpumask`: this CPU's bit in `ITARGETSR`, read from the
    /// banked SGI/PPI target bytes (the first non-zero word, folded).
    ///
    /// `Error::Gone` on an all-ones word: each banked byte reads as the
    /// reading CPU's own single bit, so all ones is a departed frame
    /// (Linux would target every SPI at CPUs 0-7).
    pub fn cpu_mask(&self) -> Result<u8> {
        let mut mask = 0u32;
        for i in (0..32).step_by(4) {
            mask = self.regs.read32(bank::ITARGETSR + i);
            if mask == u32::MAX {
                return Err(Error::Gone);
            }
            mask |= mask >> 16;
            mask |= mask >> 8;
            if mask != 0 {
                break;
            }
        }
        Ok(mask as u8)
    }

    /// `gic_dist_init`: disable; every SPI targeted at this CPU,
    /// level-triggered, at `GICD_INT_DEF_PRI`, inactive and disabled;
    /// enable. `Error::Gone` as for [`cpu_mask`](Self::cpu_mask).
    pub fn init(&self) -> Result<()> {
        let r = &self.regs;
        r.write(gicv2::CTRL, GicdCtlr(0));
        let mut cpumask = u32::from(self.cpu_mask()?);
        cpumask |= cpumask << 8;
        cpumask |= cpumask << 16;
        for i in (32..self.gic_irqs).step_by(4) {
            r.write32(bank::ITARGETSR + i as usize, cpumask);
        }
        banks::dist_config(r, self.gic_irqs, gicv2::INT_DEF_PRI);
        r.write(gicv2::CTRL, GicdCtlr(0).with(GicdCtlr::ENABLE_G1, 1));
        Ok(())
    }

    /// `gic_cpu_config(dist_base, 32, GICD_INT_DEF_PRI)`: this CPU's banked
    /// SGIs and PPIs, deactivated, disabled, at the default priority. Run
    /// on each CPU (part of [`CpuInterface::init`]).
    pub fn cpu_config(&self) {
        banks::cpu_config(&self.regs, 32, gicv2::INT_DEF_PRI);
    }

    #[inline]
    fn slot(&self, intid: u32) -> Result<u32> {
        if intid < self.gic_irqs {
            Ok(intid)
        } else {
            Err(Invalid::NotHere { intid }.into())
        }
    }

    /// `gic_unmask_irq`.
    #[inline]
    pub fn enable(&self, intid: u32) -> Result<()> {
        banks::poke(&self.regs, Bank::Normal, bank::ISENABLER, self.slot(intid)?);
        Ok(())
    }
    /// `gic_mask_irq`: synchronous, GICv2 has no `RWP`.
    #[inline]
    pub fn mask(&self, intid: u32) -> Result<()> {
        banks::poke(&self.regs, Bank::Normal, bank::ICENABLER, self.slot(intid)?);
        Ok(())
    }
    /// Is it enabled?
    pub fn is_enabled(&self, intid: u32) -> Result<bool> {
        Ok(banks::peek(
            &self.regs,
            Bank::Normal,
            bank::ISENABLER,
            self.slot(intid)?,
        ))
    }
    /// `gic_set_type`: SGIs are edge only; an SPI write that does not stick
    /// is an error, a PPI one is `Ok(false)` (Linux warns).
    pub fn set_trigger(&self, intid: u32, t: Trigger) -> Result<bool> {
        let i = self.slot(intid)?;
        match Range::of(intid) {
            Some(Range::Sgi) if t == Trigger::Edge => Ok(true),
            Some(Range::Sgi) => Err(Invalid::Trigger { intid }.into()),
            Some(Range::Ppi) => banks::configure(&self.regs, Bank::Normal, i, t),
            _ if banks::configure(&self.regs, Bank::Normal, i, t)? => Ok(true),
            _ => Err(Invalid::TriggerNotAccepted { intid }.into()),
        }
    }
    /// The trigger `ICFGR` holds.
    pub fn trigger(&self, intid: u32) -> Result<Trigger> {
        Ok(banks::trigger(&self.regs, Bank::Normal, self.slot(intid)?))
    }
    /// Set the priority byte.
    pub fn set_priority(&self, intid: u32, prio: u8) -> Result<()> {
        banks::set_priority(&self.regs, Bank::Normal, self.slot(intid)?, prio);
        Ok(())
    }
    /// The priority byte.
    pub fn priority(&self, intid: u32) -> Result<u8> {
        Ok(banks::priority(&self.regs, Bank::Normal, self.slot(intid)?))
    }
    /// Set or clear the pending state.
    pub fn set_pending(&self, intid: u32, pending: bool) -> Result<()> {
        let reg = if pending {
            bank::ISPENDR
        } else {
            bank::ICPENDR
        };
        banks::poke(&self.regs, Bank::Normal, reg, self.slot(intid)?);
        Ok(())
    }
    /// Is it pending?
    pub fn is_pending(&self, intid: u32) -> Result<bool> {
        Ok(banks::peek(
            &self.regs,
            Bank::Normal,
            bank::ISPENDR,
            self.slot(intid)?,
        ))
    }
    /// Set or clear the active state.
    pub fn set_active(&self, intid: u32, active: bool) -> Result<()> {
        let reg = if active {
            bank::ISACTIVER
        } else {
            bank::ICACTIVER
        };
        banks::poke(&self.regs, Bank::Normal, reg, self.slot(intid)?);
        Ok(())
    }
    /// Is it active?
    pub fn is_active(&self, intid: u32) -> Result<bool> {
        Ok(banks::peek(
            &self.regs,
            Bank::Normal,
            bank::ISACTIVER,
            self.slot(intid)?,
        ))
    }

    /// `gic_set_affinity`: write the SPI's `ITARGETSR` byte (`cpu_mask`
    /// from [`cpu_mask`](Self::cpu_mask) on the target CPU). With
    /// [`Quirks::V2_RMW_ACCESS`] the byte is merged into its word
    /// (`rmw_writeb`), which the caller must serialise.
    pub fn set_targets(&self, intid: u32, cpu_mask: u8) -> Result<()> {
        let i = self.slot(intid)?;
        if i < 32 {
            return Err(Invalid::NotRoutable { intid }.into());
        }
        let off = bank::ITARGETSR + i as usize;
        if self.cfg.quirks.contains(Quirks::V2_RMW_ACCESS) {
            let word = off & !3;
            let shift = (off & 3) * 8;
            let v = (self.regs.read32(word) & !(0xff << shift)) | (u32::from(cpu_mask) << shift);
            self.regs.write32(word, v);
        } else {
            self.regs.write8(off, cpu_mask);
        }
        Ok(())
    }
    /// The SPI's `ITARGETSR` byte.
    pub fn targets(&self, intid: u32) -> Result<u8> {
        let i = self.slot(intid)?;
        Ok(self.regs.read8(bank::ITARGETSR + i as usize))
    }

    /// `gic_ipi_send_mask`: raise SGI `intid` on the CPU interfaces in
    /// `cpu_map` (an OR of [`cpu_mask`](Self::cpu_mask) values), stores to
    /// normal memory ordered before it (`dmb(ishst)`).
    pub fn send_sgi<B: Barrier + ?Sized>(&self, hal: &B, cpu_map: u8, intid: u32) -> Result<()> {
        if intid >= SGI_NR {
            return Err(Invalid::NotSgi { intid }.into());
        }
        hal.fence(Fence::DmaWrite);
        self.regs
            .write(gicv2::SOFTINT, (u32::from(cpu_map) << 16) | intid);
        Ok(())
    }
    /// The single-CPU self-IPI (`TargetListFilter` = 2: "this CPU only").
    pub fn send_sgi_self(&self, intid: u32) -> Result<()> {
        if intid >= SGI_NR {
            return Err(Invalid::NotSgi { intid }.into());
        }
        self.regs.write(gicv2::SOFTINT, (2 << 24) | intid);
        Ok(())
    }

    /// Give the register region back.
    pub fn into_regs(self) -> M {
        self.regs
    }
}

/// What [`CpuInterface::ack`] returns: the INTID and the raw `GICC_IAR`
/// (whose bits 12:10 name an SGI's source CPU and must be written back
/// as is).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ack {
    /// The interrupt.
    pub intid: u32,
    /// `GICC_IAR` as read.
    pub raw: u32,
}

impl Ack {
    /// The CPU that sent an SGI.
    #[must_use]
    pub const fn source_cpu(self) -> u32 {
        (self.raw >> 10) & 0x7
    }
}

/// A GICv2 CPU interface (banked: every CPU sees its own at one address).
#[derive(Debug)]
pub struct CpuInterface<M: Mmio> {
    regs: M,
    split_eoi: bool,
    pmr: u8,
}

impl<M: Mmio> CpuInterface<M> {
    /// Attach. Touches nothing.
    pub fn new(regs: M, cfg: &Config) -> Self {
        Self {
            regs,
            split_eoi: cfg.split_eoi,
            pmr: cfg.pmr,
        }
    }
    /// The register region.
    pub fn regs(&self) -> &M {
        &self.regs
    }

    /// `gic_check_gicv2`: `GICC_IIDR` names an Arm GICv2 (`(v & 0xff0fff) == 0x02043b`).
    pub fn is_arm_gicv2(&self) -> bool {
        self.regs.read(gicc::IDENT).0 & 0x00ff_0fff == 0x0002_043b
    }

    /// `gic_cpu_init` for the primary GIC: this CPU's banked interrupts
    /// configured through `dist`, the priority mask, then `gic_cpu_if_up`
    /// (active priorities cleared on an Arm GICv2, bypass-disable bits
    /// preserved, EOI mode, enable). Returns this CPU's `ITARGETSR` mask.
    /// `Error::Gone` when the distributor's mask or `GICC_CTLR` (bits
    /// 10..31 RES0) reads all ones.
    pub fn init<D: Mmio>(&self, dist: &Distributor<D>) -> Result<u8> {
        let mask = dist.cpu_mask()?;
        dist.cpu_config();
        self.regs.write(gicc::PRIMASK, u32::from(self.pmr));
        if self.is_arm_gicv2() {
            for i in 0..4 {
                self.regs.write(gicc::ACTIVEPRIO.at(i, 4), 0);
            }
        }
        let ctlr = self.regs.read(gicc::CTRL);
        if ctlr.is_all_ones() {
            return Err(Error::Gone);
        }
        let bypass = ctlr.get(GiccCtlr::DIS_BYPASS);
        let ctlr = GiccCtlr(0)
            .with(GiccCtlr::DIS_BYPASS, bypass)
            .with(GiccCtlr::EOIMODE_NS, u32::from(self.split_eoi))
            .with(GiccCtlr::ENABLE_GRP0, 1);
        self.regs.write(gicc::CTRL, ctlr);
        Ok(mask)
    }

    /// `gic_handle_irq`, one pass: read `GICC_IAR`; `None` at 1020..1023;
    /// in EOI mode 1 drop priority at once (`GICC_EOIR`). Finish with
    /// [`eoi`](Self::eoi).
    #[inline]
    pub fn ack(&self) -> Option<Ack> {
        let raw = self.regs.read(gicc::INTACK);
        let intid = raw & gicc::IAR_INT_ID_MASK;
        if is_special(intid) {
            return None;
        }
        if self.split_eoi {
            self.regs.write(gicc::EOI, raw);
        }
        Some(Ack { intid, raw })
    }

    /// `gic_eoimode1_eoi_irq` (`GICC_DIR`) or `gic_eoi_irq` (`GICC_EOIR`),
    /// writing an SGI's raw `IAR` back as Linux's `sgi_intid` does.
    #[inline]
    pub fn eoi(&self, ack: Ack) {
        let v = if ack.intid < SGI_NR {
            ack.raw
        } else {
            ack.intid
        };
        if self.split_eoi {
            self.regs.write(gicc::DEACTIVATE, v);
        } else {
            self.regs.write(gicc::EOI, v);
        }
    }

    /// The highest-priority pending INTID (`GICC_HPPIR`), not acknowledged.
    pub fn pending(&self) -> Option<u32> {
        let i = self.regs.read(gicc::HIGHPRI) & gicc::IAR_INT_ID_MASK;
        (!is_special(i)).then_some(i)
    }

    /// `gic_cpu_if_down`: clear `GICC_ENABLE`.
    pub fn stop(&self) {
        self.regs
            .modify(gicc::CTRL, |c| c.without(GiccCtlr::ENABLE_GRP0));
    }

    /// Give the register region back.
    pub fn into_regs(self) -> M {
        self.regs
    }
}
