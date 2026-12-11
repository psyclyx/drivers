//! The GICv3 CPU interface: one per PE, reached through system registers
//! ([`CpuIf`]). This is the interrupt data path.
//!
//! | Here | Linux (`irq-gic-v3.c`) |
//! |------|------------------------|
//! | [`CpuInterface::enable_sre`] | `gic_cpu_sys_reg_enable` → `gic_enable_sre` |
//! | [`CpuInterface::has_group0`] | `gic_has_group0` |
//! | [`CpuInterface::init`] | `gic_cpu_sys_reg_init` |
//! | [`CpuInterface::ack`] | `__gic_handle_irq_from_irqson` → `gic_read_iar`, `gic_complete_ack` |
//! | [`CpuInterface::eoi`] | `gic_eoi_irq` / `gic_eoimode1_eoi_irq` |
//! | [`CpuInterface::deactivate_unhandled`] | `gic_deactivate_unhandled` |
//! | [`CpuInterface::send_sgi`] | `gic_ipi_send_mask` → `gic_compute_target_list`, `gic_send_sgi` |
//! | [`CpuInterface::stop`] | `gic_cpu_pm_notifier(CPU_PM_ENTER)` |

use hw::{Barrier, Fence};

use crate::ctrl::Config;
use crate::error::{Invalid, Result, Unsupported};
use crate::quirks::Quirks;
use crate::regs::{IccCtlr, IccSre};
use crate::sysreg::CpuIf;
use crate::wire::affinity::{TargetLists, sgi1r};
use crate::wire::intid::{LPI_BASE, Range, SGI_NR, is_special};
use crate::wire::prio::{ap_regs, group0_probe, pribits};

/// One PE's CPU interface.
#[derive(Debug)]
pub struct CpuInterface<C: CpuIf> {
    regs: C,
    split_eoi: bool,
    pmr: u8,
    pribits: u32,
    rss: bool,
    erratum_2941627: bool,
}

impl<C: CpuIf> CpuInterface<C> {
    /// Attach: read `ICC_CTLR_EL1` for the implemented priority bits.
    /// Writes nothing.
    pub fn new(regs: C, cfg: &Config) -> Self {
        let ctlr = regs.ctlr();
        Self {
            pribits: pribits(ctlr),
            rss: ctlr.is_set(IccCtlr::RSS),
            regs,
            split_eoi: cfg.split_eoi,
            pmr: cfg.pmr,
            erratum_2941627: cfg.quirks.contains(Quirks::ARM64_2941627),
        }
    }

    /// The register handle.
    pub fn regs(&self) -> &C {
        &self.regs
    }
    /// Implemented priority bits (`gic_get_pribits`).
    pub fn pribits(&self) -> u32 {
        self.pribits
    }
    /// `ICC_CTLR_EL1.RSS` as read at [`init`](Self::init) (`has_rss`).
    pub fn has_rss(&self) -> bool {
        self.rss
    }
    /// EOI mode 1 in use.
    pub fn split_eoi(&self) -> bool {
        self.split_eoi
    }

    /// `gic_enable_sre`: set `ICC_SRE_EL1.SRE` if firmware has not, and
    /// check that it stuck (it does not when EL2 keeps the memory-mapped
    /// interface: "unable to set SRE (disabled at EL2), panic ahead").
    pub fn enable_sre(&self) -> Result<()> {
        let v = self.regs.sre();
        if v.is_set(IccSre::SRE) {
            return Ok(());
        }
        self.regs.set_sre(v.with(IccSre::SRE, 1));
        if self.regs.sre().is_set(IccSre::SRE) {
            Ok(())
        } else {
            Err(Unsupported::SreDisabled.into())
        }
    }

    /// `gic_has_group0`: write the highest non-zero priority to `PMR` and
    /// read it back. With `SCR_EL3.FIQ` set the non-secure view shifts it
    /// to zero, meaning Group 0 belongs to EL3. `PMR` is restored.
    pub fn has_group0(&self) -> bool {
        let old = self.regs.pmr();
        self.regs.set_pmr(group0_probe(self.pribits));
        let val = self.regs.pmr();
        self.regs.set_pmr(old);
        val != 0
    }

    /// `gic_cpu_sys_reg_init`: priority mask, `BPR1` back to its reset
    /// value, the EOI mode, every active-priority register cleared (Group 0
    /// first, when `group0`), then Group 1 on; records `ICC_CTLR_EL1.RSS`.
    pub fn init(&mut self, group0: bool) {
        let r = &self.regs;
        r.set_pmr(self.pmr);
        r.set_bpr1(0);
        r.set_ctlr(IccCtlr(0).with(IccCtlr::EOIMODE, u32::from(self.split_eoi)));
        let n = ap_regs(self.pribits);
        if group0 {
            for i in (0..n).rev() {
                r.set_ap0r(i, 0);
            }
            r.isb();
        }
        for i in (0..n).rev() {
            r.set_ap1r(i, 0);
        }
        r.isb();
        r.set_igrpen1(true);
        self.rss = r.ctlr().is_set(IccCtlr::RSS);
    }

    /// Acknowledge the highest-priority pending interrupt: read
    /// `ICC_IAR1_EL1`; `None` for a spurious/special INTID. In EOI mode 1
    /// this also drops the running priority (`gic_complete_ack`), so the
    /// handler runs preemptible by higher priorities; finish with
    /// [`eoi`](Self::eoi) either way.
    #[inline]
    pub fn ack(&self) -> Option<u32> {
        let intid = self.regs.iar1();
        if is_special(intid) {
            return None;
        }
        if self.split_eoi {
            self.regs.set_eoir1(intid);
        }
        self.regs.isb();
        Some(intid)
    }

    /// End the interrupt: deactivate through `ICC_DIR_EL1` (mode 1; LPIs
    /// have no active state) or drop priority and deactivate through
    /// `ICC_EOIR1_EL1` (mode 0).
    #[inline]
    pub fn eoi(&self, intid: u32) {
        if self.split_eoi {
            if intid < LPI_BASE {
                self.regs.set_dir(intid);
                self.regs.isb();
            }
        } else {
            self.regs.set_eoir1(intid);
            self.regs.isb();
        }
    }

    /// GIC-700 erratum 2941627: after [`eoi`](Self::eoi) of an SPI routed
    /// to another PE, the caller must also issue a full barrier and clear
    /// the active state in the distributor
    /// ([`Distributor::set_active`](crate::Distributor::set_active)`(intid, false)`).
    /// `routed_here` is whether the SPI's effective affinity is this PE.
    #[inline]
    pub fn needs_dist_deactivate(&self, intid: u32, routed_here: bool) -> bool {
        self.erratum_2941627
            && !routed_here
            && matches!(Range::of(intid), Some(Range::Spi | Range::Espi))
    }

    /// `gic_deactivate_unhandled`: an acknowledged INTID nobody claimed.
    pub fn deactivate_unhandled(&self, intid: u32) {
        if self.split_eoi {
            if intid < LPI_BASE {
                self.regs.set_dir(intid);
                self.regs.isb();
            }
        } else {
            self.regs.set_eoir1(intid);
            self.regs.isb();
        }
    }

    /// `gic_ipi_send_mask`: raise SGI `intid` on every PE in `targets`
    /// (routing affinities, in the caller's CPU order). Stores to normal
    /// memory are ordered before the SGI (`dsb(ishst)`, here
    /// [`Fence::DmaWrite`]) and an `isb` follows the writes.
    pub fn send_sgi<B: Barrier + ?Sized>(
        &self,
        hal: &B,
        targets: &[u64],
        intid: u32,
    ) -> Result<()> {
        if intid >= SGI_NR {
            return Err(Invalid::NotSgi { intid }.into());
        }
        hal.fence(Fence::DmaWrite);
        for (cluster, tlist) in TargetLists::new(targets) {
            self.regs.set_sgi1r(sgi1r(cluster, tlist, intid));
        }
        self.regs.isb();
        Ok(())
    }

    /// The highest-priority pending Group 1 INTID, without acknowledging
    /// it (`ICC_HPPIR1_EL1`); `None` when nothing is pending.
    #[inline]
    pub fn pending(&self) -> Option<u32> {
        let i = self.regs.hppir1();
        (!is_special(i)).then_some(i)
    }
    /// `ICC_RPR_EL1`.
    pub fn running_priority(&self) -> u8 {
        self.regs.rpr()
    }
    /// Write `ICC_PMR_EL1` (what `local_irq_disable` does with pseudo-NMIs).
    pub fn set_priority_mask(&self, pmr: u8) {
        self.regs.set_pmr(pmr);
    }

    /// `gic_cpu_pm_notifier(CPU_PM_ENTER)`: Group 1 off (`gic_write_grpen1(0)`);
    /// follow with [`Redistributor::sleep`](crate::Redistributor::sleep).
    pub fn stop(&self) {
        self.regs.set_igrpen1(false);
    }

    /// Give the register handle back.
    pub fn into_regs(self) -> C {
        self.regs
    }
}
