//! The GICv3 CPU interface's system registers (`ICC_*_EL1`), as the
//! caller reaches them.
//!
//! A bare-metal caller implements [`CpuIf`] with `mrs`/`msr` (Linux's
//! `arch/arm64/include/asm/arch_gicv3.h`: `gic_read_iar`, `gic_write_eoir`,
//! ...); a hypervisor with its trap handlers; a test with the model's
//! handle. The driver issues every `isb` Linux does through [`CpuIf::isb`].
//! Methods take `&self` like [`Mmio`](pure_hw::Mmio): the interface changes
//! state on its own (an interrupt arrives).

use crate::regs::{IccCtlr, IccSre, Sgi1r};

/// `ICC_*_EL1`, Group 1 non-secure view.
pub trait CpuIf {
    /// `ICC_SRE_EL1`.
    fn sre(&self) -> IccSre;
    /// Write `ICC_SRE_EL1` (`gic_write_sre`, which includes the `isb`).
    fn set_sre(&self, v: IccSre);
    /// `ICC_CTLR_EL1`.
    fn ctlr(&self) -> IccCtlr;
    /// Write `ICC_CTLR_EL1` (`gic_write_ctlr`, with its `isb`).
    fn set_ctlr(&self, v: IccCtlr);
    /// `ICC_PMR_EL1`, the priority mask.
    fn pmr(&self) -> u8;
    /// Write `ICC_PMR_EL1`.
    fn set_pmr(&self, v: u8);
    /// Write `ICC_BPR1_EL1`.
    fn set_bpr1(&self, v: u32);
    /// Write `ICC_AP0R<n>_EL1`, `n` in `0..4`.
    fn set_ap0r(&self, n: u32, v: u32);
    /// Write `ICC_AP1R<n>_EL1`, `n` in `0..4`.
    fn set_ap1r(&self, n: u32, v: u32);
    /// Write `ICC_IGRPEN1_EL1` (`gic_write_grpen1`, with its `isb`).
    fn set_igrpen1(&self, enable: bool);
    /// Read `ICC_IAR1_EL1`: acknowledge the highest-priority pending
    /// Group 1 interrupt (`gic_read_iar`, ordered after it by a `dsb sy`
    /// where the caller's CPU needs one; Cavium 23154 wants `nops`).
    fn iar1(&self) -> u32;
    /// Write `ICC_EOIR1_EL1`.
    fn set_eoir1(&self, intid: u32);
    /// Write `ICC_DIR_EL1` (`gic_write_dir`, with its `isb`).
    fn set_dir(&self, intid: u32);
    /// `ICC_RPR_EL1`, the running priority.
    fn rpr(&self) -> u8;
    /// `ICC_HPPIR1_EL1`, the highest-priority pending Group 1 INTID.
    fn hppir1(&self) -> u32;
    /// Write `ICC_SGI1R_EL1`.
    fn set_sgi1r(&self, v: Sgi1r);
    /// Instruction synchronisation barrier. The default does nothing (a
    /// simulator, or a caller whose accessors already synchronise).
    #[inline(always)]
    fn isb(&self) {}
}

impl<C: CpuIf + ?Sized> CpuIf for &C {
    #[inline(always)]
    fn sre(&self) -> IccSre {
        (**self).sre()
    }
    #[inline(always)]
    fn set_sre(&self, v: IccSre) {
        (**self).set_sre(v);
    }
    #[inline(always)]
    fn ctlr(&self) -> IccCtlr {
        (**self).ctlr()
    }
    #[inline(always)]
    fn set_ctlr(&self, v: IccCtlr) {
        (**self).set_ctlr(v);
    }
    #[inline(always)]
    fn pmr(&self) -> u8 {
        (**self).pmr()
    }
    #[inline(always)]
    fn set_pmr(&self, v: u8) {
        (**self).set_pmr(v);
    }
    #[inline(always)]
    fn set_bpr1(&self, v: u32) {
        (**self).set_bpr1(v);
    }
    #[inline(always)]
    fn set_ap0r(&self, n: u32, v: u32) {
        (**self).set_ap0r(n, v);
    }
    #[inline(always)]
    fn set_ap1r(&self, n: u32, v: u32) {
        (**self).set_ap1r(n, v);
    }
    #[inline(always)]
    fn set_igrpen1(&self, enable: bool) {
        (**self).set_igrpen1(enable);
    }
    #[inline(always)]
    fn iar1(&self) -> u32 {
        (**self).iar1()
    }
    #[inline(always)]
    fn set_eoir1(&self, intid: u32) {
        (**self).set_eoir1(intid);
    }
    #[inline(always)]
    fn set_dir(&self, intid: u32) {
        (**self).set_dir(intid);
    }
    #[inline(always)]
    fn rpr(&self) -> u8 {
        (**self).rpr()
    }
    #[inline(always)]
    fn hppir1(&self) -> u32 {
        (**self).hppir1()
    }
    #[inline(always)]
    fn set_sgi1r(&self, v: Sgi1r) {
        (**self).set_sgi1r(v);
    }
    #[inline(always)]
    fn isb(&self) {
        (**self).isb();
    }
}
