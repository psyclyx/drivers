//! Register maps with the names of `include/linux/irqchip/arm-gic-v3.h`
//! and `arm-gic.h` (GICv3/v4 architecture specification IHI 0069, GICv2
//! IHI 0048).
//!
//! The distributor (`GICD_*`), the redistributor's `SGI_base` frame
//! (`GICR_*0`) and the GICv2 distributor share one layout for the
//! one-bit-, two-bit- and eight-bit-per-interrupt banks; [`bank`] holds
//! those offsets once.

use pure_hw::{Reg, bitfield};

/// Offsets of the per-interrupt banks, common to `GICD_*`, the
/// redistributor's `SGI_base` (`GICR_*0`) and the GICv2 distributor
/// (`GIC_DIST_*`).
pub mod bank {
    /// `GICD_IGROUPR` / `GIC_DIST_IGROUP`: one bit per INTID, 1 = Group 1.
    pub const IGROUPR: usize = 0x0080;
    /// `GICD_ISENABLER` / `GIC_DIST_ENABLE_SET`.
    pub const ISENABLER: usize = 0x0100;
    /// `GICD_ICENABLER` / `GIC_DIST_ENABLE_CLEAR`.
    pub const ICENABLER: usize = 0x0180;
    /// `GICD_ISPENDR` / `GIC_DIST_PENDING_SET`.
    pub const ISPENDR: usize = 0x0200;
    /// `GICD_ICPENDR` / `GIC_DIST_PENDING_CLEAR`.
    pub const ICPENDR: usize = 0x0280;
    /// `GICD_ISACTIVER` / `GIC_DIST_ACTIVE_SET`.
    pub const ISACTIVER: usize = 0x0300;
    /// `GICD_ICACTIVER` / `GIC_DIST_ACTIVE_CLEAR`.
    pub const ICACTIVER: usize = 0x0380;
    /// `GICD_IPRIORITYR` / `GIC_DIST_PRI`: one byte per INTID.
    pub const IPRIORITYR: usize = 0x0400;
    /// `GICD_ITARGETSR` / `GIC_DIST_TARGET`: one byte per INTID (GICv2,
    /// and GICv3 with `ARE` off).
    pub const ITARGETSR: usize = 0x0800;
    /// `GICD_ICFGR` / `GIC_DIST_CONFIG`: two bits per INTID, bit 1 = edge.
    pub const ICFGR: usize = 0x0c00;
    /// `GICD_IGRPMODR`.
    pub const IGRPMODR: usize = 0x0d00;
    /// `GICD_NSACR`.
    pub const NSACR: usize = 0x0e00;
}

/// The extended SPI banks (`GICD_*nE`), indexed from `ESPI_BASE_INTID`.
pub mod espi {
    /// `GICD_IGROUPRnE`.
    pub const IGROUPR: usize = 0x1000;
    /// `GICD_ISENABLERnE`.
    pub const ISENABLER: usize = 0x1200;
    /// `GICD_ICENABLERnE`.
    pub const ICENABLER: usize = 0x1400;
    /// `GICD_ISPENDRnE`.
    pub const ISPENDR: usize = 0x1600;
    /// `GICD_ICPENDRnE`.
    pub const ICPENDR: usize = 0x1800;
    /// `GICD_ISACTIVERnE`.
    pub const ISACTIVER: usize = 0x1a00;
    /// `GICD_ICACTIVERnE`.
    pub const ICACTIVER: usize = 0x1c00;
    /// `GICD_IPRIORITYRnE`.
    pub const IPRIORITYR: usize = 0x2000;
    /// `GICD_ICFGRnE`.
    pub const ICFGR: usize = 0x3000;
    /// `GICD_IROUTERnE`.
    pub const IROUTER: usize = 0x8000;
}

bitfield! {
    /// `GICD_CTLR` in the view Linux runs in (non-secure, or a GIC with a
    /// single security state). On GICv2 only bit 0 (`GICD_ENABLE`) exists.
    pub struct GicdCtlr(u32) {
        /// `GICD_CTLR_ENABLE_G1` (`GICD_ENABLE` on GICv2; `EnableGrp0` with `DS`).
        ENABLE_G1: [0],
        /// `GICD_CTLR_ENABLE_G1A`: non-secure Group 1.
        ENABLE_G1A: [1],
        /// `GICD_CTLR_ARE_NS`: affinity routing enable.
        ARE_NS: [4],
        /// `GICD_CTLR_DS`: disable security (single security state).
        DS: [6],
        /// `GICD_CTLR_nASSGIreq`: SGIs without an active state.
        N_ASSGI_REQ: [8],
        /// `GICD_CTLR_RWP`: register write pending.
        RWP: [31],
    }
}

bitfield! {
    /// `GICD_TYPER` (`GIC_DIST_CTR` on GICv2).
    pub struct GicdTyper(u32) {
        /// `ITLinesNumber`: SPIs = 32 × (N + 1) − 32 (`GICD_TYPER_SPIS`).
        IT_LINES: [0..5],
        /// `CPUNumber`: implemented CPU interfaces − 1 (GICv2, or `ARE` off).
        CPU_NUMBER: [5..8],
        /// `GICD_TYPER_ESPI`: the extended SPI range is implemented.
        ESPI: [8],
        /// Non-maskable interrupts (GICv3.3).
        NMI: [9],
        /// Two security states.
        SECURITY_EXTN: [10],
        /// `num_LPIs`.
        NUM_LPIS: [11..16],
        /// `GICD_TYPER_MBIS`: message-based SPIs.
        MBIS: [16],
        /// `GICD_TYPER_LPIS`.
        LPIS: [17],
        /// Direct virtual LPI injection.
        DVIS: [18],
        /// `IDbits`: INTID width − 1 (`GICD_TYPER_ID_BITS`).
        ID_BITS: [19..24],
        /// Affinity level 3 supported.
        A3V: [24],
        /// 1-of-N SPI routing not supported.
        NO1N: [25],
        /// `GICD_TYPER_RSS`: range selector support.
        RSS: [26],
        /// `ESPI_range`: extended SPIs = 32 × (N + 1) (`GICD_TYPER_ESPIS`).
        ESPI_RANGE: [27..32],
    }
}

bitfield! {
    /// `GICD_IIDR` / `GICR_IIDR` / `GICC_IIDR`: what the quirk table keys on.
    pub struct Iidr(u32) {
        /// JEP106 implementer (`0x43b` = Arm).
        IMPLEMENTER: [0..12],
        /// Revision.
        REVISION: [12..16],
        /// Variant.
        VARIANT: [16..20],
        /// Product id.
        PRODUCT_ID: [24..32],
    }
}

bitfield! {
    /// `GICD_TYPER2`.
    pub struct GicdTyper2(u32) {
        /// `GICD_TYPER2_VID`.
        VID: [0..5],
        /// `GICD_TYPER2_VIL`.
        VIL: [7],
        /// `GICD_TYPER2_nASSGIcap`: SGIs can be configured without an active state.
        N_ASSGI_CAP: [8],
    }
}

/// The distributor's own registers (GICv3 `GICD_*`).
pub mod gicd {
    use super::{GicdCtlr, GicdTyper, GicdTyper2, Iidr, Reg};

    /// `GICD_CTLR`.
    pub const CTLR: Reg<GicdCtlr> = Reg::new(0x0000);
    /// `GICD_TYPER`.
    pub const TYPER: Reg<GicdTyper> = Reg::new(0x0004);
    /// `GICD_IIDR`.
    pub const IIDR: Reg<Iidr> = Reg::new(0x0008);
    /// `GICD_TYPER2`.
    pub const TYPER2: Reg<GicdTyper2> = Reg::new(0x000c);
    /// `GICD_STATUSR`.
    pub const STATUSR: Reg<u32> = Reg::new(0x0010);
    /// `GICD_SETSPI_NSR`.
    pub const SETSPI_NSR: Reg<u32> = Reg::new(0x0040);
    /// `GICD_CLRSPI_NSR`.
    pub const CLRSPI_NSR: Reg<u32> = Reg::new(0x0048);
    /// `GICD_IROUTER`: 64 bits per INTID, indexed from 0 (SPIs only).
    pub const IROUTER: usize = 0x6000;
    /// `GICD_PIDR2`: the architecture revision in bits 7:4.
    pub const PIDR2: Reg<u32> = Reg::new(0xffe8);
    /// `GIC_V3_DIST_SIZE`.
    pub const SIZE: usize = 0x1_0000;
}

bitfield! {
    /// `GICD_IROUTER<n>`: the affinity an SPI is routed to.
    pub struct Irouter(u64) {
        /// Aff0.
        AFF0: [0..8],
        /// Aff1.
        AFF1: [8..16],
        /// Aff2.
        AFF2: [16..24],
        /// `GICD_IROUTER_SPI_MODE_ANY`: 1-of-N routing.
        IRM: [31],
        /// Aff3.
        AFF3: [32..40],
    }
}

/// `GIC_PIDR2_ARCH_MASK`.
pub const PIDR2_ARCH_MASK: u32 = 0xf0;
/// `GIC_PIDR2_ARCH_GICv3`.
pub const PIDR2_ARCH_GICV3: u32 = 0x30;
/// `GIC_PIDR2_ARCH_GICv4`.
pub const PIDR2_ARCH_GICV4: u32 = 0x40;
/// GICv2's `ICPIDR2` architecture field (`0x20`), at [`gicv2::PIDR2`].
pub const PIDR2_ARCH_GICV2: u32 = 0x20;

bitfield! {
    /// `GICR_CTLR`.
    pub struct GicrCtlr(u32) {
        /// `GICR_CTLR_ENABLE_LPIS`.
        ENABLE_LPIS: [0],
        /// `GICR_CTLR_CES`.
        CES: [1],
        /// `GICR_CTLR_IR`.
        IR: [2],
        /// `GICR_CTLR_RWP`.
        RWP: [3],
    }
}

bitfield! {
    /// `GICR_TYPER`.
    pub struct GicrTyper(u64) {
        /// `GICR_TYPER_PLPIS`.
        PLPIS: [0],
        /// `GICR_TYPER_VLPIS`.
        VLPIS: [1],
        /// `GICR_TYPER_DIRTY`.
        DIRTY: [2],
        /// `GICR_TYPER_DirectLPIS`.
        DIRECT_LPIS: [3],
        /// `GICR_TYPER_LAST`: the last redistributor in its region.
        LAST: [4],
        /// Processor number (`GICR_TYPER_CPU_NUMBER`).
        PROCESSOR_NUMBER: [8..24],
        /// `GICR_TYPER_RVPEID`.
        RVPEID: [7],
        /// `GICR_TYPER_COMMON_LPI_AFF`.
        COMMON_LPI_AFF: [24..26],
        /// `PPInum`: 0 = 16 PPIs, 1 = 16 + 32 EPPIs, 2 = 16 + 64 (`GICR_TYPER_NR_PPIS`).
        PPI_NUM: [27..32],
        /// `GICR_TYPER_AFFINITY`: Aff3.Aff2.Aff1.Aff0 of the PE.
        AFFINITY: [32..64],
    }
}

bitfield! {
    /// `GICR_WAKER`.
    pub struct GicrWaker(u32) {
        /// `GICR_WAKER_ProcessorSleep`.
        PROCESSOR_SLEEP: [1],
        /// `GICR_WAKER_ChildrenAsleep`.
        CHILDREN_ASLEEP: [2],
    }
}

/// One redistributor's `RD_base` frame (GICv3 `GICR_*`); `SGI_base`
/// follows at [`SGI_BASE`](gicr::SGI_BASE) with the [`bank`] layout.
pub mod gicr {
    use super::{GicrCtlr, GicrTyper, GicrWaker, Iidr, Reg};

    /// `GICR_CTLR`.
    pub const CTLR: Reg<GicrCtlr> = Reg::new(0x0000);
    /// `GICR_IIDR`.
    pub const IIDR: Reg<Iidr> = Reg::new(0x0004);
    /// `GICR_TYPER` (64-bit).
    pub const TYPER: Reg<GicrTyper> = Reg::new(0x0008);
    /// `GICR_STATUSR`.
    pub const STATUSR: Reg<u32> = Reg::new(0x0010);
    /// `GICR_WAKER`.
    pub const WAKER: Reg<GicrWaker> = Reg::new(0x0014);
    /// `GICR_PIDR2`.
    pub const PIDR2: Reg<u32> = Reg::new(0xffe8);
    /// `SGI_base`: the frame holding `GICR_IGROUPR0` .. `GICR_ICFGR1`
    /// (`gic_data_rdist_sgi_base`: `rd_base + SZ_64K`).
    pub const SGI_BASE: usize = 0x1_0000;
    /// One GICv3 redistributor: `RD_base` + `SGI_base` (`SZ_64K * 2`).
    pub const STRIDE_V3: usize = 0x2_0000;
    /// One GICv4 redistributor with `VLPIS`: plus `VLPI_base` and a
    /// reserved page (`SZ_64K * 4`).
    pub const STRIDE_V4: usize = 0x4_0000;
}

bitfield! {
    /// `ICC_CTLR_EL1`.
    pub struct IccCtlr(u32) {
        /// `ICC_CTLR_EL1_CBPR`: common binary point.
        CBPR: [0],
        /// `ICC_CTLR_EL1_EOImode`: 1 = `EOIR` drops priority only, `DIR` deactivates.
        EOIMODE: [1],
        /// `ICC_CTLR_EL1_PMHE`: priority-mask hint enable.
        PMHE: [6],
        /// `ICC_CTLR_EL1_PRI_BITS`: priority bits − 1.
        PRI_BITS: [8..11],
        /// `ICC_CTLR_EL1_ID_BITS`: 0 = 16-bit INTIDs, 1 = 24-bit.
        ID_BITS: [11..14],
        /// `ICC_CTLR_EL1_SEIS`.
        SEIS: [14],
        /// `ICC_CTLR_EL1_A3V`.
        A3V: [15],
        /// `ICC_CTLR_EL1_RSS`: range selector support (SGI targets 0..255).
        RSS: [18],
        /// `ICC_CTLR_EL1_ExtRange`: the CPU interface handles EPPI/ESPI INTIDs.
        EXT_RANGE: [19],
    }
}

bitfield! {
    /// `ICC_SRE_EL1`.
    pub struct IccSre(u32) {
        /// `ICC_SRE_EL1_SRE`: system-register interface enable.
        SRE: [0],
        /// `ICC_SRE_EL1_DFB`: disable FIQ bypass.
        DFB: [1],
        /// `ICC_SRE_EL1_DIB`: disable IRQ bypass.
        DIB: [2],
    }
}

bitfield! {
    /// `ICC_SGI1R_EL1`: generate a Group 1 SGI.
    pub struct Sgi1r(u64) {
        /// `ICC_SGI1R_TARGET_LIST`: Aff0 bits of the targets (plus `RS × 16`).
        TARGET_LIST: [0..16],
        /// `ICC_SGI1R_AFFINITY_1`.
        AFF1: [16..24],
        /// `ICC_SGI1R_SGI_ID`.
        INTID: [24..28],
        /// `ICC_SGI1R_AFFINITY_2`.
        AFF2: [32..40],
        /// `ICC_SGI1R_IRQ_ROUTING_MODE_BIT`: 1 = every PE but this one.
        IRM: [40],
        /// `ICC_SGI1R_RS`: range selector.
        RS: [44..48],
        /// `ICC_SGI1R_AFFINITY_3`.
        AFF3: [48..56],
    }
}

/// `ICC_IAR1_EL1_SPURIOUS`.
pub const ICC_IAR1_EL1_SPURIOUS: u32 = 0x3ff;

bitfield! {
    /// `GICC_CTLR` (GICv2 `GIC_CPU_CTRL`).
    pub struct GiccCtlr(u32) {
        /// `GIC_CPU_CTRL_EnableGrp0` (`GICC_ENABLE` in the non-secure view).
        ENABLE_GRP0: [0],
        /// `GIC_CPU_CTRL_EnableGrp1`.
        ENABLE_GRP1: [1],
        /// `GIC_CPU_CTRL_AckCtl`.
        ACK_CTL: [2],
        /// `GIC_CPU_CTRL_FIQEn`.
        FIQ_EN: [3],
        /// `GIC_CPU_CTRL_CBPR`.
        CBPR: [4],
        /// The four bypass-disable bits Linux preserves (`GICC_DIS_BYPASS_MASK`).
        DIS_BYPASS: [5..9],
        /// `GIC_CPU_CTRL_EOImodeNS`: split priority drop and deactivation.
        EOIMODE_NS: [9],
    }
}

/// The GICv2 CPU interface (`GIC_CPU_*`), 8 KiB.
pub mod gicc {
    use super::{GiccCtlr, Iidr, Reg};

    /// `GIC_CPU_CTRL`.
    pub const CTRL: Reg<GiccCtlr> = Reg::new(0x00);
    /// `GIC_CPU_PRIMASK`.
    pub const PRIMASK: Reg<u32> = Reg::new(0x04);
    /// `GIC_CPU_BINPOINT`.
    pub const BINPOINT: Reg<u32> = Reg::new(0x08);
    /// `GIC_CPU_INTACK`: bits 9:0 the INTID, 12:10 the SGI source CPU.
    pub const INTACK: Reg<u32> = Reg::new(0x0c);
    /// `GIC_CPU_EOI`.
    pub const EOI: Reg<u32> = Reg::new(0x10);
    /// `GIC_CPU_RUNNINGPRI`.
    pub const RUNNINGPRI: Reg<u32> = Reg::new(0x14);
    /// `GIC_CPU_HIGHPRI`.
    pub const HIGHPRI: Reg<u32> = Reg::new(0x18);
    /// `GIC_CPU_ALIAS_BINPOINT`.
    pub const ALIAS_BINPOINT: Reg<u32> = Reg::new(0x1c);
    /// `GIC_CPU_ACTIVEPRIO`: four words (`GICC_APRn`).
    pub const ACTIVEPRIO: usize = 0xd0;
    /// `GIC_CPU_IDENT` (`GICC_IIDR`).
    pub const IDENT: Reg<Iidr> = Reg::new(0xfc);
    /// `GIC_CPU_DEACTIVATE` (`GICC_DIR`), in the second 4 KiB page.
    pub const DEACTIVATE: Reg<u32> = Reg::new(0x1000);
    /// `GICC_IAR_INT_ID_MASK`.
    pub const IAR_INT_ID_MASK: u32 = 0x3ff;
    /// `GICC_INT_SPURIOUS`.
    pub const INT_SPURIOUS: u32 = 1023;
    /// `GICC_INT_PRI_THRESHOLD`: the `PMR` Linux programs.
    pub const INT_PRI_THRESHOLD: u32 = 0xf0;
}

/// The GICv2 distributor's own registers (`GIC_DIST_*`).
pub mod gicv2 {
    use super::{GicdCtlr, GicdTyper, Iidr, Reg};

    /// `GIC_DIST_CTRL`.
    pub const CTRL: Reg<GicdCtlr> = Reg::new(0x000);
    /// `GIC_DIST_CTR` (`GICD_TYPER`).
    pub const CTR: Reg<GicdTyper> = Reg::new(0x004);
    /// `GIC_DIST_IIDR`.
    pub const IIDR: Reg<Iidr> = Reg::new(0x008);
    /// `GIC_DIST_SOFTINT` (`GICD_SGIR`).
    pub const SOFTINT: Reg<u32> = Reg::new(0xf00);
    /// `GIC_DIST_SGI_PENDING_CLEAR`.
    pub const SGI_PENDING_CLEAR: usize = 0xf10;
    /// `GIC_DIST_SGI_PENDING_SET`.
    pub const SGI_PENDING_SET: usize = 0xf20;
    /// `ICPIDR2`: the architecture revision in bits 7:4.
    pub const PIDR2: Reg<u32> = Reg::new(0xfe8);
    /// `GICD_INT_DEF_PRI`: the priority GICv2 Linux programs everywhere.
    pub const INT_DEF_PRI: u8 = 0xa0;
}

/// `GICD_INT_ACTLOW_LVLTRIG`: every SPI level-triggered.
pub const GICD_INT_ACTLOW_LVLTRIG: u32 = 0;
/// `GICD_INT_EN_CLR_X32`.
pub const GICD_INT_EN_CLR_X32: u32 = 0xffff_ffff;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bits_match_linux() {
        assert_eq!(GicdCtlr::RWP.mask(), 1 << 31);
        assert_eq!(GicdCtlr::N_ASSGI_REQ.mask(), 1 << 8);
        assert_eq!(GicdCtlr::DS.mask(), 1 << 6);
        assert_eq!(GicdCtlr::ARE_NS.mask(), 1 << 4);
        assert_eq!(GicdCtlr::ENABLE_G1A.mask(), 1 << 1);
        assert_eq!(GicdCtlr::ENABLE_G1.mask(), 1);
        assert_eq!(GicdTyper::RSS.mask(), 1 << 26);
        assert_eq!(GicdTyper::LPIS.mask(), 1 << 17);
        assert_eq!(GicdTyper::MBIS.mask(), 1 << 16);
        assert_eq!(GicdTyper::ESPI.mask(), 1 << 8);
        assert_eq!(GicdTyper2::N_ASSGI_CAP.mask(), 1 << 8);
        assert_eq!(GicrCtlr::RWP.mask(), 1 << 3);
        assert_eq!(GicrTyper::LAST.mask(), 1 << 4);
        assert_eq!(GicrTyper::VLPIS.mask(), 1 << 1);
        assert_eq!(GicrTyper::RVPEID.mask(), 1 << 7);
        assert_eq!(GicrTyper::AFFINITY.mask(), 0xffff_ffff << 32);
        assert_eq!(GicrWaker::PROCESSOR_SLEEP.mask(), 1 << 1);
        assert_eq!(GicrWaker::CHILDREN_ASLEEP.mask(), 1 << 2);
        assert_eq!(IccCtlr::EOIMODE.mask(), 1 << 1);
        assert_eq!(IccCtlr::PRI_BITS.mask(), 0x7 << 8);
        assert_eq!(IccCtlr::ID_BITS.mask(), 0x7 << 11);
        assert_eq!(IccCtlr::RSS.mask(), 1 << 18);
        assert_eq!(IccCtlr::EXT_RANGE.mask(), 1 << 19);
        assert_eq!(IccSre::SRE.mask(), 1);
        assert_eq!(Sgi1r::AFF1.mask(), 0xff << 16);
        assert_eq!(Sgi1r::INTID.mask(), 0xf << 24);
        assert_eq!(Sgi1r::AFF2.mask(), 0xff << 32);
        assert_eq!(Sgi1r::RS.mask(), 0xf << 44);
        assert_eq!(Sgi1r::AFF3.mask(), 0xff << 48);
        assert_eq!(GiccCtlr::DIS_BYPASS.mask(), 0x1e0);
        assert_eq!(GiccCtlr::EOIMODE_NS.mask(), 1 << 9);
        assert_eq!(Irouter::IRM.mask(), 1 << 31);
        assert_eq!(gicd::PIDR2.offset, 0xffe8);
        assert_eq!(gicd::IROUTER, 0x6000);
        assert_eq!(espi::IROUTER, 0x8000);
        assert_eq!(gicr::WAKER.offset, 0x14);
        assert_eq!(gicc::DEACTIVATE.offset, 0x1000);
        assert_eq!(gicv2::PIDR2.offset, 0xfe8);
    }
}
