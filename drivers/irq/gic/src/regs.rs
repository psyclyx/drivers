//! Register maps with the names of `include/linux/irqchip/arm-gic-v3.h`
//! and `arm-gic.h` (GICv3/v4 architecture specification IHI 0069, GICv2
//! IHI 0048).
//!
//! The distributor (`GICD_*`), the redistributor's `SGI_base` frame
//! (`GICR_*0`) and the GICv2 distributor share one layout for the
//! one-bit-, two-bit- and eight-bit-per-interrupt banks; [`bank`] holds
//! those offsets once.

use hw::bitfield;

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
    use super::{GicdCtlr, GicdTyper, GicdTyper2, Iidr, Irouter, bank, espi};

    hw::regs! {
        /// The GICv3 distributor (IHI 0069 12.9). Nothing here publishes
        /// memory, so every row is `unordered`.
        pub map GICD {
            /// `GICD_CTLR`.
            CTLR: GicdCtlr = 0x0000, unordered;
            /// `GICD_TYPER`.
            TYPER: GicdTyper = 0x0004, unordered;
            /// `GICD_IIDR`.
            IIDR: Iidr = 0x0008, unordered;
            /// `GICD_TYPER2`.
            TYPER2: GicdTyper2 = 0x000c, unordered;
            /// `GICD_STATUSR`.
            STATUSR: u32 = 0x0010, unordered;
            /// `GICD_SETCLASSR` of the Qualcomm virtual GIC.
            SETCLASSR: u32 = 0x0028, unordered;
            /// `GICD_SETSPI_NSR`.
            SETSPI_NSR: u32 = 0x0040, unordered;
            /// `GICD_CLRSPI_NSR`.
            CLRSPI_NSR: u32 = 0x0048, unordered;
            /// `GICD_IGROUPR<n>`.
            IGROUPR: u32 = bank::IGROUPR, array(32, 4), unordered;
            /// `GICD_ISENABLER<n>`.
            ISENABLER: u32 = bank::ISENABLER, array(32, 4), unordered;
            /// `GICD_ICENABLER<n>`.
            ICENABLER: u32 = bank::ICENABLER, array(32, 4), unordered;
            /// `GICD_ISPENDR<n>`.
            ISPENDR: u32 = bank::ISPENDR, array(32, 4), unordered;
            /// `GICD_ICPENDR<n>`.
            ICPENDR: u32 = bank::ICPENDR, array(32, 4), unordered;
            /// `GICD_ISACTIVER<n>`.
            ISACTIVER: u32 = bank::ISACTIVER, array(32, 4), unordered;
            /// `GICD_ICACTIVER<n>`.
            ICACTIVER: u32 = bank::ICACTIVER, array(32, 4), unordered;
            /// `GICD_IPRIORITYR<n>`: a byte per INTID, written a word at a time.
            IPRIORITYR: u32 = bank::IPRIORITYR, array(255, 4), unordered;
            /// `GICD_ICFGR<n>`.
            ICFGR: u32 = bank::ICFGR, array(64, 4), unordered;
            /// `GICD_IGRPMODR<n>`.
            IGRPMODR: u32 = bank::IGRPMODR, array(32, 4), unordered;
            /// `GICD_NSACR<n>`.
            NSACR: u32 = bank::NSACR, array(64, 4), unordered;
            /// `GICD_IGROUPR<n>E`.
            IGROUPRE: u32 = espi::IGROUPR, array(32, 4), unordered;
            /// `GICD_ISENABLER<n>E`.
            ISENABLERE: u32 = espi::ISENABLER, array(32, 4), unordered;
            /// `GICD_ICENABLER<n>E`.
            ICENABLERE: u32 = espi::ICENABLER, array(32, 4), unordered;
            /// `GICD_ISPENDR<n>E`.
            ISPENDRE: u32 = espi::ISPENDR, array(32, 4), unordered;
            /// `GICD_ICPENDR<n>E`.
            ICPENDRE: u32 = espi::ICPENDR, array(32, 4), unordered;
            /// `GICD_ISACTIVER<n>E`.
            ISACTIVERE: u32 = espi::ISACTIVER, array(32, 4), unordered;
            /// `GICD_ICACTIVER<n>E`.
            ICACTIVERE: u32 = espi::ICACTIVER, array(32, 4), unordered;
            /// `GICD_IPRIORITYR<n>E`.
            IPRIORITYRE: u32 = espi::IPRIORITYR, array(256, 4), unordered;
            /// `GICD_ICFGR<n>E`.
            ICFGRE: u32 = espi::ICFGR, array(64, 4), unordered;
            /// `GICD_IROUTER<n>`: 64 bits per INTID, indexed from 0 (SPIs only).
            IROUTER: Irouter = 0x6000, array(1020, 8), unordered;
            /// `GICD_IROUTER<n>E`.
            IROUTERE: Irouter = espi::IROUTER, array(1024, 8), unordered;
            /// `GICD_ICLAR<n>` of GIC-600 and GIC-700: two bits per INTID, indexed
            /// from 0 (SPIs only).
            ICLAR: u32 = 0xe000, array(64, 4), unordered;
            /// `GICD_PIDR2`: the architecture revision in bits 7:4.
            PIDR2: u32 = 0xffe8, unordered;
        }
    }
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
        /// `GICR_CTLR_DPG1NS`: not a target of shared Group 1 SPIs.
        DPG1NS: [25],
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
    use super::{GicrCtlr, GicrTyper, GicrWaker, Iidr, bank};

    hw::regs! {
        /// One GICv3 redistributor, `RD_base` then `SGI_base` (IHI 0069
        /// 12.10, 12.11). Every row is `unordered`.
        pub map GICR {
            /// `GICR_CTLR`.
            CTLR: GicrCtlr = 0x0000, unordered;
            /// `GICR_IIDR`.
            IIDR: Iidr = 0x0004, unordered;
            /// `GICR_TYPER` (64-bit).
            TYPER: GicrTyper = 0x0008, unordered;
            /// `GICR_STATUSR`.
            STATUSR: u32 = 0x0010, unordered;
            /// `GICR_WAKER`.
            WAKER: GicrWaker = 0x0014, unordered;
            /// `GICR_PIDR2`.
            PIDR2: u32 = 0xffe8, unordered;
            /// `GICR_IGROUPR0` and the two EPPI banks.
            IGROUPR0: u32 = SGI_BASE + bank::IGROUPR, array(3, 4), unordered;
            /// `GICR_ISENABLER0`.
            ISENABLER0: u32 = SGI_BASE + bank::ISENABLER, array(3, 4), unordered;
            /// `GICR_ICENABLER0`.
            ICENABLER0: u32 = SGI_BASE + bank::ICENABLER, array(3, 4), unordered;
            /// `GICR_ISPENDR0`.
            ISPENDR0: u32 = SGI_BASE + bank::ISPENDR, array(3, 4), unordered;
            /// `GICR_ICPENDR0`.
            ICPENDR0: u32 = SGI_BASE + bank::ICPENDR, array(3, 4), unordered;
            /// `GICR_ISACTIVER0`.
            ISACTIVER0: u32 = SGI_BASE + bank::ISACTIVER, array(3, 4), unordered;
            /// `GICR_ICACTIVER0`.
            ICACTIVER0: u32 = SGI_BASE + bank::ICACTIVER, array(3, 4), unordered;
            /// `GICR_IPRIORITYR<n>`.
            IPRIORITYR0: u32 = SGI_BASE + bank::IPRIORITYR, array(24, 4), unordered;
            /// `GICR_ICFGR0`, `GICR_ICFGR1` and the EPPI banks.
            ICFGR0: u32 = SGI_BASE + bank::ICFGR, array(6, 4), unordered;
            /// `GICR_IGRPMODR0`.
            IGRPMODR0: u32 = SGI_BASE + bank::IGRPMODR, array(3, 4), unordered;
            /// `GICR_NSACR`.
            NSACR: u32 = SGI_BASE + bank::NSACR, unordered;
        }
    }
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
    use super::{GiccCtlr, Iidr};

    hw::regs! {
        /// The GICv2 CPU interface (IHI 0048 4.4). Every row is `unordered`.
        pub map GICC {
            /// `GIC_CPU_CTRL`.
            CTRL: GiccCtlr = 0x00, unordered;
            /// `GIC_CPU_PRIMASK`.
            PRIMASK: u32 = 0x04, unordered;
            /// `GIC_CPU_BINPOINT`.
            BINPOINT: u32 = 0x08, unordered;
            /// `GIC_CPU_INTACK`: bits 9:0 the INTID, 12:10 the SGI source CPU.
            INTACK: u32 = 0x0c, unordered;
            /// `GIC_CPU_EOI`.
            EOI: u32 = 0x10, unordered;
            /// `GIC_CPU_RUNNINGPRI`.
            RUNNINGPRI: u32 = 0x14, unordered;
            /// `GIC_CPU_HIGHPRI`.
            HIGHPRI: u32 = 0x18, unordered;
            /// `GIC_CPU_ALIAS_BINPOINT`.
            ALIAS_BINPOINT: u32 = 0x1c, unordered;
            /// `GIC_CPU_ACTIVEPRIO`: four words (`GICC_APRn`).
            ACTIVEPRIO: u32 = 0xd0, array(4, 4), unordered;
            /// `GIC_CPU_IDENT` (`GICC_IIDR`).
            IDENT: Iidr = 0xfc, unordered;
            /// `GIC_CPU_DEACTIVATE` (`GICC_DIR`), in the second 4 KiB page.
            DEACTIVATE: u32 = 0x1000, unordered;
        }
    }
    /// `GICC_IAR_INT_ID_MASK`.
    pub const IAR_INT_ID_MASK: u32 = 0x3ff;
    /// `GICC_INT_SPURIOUS`.
    pub const INT_SPURIOUS: u32 = 1023;
    /// `GICC_INT_PRI_THRESHOLD`: the `PMR` Linux programs.
    pub const INT_PRI_THRESHOLD: u32 = 0xf0;
}

/// The GICv2 distributor's own registers (`GIC_DIST_*`).
pub mod gicv2 {
    use super::{GicdCtlr, GicdTyper, Iidr, bank};

    hw::regs! {
        /// The GICv2 distributor (IHI 0048 4.3). `SOFTINT` publishes the
        /// sender's memory to the target CPU (Linux `dmb(ishst)` before
        /// it), so it alone is ordered.
        pub map GICV2_DIST {
            /// `GIC_DIST_CTRL`.
            CTRL: GicdCtlr = 0x000, unordered;
            /// `GIC_DIST_CTR` (`GICD_TYPER`).
            CTR: GicdTyper = 0x004, unordered;
            /// `GIC_DIST_IIDR`.
            IIDR: Iidr = 0x008, unordered;
            /// `GIC_DIST_IGROUP`.
            IGROUPR: u32 = bank::IGROUPR, array(32, 4), unordered;
            /// `GIC_DIST_ENABLE_SET`.
            ISENABLER: u32 = bank::ISENABLER, array(32, 4), unordered;
            /// `GIC_DIST_ENABLE_CLEAR`.
            ICENABLER: u32 = bank::ICENABLER, array(32, 4), unordered;
            /// `GIC_DIST_PENDING_SET`.
            ISPENDR: u32 = bank::ISPENDR, array(32, 4), unordered;
            /// `GIC_DIST_PENDING_CLEAR`.
            ICPENDR: u32 = bank::ICPENDR, array(32, 4), unordered;
            /// `GIC_DIST_ACTIVE_SET`.
            ISACTIVER: u32 = bank::ISACTIVER, array(32, 4), unordered;
            /// `GIC_DIST_ACTIVE_CLEAR`.
            ICACTIVER: u32 = bank::ICACTIVER, array(32, 4), unordered;
            /// `GIC_DIST_PRI`.
            IPRIORITYR: u32 = bank::IPRIORITYR, array(255, 4), unordered;
            /// `GIC_DIST_TARGET`.
            ITARGETSR: u32 = bank::ITARGETSR, array(255, 4), unordered;
            /// `GIC_DIST_CONFIG`.
            ICFGR: u32 = bank::ICFGR, array(64, 4), unordered;
            /// `GIC_DIST_SOFTINT` (`GICD_SGIR`).
            SOFTINT: u32 = 0xf00;
            /// `GIC_DIST_SGI_PENDING_CLEAR`.
            SGI_PENDING_CLEAR: u32 = 0xf10, array(4, 4), unordered;
            /// `GIC_DIST_SGI_PENDING_SET`.
            SGI_PENDING_SET: u32 = 0xf20, array(4, 4), unordered;
            /// `ICPIDR2`: the architecture revision in bits 7:4.
            PIDR2: u32 = 0xfe8, unordered;
        }
    }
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
        assert_eq!(gicd::IROUTER.offset, 0x6000);
        assert_eq!(gicd::IROUTER.at(32, 8).offset, 0x6100);
        let hit = hw::regmap::lookup(gicd::GICD, 0x6000 + 70 * 8).unwrap();
        assert_eq!((hit.reg.name, hit.index), ("IROUTER", 70));
        let hit = hw::regmap::lookup(gicr::GICR, gicr::SGI_BASE + 0x104).unwrap();
        assert_eq!((hit.reg.name, hit.index), ("ISENABLER0", 1));
        assert!(
            hw::regmap::lookup(gicv2::GICV2_DIST, 0xf00)
                .unwrap()
                .reg
                .ordered
        );
        assert_eq!(espi::IROUTER, 0x8000);
        assert_eq!(gicr::WAKER.offset, 0x14);
        assert_eq!(gicc::DEACTIVATE.offset, 0x1000);
        assert_eq!(gicv2::PIDR2.offset, 0xfe8);
    }
}
