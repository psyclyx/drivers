//! The SMMUv3 register file (IHI 0070 §6 "Memory map and registers") with
//! the names of `arm-smmu-v3.h` (`ARM_SMMU_*`, `IDR0_*`, `CR0_*`, ...).
//!
//! The registers live in two 64 KiB pages; the event and PRI queue
//! indices are in page 1 (`ARM_SMMU_EVTQ_PROD` is `0xa8` *within page
//! 1*). Linux reaches them through `smmu->page1`, which is the base itself
//! on Cavium CN99xx (`ARM_SMMU_OPT_PAGE0_REGS_ONLY`); [`page1`] gives the
//! offset and the `*_prod`/`*_cons` functions the registers for either
//! layout. The map below lists them at their architectural place.

use hw::bitfield;
use hw::mmio::Reg;

/// `ARM_SMMU_PAGE1`'s offset from the base (`SZ_64K`).
pub const PAGE1: usize = 0x1_0000;
/// The register window: two 64 KiB pages.
pub const REG_WINDOW: usize = 2 * PAGE1;

/// Offset of page 1 for a device with (`false`) or without (`true`) a
/// separate page 1 (`ARM_SMMU_OPT_PAGE0_REGS_ONLY`).
#[inline(always)]
#[must_use]
pub const fn page1(page0_only: bool) -> usize {
    if page0_only { 0 } else { PAGE1 }
}

bitfield! {
    /// `ARM_SMMU_IDR0`.
    pub struct Idr0(u32) {
        /// `IDR0_S2P`: stage 2 translation.
        S2P: [0],
        /// `IDR0_S1P`: stage 1 translation.
        S1P: [1],
        /// `IDR0_TTF`: translation table formats (bit 1 = AArch64).
        TTF: [2..4],
        /// `IDR0_COHACC`: coherent table walks and queue accesses.
        COHACC: [4],
        /// `IDR0_HTTU`: hardware access/dirty flag updates.
        HTTU: [6..8],
        /// `IDR0_HYP`: hypervisor stage 1 contexts.
        HYP: [9],
        /// `IDR0_ATS`.
        ATS: [10],
        /// `IDR0_ASID16`.
        ASID16: [12],
        /// `IDR0_MSI`.
        MSI: [13],
        /// `IDR0_SEV`: CMD_SYNC can signal WFE.
        SEV: [14],
        /// `IDR0_PRI`.
        PRI: [16],
        /// `IDR0_VMID16`.
        VMID16: [18],
        /// `IDR0_CD2L`: two-level CD tables.
        CD2L: [19],
        /// `IDR0_TTENDIAN`.
        TTENDIAN: [21..23],
        /// `IDR0_STALL_MODEL`.
        STALL_MODEL: [24..26],
        /// `IDR0_ST_LVL`: multi-level stream tables.
        ST_LVL: [27..29],
    }
}

/// `IDR0_ST_LVL_2LVL`.
pub const IDR0_ST_LVL_2LVL: u32 = 1;
/// `IDR0_STALL_MODEL_STALL`.
pub const IDR0_STALL_MODEL_STALL: u32 = 0;
/// `IDR0_STALL_MODEL_FORCE`.
pub const IDR0_STALL_MODEL_FORCE: u32 = 2;
/// `IDR0_TTENDIAN_MIXED`.
pub const IDR0_TTENDIAN_MIXED: u32 = 0;
/// `IDR0_TTENDIAN_LE`.
pub const IDR0_TTENDIAN_LE: u32 = 2;
/// `IDR0_TTENDIAN_BE`.
pub const IDR0_TTENDIAN_BE: u32 = 3;
/// `IDR0_TTF_AARCH64`.
pub const IDR0_TTF_AARCH64: u32 = 2;
/// `IDR0_HTTU_ACCESS`.
pub const IDR0_HTTU_ACCESS: u32 = 1;
/// `IDR0_HTTU_ACCESS_DIRTY`.
pub const IDR0_HTTU_ACCESS_DIRTY: u32 = 2;
/// `IDR0_HTTU_ACCESS_DIRTY_HAFT`.
pub const IDR0_HTTU_ACCESS_DIRTY_HAFT: u32 = 3;

bitfield! {
    /// `ARM_SMMU_IDR1`.
    pub struct Idr1(u32) {
        /// `IDR1_SIDSIZE`: StreamID bits.
        SIDSIZE: [0..6],
        /// `IDR1_SSIDSIZE`: SubstreamID bits.
        SSIDSIZE: [6..11],
        /// `IDR1_PRIQS`: log2 of the largest PRI queue.
        PRIQS: [11..16],
        /// `IDR1_EVTQS`: log2 of the largest event queue.
        EVTQS: [16..21],
        /// `IDR1_CMDQS`: log2 of the largest command queue.
        CMDQS: [21..26],
        /// `IDR1_ATTR_PERMS_OVR`.
        ATTR_PERMS_OVR: [26],
        /// `IDR1_ATTR_TYPES_OVR`.
        ATTR_TYPES_OVR: [27],
        /// `IDR1_REL`: embedded implementation, base registers relative.
        REL: [28],
        /// `IDR1_QUEUES_PRESET`.
        QUEUES_PRESET: [29],
        /// `IDR1_TABLES_PRESET`.
        TABLES_PRESET: [30],
    }
}

bitfield! {
    /// `ARM_SMMU_IDR3`.
    pub struct Idr3(u32) {
        /// `IDR3_FWB`: stage-2 forced write-back.
        FWB: [8],
        /// `IDR3_RIL`: range invalidation.
        RIL: [10],
        /// `IDR3_BBM`: break-before-make level.
        BBM: [11..13],
    }
}

bitfield! {
    /// `ARM_SMMU_IDR5`.
    pub struct Idr5(u32) {
        /// `IDR5_OAS`: output address size.
        OAS: [0..3],
        /// `IDR5_GRAN4K`.
        GRAN4K: [4],
        /// `IDR5_GRAN16K`.
        GRAN16K: [5],
        /// `IDR5_GRAN64K`.
        GRAN64K: [6],
        /// `IDR5_DS`: 52-bit addresses with 4K/16K granules.
        DS: [7],
        /// `IDR5_VAX`: 52-bit virtual addresses.
        VAX: [10..12],
        /// `IDR5_STALL_MAX`: outstanding stalls.
        STALL_MAX: [16..32],
    }
}

/// `IDR5_VAX_52_BIT`.
pub const IDR5_VAX_52_BIT: u32 = 1;

bitfield! {
    /// `ARM_SMMU_IIDR`.
    pub struct Iidr(u32) {
        /// `IIDR_IMPLEMENTER` (JEP106; `0x43b` is Arm).
        IMPLEMENTER: [0..12],
        /// `IIDR_REVISION`.
        REVISION: [12..16],
        /// `IIDR_VARIANT`.
        VARIANT: [16..20],
        /// `IIDR_PRODUCTID`.
        PRODUCTID: [20..32],
    }
}

bitfield! {
    /// `ARM_SMMU_CR0` and `ARM_SMMU_CR0ACK`.
    pub struct Cr0(u32) {
        /// `CR0_SMMUEN`: translation enabled.
        SMMUEN: [0],
        /// `CR0_PRIQEN`.
        PRIQEN: [1],
        /// `CR0_EVTQEN`.
        EVTQEN: [2],
        /// `CR0_CMDQEN`.
        CMDQEN: [3],
        /// `CR0_ATSCHK`.
        ATSCHK: [4],
    }
}

bitfield! {
    /// `ARM_SMMU_CR1`: memory attributes of table and queue accesses.
    pub struct Cr1(u32) {
        /// `CR1_QUEUE_IC`.
        QUEUE_IC: [0..2],
        /// `CR1_QUEUE_OC`.
        QUEUE_OC: [2..4],
        /// `CR1_QUEUE_SH`.
        QUEUE_SH: [4..6],
        /// `CR1_TABLE_IC`.
        TABLE_IC: [6..8],
        /// `CR1_TABLE_OC`.
        TABLE_OC: [8..10],
        /// `CR1_TABLE_SH`.
        TABLE_SH: [10..12],
    }
}

/// `CR1_CACHE_NC`.
pub const CR1_CACHE_NC: u32 = 0;
/// `CR1_CACHE_WB`.
pub const CR1_CACHE_WB: u32 = 1;
/// `CR1_CACHE_WT`.
pub const CR1_CACHE_WT: u32 = 2;
/// `ARM_SMMU_SH_NSH`.
pub const ARM_SMMU_SH_NSH: u32 = 0;
/// `ARM_SMMU_SH_OSH`.
pub const ARM_SMMU_SH_OSH: u32 = 2;
/// `ARM_SMMU_SH_ISH`.
pub const ARM_SMMU_SH_ISH: u32 = 3;

bitfield! {
    /// `ARM_SMMU_CR2`.
    pub struct Cr2(u32) {
        /// `CR2_E2H`.
        E2H: [0],
        /// `CR2_RECINVSID`: record `C_BAD_STREAMID`.
        RECINVSID: [1],
        /// `CR2_PTM`: private TLB maintenance (ignore broadcast TLBIs).
        PTM: [2],
    }
}

bitfield! {
    /// `ARM_SMMU_GBPA`: what happens to traffic while `SMMUEN` is clear.
    pub struct Gbpa(u32) {
        /// `GBPA_ABORT`: abort it instead of letting it through.
        ABORT: [20],
        /// `GBPA_UPDATE`: an update is in progress.
        UPDATE: [31],
    }
}

bitfield! {
    /// `ARM_SMMU_IRQ_CTRL` and `ARM_SMMU_IRQ_CTRLACK`.
    pub struct IrqCtrl(u32) {
        /// `IRQ_CTRL_GERROR_IRQEN`.
        GERROR_IRQEN: [0],
        /// `IRQ_CTRL_PRIQ_IRQEN`.
        PRIQ_IRQEN: [1],
        /// `IRQ_CTRL_EVTQ_IRQEN`.
        EVTQ_IRQEN: [2],
    }
}

bitfield! {
    /// `ARM_SMMU_GERROR` and `ARM_SMMU_GERRORN`: an error is active while
    /// its bit differs between the two.
    pub struct Gerror(u32) {
        /// `GERROR_CMDQ_ERR`: the command at `CMDQ_CONS` failed.
        CMDQ_ERR: [0],
        /// `GERROR_EVTQ_ABT_ERR`: an event queue write aborted.
        EVTQ_ABT_ERR: [2],
        /// `GERROR_PRIQ_ABT_ERR`.
        PRIQ_ABT_ERR: [3],
        /// `GERROR_MSI_CMDQ_ABT_ERR`.
        MSI_CMDQ_ABT_ERR: [4],
        /// `GERROR_MSI_EVTQ_ABT_ERR`.
        MSI_EVTQ_ABT_ERR: [5],
        /// `GERROR_MSI_PRIQ_ABT_ERR`.
        MSI_PRIQ_ABT_ERR: [6],
        /// `GERROR_MSI_GERROR_ABT_ERR`.
        MSI_GERROR_ABT_ERR: [7],
        /// `GERROR_SFM_ERR`: the SMMU entered Service Failure Mode.
        SFM_ERR: [8],
    }
}

/// `GERROR_ERR_MASK`.
pub const GERROR_ERR_MASK: u32 = 0x1fd;

bitfield! {
    /// `ARM_SMMU_STRTAB_BASE_CFG`.
    pub struct StrtabBaseCfg(u32) {
        /// `STRTAB_BASE_CFG_LOG2SIZE`: StreamID bits the table covers.
        LOG2SIZE: [0..6],
        /// `STRTAB_BASE_CFG_SPLIT`: StreamID bits per level-2 table.
        SPLIT: [6..11],
        /// `STRTAB_BASE_CFG_FMT`.
        FMT: [16..18],
    }
}

/// `STRTAB_BASE_CFG_FMT_LINEAR`.
pub const STRTAB_BASE_CFG_FMT_LINEAR: u32 = 0;
/// `STRTAB_BASE_CFG_FMT_2LVL`.
pub const STRTAB_BASE_CFG_FMT_2LVL: u32 = 1;
/// `STRTAB_BASE_RA`: read-allocate hint.
pub const STRTAB_BASE_RA: u64 = 1 << 62;
/// `STRTAB_BASE_ADDR_MASK` (bits 51:6).
pub const STRTAB_BASE_ADDR_MASK: u64 = 0x000f_ffff_ffff_ffc0;

/// `Q_BASE_RWA`: read/write-allocate hint.
pub const Q_BASE_RWA: u64 = 1 << 62;
/// `Q_BASE_ADDR_MASK` (bits 51:5).
pub const Q_BASE_ADDR_MASK: u64 = 0x000f_ffff_ffff_ffe0;
/// `Q_BASE_LOG2SIZE` (bits 4:0).
pub const Q_BASE_LOG2SIZE: u64 = 0x1f;

/// `CMDQ_CONS_ERR` (bits 30:24): the error a failed command reported.
pub const CMDQ_CONS_ERR_SHIFT: u32 = 24;
/// The width of `CMDQ_CONS_ERR`.
pub const CMDQ_CONS_ERR_MASK: u32 = 0x7f;
/// `CMDQ_ERR_CERROR_NONE_IDX`.
pub const CMDQ_ERR_CERROR_NONE_IDX: u32 = 0;
/// `CMDQ_ERR_CERROR_ILL_IDX`: an illegal command.
pub const CMDQ_ERR_CERROR_ILL_IDX: u32 = 1;
/// `CMDQ_ERR_CERROR_ABT_IDX`: the command fetch aborted.
pub const CMDQ_ERR_CERROR_ABT_IDX: u32 = 2;
/// `CMDQ_ERR_CERROR_ATC_INV_IDX`: an ATC invalidation timed out.
pub const CMDQ_ERR_CERROR_ATC_INV_IDX: u32 = 3;

hw::regs! {
    /// The SMMUv3 programming interface, pages 0 and 1. `unordered` marks
    /// registers whose write never hands memory to the SMMU.
    pub map SMMU {
        /// `ARM_SMMU_IDR0`.
        ARM_SMMU_IDR0: Idr0 = 0x0, unordered;
        /// `ARM_SMMU_IDR1`.
        ARM_SMMU_IDR1: Idr1 = 0x4, unordered;
        /// `ARM_SMMU_IDR2`.
        ARM_SMMU_IDR2: u32 = 0x8, unordered;
        /// `ARM_SMMU_IDR3`.
        ARM_SMMU_IDR3: Idr3 = 0xc, unordered;
        /// `ARM_SMMU_IDR4`.
        ARM_SMMU_IDR4: u32 = 0x10, unordered;
        /// `ARM_SMMU_IDR5`.
        ARM_SMMU_IDR5: Idr5 = 0x14, unordered;
        /// `ARM_SMMU_IIDR`.
        ARM_SMMU_IIDR: Iidr = 0x18, unordered;
        /// `ARM_SMMU_AIDR`.
        ARM_SMMU_AIDR: u32 = 0x1c, unordered;
        /// `ARM_SMMU_CR0`: enabling the queues or translation makes the
        /// SMMU read the tables and queues.
        ARM_SMMU_CR0: Cr0 = 0x20;
        /// `ARM_SMMU_CR0ACK`.
        ARM_SMMU_CR0ACK: Cr0 = 0x24, unordered;
        /// `ARM_SMMU_CR1`.
        ARM_SMMU_CR1: Cr1 = 0x28, unordered;
        /// `ARM_SMMU_CR2`.
        ARM_SMMU_CR2: Cr2 = 0x2c, unordered;
        /// `ARM_SMMU_STATUSR`.
        ARM_SMMU_STATUSR: u32 = 0x40, unordered;
        /// `ARM_SMMU_GBPA`.
        ARM_SMMU_GBPA: Gbpa = 0x44, unordered;
        /// `ARM_SMMU_IRQ_CTRL`.
        ARM_SMMU_IRQ_CTRL: IrqCtrl = 0x50, unordered;
        /// `ARM_SMMU_IRQ_CTRLACK`.
        ARM_SMMU_IRQ_CTRLACK: IrqCtrl = 0x54, unordered;
        /// `ARM_SMMU_GERROR`.
        ARM_SMMU_GERROR: Gerror = 0x60, unordered;
        /// `ARM_SMMU_GERRORN`: acknowledging a command error lets the
        /// queue resume over a rewritten entry.
        ARM_SMMU_GERRORN: Gerror = 0x64;
        /// `ARM_SMMU_GERROR_IRQ_CFG0`.
        ARM_SMMU_GERROR_IRQ_CFG0: u64 = 0x68, unordered;
        /// `ARM_SMMU_GERROR_IRQ_CFG1`.
        ARM_SMMU_GERROR_IRQ_CFG1: u32 = 0x70, unordered;
        /// `ARM_SMMU_GERROR_IRQ_CFG2`.
        ARM_SMMU_GERROR_IRQ_CFG2: u32 = 0x74, unordered;
        /// `ARM_SMMU_STRTAB_BASE`.
        ARM_SMMU_STRTAB_BASE: u64 = 0x80;
        /// `ARM_SMMU_STRTAB_BASE_CFG`.
        ARM_SMMU_STRTAB_BASE_CFG: StrtabBaseCfg = 0x88;
        /// `ARM_SMMU_CMDQ_BASE`.
        ARM_SMMU_CMDQ_BASE: u64 = 0x90;
        /// `ARM_SMMU_CMDQ_PROD`: the command doorbell.
        ARM_SMMU_CMDQ_PROD: u32 = 0x98;
        /// `ARM_SMMU_CMDQ_CONS`.
        ARM_SMMU_CMDQ_CONS: u32 = 0x9c, unordered;
        /// `ARM_SMMU_EVTQ_BASE`.
        ARM_SMMU_EVTQ_BASE: u64 = 0xa0;
        /// `ARM_SMMU_EVTQ_IRQ_CFG0`.
        ARM_SMMU_EVTQ_IRQ_CFG0: u64 = 0xb0, unordered;
        /// `ARM_SMMU_EVTQ_IRQ_CFG1`.
        ARM_SMMU_EVTQ_IRQ_CFG1: u32 = 0xb8, unordered;
        /// `ARM_SMMU_EVTQ_IRQ_CFG2`.
        ARM_SMMU_EVTQ_IRQ_CFG2: u32 = 0xbc, unordered;
        /// `ARM_SMMU_PRIQ_BASE`.
        ARM_SMMU_PRIQ_BASE: u64 = 0xc0;
        /// `ARM_SMMU_PRIQ_IRQ_CFG0`.
        ARM_SMMU_PRIQ_IRQ_CFG0: u64 = 0xd0, unordered;
        /// `ARM_SMMU_PRIQ_IRQ_CFG1`.
        ARM_SMMU_PRIQ_IRQ_CFG1: u32 = 0xd8, unordered;
        /// `ARM_SMMU_PRIQ_IRQ_CFG2`.
        ARM_SMMU_PRIQ_IRQ_CFG2: u32 = 0xdc, unordered;
        /// `ARM_SMMU_EVTQ_PROD` (page 1).
        ARM_SMMU_EVTQ_PROD: u32 = PAGE1 + 0xa8, unordered;
        /// `ARM_SMMU_EVTQ_CONS` (page 1): hands consumed slots back.
        ARM_SMMU_EVTQ_CONS: u32 = PAGE1 + 0xac;
        /// `ARM_SMMU_PRIQ_PROD` (page 1).
        ARM_SMMU_PRIQ_PROD: u32 = PAGE1 + 0xc8, unordered;
        /// `ARM_SMMU_PRIQ_CONS` (page 1).
        ARM_SMMU_PRIQ_CONS: u32 = PAGE1 + 0xcc;
    }
}

/// `ARM_SMMU_EVTQ_PROD` in a layout with page 1 at `page1`.
#[inline(always)]
#[must_use]
pub const fn evtq_prod(page1: usize) -> Reg<u32> {
    Reg::new(page1 + 0xa8)
}

/// `ARM_SMMU_EVTQ_CONS` in a layout with page 1 at `page1`.
#[inline(always)]
#[must_use]
pub const fn evtq_cons(page1: usize) -> Reg<u32> {
    Reg::new(page1 + 0xac)
}

/// `ARM_SMMU_PRIQ_PROD` in a layout with page 1 at `page1`.
#[inline(always)]
#[must_use]
pub const fn priq_prod(page1: usize) -> Reg<u32> {
    Reg::new(page1 + 0xc8)
}

/// `ARM_SMMU_PRIQ_CONS` in a layout with page 1 at `page1`.
#[inline(always)]
#[must_use]
pub const fn priq_cons(page1: usize) -> Reg<u32> {
    Reg::new(page1 + 0xcc)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn page1_registers_follow_the_layout() {
        assert_eq!(evtq_prod(page1(false)).offset, ARM_SMMU_EVTQ_PROD.offset);
        assert_eq!(evtq_cons(page1(false)).offset, ARM_SMMU_EVTQ_CONS.offset);
        assert_eq!(priq_prod(page1(false)).offset, ARM_SMMU_PRIQ_PROD.offset);
        assert_eq!(priq_cons(page1(false)).offset, ARM_SMMU_PRIQ_CONS.offset);
        assert_eq!(evtq_prod(page1(true)).offset, 0xa8);
        let hit = hw::regmap::lookup(SMMU, 0x100ac).unwrap();
        assert_eq!(hit.reg.name, "ARM_SMMU_EVTQ_CONS");
        assert!(hit.reg.ordered);
        assert!(!hw::regmap::lookup(SMMU, 0x9c).unwrap().reg.ordered);
    }
}
