//! The IOMMU's MMIO register file (AMD I/O Virtualization Technology
//! (IOMMU) Specification, §3.4 "IOMMU MMIO Registers"; Linux
//! `amd_iommu_types.h` `MMIO_*_OFFSET`, `CONTROL_*`, `MMIO_STATUS_*`,
//! `FEATURE_*`).
//!
//! Offsets are bytes from the base the ACPI IVRS table's IVHD block gives
//! ([`Ivhd::mmio_base`](crate::wire::ivrs::Ivhd::mmio_base); `0xfed80000`
//! on QEMU). The 64-bit registers are written low dword first (Linux
//! `memcpy_toio()` / `writeq()`); the head, tail and status registers are
//! 32-bit (Linux `readl()`/`writel()`).
//!
//! Every write that can make table, buffer or log memory live (the base
//! registers, `CONTROL`, the command tail, the event head) is ordered:
//! the driver fences before it. `STATUS` (write 1 to clear) and the MSI
//! mirror registers never publish memory and are `unordered`.

use hw::bitfield;

hw::regs! {
    /// The AMD IOMMU MMIO registers (Linux `amd_iommu_types.h`).
    pub map AMD_IOMMU {
        /// Device table base and size (`MMIO_DEV_TABLE_OFFSET`), 64-bit.
        MMIO_DEV_TABLE_OFFSET: DevTableBase = 0x0000;
        /// Command buffer base and length (`MMIO_CMD_BUF_OFFSET`), 64-bit.
        MMIO_CMD_BUF_OFFSET: LogBase = 0x0008;
        /// Event log base and length (`MMIO_EVT_BUF_OFFSET`), 64-bit.
        MMIO_EVT_BUF_OFFSET: LogBase = 0x0010;
        /// Control (`MMIO_CONTROL_OFFSET`), 64-bit.
        MMIO_CONTROL_OFFSET: Control = 0x0018;
        /// Exclusion range base (`MMIO_EXCL_BASE_OFFSET`), 64-bit.
        MMIO_EXCL_BASE_OFFSET: u64 = 0x0020;
        /// Exclusion range limit (`MMIO_EXCL_LIMIT_OFFSET`), 64-bit.
        MMIO_EXCL_LIMIT_OFFSET: u64 = 0x0028;
        /// Extended feature register (`MMIO_EXT_FEATURES`), read-only.
        MMIO_EXT_FEATURES: Efr = 0x0030;
        /// Peripheral page request log base (`MMIO_PPR_LOG_OFFSET`), 64-bit.
        MMIO_PPR_LOG_OFFSET: LogBase = 0x0038;
        /// MSI address, low (`MMIO_MSI_ADDR_LO_OFFSET`; with `MsiCapMmioSup`).
        MMIO_MSI_ADDR_LO_OFFSET: u32 = 0x015c, unordered;
        /// MSI address, high (`MMIO_MSI_ADDR_HI_OFFSET`).
        MMIO_MSI_ADDR_HI_OFFSET: u32 = 0x0160, unordered;
        /// MSI data (`MMIO_MSI_DATA_OFFSET`).
        MMIO_MSI_DATA_OFFSET: u32 = 0x0164, unordered;
        /// Extended feature register 2 (`MMIO_EXT_FEATURES2`), read-only.
        MMIO_EXT_FEATURES2: u64 = 0x01a0;
        /// Command buffer head (`MMIO_CMD_HEAD_OFFSET`): the byte offset
        /// of the next command the IOMMU fetches (bits 18:4).
        MMIO_CMD_HEAD_OFFSET: u32 = 0x2000;
        /// Command buffer tail (`MMIO_CMD_TAIL_OFFSET`): the doorbell, a
        /// byte offset (bits 18:4).
        MMIO_CMD_TAIL_OFFSET: u32 = 0x2008;
        /// Event log head (`MMIO_EVT_HEAD_OFFSET`): the byte offset of the
        /// next record software reads; writing it hands slots back.
        MMIO_EVT_HEAD_OFFSET: u32 = 0x2010;
        /// Event log tail (`MMIO_EVT_TAIL_OFFSET`): where the IOMMU writes
        /// next.
        MMIO_EVT_TAIL_OFFSET: u32 = 0x2018;
        /// Status (`MMIO_STATUS_OFFSET`); the interrupt and overflow bits
        /// are write 1 to clear.
        MMIO_STATUS_OFFSET: Status = 0x2020, unordered;
    }
}

/// Bytes of the register window a driver maps (QEMU's `AMDVI_MMIO_SIZE`;
/// Linux maps up to `MMIO_CNTR_CONF_OFFSET` without performance counters).
pub const MMIO_WINDOW: usize = 0x4000;

/// Head and tail registers hold a byte offset of 16-byte entries
/// (`MMIO_CMD_HEAD_MASK` = bits 18:4): index `<< 4`.
pub const PTR_SHIFT: u32 = 4;
/// The pointer field of a head or tail register (bits 18:4).
pub const PTR_MASK: u32 = 0x0007_fff0;

bitfield! {
    /// Device table base (`MMIO_DEV_TABLE_OFFSET`; Linux
    /// `iommu_set_device_table()`).
    pub struct DevTableBase(u64) {
        /// Table size in 4 KiB pages, minus one.
        SIZE: [0..9],
        /// Base address bits 51:12.
        BASE: [12..52],
    }
}

bitfield! {
    /// A command buffer, event log or PPR log base (`MMIO_CMD_SIZE_512`,
    /// `EVTLOG_LEN_MASK_DEF`).
    pub struct LogBase(u64) {
        /// Base address bits 51:12.
        BASE: [12..52],
        /// Length: `2^LEN` entries (8 to 15).
        LEN: [56..60],
    }
}

bitfield! {
    /// Control (`MMIO_CONTROL_OFFSET`; Linux `CONTROL_*` bit numbers).
    pub struct Control(u64) {
        /// Translation on (`CONTROL_IOMMU_EN`).
        IOMMU_EN: [0],
        /// HyperTransport tunnel translation (`CONTROL_HT_TUN_EN`).
        HT_TUN_EN: [1],
        /// Event logging (`CONTROL_EVT_LOG_EN`).
        EVT_LOG_EN: [2],
        /// Event log interrupt (`CONTROL_EVT_INT_EN`).
        EVT_INT_EN: [3],
        /// Completion-wait interrupt (`CONTROL_COMWAIT_EN`).
        COMWAIT_EN: [4],
        /// Device IOTLB invalidation time-out (`CONTROL_INV_TIMEOUT`, `CTRL_INV_TO_*`).
        INV_TIMEOUT: [5..8],
        /// Pass posted write (`CONTROL_PASSPW_EN`).
        PASSPW_EN: [8],
        /// Response pass posted write (`CONTROL_RESPASSPW_EN`).
        RESPASSPW_EN: [9],
        /// Coherent table walks (`CONTROL_COHERENT_EN`).
        COHERENT_EN: [10],
        /// Isochronous (`CONTROL_ISOC_EN`).
        ISOC_EN: [11],
        /// Command buffer (`CONTROL_CMDBUF_EN`).
        CMDBUF_EN: [12],
        /// PPR logging (`CONTROL_PPRLOG_EN`).
        PPRLOG_EN: [13],
        /// PPR interrupt (`CONTROL_PPRINT_EN`).
        PPRINT_EN: [14],
        /// Peripheral page requests (`CONTROL_PPR_EN`).
        PPR_EN: [15],
        /// Guest translation (`CONTROL_GT_EN`).
        GT_EN: [16],
        /// Guest virtual APIC (`CONTROL_GA_EN`).
        GA_EN: [17],
        /// Guest virtual APIC mode (`CONTROL_GAM_EN`).
        GAM_EN: [25..28],
        /// GA log (`CONTROL_GALOG_EN`).
        GALOG_EN: [28],
        /// GA log interrupt (`CONTROL_GAINT_EN`).
        GAINT_EN: [29],
        /// Interrupt remapping table size mode (`CONTROL_NUM_INT_REMAP_MODE`).
        NUM_INT_REMAP_MODE: [43..45],
        /// Enhanced PPR handling (`CONTROL_EPH_EN`).
        EPH_EN: [45],
        /// x2APIC interrupt remapping (`CONTROL_XT_EN`).
        XT_EN: [50],
        /// x2APIC IOMMU interrupts (`CONTROL_INTCAPXT_EN`).
        INTCAPXT_EN: [51],
        /// GCR3 trap mode (`CONTROL_GCR3TRPMODE`).
        GCR3TRPMODE: [58],
        /// Interrupt remapping table cache off (`CONTROL_IRTCACHEDIS`).
        IRTCACHEDIS: [59],
        /// SNP virtual APIC (`CONTROL_SNPAVIC_EN`).
        SNPAVIC_EN: [61..64],
    }
}

bitfield! {
    /// Status (`MMIO_STATUS_OFFSET`; Linux `MMIO_STATUS_*_MASK`).
    pub struct Status(u32) {
        /// The event log overflowed (`MMIO_STATUS_EVT_OVERFLOW_MASK`), W1C.
        EVT_OVERFLOW: [0],
        /// An event was logged (`MMIO_STATUS_EVT_INT_MASK`), W1C.
        EVT_INT: [1],
        /// A completion wait with the interrupt flag finished
        /// (`MMIO_STATUS_COM_WAIT_INT_MASK`), W1C.
        COM_WAIT_INT: [2],
        /// The event log is running (`MMIO_STATUS_EVT_RUN_MASK`).
        EVT_RUN: [3],
        /// The command buffer is running (`CmdBufRun`).
        CMDBUF_RUN: [4],
        /// The PPR log overflowed (`MMIO_STATUS_PPR_OVERFLOW_MASK`), W1C.
        PPR_OVERFLOW: [5],
        /// A PPR request was logged (`MMIO_STATUS_PPR_INT_MASK`), W1C.
        PPR_INT: [6],
        /// The PPR log is running (`MMIO_STATUS_PPR_RUN_MASK`).
        PPR_RUN: [7],
        /// The GA log is running (`MMIO_STATUS_GALOG_RUN_MASK`).
        GALOG_RUN: [8],
        /// The GA log overflowed (`MMIO_STATUS_GALOG_OVERFLOW_MASK`), W1C.
        GALOG_OVERFLOW: [9],
        /// A GA log entry was written (`MMIO_STATUS_GALOG_INT_MASK`), W1C.
        GALOG_INT: [10],
    }
}

impl Status {
    /// The write-1-to-clear interrupt and overflow bits Linux's interrupt
    /// threads acknowledge (`amd_iommu_handle_irq()`'s `int_mask |
    /// overflow_mask` for the event, PPR and GA logs, plus the
    /// completion-wait interrupt).
    pub const ACK: u32 = 0x667;
}

bitfield! {
    /// Extended feature register (`MMIO_EXT_FEATURES`; Linux `FEATURE_*`).
    pub struct Efr(u64) {
        /// Prefetch (`FEATURE_PREFETCH`).
        PREFETCH: [0],
        /// Peripheral page requests (`FEATURE_PPR`).
        PPR: [1],
        /// x2APIC (`FEATURE_X2APIC`).
        X2APIC: [2],
        /// No-execute (`FEATURE_NX`).
        NX: [3],
        /// Guest translation (`FEATURE_GT`).
        GT: [4],
        /// `INVALIDATE_IOMMU_ALL` (`FEATURE_IA`).
        IA: [6],
        /// Guest virtual APIC (`FEATURE_GA`).
        GA: [7],
        /// Hardware error registers (`FEATURE_HE`).
        HE: [8],
        /// Performance counters (`FEATURE_PC`).
        PC: [9],
        /// Host address translation size (`FEATURE_HATS`): 0 = 4 levels,
        /// 1 = 5, 2 = 6, 3 = reserved.
        HATS: [10..12],
        /// Guest address translation size (`FEATURE_GATS`).
        GATS: [12..14],
        /// Guest CR3 table levels (`FEATURE_GLX`).
        GLX: [14..16],
        /// Guest virtual APIC modes (`FEATURE_GAM_VAPIC`).
        GAM_VAPIC: [21],
        /// Maximum PASID width minus one (`FEATURE_PASMAX`).
        PASMAX: [32..37],
        /// Performance optimisation (`FEATURE_PERF_OPT`).
        PERF_OPT: [45],
        /// Guest I/O protection (`FEATURE_GIOSUP`).
        GIOSUP: [48],
        /// Host access bit (`FEATURE_HASUP`).
        HASUP: [49],
        /// Enhanced PPR handling (`FEATURE_EPHSUP`).
        EPHSUP: [50],
        /// Host dirty bit (`FEATURE_HDSUP`).
        HDSUP: [52],
        /// SEV-SNP (`FEATURE_SNP`).
        SNP: [63],
    }
}

/// `CTRL_INV_TO_1S`: the device-IOTLB invalidation time-out Linux programs
/// (`iommu_init_flags()`).
pub const CTRL_INV_TO_1S: u64 = 4;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_and_bits_are_linuxs() {
        assert_eq!(MMIO_CONTROL_OFFSET.offset, 0x18);
        assert_eq!(MMIO_STATUS_OFFSET.offset, 0x2020);
        assert_eq!(Control(0).with(Control::CMDBUF_EN, 1).0, 1 << 12);
        assert_eq!(Control(0).with(Control::IRTCACHEDIS, 1).0, 1 << 59);
        assert_eq!(
            Control(0).with(Control::INV_TIMEOUT, CTRL_INV_TO_1S).0,
            4 << 5
        );
        assert_eq!(Status(0).with(Status::CMDBUF_RUN, 1).0, 1 << 4);
        let ack = Status(0)
            .with(Status::EVT_OVERFLOW, 1)
            .with(Status::EVT_INT, 1)
            .with(Status::COM_WAIT_INT, 1)
            .with(Status::PPR_OVERFLOW, 1)
            .with(Status::PPR_INT, 1)
            .with(Status::GALOG_OVERFLOW, 1)
            .with(Status::GALOG_INT, 1);
        assert_eq!(ack.0, Status::ACK);
        // QEMU's AMDVI_MMIO_CMDBUF_SIZE_BYTE: the length nibble of byte 7.
        assert_eq!(LogBase(0).with(LogBase::LEN, 9).0, 0x9 << 56);
    }
}
