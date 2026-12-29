//! Configuration-space register map: every offset and bit this crate uses,
//! named as `include/uapi/linux/pci_regs.h` names it, plus `bitfield!`
//! types for the registers a driver decodes field by field.
//!
//! `hw::pci` already holds the common header's identity registers,
//! the capability-list vocabulary and the MSI-X capability; this module
//! holds the rest: the type 0 and type 1 headers, the command/status bits,
//! the BAR encodings, the power-management, MSI and PCI Express
//! capabilities, and the extended capabilities (AER, ACS, ARI, SR-IOV,
//! DPC, PTM, L1 PM Substates). Offsets *into* a capability are relative to
//! its header, as in the Linux header; the `Device` handle adds the
//! capability position.

#![allow(clippy::unreadable_literal)]

use hw::bitfield;
use hw::regmap::{RegInfo, RegMap, Width};

pub use hw::pci::{
    PCI_CAP_FLAGS, PCI_CAP_ID_EXP, PCI_CAP_ID_MSI, PCI_CAP_ID_MSIX, PCI_CAP_ID_VNDR,
    PCI_CAP_LIST_ID, PCI_CAP_LIST_NEXT, PCI_CAPABILITY_LIST, PCI_CLASS_DEVICE, PCI_CLASS_REVISION,
    PCI_COMMAND, PCI_DEVICE_ID, PCI_MSIX_ENTRY_CTRL_MASKBIT, PCI_MSIX_ENTRY_DATA,
    PCI_MSIX_ENTRY_LOWER_ADDR, PCI_MSIX_ENTRY_SIZE, PCI_MSIX_ENTRY_UPPER_ADDR,
    PCI_MSIX_ENTRY_VECTOR_CTRL, PCI_MSIX_FLAGS, PCI_MSIX_FLAGS_ENABLE, PCI_MSIX_FLAGS_MASKALL,
    PCI_MSIX_FLAGS_QSIZE, PCI_MSIX_PBA, PCI_MSIX_PBA_BIR, PCI_MSIX_PBA_OFFSET, PCI_MSIX_TABLE,
    PCI_MSIX_TABLE_BIR, PCI_MSIX_TABLE_OFFSET, PCI_REVISION_ID, PCI_STATUS, PCI_STATUS_CAP_LIST,
    PCI_STD_NUM_BARS, PCI_SUBSYSTEM_ID, PCI_SUBSYSTEM_VENDOR_ID, PCI_VENDOR_ID,
};

// ---------------------------------------------------------------------------
// Configuration space geometry
// ---------------------------------------------------------------------------

pub use hw::pci::{PCI_CFG_SPACE_EXP_SIZE, PCI_CFG_SPACE_SIZE};
/// `PCI_STD_HEADER_SIZEOF`.
pub const PCI_STD_HEADER_SIZEOF: u16 = 64;
/// `PCI_MAX_NR_DEVS` (`drivers/pci/pci.h`): devices per bus.
pub const PCI_MAX_NR_DEVS: u8 = 32;
/// Functions per device.
pub const PCI_MAX_NR_FUNCS: u8 = 8;
/// `PCI_ERROR_RESPONSE`: what a read of nothing returns.
pub const PCI_ERROR_RESPONSE: u32 = u32::MAX;
/// `PCI_VENDOR_ID_PCI_SIG`: the vendor id a Configuration Request Retry
/// Status completion is made visible as (`pci_bus_rrs_vendor_id()`).
pub const PCI_VENDOR_ID_PCI_SIG: u16 = 0x0001;

// ---------------------------------------------------------------------------
// Common header
// ---------------------------------------------------------------------------

/// `PCI_COMMAND_IO`.
pub const PCI_COMMAND_IO: u16 = 0x1;
/// `PCI_COMMAND_MEMORY`.
pub const PCI_COMMAND_MEMORY: u16 = 0x2;
/// `PCI_COMMAND_MASTER`.
pub const PCI_COMMAND_MASTER: u16 = 0x4;
/// `PCI_COMMAND_SPECIAL`.
pub const PCI_COMMAND_SPECIAL: u16 = 0x8;
/// `PCI_COMMAND_INVALIDATE`.
pub const PCI_COMMAND_INVALIDATE: u16 = 0x10;
/// `PCI_COMMAND_VGA_PALETTE`.
pub const PCI_COMMAND_VGA_PALETTE: u16 = 0x20;
/// `PCI_COMMAND_PARITY`.
pub const PCI_COMMAND_PARITY: u16 = 0x40;
/// `PCI_COMMAND_WAIT`.
pub const PCI_COMMAND_WAIT: u16 = 0x80;
/// `PCI_COMMAND_SERR`.
pub const PCI_COMMAND_SERR: u16 = 0x100;
/// `PCI_COMMAND_FAST_BACK`.
pub const PCI_COMMAND_FAST_BACK: u16 = 0x200;
/// `PCI_COMMAND_INTX_DISABLE`.
pub const PCI_COMMAND_INTX_DISABLE: u16 = 0x400;
/// `PCI_COMMAND_DECODE_ENABLE` (`drivers/pci/pci.h`): the two decode bits.
pub const PCI_COMMAND_DECODE_ENABLE: u16 = PCI_COMMAND_IO | PCI_COMMAND_MEMORY;

bitfield! {
    /// `PCI_COMMAND`.
    pub struct Command(u16) {
        /// `PCI_COMMAND_IO`.
        IO: [0],
        /// `PCI_COMMAND_MEMORY`.
        MEMORY: [1],
        /// `PCI_COMMAND_MASTER`.
        MASTER: [2],
        /// `PCI_COMMAND_SPECIAL`.
        SPECIAL: [3],
        /// `PCI_COMMAND_INVALIDATE`.
        INVALIDATE: [4],
        /// `PCI_COMMAND_VGA_PALETTE`.
        VGA_PALETTE: [5],
        /// `PCI_COMMAND_PARITY`.
        PARITY: [6],
        /// `PCI_COMMAND_WAIT`.
        WAIT: [7],
        /// `PCI_COMMAND_SERR`.
        SERR: [8],
        /// `PCI_COMMAND_FAST_BACK`.
        FAST_BACK: [9],
        /// `PCI_COMMAND_INTX_DISABLE`.
        INTX_DISABLE: [10],
    }
}

/// `PCI_STATUS_IMM_READY`: Immediate Readiness.
pub const PCI_STATUS_IMM_READY: u16 = 0x01;
/// `PCI_STATUS_INTERRUPT`.
pub const PCI_STATUS_INTERRUPT: u16 = 0x08;
/// `PCI_STATUS_66MHZ`.
pub const PCI_STATUS_66MHZ: u16 = 0x20;
/// `PCI_STATUS_FAST_BACK`.
pub const PCI_STATUS_FAST_BACK: u16 = 0x80;
/// `PCI_STATUS_PARITY`.
pub const PCI_STATUS_PARITY: u16 = 0x100;
/// `PCI_STATUS_DEVSEL_MASK`.
pub const PCI_STATUS_DEVSEL_MASK: u16 = 0x600;
/// `PCI_STATUS_SIG_TARGET_ABORT`.
pub const PCI_STATUS_SIG_TARGET_ABORT: u16 = 0x800;
/// `PCI_STATUS_REC_TARGET_ABORT`.
pub const PCI_STATUS_REC_TARGET_ABORT: u16 = 0x1000;
/// `PCI_STATUS_REC_MASTER_ABORT`.
pub const PCI_STATUS_REC_MASTER_ABORT: u16 = 0x2000;
/// `PCI_STATUS_SIG_SYSTEM_ERROR`.
pub const PCI_STATUS_SIG_SYSTEM_ERROR: u16 = 0x4000;
/// `PCI_STATUS_DETECTED_PARITY`.
pub const PCI_STATUS_DETECTED_PARITY: u16 = 0x8000;
/// The RW1C error bits of `PCI_STATUS` (what `pci_scan_bridge_extend()`
/// clears with `0xffff`).
pub const PCI_STATUS_ERROR_BITS: u16 = PCI_STATUS_PARITY
    | PCI_STATUS_SIG_TARGET_ABORT
    | PCI_STATUS_REC_TARGET_ABORT
    | PCI_STATUS_REC_MASTER_ABORT
    | PCI_STATUS_SIG_SYSTEM_ERROR
    | PCI_STATUS_DETECTED_PARITY;

/// `PCI_CLASS_PROG`: programming interface byte.
pub const PCI_CLASS_PROG: u16 = 0x09;
/// `PCI_CACHE_LINE_SIZE`.
pub const PCI_CACHE_LINE_SIZE: u16 = 0x0c;
/// `PCI_LATENCY_TIMER`.
pub const PCI_LATENCY_TIMER: u16 = 0x0d;
/// `PCI_HEADER_TYPE`.
pub const PCI_HEADER_TYPE: u16 = 0x0e;
/// `PCI_HEADER_TYPE_MASK`.
pub const PCI_HEADER_TYPE_MASK: u8 = 0x7f;
/// `PCI_HEADER_TYPE_NORMAL`.
pub const PCI_HEADER_TYPE_NORMAL: u8 = 0;
/// `PCI_HEADER_TYPE_BRIDGE`.
pub const PCI_HEADER_TYPE_BRIDGE: u8 = 1;
/// `PCI_HEADER_TYPE_CARDBUS`.
pub const PCI_HEADER_TYPE_CARDBUS: u8 = 2;
/// `PCI_HEADER_TYPE_MFD`: multi-function device.
pub const PCI_HEADER_TYPE_MFD: u8 = 0x80;
/// `PCI_BIST`.
pub const PCI_BIST: u16 = 0x0f;
/// `PCI_BASE_ADDRESS_0`.
pub const PCI_BASE_ADDRESS_0: u16 = 0x10;
/// `PCI_BASE_ADDRESS_SPACE_IO`: bit 0 set means I/O.
pub const PCI_BASE_ADDRESS_SPACE_IO: u32 = 0x01;
/// `PCI_BASE_ADDRESS_MEM_TYPE_MASK`.
pub const PCI_BASE_ADDRESS_MEM_TYPE_MASK: u32 = 0x06;
/// `PCI_BASE_ADDRESS_MEM_TYPE_32`.
pub const PCI_BASE_ADDRESS_MEM_TYPE_32: u32 = 0x00;
/// `PCI_BASE_ADDRESS_MEM_TYPE_1M` (obsolete; treated as 32-bit).
pub const PCI_BASE_ADDRESS_MEM_TYPE_1M: u32 = 0x02;
/// `PCI_BASE_ADDRESS_MEM_TYPE_64`.
pub const PCI_BASE_ADDRESS_MEM_TYPE_64: u32 = 0x04;
/// `PCI_BASE_ADDRESS_MEM_PREFETCH`.
pub const PCI_BASE_ADDRESS_MEM_PREFETCH: u32 = 0x08;
/// `PCI_BASE_ADDRESS_MEM_MASK`.
pub const PCI_BASE_ADDRESS_MEM_MASK: u32 = !0x0f;
/// `PCI_BASE_ADDRESS_IO_MASK`.
pub const PCI_BASE_ADDRESS_IO_MASK: u32 = !0x03;
/// `IO_SPACE_LIMIT` as the 32-bit I/O mask Linux applies on most
/// architectures (`0xffff` on x86 and arm64).
pub const IO_SPACE_LIMIT: u32 = 0xffff;

// Type 0.
/// `PCI_CARDBUS_CIS`.
pub const PCI_CARDBUS_CIS: u16 = 0x28;
/// `PCI_ROM_ADDRESS` (type 0).
pub const PCI_ROM_ADDRESS: u16 = 0x30;
/// `PCI_ROM_ADDRESS_ENABLE`.
pub const PCI_ROM_ADDRESS_ENABLE: u32 = 0x01;
/// `PCI_ROM_ADDRESS_MASK`.
pub const PCI_ROM_ADDRESS_MASK: u32 = !0x7ff;
/// `PCI_INTERRUPT_LINE`.
pub const PCI_INTERRUPT_LINE: u16 = 0x3c;
/// `PCI_INTERRUPT_PIN`.
pub const PCI_INTERRUPT_PIN: u16 = 0x3d;
/// `PCI_MIN_GNT`.
pub const PCI_MIN_GNT: u16 = 0x3e;
/// `PCI_MAX_LAT`.
pub const PCI_MAX_LAT: u16 = 0x3f;

// Type 1.
/// `PCI_PRIMARY_BUS`.
pub const PCI_PRIMARY_BUS: u16 = 0x18;
/// `PCI_SECONDARY_BUS`.
pub const PCI_SECONDARY_BUS: u16 = 0x19;
/// `PCI_SUBORDINATE_BUS`.
pub const PCI_SUBORDINATE_BUS: u16 = 0x1a;
/// `PCI_SEC_LATENCY_TIMER`.
pub const PCI_SEC_LATENCY_TIMER: u16 = 0x1b;
/// `PCI_PRIMARY_BUS_MASK` in the dword at `PCI_PRIMARY_BUS`.
pub const PCI_PRIMARY_BUS_MASK: u32 = 0x0000_00ff;
/// `PCI_SECONDARY_BUS_MASK`.
pub const PCI_SECONDARY_BUS_MASK: u32 = 0x0000_ff00;
/// `PCI_SUBORDINATE_BUS_MASK`.
pub const PCI_SUBORDINATE_BUS_MASK: u32 = 0x00ff_0000;
/// `PCI_SEC_LATENCY_TIMER_MASK`.
pub const PCI_SEC_LATENCY_TIMER_MASK: u32 = 0xff00_0000;
/// `PCI_IO_BASE`.
pub const PCI_IO_BASE: u16 = 0x1c;
/// `PCI_IO_LIMIT`.
pub const PCI_IO_LIMIT: u16 = 0x1d;
/// `PCI_IO_RANGE_TYPE_MASK`.
pub const PCI_IO_RANGE_TYPE_MASK: u8 = 0x0f;
/// `PCI_IO_RANGE_TYPE_16`.
pub const PCI_IO_RANGE_TYPE_16: u8 = 0x00;
/// `PCI_IO_RANGE_TYPE_32`.
pub const PCI_IO_RANGE_TYPE_32: u8 = 0x01;
/// `PCI_IO_RANGE_MASK`: standard 4 KiB I/O windows.
pub const PCI_IO_RANGE_MASK: u8 = !0x0f;
/// `PCI_IO_1K_RANGE_MASK`: Intel 1 KiB I/O windows.
pub const PCI_IO_1K_RANGE_MASK: u8 = !0x03;
/// `PCI_SEC_STATUS`.
pub const PCI_SEC_STATUS: u16 = 0x1e;
/// `PCI_MEMORY_BASE`.
pub const PCI_MEMORY_BASE: u16 = 0x20;
/// `PCI_MEMORY_LIMIT`.
pub const PCI_MEMORY_LIMIT: u16 = 0x22;
/// `PCI_MEMORY_RANGE_TYPE_MASK`.
pub const PCI_MEMORY_RANGE_TYPE_MASK: u16 = 0x0f;
/// `PCI_MEMORY_RANGE_MASK`.
pub const PCI_MEMORY_RANGE_MASK: u16 = !0x0f;
/// `PCI_PREF_MEMORY_BASE`.
pub const PCI_PREF_MEMORY_BASE: u16 = 0x24;
/// `PCI_PREF_MEMORY_LIMIT`.
pub const PCI_PREF_MEMORY_LIMIT: u16 = 0x26;
/// `PCI_PREF_RANGE_TYPE_MASK`.
pub const PCI_PREF_RANGE_TYPE_MASK: u16 = 0x0f;
/// `PCI_PREF_RANGE_TYPE_32`.
pub const PCI_PREF_RANGE_TYPE_32: u16 = 0x00;
/// `PCI_PREF_RANGE_TYPE_64`.
pub const PCI_PREF_RANGE_TYPE_64: u16 = 0x01;
/// `PCI_PREF_RANGE_MASK`.
pub const PCI_PREF_RANGE_MASK: u16 = !0x0f;
/// `PCI_PREF_BASE_UPPER32`.
pub const PCI_PREF_BASE_UPPER32: u16 = 0x28;
/// `PCI_PREF_LIMIT_UPPER32`.
pub const PCI_PREF_LIMIT_UPPER32: u16 = 0x2c;
/// `PCI_IO_BASE_UPPER16`.
pub const PCI_IO_BASE_UPPER16: u16 = 0x30;
/// `PCI_IO_LIMIT_UPPER16`.
pub const PCI_IO_LIMIT_UPPER16: u16 = 0x32;
/// `PCI_ROM_ADDRESS1` (type 1).
pub const PCI_ROM_ADDRESS1: u16 = 0x38;
/// `PCI_BRIDGE_CONTROL`.
pub const PCI_BRIDGE_CONTROL: u16 = 0x3e;
/// `PCI_BRIDGE_CTL_PARITY`.
pub const PCI_BRIDGE_CTL_PARITY: u16 = 0x01;
/// `PCI_BRIDGE_CTL_SERR`.
pub const PCI_BRIDGE_CTL_SERR: u16 = 0x02;
/// `PCI_BRIDGE_CTL_ISA`.
pub const PCI_BRIDGE_CTL_ISA: u16 = 0x04;
/// `PCI_BRIDGE_CTL_VGA`.
pub const PCI_BRIDGE_CTL_VGA: u16 = 0x08;
/// `PCI_BRIDGE_CTL_MASTER_ABORT`.
pub const PCI_BRIDGE_CTL_MASTER_ABORT: u16 = 0x20;
/// `PCI_BRIDGE_CTL_BUS_RESET`.
pub const PCI_BRIDGE_CTL_BUS_RESET: u16 = 0x40;
/// `PCI_BRIDGE_CTL_FAST_BACK`.
pub const PCI_BRIDGE_CTL_FAST_BACK: u16 = 0x80;
/// `PCI_SSVID_VENDOR_ID`: in the bridge subsystem id capability.
pub const PCI_SSVID_VENDOR_ID: u16 = 4;
/// `PCI_SSVID_DEVICE_ID`.
pub const PCI_SSVID_DEVICE_ID: u16 = 6;

/// `PCI_P2P_DEFAULT_MEM_ALIGN` (`drivers/pci/pci.h`): bridge memory
/// windows are 1 MiB granular.
pub const PCI_P2P_DEFAULT_MEM_ALIGN: u64 = 1 << 20;
/// `PCI_P2P_DEFAULT_IO_ALIGN`: 4 KiB I/O windows.
pub const PCI_P2P_DEFAULT_IO_ALIGN: u64 = 1 << 12;
/// `PCI_P2P_DEFAULT_IO_ALIGN_1K`: Intel 1 KiB I/O windows.
pub const PCI_P2P_DEFAULT_IO_ALIGN_1K: u64 = 1 << 10;

// Classes used by the enumerator.
/// `PCI_CLASS_NOT_DEFINED`.
pub const PCI_CLASS_NOT_DEFINED: u16 = 0x0000;
/// `PCI_CLASS_STORAGE_IDE`.
pub const PCI_CLASS_STORAGE_IDE: u16 = 0x0101;
/// `PCI_CLASS_BRIDGE_HOST`.
pub const PCI_CLASS_BRIDGE_HOST: u16 = 0x0600;
/// `PCI_CLASS_BRIDGE_PCI`.
pub const PCI_CLASS_BRIDGE_PCI: u16 = 0x0604;
/// `PCI_CLASS_BRIDGE_CARDBUS`.
pub const PCI_CLASS_BRIDGE_CARDBUS: u16 = 0x0607;
/// `PCI_CLASS_SYSTEM_PIC`.
pub const PCI_CLASS_SYSTEM_PIC: u16 = 0x0800;

// ---------------------------------------------------------------------------
// Standard capability ids beyond halos-hw's
// ---------------------------------------------------------------------------

/// `PCI_CAP_ID_PM`.
pub const PCI_CAP_ID_PM: u8 = 0x01;
/// `PCI_CAP_ID_AGP`.
pub const PCI_CAP_ID_AGP: u8 = 0x02;
/// `PCI_CAP_ID_VPD`.
pub const PCI_CAP_ID_VPD: u8 = 0x03;
/// `PCI_CAP_ID_PCIX`.
pub const PCI_CAP_ID_PCIX: u8 = 0x07;
/// `PCI_CAP_ID_HT`.
pub const PCI_CAP_ID_HT: u8 = 0x08;
/// `PCI_CAP_ID_SSVID`.
pub const PCI_CAP_ID_SSVID: u8 = 0x0d;
/// `PCI_CAP_ID_AF`: Advanced Features (conventional-PCI FLR).
pub const PCI_CAP_ID_AF: u8 = 0x13;
/// `PCI_CAP_ID_EA`: Enhanced Allocation.
pub const PCI_CAP_ID_EA: u8 = 0x14;
/// `PCI_X_STATUS` in a PCI-X capability.
pub const PCI_X_STATUS: u16 = 4;
/// `PCI_X_STATUS_266MHZ`.
pub const PCI_X_STATUS_266MHZ: u32 = 0x4000_0000;
/// `PCI_X_STATUS_533MHZ`.
pub const PCI_X_STATUS_533MHZ: u32 = 0x8000_0000;
/// `PCI_AF_CAP`.
pub const PCI_AF_CAP: u16 = 3;
/// `PCI_AF_CAP_TP`.
pub const PCI_AF_CAP_TP: u8 = 0x01;
/// `PCI_AF_CAP_FLR`.
pub const PCI_AF_CAP_FLR: u8 = 0x02;
/// `PCI_AF_CTRL`.
pub const PCI_AF_CTRL: u16 = 4;
/// `PCI_AF_CTRL_FLR`.
pub const PCI_AF_CTRL_FLR: u8 = 0x01;
/// `PCI_AF_STATUS`.
pub const PCI_AF_STATUS: u16 = 5;
/// `PCI_AF_STATUS_TP`.
pub const PCI_AF_STATUS_TP: u8 = 0x01;

// ---------------------------------------------------------------------------
// Power management capability (`PCI_PM_*`)
// ---------------------------------------------------------------------------

/// `PCI_PM_PMC`: capabilities word.
pub const PCI_PM_PMC: u16 = 2;
/// `PCI_PM_CAP_VER_MASK`.
pub const PCI_PM_CAP_VER_MASK: u16 = 0x0007;
/// `PCI_PM_CAP_PME_CLOCK`.
pub const PCI_PM_CAP_PME_CLOCK: u16 = 0x0008;
/// `PCI_PM_CAP_DSI`.
pub const PCI_PM_CAP_DSI: u16 = 0x0020;
/// `PCI_PM_CAP_AUX_POWER`.
pub const PCI_PM_CAP_AUX_POWER: u16 = 0x01c0;
/// `PCI_PM_CAP_D1`.
pub const PCI_PM_CAP_D1: u16 = 0x0200;
/// `PCI_PM_CAP_D2`.
pub const PCI_PM_CAP_D2: u16 = 0x0400;
/// `PCI_PM_CAP_PME`.
pub const PCI_PM_CAP_PME: u16 = 0x0800;
/// `PCI_PM_CAP_PME_MASK`.
pub const PCI_PM_CAP_PME_MASK: u16 = 0xf800;
/// `PCI_PM_CAP_PME_D0`.
pub const PCI_PM_CAP_PME_D0: u16 = 0x0800;
/// `PCI_PM_CAP_PME_D1`.
pub const PCI_PM_CAP_PME_D1: u16 = 0x1000;
/// `PCI_PM_CAP_PME_D2`.
pub const PCI_PM_CAP_PME_D2: u16 = 0x2000;
/// `PCI_PM_CAP_PME_D3hot`.
pub const PCI_PM_CAP_PME_D3HOT: u16 = 0x4000;
/// `PCI_PM_CAP_PME_D3cold`.
pub const PCI_PM_CAP_PME_D3COLD: u16 = 0x8000;
/// `PCI_PM_CAP_PME_SHIFT`.
pub const PCI_PM_CAP_PME_SHIFT: u32 = 11;
/// `PCI_PM_CTRL`: control/status word.
pub const PCI_PM_CTRL: u16 = 4;
/// `PCI_PM_CTRL_STATE_MASK`.
pub const PCI_PM_CTRL_STATE_MASK: u16 = 0x0003;
/// `PCI_PM_CTRL_NO_SOFT_RESET`.
pub const PCI_PM_CTRL_NO_SOFT_RESET: u16 = 0x0008;
/// `PCI_PM_CTRL_PME_ENABLE`.
pub const PCI_PM_CTRL_PME_ENABLE: u16 = 0x0100;
/// `PCI_PM_CTRL_DATA_SEL_MASK`.
pub const PCI_PM_CTRL_DATA_SEL_MASK: u16 = 0x1e00;
/// `PCI_PM_CTRL_DATA_SCALE_MASK`.
pub const PCI_PM_CTRL_DATA_SCALE_MASK: u16 = 0x6000;
/// `PCI_PM_CTRL_PME_STATUS`.
pub const PCI_PM_CTRL_PME_STATUS: u16 = 0x8000;
/// `PCI_PM_SIZEOF`.
pub const PCI_PM_SIZEOF: u8 = 8;

bitfield! {
    /// `PCI_PM_PMC`.
    pub struct Pmc(u16) {
        /// `PCI_PM_CAP_VER_MASK`.
        VERSION: [0..3],
        /// `PCI_PM_CAP_PME_CLOCK`.
        PME_CLOCK: [3],
        /// `PCI_PM_CAP_DSI`.
        DSI: [5],
        /// `PCI_PM_CAP_AUX_POWER`.
        AUX_POWER: [6..9],
        /// `PCI_PM_CAP_D1`.
        D1: [9],
        /// `PCI_PM_CAP_D2`.
        D2: [10],
        /// `PCI_PM_CAP_PME_MASK`: PME# support per state, D0 at bit 11.
        PME_SUPPORT: [11..16],
    }
}

bitfield! {
    /// `PCI_PM_CTRL` (PMCSR).
    pub struct Pmcsr(u16) {
        /// `PCI_PM_CTRL_STATE_MASK`.
        STATE: [0..2],
        /// `PCI_PM_CTRL_NO_SOFT_RESET`.
        NO_SOFT_RESET: [3],
        /// `PCI_PM_CTRL_PME_ENABLE`.
        PME_ENABLE: [8],
        /// `PCI_PM_CTRL_DATA_SEL_MASK`.
        DATA_SEL: [9..13],
        /// `PCI_PM_CTRL_DATA_SCALE_MASK`.
        DATA_SCALE: [13..15],
        /// `PCI_PM_CTRL_PME_STATUS`.
        PME_STATUS: [15],
    }
}

// ---------------------------------------------------------------------------
// MSI capability (`PCI_MSI_*`)
// ---------------------------------------------------------------------------

/// `PCI_MSI_FLAGS`: message control.
pub const PCI_MSI_FLAGS: u16 = 0x02;
/// `PCI_MSI_FLAGS_ENABLE`.
pub const PCI_MSI_FLAGS_ENABLE: u16 = 0x0001;
/// `PCI_MSI_FLAGS_QMASK`: multiple message capable (log2).
pub const PCI_MSI_FLAGS_QMASK: u16 = 0x000e;
/// `PCI_MSI_FLAGS_QSIZE`: multiple message enable (log2).
pub const PCI_MSI_FLAGS_QSIZE: u16 = 0x0070;
/// `PCI_MSI_FLAGS_64BIT`.
pub const PCI_MSI_FLAGS_64BIT: u16 = 0x0080;
/// `PCI_MSI_FLAGS_MASKBIT`.
pub const PCI_MSI_FLAGS_MASKBIT: u16 = 0x0100;
/// `PCI_MSI_ADDRESS_LO`.
pub const PCI_MSI_ADDRESS_LO: u16 = 0x04;
/// `PCI_MSI_ADDRESS_HI` (64-bit capability).
pub const PCI_MSI_ADDRESS_HI: u16 = 0x08;
/// `PCI_MSI_DATA_32`.
pub const PCI_MSI_DATA_32: u16 = 0x08;
/// `PCI_MSI_MASK_32`.
pub const PCI_MSI_MASK_32: u16 = 0x0c;
/// `PCI_MSI_PENDING_32`.
pub const PCI_MSI_PENDING_32: u16 = 0x10;
/// `PCI_MSI_DATA_64`.
pub const PCI_MSI_DATA_64: u16 = 0x0c;
/// `PCI_MSI_MASK_64`.
pub const PCI_MSI_MASK_64: u16 = 0x10;
/// `PCI_MSI_PENDING_64`.
pub const PCI_MSI_PENDING_64: u16 = 0x14;

bitfield! {
    /// `PCI_MSI_FLAGS`.
    pub struct MsiFlags(u16) {
        /// `PCI_MSI_FLAGS_ENABLE`.
        ENABLE: [0],
        /// `PCI_MSI_FLAGS_QMASK`: log2 of the vectors the function can use.
        MULTI_CAP: [1..4],
        /// `PCI_MSI_FLAGS_QSIZE`: log2 of the vectors enabled.
        MULTIPLE: [4..7],
        /// `PCI_MSI_FLAGS_64BIT`.
        IS_64: [7],
        /// `PCI_MSI_FLAGS_MASKBIT`.
        MASKBIT: [8],
    }
}

bitfield! {
    /// `PCI_MSIX_FLAGS`.
    pub struct MsixFlags(u16) {
        /// `PCI_MSIX_FLAGS_QSIZE`: table size minus one.
        QSIZE: [0..11],
        /// `PCI_MSIX_FLAGS_MASKALL`.
        MASKALL: [14],
        /// `PCI_MSIX_FLAGS_ENABLE`.
        ENABLE: [15],
    }
}

// ---------------------------------------------------------------------------
// PCI Express capability (`PCI_EXP_*`)
// ---------------------------------------------------------------------------

/// `PCI_EXP_FLAGS` (from `hw::pci::pcie`).
pub use hw::pci::pcie::PCI_EXP_FLAGS;
/// `PCI_EXP_FLAGS_VERS`.
pub const PCI_EXP_FLAGS_VERS: u16 = 0x000f;
/// `PCI_EXP_FLAGS_TYPE`.
pub const PCI_EXP_FLAGS_TYPE: u16 = 0x00f0;
/// `PCI_EXP_TYPE_ENDPOINT`.
pub const PCI_EXP_TYPE_ENDPOINT: u8 = 0x0;
/// `PCI_EXP_TYPE_LEG_END`.
pub const PCI_EXP_TYPE_LEG_END: u8 = 0x1;
/// `PCI_EXP_TYPE_ROOT_PORT`.
pub const PCI_EXP_TYPE_ROOT_PORT: u8 = 0x4;
/// `PCI_EXP_TYPE_UPSTREAM`.
pub const PCI_EXP_TYPE_UPSTREAM: u8 = 0x5;
/// `PCI_EXP_TYPE_DOWNSTREAM`.
pub const PCI_EXP_TYPE_DOWNSTREAM: u8 = 0x6;
/// `PCI_EXP_TYPE_PCI_BRIDGE`.
pub const PCI_EXP_TYPE_PCI_BRIDGE: u8 = 0x7;
/// `PCI_EXP_TYPE_PCIE_BRIDGE`.
pub const PCI_EXP_TYPE_PCIE_BRIDGE: u8 = 0x8;
/// `PCI_EXP_TYPE_RC_END`.
pub const PCI_EXP_TYPE_RC_END: u8 = 0x9;
/// `PCI_EXP_TYPE_RC_EC`.
pub const PCI_EXP_TYPE_RC_EC: u8 = 0xa;
/// `PCI_EXP_FLAGS_SLOT`.
pub const PCI_EXP_FLAGS_SLOT: u16 = 0x0100;
/// `PCI_EXP_FLAGS_IRQ`.
pub const PCI_EXP_FLAGS_IRQ: u16 = 0x3e00;
/// `PCI_EXP_FLAGS_FLIT`.
pub const PCI_EXP_FLAGS_FLIT: u16 = 0x8000;

bitfield! {
    /// `PCI_EXP_FLAGS`: the PCI Express capabilities register.
    pub struct ExpFlags(u16) {
        /// `PCI_EXP_FLAGS_VERS`.
        VERS: [0..4],
        /// `PCI_EXP_FLAGS_TYPE` (`PCI_EXP_TYPE_*`).
        TYPE: [4..8],
        /// `PCI_EXP_FLAGS_SLOT`.
        SLOT: [8],
        /// `PCI_EXP_FLAGS_IRQ`.
        IRQ: [9..14],
        /// `PCI_EXP_FLAGS_FLIT`.
        FLIT: [15],
    }
}

/// `PCI_EXP_DEVCAP` (from `hw::pci::pcie`).
pub use hw::pci::pcie::PCI_EXP_DEVCAP;
/// `PCI_EXP_DEVCAP_PAYLOAD`.
pub const PCI_EXP_DEVCAP_PAYLOAD: u32 = 0x0000_0007;
/// `PCI_EXP_DEVCAP_PHANTOM`.
pub const PCI_EXP_DEVCAP_PHANTOM: u32 = 0x0000_0018;
/// `PCI_EXP_DEVCAP_EXT_TAG`.
pub const PCI_EXP_DEVCAP_EXT_TAG: u32 = 0x0000_0020;
/// `PCI_EXP_DEVCAP_L0S`.
pub const PCI_EXP_DEVCAP_L0S: u32 = 0x0000_01c0;
/// `PCI_EXP_DEVCAP_L1`.
pub const PCI_EXP_DEVCAP_L1: u32 = 0x0000_0e00;
/// `PCI_EXP_DEVCAP_RBER`.
pub const PCI_EXP_DEVCAP_RBER: u32 = 0x0000_8000;
/// `PCI_EXP_DEVCAP_FLR`.
pub const PCI_EXP_DEVCAP_FLR: u32 = 0x1000_0000;

bitfield! {
    /// `PCI_EXP_DEVCAP`.
    pub struct DevCap(u32) {
        /// `PCI_EXP_DEVCAP_PAYLOAD`: Max_Payload_Size supported, `128 << n`.
        PAYLOAD: [0..3],
        /// `PCI_EXP_DEVCAP_PHANTOM`.
        PHANTOM: [3..5],
        /// `PCI_EXP_DEVCAP_EXT_TAG`.
        EXT_TAG: [5],
        /// `PCI_EXP_DEVCAP_L0S`: L0s acceptable latency.
        L0S: [6..9],
        /// `PCI_EXP_DEVCAP_L1`: L1 acceptable latency.
        L1: [9..12],
        /// `PCI_EXP_DEVCAP_ATN_BUT`.
        ATN_BUT: [12],
        /// `PCI_EXP_DEVCAP_ATN_IND`.
        ATN_IND: [13],
        /// `PCI_EXP_DEVCAP_PWR_IND`.
        PWR_IND: [14],
        /// `PCI_EXP_DEVCAP_RBER`: role-based error reporting.
        RBER: [15],
        /// `PCI_EXP_DEVCAP_PWR_VAL`.
        PWR_VAL: [18..26],
        /// `PCI_EXP_DEVCAP_PWR_SCL`.
        PWR_SCL: [26..28],
        /// `PCI_EXP_DEVCAP_FLR`.
        FLR: [28],
        /// `PCI_EXP_DEVCAP_TEE`.
        TEE: [30],
    }
}

/// `PCI_EXP_DEVCTL` (from `hw::pci::pcie`).
pub use hw::pci::pcie::PCI_EXP_DEVCTL;
/// `PCI_EXP_DEVCTL_CERE`.
pub const PCI_EXP_DEVCTL_CERE: u16 = 0x0001;
/// `PCI_EXP_DEVCTL_NFERE`.
pub const PCI_EXP_DEVCTL_NFERE: u16 = 0x0002;
/// `PCI_EXP_DEVCTL_FERE`.
pub const PCI_EXP_DEVCTL_FERE: u16 = 0x0004;
/// `PCI_EXP_DEVCTL_URRE`.
pub const PCI_EXP_DEVCTL_URRE: u16 = 0x0008;
/// `PCI_EXP_DEVCTL_RELAX_EN`.
pub const PCI_EXP_DEVCTL_RELAX_EN: u16 = 0x0010;
/// `PCI_EXP_DEVCTL_PAYLOAD`.
pub const PCI_EXP_DEVCTL_PAYLOAD: u16 = 0x00e0;
/// `PCI_EXP_DEVCTL_EXT_TAG`.
pub const PCI_EXP_DEVCTL_EXT_TAG: u16 = 0x0100;
/// `PCI_EXP_DEVCTL_PHANTOM`.
pub const PCI_EXP_DEVCTL_PHANTOM: u16 = 0x0200;
/// `PCI_EXP_DEVCTL_AUX_PME`.
pub const PCI_EXP_DEVCTL_AUX_PME: u16 = 0x0400;
/// `PCI_EXP_DEVCTL_NOSNOOP_EN`.
pub const PCI_EXP_DEVCTL_NOSNOOP_EN: u16 = 0x0800;
/// `PCI_EXP_DEVCTL_READRQ`.
pub const PCI_EXP_DEVCTL_READRQ: u16 = 0x7000;
/// `PCI_EXP_DEVCTL_BCR_FLR`.
pub const PCI_EXP_DEVCTL_BCR_FLR: u16 = 0x8000;
/// `PCI_EXP_AER_FLAGS` (`drivers/pci/pci.h`): the four error reporting
/// enables `pci_enable_pcie_error_reporting()` sets.
pub const PCI_EXP_AER_FLAGS: u16 =
    PCI_EXP_DEVCTL_CERE | PCI_EXP_DEVCTL_NFERE | PCI_EXP_DEVCTL_FERE | PCI_EXP_DEVCTL_URRE;

bitfield! {
    /// `PCI_EXP_DEVCTL`.
    pub struct DevCtl(u16) {
        /// `PCI_EXP_DEVCTL_CERE`.
        CERE: [0],
        /// `PCI_EXP_DEVCTL_NFERE`.
        NFERE: [1],
        /// `PCI_EXP_DEVCTL_FERE`.
        FERE: [2],
        /// `PCI_EXP_DEVCTL_URRE`.
        URRE: [3],
        /// `PCI_EXP_DEVCTL_RELAX_EN`.
        RELAX_EN: [4],
        /// `PCI_EXP_DEVCTL_PAYLOAD`: Max_Payload_Size, `128 << n`.
        PAYLOAD: [5..8],
        /// `PCI_EXP_DEVCTL_EXT_TAG`.
        EXT_TAG: [8],
        /// `PCI_EXP_DEVCTL_PHANTOM`.
        PHANTOM: [9],
        /// `PCI_EXP_DEVCTL_AUX_PME`.
        AUX_PME: [10],
        /// `PCI_EXP_DEVCTL_NOSNOOP_EN`.
        NOSNOOP_EN: [11],
        /// `PCI_EXP_DEVCTL_READRQ`: Max_Read_Request_Size, `128 << n`.
        READRQ: [12..15],
        /// `PCI_EXP_DEVCTL_BCR_FLR`: Initiate Function Level Reset.
        BCR_FLR: [15],
    }
}

/// `PCI_EXP_DEVSTA` (from `hw::pci::pcie`).
pub use hw::pci::pcie::PCI_EXP_DEVSTA;
/// `PCI_EXP_DEVSTA_CED`.
pub const PCI_EXP_DEVSTA_CED: u16 = 0x0001;
/// `PCI_EXP_DEVSTA_NFED`.
pub const PCI_EXP_DEVSTA_NFED: u16 = 0x0002;
/// `PCI_EXP_DEVSTA_FED`.
pub const PCI_EXP_DEVSTA_FED: u16 = 0x0004;
/// `PCI_EXP_DEVSTA_URD`.
pub const PCI_EXP_DEVSTA_URD: u16 = 0x0008;
/// `PCI_EXP_DEVSTA_AUXPD`.
pub const PCI_EXP_DEVSTA_AUXPD: u16 = 0x0010;
/// `PCI_EXP_DEVSTA_TRPND`.
pub const PCI_EXP_DEVSTA_TRPND: u16 = 0x0020;

bitfield! {
    /// `PCI_EXP_DEVSTA`.
    pub struct DevSta(u16) {
        /// `PCI_EXP_DEVSTA_CED`.
        CED: [0],
        /// `PCI_EXP_DEVSTA_NFED`.
        NFED: [1],
        /// `PCI_EXP_DEVSTA_FED`.
        FED: [2],
        /// `PCI_EXP_DEVSTA_URD`.
        URD: [3],
        /// `PCI_EXP_DEVSTA_AUXPD`.
        AUXPD: [4],
        /// `PCI_EXP_DEVSTA_TRPND`: transactions pending.
        TRPND: [5],
    }
}

/// `PCI_CAP_EXP_RC_ENDPOINT_SIZEOF_V1`.
pub const PCI_CAP_EXP_RC_ENDPOINT_SIZEOF_V1: u16 = 12;
/// `PCI_EXP_LNKCAP` (from `hw::pci::pcie`).
pub use hw::pci::pcie::PCI_EXP_LNKCAP;
/// `PCI_EXP_LNKCAP_SLS`.
pub const PCI_EXP_LNKCAP_SLS: u32 = 0x0000_000f;
/// `PCI_EXP_LNKCAP_SLS_2_5GB`.
pub const PCI_EXP_LNKCAP_SLS_2_5GB: u32 = 0x1;
/// `PCI_EXP_LNKCAP_SLS_5_0GB`.
pub const PCI_EXP_LNKCAP_SLS_5_0GB: u32 = 0x2;
/// `PCI_EXP_LNKCAP_MLW`.
pub const PCI_EXP_LNKCAP_MLW: u32 = 0x0000_03f0;
/// `PCI_EXP_LNKCAP_ASPMS`.
pub const PCI_EXP_LNKCAP_ASPMS: u32 = 0x0000_0c00;
/// `PCI_EXP_LNKCAP_ASPM_L0S`.
pub const PCI_EXP_LNKCAP_ASPM_L0S: u32 = 0x0000_0400;
/// `PCI_EXP_LNKCAP_ASPM_L1`.
pub const PCI_EXP_LNKCAP_ASPM_L1: u32 = 0x0000_0800;
/// `PCI_EXP_LNKCAP_L0SEL`.
pub const PCI_EXP_LNKCAP_L0SEL: u32 = 0x0000_7000;
/// `PCI_EXP_LNKCAP_L1EL`.
pub const PCI_EXP_LNKCAP_L1EL: u32 = 0x0003_8000;
/// `PCI_EXP_LNKCAP_CLKPM`.
pub const PCI_EXP_LNKCAP_CLKPM: u32 = 0x0004_0000;
/// `PCI_EXP_LNKCAP_SDERC`.
pub const PCI_EXP_LNKCAP_SDERC: u32 = 0x0008_0000;
/// `PCI_EXP_LNKCAP_DLLLARC`.
pub const PCI_EXP_LNKCAP_DLLLARC: u32 = 0x0010_0000;
/// `PCI_EXP_LNKCAP_LBNC`.
pub const PCI_EXP_LNKCAP_LBNC: u32 = 0x0020_0000;
/// `PCI_EXP_LNKCAP_PN`.
pub const PCI_EXP_LNKCAP_PN: u32 = 0xff00_0000;

bitfield! {
    /// `PCI_EXP_LNKCAP`.
    pub struct LnkCap(u32) {
        /// `PCI_EXP_LNKCAP_SLS`: max link speed, 1 = 2.5 GT/s ... 6 = 64 GT/s.
        SLS: [0..4],
        /// `PCI_EXP_LNKCAP_MLW`: maximum link width in lanes.
        MLW: [4..10],
        /// `PCI_EXP_LNKCAP_ASPM_L0S`.
        ASPM_L0S: [10],
        /// `PCI_EXP_LNKCAP_ASPM_L1`.
        ASPM_L1: [11],
        /// `PCI_EXP_LNKCAP_L0SEL`: L0s exit latency encoding.
        L0SEL: [12..15],
        /// `PCI_EXP_LNKCAP_L1EL`: L1 exit latency encoding.
        L1EL: [15..18],
        /// `PCI_EXP_LNKCAP_CLKPM`.
        CLKPM: [18],
        /// `PCI_EXP_LNKCAP_SDERC`.
        SDERC: [19],
        /// `PCI_EXP_LNKCAP_DLLLARC`: data link layer link active reporting.
        DLLLARC: [20],
        /// `PCI_EXP_LNKCAP_LBNC`.
        LBNC: [21],
        /// `PCI_EXP_LNKCAP_PN`.
        PN: [24..32],
    }
}

/// `PCI_EXP_LNKCTL` (from `hw::pci::pcie`).
pub use hw::pci::pcie::PCI_EXP_LNKCTL;
/// `PCI_EXP_LNKCTL_ASPMC`.
pub const PCI_EXP_LNKCTL_ASPMC: u16 = 0x0003;
/// `PCI_EXP_LNKCTL_ASPM_L0S`.
pub const PCI_EXP_LNKCTL_ASPM_L0S: u16 = 0x0001;
/// `PCI_EXP_LNKCTL_ASPM_L1`.
pub const PCI_EXP_LNKCTL_ASPM_L1: u16 = 0x0002;
/// `PCI_EXP_LNKCTL_RCB`.
pub const PCI_EXP_LNKCTL_RCB: u16 = 0x0008;
/// `PCI_EXP_LNKCTL_LD`.
pub const PCI_EXP_LNKCTL_LD: u16 = 0x0010;
/// `PCI_EXP_LNKCTL_RL`.
pub const PCI_EXP_LNKCTL_RL: u16 = 0x0020;
/// `PCI_EXP_LNKCTL_CCC`.
pub const PCI_EXP_LNKCTL_CCC: u16 = 0x0040;
/// `PCI_EXP_LNKCTL_ES`.
pub const PCI_EXP_LNKCTL_ES: u16 = 0x0080;
/// `PCI_EXP_LNKCTL_CLKREQ_EN`.
pub const PCI_EXP_LNKCTL_CLKREQ_EN: u16 = 0x0100;
/// `PCI_EXP_LNKCTL_HAWD`.
pub const PCI_EXP_LNKCTL_HAWD: u16 = 0x0200;
/// `PCI_EXP_LNKCTL_LBMIE`.
pub const PCI_EXP_LNKCTL_LBMIE: u16 = 0x0400;
/// `PCI_EXP_LNKCTL_LABIE`.
pub const PCI_EXP_LNKCTL_LABIE: u16 = 0x0800;

bitfield! {
    /// `PCI_EXP_LNKCTL`.
    pub struct LnkCtl(u16) {
        /// `PCI_EXP_LNKCTL_ASPMC`: bit 0 L0s, bit 1 L1.
        ASPMC: [0..2],
        /// `PCI_EXP_LNKCTL_RCB`.
        RCB: [3],
        /// `PCI_EXP_LNKCTL_LD`: link disable.
        LD: [4],
        /// `PCI_EXP_LNKCTL_RL`: retrain link.
        RL: [5],
        /// `PCI_EXP_LNKCTL_CCC`: common clock configuration.
        CCC: [6],
        /// `PCI_EXP_LNKCTL_ES`.
        ES: [7],
        /// `PCI_EXP_LNKCTL_CLKREQ_EN`.
        CLKREQ_EN: [8],
        /// `PCI_EXP_LNKCTL_HAWD`.
        HAWD: [9],
        /// `PCI_EXP_LNKCTL_LBMIE`.
        LBMIE: [10],
        /// `PCI_EXP_LNKCTL_LABIE`.
        LABIE: [11],
    }
}

/// `PCI_EXP_LNKSTA` (from `hw::pci::pcie`).
pub use hw::pci::pcie::PCI_EXP_LNKSTA;
/// `PCI_EXP_LNKSTA_CLS`.
pub const PCI_EXP_LNKSTA_CLS: u16 = 0x000f;
/// `PCI_EXP_LNKSTA_NLW`.
pub const PCI_EXP_LNKSTA_NLW: u16 = 0x03f0;
/// `PCI_EXP_LNKSTA_NLW_SHIFT`.
pub const PCI_EXP_LNKSTA_NLW_SHIFT: u32 = 4;
/// `PCI_EXP_LNKSTA_LT`.
pub const PCI_EXP_LNKSTA_LT: u16 = 0x0800;
/// `PCI_EXP_LNKSTA_SLC`.
pub const PCI_EXP_LNKSTA_SLC: u16 = 0x1000;
/// `PCI_EXP_LNKSTA_DLLLA`.
pub const PCI_EXP_LNKSTA_DLLLA: u16 = 0x2000;
/// `PCI_EXP_LNKSTA_LBMS`.
pub const PCI_EXP_LNKSTA_LBMS: u16 = 0x4000;
/// `PCI_EXP_LNKSTA_LABS`.
pub const PCI_EXP_LNKSTA_LABS: u16 = 0x8000;

bitfield! {
    /// `PCI_EXP_LNKSTA`.
    pub struct LnkSta(u16) {
        /// `PCI_EXP_LNKSTA_CLS`: current link speed, same encoding as `SLS`.
        CLS: [0..4],
        /// `PCI_EXP_LNKSTA_NLW`: negotiated link width in lanes.
        NLW: [4..10],
        /// `PCI_EXP_LNKSTA_LT`: link training.
        LT: [11],
        /// `PCI_EXP_LNKSTA_SLC`: slot clock configuration.
        SLC: [12],
        /// `PCI_EXP_LNKSTA_DLLLA`: data link layer link active.
        DLLLA: [13],
        /// `PCI_EXP_LNKSTA_LBMS`.
        LBMS: [14],
        /// `PCI_EXP_LNKSTA_LABS`.
        LABS: [15],
    }
}

/// `PCI_CAP_EXP_ENDPOINT_SIZEOF_V1`.
pub const PCI_CAP_EXP_ENDPOINT_SIZEOF_V1: u16 = 20;
/// `PCI_EXP_SLTCAP`.
pub const PCI_EXP_SLTCAP: u16 = 0x14;
/// `PCI_EXP_SLTCAP_ABP`.
pub const PCI_EXP_SLTCAP_ABP: u32 = 0x0000_0001;
/// `PCI_EXP_SLTCAP_PCP`.
pub const PCI_EXP_SLTCAP_PCP: u32 = 0x0000_0002;
/// `PCI_EXP_SLTCAP_MRLSP`.
pub const PCI_EXP_SLTCAP_MRLSP: u32 = 0x0000_0004;
/// `PCI_EXP_SLTCAP_AIP`.
pub const PCI_EXP_SLTCAP_AIP: u32 = 0x0000_0008;
/// `PCI_EXP_SLTCAP_PIP`.
pub const PCI_EXP_SLTCAP_PIP: u32 = 0x0000_0010;
/// `PCI_EXP_SLTCAP_HPS`.
pub const PCI_EXP_SLTCAP_HPS: u32 = 0x0000_0020;
/// `PCI_EXP_SLTCAP_HPC`.
pub const PCI_EXP_SLTCAP_HPC: u32 = 0x0000_0040;
/// `PCI_EXP_SLTCAP_SPLV`.
pub const PCI_EXP_SLTCAP_SPLV: u32 = 0x0000_7f80;
/// `PCI_EXP_SLTCAP_SPLS`.
pub const PCI_EXP_SLTCAP_SPLS: u32 = 0x0001_8000;
/// `PCI_EXP_SLTCAP_EIP`.
pub const PCI_EXP_SLTCAP_EIP: u32 = 0x0002_0000;
/// `PCI_EXP_SLTCAP_NCCS`.
pub const PCI_EXP_SLTCAP_NCCS: u32 = 0x0004_0000;
/// `PCI_EXP_SLTCAP_PSN`.
pub const PCI_EXP_SLTCAP_PSN: u32 = 0xfff8_0000;

bitfield! {
    /// `PCI_EXP_SLTCAP`.
    pub struct SltCap(u32) {
        /// `PCI_EXP_SLTCAP_ABP`: attention button present.
        ABP: [0],
        /// `PCI_EXP_SLTCAP_PCP`: power controller present.
        PCP: [1],
        /// `PCI_EXP_SLTCAP_MRLSP`: MRL sensor present.
        MRLSP: [2],
        /// `PCI_EXP_SLTCAP_AIP`: attention indicator present.
        AIP: [3],
        /// `PCI_EXP_SLTCAP_PIP`: power indicator present.
        PIP: [4],
        /// `PCI_EXP_SLTCAP_HPS`: hot-plug surprise.
        HPS: [5],
        /// `PCI_EXP_SLTCAP_HPC`: hot-plug capable.
        HPC: [6],
        /// `PCI_EXP_SLTCAP_SPLV`.
        SPLV: [7..15],
        /// `PCI_EXP_SLTCAP_SPLS`.
        SPLS: [15..17],
        /// `PCI_EXP_SLTCAP_EIP`: electromechanical interlock present.
        EIP: [17],
        /// `PCI_EXP_SLTCAP_NCCS`: no command completed support.
        NCCS: [18],
        /// `PCI_EXP_SLTCAP_PSN`: physical slot number.
        PSN: [19..32],
    }
}

/// `PCI_EXP_SLTCTL`.
pub const PCI_EXP_SLTCTL: u16 = 0x18;
/// `PCI_EXP_SLTCTL_ABPE`.
pub const PCI_EXP_SLTCTL_ABPE: u16 = 0x0001;
/// `PCI_EXP_SLTCTL_PFDE`.
pub const PCI_EXP_SLTCTL_PFDE: u16 = 0x0002;
/// `PCI_EXP_SLTCTL_MRLSCE`.
pub const PCI_EXP_SLTCTL_MRLSCE: u16 = 0x0004;
/// `PCI_EXP_SLTCTL_PDCE`.
pub const PCI_EXP_SLTCTL_PDCE: u16 = 0x0008;
/// `PCI_EXP_SLTCTL_CCIE`.
pub const PCI_EXP_SLTCTL_CCIE: u16 = 0x0010;
/// `PCI_EXP_SLTCTL_HPIE`.
pub const PCI_EXP_SLTCTL_HPIE: u16 = 0x0020;
/// `PCI_EXP_SLTCTL_AIC`.
pub const PCI_EXP_SLTCTL_AIC: u16 = 0x00c0;
/// `PCI_EXP_SLTCTL_ATTN_IND_SHIFT`.
pub const PCI_EXP_SLTCTL_ATTN_IND_SHIFT: u32 = 6;
/// `PCI_EXP_SLTCTL_ATTN_IND_ON`.
pub const PCI_EXP_SLTCTL_ATTN_IND_ON: u16 = 0x0040;
/// `PCI_EXP_SLTCTL_ATTN_IND_BLINK`.
pub const PCI_EXP_SLTCTL_ATTN_IND_BLINK: u16 = 0x0080;
/// `PCI_EXP_SLTCTL_ATTN_IND_OFF`.
pub const PCI_EXP_SLTCTL_ATTN_IND_OFF: u16 = 0x00c0;
/// `PCI_EXP_SLTCTL_PIC`.
pub const PCI_EXP_SLTCTL_PIC: u16 = 0x0300;
/// `PCI_EXP_SLTCTL_PWR_IND_ON`.
pub const PCI_EXP_SLTCTL_PWR_IND_ON: u16 = 0x0100;
/// `PCI_EXP_SLTCTL_PWR_IND_BLINK`.
pub const PCI_EXP_SLTCTL_PWR_IND_BLINK: u16 = 0x0200;
/// `PCI_EXP_SLTCTL_PWR_IND_OFF`.
pub const PCI_EXP_SLTCTL_PWR_IND_OFF: u16 = 0x0300;
/// `PCI_EXP_SLTCTL_PCC`.
pub const PCI_EXP_SLTCTL_PCC: u16 = 0x0400;
/// `PCI_EXP_SLTCTL_PWR_ON`.
pub const PCI_EXP_SLTCTL_PWR_ON: u16 = 0x0000;
/// `PCI_EXP_SLTCTL_PWR_OFF`.
pub const PCI_EXP_SLTCTL_PWR_OFF: u16 = 0x0400;
/// `PCI_EXP_SLTCTL_EIC`.
pub const PCI_EXP_SLTCTL_EIC: u16 = 0x0800;
/// `PCI_EXP_SLTCTL_DLLSCE`.
pub const PCI_EXP_SLTCTL_DLLSCE: u16 = 0x1000;
/// `PCI_EXP_SLTCTL_ASPL_DISABLE`.
pub const PCI_EXP_SLTCTL_ASPL_DISABLE: u16 = 0x2000;
/// `PCI_EXP_SLTCTL_IBPD_DISABLE`.
pub const PCI_EXP_SLTCTL_IBPD_DISABLE: u16 = 0x4000;
/// `CC_ERRATUM_MASK` (`pciehp_hpc.c`): the control bits whose change the
/// Intel CF118-class controllers signal Command Completed for.
pub const CC_ERRATUM_MASK: u16 =
    PCI_EXP_SLTCTL_PCC | PCI_EXP_SLTCTL_PIC | PCI_EXP_SLTCTL_AIC | PCI_EXP_SLTCTL_EIC;

bitfield! {
    /// `PCI_EXP_SLTCTL`.
    pub struct SltCtl(u16) {
        /// `PCI_EXP_SLTCTL_ABPE`.
        ABPE: [0],
        /// `PCI_EXP_SLTCTL_PFDE`.
        PFDE: [1],
        /// `PCI_EXP_SLTCTL_MRLSCE`.
        MRLSCE: [2],
        /// `PCI_EXP_SLTCTL_PDCE`.
        PDCE: [3],
        /// `PCI_EXP_SLTCTL_CCIE`.
        CCIE: [4],
        /// `PCI_EXP_SLTCTL_HPIE`.
        HPIE: [5],
        /// `PCI_EXP_SLTCTL_AIC`: attention indicator, 1 on, 2 blink, 3 off.
        AIC: [6..8],
        /// `PCI_EXP_SLTCTL_PIC`: power indicator, 1 on, 2 blink, 3 off.
        PIC: [8..10],
        /// `PCI_EXP_SLTCTL_PCC`: power controller control, 1 = off.
        PCC: [10],
        /// `PCI_EXP_SLTCTL_EIC`.
        EIC: [11],
        /// `PCI_EXP_SLTCTL_DLLSCE`.
        DLLSCE: [12],
        /// `PCI_EXP_SLTCTL_ASPL_DISABLE`.
        ASPL_DISABLE: [13],
        /// `PCI_EXP_SLTCTL_IBPD_DISABLE`.
        IBPD_DISABLE: [14],
    }
}

/// `PCI_EXP_SLTSTA`.
pub const PCI_EXP_SLTSTA: u16 = 0x1a;
/// `PCI_EXP_SLTSTA_ABP`.
pub const PCI_EXP_SLTSTA_ABP: u16 = 0x0001;
/// `PCI_EXP_SLTSTA_PFD`.
pub const PCI_EXP_SLTSTA_PFD: u16 = 0x0002;
/// `PCI_EXP_SLTSTA_MRLSC`.
pub const PCI_EXP_SLTSTA_MRLSC: u16 = 0x0004;
/// `PCI_EXP_SLTSTA_PDC`.
pub const PCI_EXP_SLTSTA_PDC: u16 = 0x0008;
/// `PCI_EXP_SLTSTA_CC`.
pub const PCI_EXP_SLTSTA_CC: u16 = 0x0010;
/// `PCI_EXP_SLTSTA_MRLSS`.
pub const PCI_EXP_SLTSTA_MRLSS: u16 = 0x0020;
/// `PCI_EXP_SLTSTA_PDS`.
pub const PCI_EXP_SLTSTA_PDS: u16 = 0x0040;
/// `PCI_EXP_SLTSTA_EIS`.
pub const PCI_EXP_SLTSTA_EIS: u16 = 0x0080;
/// `PCI_EXP_SLTSTA_DLLSC`.
pub const PCI_EXP_SLTSTA_DLLSC: u16 = 0x0100;
/// The RW1C event bits of `PCI_EXP_SLTSTA` (`pcie_init()` clears them all).
pub const PCI_EXP_SLTSTA_EVENTS: u16 = PCI_EXP_SLTSTA_ABP
    | PCI_EXP_SLTSTA_PFD
    | PCI_EXP_SLTSTA_MRLSC
    | PCI_EXP_SLTSTA_PDC
    | PCI_EXP_SLTSTA_CC
    | PCI_EXP_SLTSTA_DLLSC;

bitfield! {
    /// `PCI_EXP_SLTSTA`.
    pub struct SltSta(u16) {
        /// `PCI_EXP_SLTSTA_ABP`.
        ABP: [0],
        /// `PCI_EXP_SLTSTA_PFD`.
        PFD: [1],
        /// `PCI_EXP_SLTSTA_MRLSC`.
        MRLSC: [2],
        /// `PCI_EXP_SLTSTA_PDC`.
        PDC: [3],
        /// `PCI_EXP_SLTSTA_CC`.
        CC: [4],
        /// `PCI_EXP_SLTSTA_MRLSS`: MRL sensor state (1 = open).
        MRLSS: [5],
        /// `PCI_EXP_SLTSTA_PDS`: presence detect state.
        PDS: [6],
        /// `PCI_EXP_SLTSTA_EIS`.
        EIS: [7],
        /// `PCI_EXP_SLTSTA_DLLSC`.
        DLLSC: [8],
    }
}

/// `PCI_EXP_RTCTL`.
pub const PCI_EXP_RTCTL: u16 = 0x1c;
/// `PCI_EXP_RTCTL_SECEE`.
pub const PCI_EXP_RTCTL_SECEE: u16 = 0x0001;
/// `PCI_EXP_RTCTL_SENFEE`.
pub const PCI_EXP_RTCTL_SENFEE: u16 = 0x0002;
/// `PCI_EXP_RTCTL_SEFEE`.
pub const PCI_EXP_RTCTL_SEFEE: u16 = 0x0004;
/// `PCI_EXP_RTCTL_PMEIE`.
pub const PCI_EXP_RTCTL_PMEIE: u16 = 0x0008;
/// `PCI_EXP_RTCTL_RRS_SVE`.
pub const PCI_EXP_RTCTL_RRS_SVE: u16 = 0x0010;
/// `SYSTEM_ERROR_INTR_ON_MESG_MASK` (`pcie/aer.c`).
pub const SYSTEM_ERROR_INTR_ON_MESG_MASK: u16 =
    PCI_EXP_RTCTL_SECEE | PCI_EXP_RTCTL_SENFEE | PCI_EXP_RTCTL_SEFEE;
/// `PCI_EXP_RTCAP`.
pub const PCI_EXP_RTCAP: u16 = 0x1e;
/// `PCI_EXP_RTCAP_RRS_SV`.
pub const PCI_EXP_RTCAP_RRS_SV: u16 = 0x0001;
/// `PCI_EXP_RTSTA`.
pub const PCI_EXP_RTSTA: u16 = 0x20;
/// `PCI_EXP_RTSTA_PME_RQ_ID`.
pub const PCI_EXP_RTSTA_PME_RQ_ID: u32 = 0x0000_ffff;
/// `PCI_EXP_RTSTA_PME`.
pub const PCI_EXP_RTSTA_PME: u32 = 0x0001_0000;
/// `PCI_EXP_RTSTA_PENDING`.
pub const PCI_EXP_RTSTA_PENDING: u32 = 0x0002_0000;
/// `PCI_EXP_DEVCAP2` (from `hw::pci::pcie`).
pub use hw::pci::pcie::PCI_EXP_DEVCAP2;
/// `PCI_EXP_DEVCAP2_COMP_TMOUT_DIS`.
pub const PCI_EXP_DEVCAP2_COMP_TMOUT_DIS: u32 = 0x0000_0010;
/// `PCI_EXP_DEVCAP2_ARI`.
pub const PCI_EXP_DEVCAP2_ARI: u32 = 0x0000_0020;
/// `PCI_EXP_DEVCAP2_ATOMIC_ROUTE`.
pub const PCI_EXP_DEVCAP2_ATOMIC_ROUTE: u32 = 0x0000_0040;
/// `PCI_EXP_DEVCAP2_LTR`.
pub const PCI_EXP_DEVCAP2_LTR: u32 = 0x0000_0800;
/// `PCI_EXP_DEVCTL2` (from `hw::pci::pcie`).
pub use hw::pci::pcie::PCI_EXP_DEVCTL2;
/// `PCI_EXP_DEVCTL2_COMP_TIMEOUT`.
pub const PCI_EXP_DEVCTL2_COMP_TIMEOUT: u16 = 0x000f;
/// `PCI_EXP_DEVCTL2_COMP_TMOUT_DIS`.
pub const PCI_EXP_DEVCTL2_COMP_TMOUT_DIS: u16 = 0x0010;
/// `PCI_EXP_DEVCTL2_ARI`.
pub const PCI_EXP_DEVCTL2_ARI: u16 = 0x0020;
/// `PCI_EXP_DEVCTL2_ATOMIC_REQ`.
pub const PCI_EXP_DEVCTL2_ATOMIC_REQ: u16 = 0x0040;
/// `PCI_EXP_DEVCTL2_ATOMIC_EGRESS_BLOCK`.
pub const PCI_EXP_DEVCTL2_ATOMIC_EGRESS_BLOCK: u16 = 0x0080;
/// `PCI_EXP_DEVCTL2_LTR_EN`.
pub const PCI_EXP_DEVCTL2_LTR_EN: u16 = 0x0400;
/// `PCI_EXP_DEVSTA2`.
pub const PCI_EXP_DEVSTA2: u16 = 0x2a;
/// `PCI_CAP_EXP_RC_ENDPOINT_SIZEOF_V2`.
pub const PCI_CAP_EXP_RC_ENDPOINT_SIZEOF_V2: u16 = 0x2c;
/// `PCI_EXP_LNKCAP2`.
pub const PCI_EXP_LNKCAP2: u16 = 0x2c;
/// `PCI_EXP_LNKCAP2_SLS`: supported link speeds vector.
pub const PCI_EXP_LNKCAP2_SLS: u32 = 0x0000_00fe;
/// `PCI_EXP_LNKCAP2_SLS_2_5GB`.
pub const PCI_EXP_LNKCAP2_SLS_2_5GB: u32 = 0x02;
/// `PCI_EXP_LNKCAP2_SLS_5_0GB`.
pub const PCI_EXP_LNKCAP2_SLS_5_0GB: u32 = 0x04;
/// `PCI_EXP_LNKCAP2_SLS_8_0GB`.
pub const PCI_EXP_LNKCAP2_SLS_8_0GB: u32 = 0x08;
/// `PCI_EXP_LNKCAP2_SLS_16_0GB`.
pub const PCI_EXP_LNKCAP2_SLS_16_0GB: u32 = 0x10;
/// `PCI_EXP_LNKCAP2_SLS_32_0GB`.
pub const PCI_EXP_LNKCAP2_SLS_32_0GB: u32 = 0x20;
/// `PCI_EXP_LNKCAP2_SLS_64_0GB`.
pub const PCI_EXP_LNKCAP2_SLS_64_0GB: u32 = 0x40;
/// `PCI_EXP_LNKCTL2`.
pub const PCI_EXP_LNKCTL2: u16 = 0x30;
/// `PCI_EXP_LNKCTL2_TLS`: target link speed.
pub const PCI_EXP_LNKCTL2_TLS: u16 = 0x000f;
/// `PCI_EXP_LNKCTL2_ENTER_COMP`.
pub const PCI_EXP_LNKCTL2_ENTER_COMP: u16 = 0x0010;
/// `PCI_EXP_LNKCTL2_HASD`.
pub const PCI_EXP_LNKCTL2_HASD: u16 = 0x0020;
/// `PCI_EXP_LNKSTA2`.
pub const PCI_EXP_LNKSTA2: u16 = 0x32;
/// `PCI_EXP_LNKSTA2_FLIT`.
pub const PCI_EXP_LNKSTA2_FLIT: u16 = 0x0400;
/// `PCI_CAP_EXP_ENDPOINT_SIZEOF_V2`.
pub const PCI_CAP_EXP_ENDPOINT_SIZEOF_V2: u16 = 0x34;
/// `PCI_EXP_SLTCAP2`.
pub const PCI_EXP_SLTCAP2: u16 = 0x34;
/// `PCI_EXP_SLTCAP2_IBPD`.
pub const PCI_EXP_SLTCAP2_IBPD: u32 = 0x0000_0001;
/// `PCI_EXP_SLTCTL2`.
pub const PCI_EXP_SLTCTL2: u16 = 0x38;
/// `PCI_EXP_SLTSTA2`.
pub const PCI_EXP_SLTSTA2: u16 = 0x3a;

// ---------------------------------------------------------------------------
// Extended capabilities
// ---------------------------------------------------------------------------

/// `PCI_EXT_CAP_ID_ERR`: Advanced Error Reporting.
pub const PCI_EXT_CAP_ID_ERR: u16 = 0x01;
/// `PCI_EXT_CAP_ID_VC`.
pub const PCI_EXT_CAP_ID_VC: u16 = 0x02;
/// `PCI_EXT_CAP_ID_DSN`: Device Serial Number.
pub const PCI_EXT_CAP_ID_DSN: u16 = 0x03;
/// `PCI_EXT_CAP_ID_PWR`.
pub const PCI_EXT_CAP_ID_PWR: u16 = 0x04;
/// `PCI_EXT_CAP_ID_RCEC`.
pub const PCI_EXT_CAP_ID_RCEC: u16 = 0x07;
/// `PCI_EXT_CAP_ID_VNDR`.
pub const PCI_EXT_CAP_ID_VNDR: u16 = 0x0b;
/// `PCI_EXT_CAP_ID_ACS`.
pub const PCI_EXT_CAP_ID_ACS: u16 = 0x0d;
/// `PCI_EXT_CAP_ID_ARI`.
pub const PCI_EXT_CAP_ID_ARI: u16 = 0x0e;
/// `PCI_EXT_CAP_ID_ATS`.
pub const PCI_EXT_CAP_ID_ATS: u16 = 0x0f;
/// `PCI_EXT_CAP_ID_SRIOV`.
pub const PCI_EXT_CAP_ID_SRIOV: u16 = 0x10;
/// `PCI_EXT_CAP_ID_PRI`.
pub const PCI_EXT_CAP_ID_PRI: u16 = 0x13;
/// `PCI_EXT_CAP_ID_REBAR`.
pub const PCI_EXT_CAP_ID_REBAR: u16 = 0x15;
/// `PCI_EXT_CAP_ID_LTR`.
pub const PCI_EXT_CAP_ID_LTR: u16 = 0x18;
/// `PCI_EXT_CAP_ID_SECPCI`.
pub const PCI_EXT_CAP_ID_SECPCI: u16 = 0x19;
/// `PCI_EXT_CAP_ID_PASID`.
pub const PCI_EXT_CAP_ID_PASID: u16 = 0x1b;
/// `PCI_EXT_CAP_ID_DPC`.
pub const PCI_EXT_CAP_ID_DPC: u16 = 0x1d;
/// `PCI_EXT_CAP_ID_L1SS`.
pub const PCI_EXT_CAP_ID_L1SS: u16 = 0x1e;
/// `PCI_EXT_CAP_ID_PTM`.
pub const PCI_EXT_CAP_ID_PTM: u16 = 0x1f;
/// `PCI_EXT_CAP_ID_DVSEC`.
pub const PCI_EXT_CAP_ID_DVSEC: u16 = 0x23;
/// `PCI_EXT_CAP_ID_VF_REBAR`.
pub const PCI_EXT_CAP_ID_VF_REBAR: u16 = 0x24;
/// `PCI_EXT_CAP_ID_DLF`.
pub const PCI_EXT_CAP_ID_DLF: u16 = 0x25;
/// `PCI_EXT_CAP_ID_PL_16GT`.
pub const PCI_EXT_CAP_ID_PL_16GT: u16 = 0x26;
/// `PCI_EXT_CAP_ID_DOE`.
pub const PCI_EXT_CAP_ID_DOE: u16 = 0x2e;
/// `PCI_EXT_CAP_ID_MAX`.
pub const PCI_EXT_CAP_ID_MAX: u16 = 0x31;

/// The extended capability header codecs live in `hw::pci` with the walk.
pub use hw::pci::{ext_cap_header, ext_cap_id, ext_cap_next, ext_cap_ver};

// AER.
/// `PCI_ERR_UNCOR_STATUS`.
pub const PCI_ERR_UNCOR_STATUS: u16 = 0x04;
/// `PCI_ERR_UNC_UND`.
pub const PCI_ERR_UNC_UND: u32 = 0x0000_0001;
/// `PCI_ERR_UNC_DLP`.
pub const PCI_ERR_UNC_DLP: u32 = 0x0000_0010;
/// `PCI_ERR_UNC_SURPDN`.
pub const PCI_ERR_UNC_SURPDN: u32 = 0x0000_0020;
/// `PCI_ERR_UNC_POISON_TLP`.
pub const PCI_ERR_UNC_POISON_TLP: u32 = 0x0000_1000;
/// `PCI_ERR_UNC_FCP`.
pub const PCI_ERR_UNC_FCP: u32 = 0x0000_2000;
/// `PCI_ERR_UNC_COMP_TIME`.
pub const PCI_ERR_UNC_COMP_TIME: u32 = 0x0000_4000;
/// `PCI_ERR_UNC_COMP_ABORT`.
pub const PCI_ERR_UNC_COMP_ABORT: u32 = 0x0000_8000;
/// `PCI_ERR_UNC_UNX_COMP`.
pub const PCI_ERR_UNC_UNX_COMP: u32 = 0x0001_0000;
/// `PCI_ERR_UNC_RX_OVER`.
pub const PCI_ERR_UNC_RX_OVER: u32 = 0x0002_0000;
/// `PCI_ERR_UNC_MALF_TLP`.
pub const PCI_ERR_UNC_MALF_TLP: u32 = 0x0004_0000;
/// `PCI_ERR_UNC_ECRC`.
pub const PCI_ERR_UNC_ECRC: u32 = 0x0008_0000;
/// `PCI_ERR_UNC_UNSUP`.
pub const PCI_ERR_UNC_UNSUP: u32 = 0x0010_0000;
/// `PCI_ERR_UNC_ACSV`.
pub const PCI_ERR_UNC_ACSV: u32 = 0x0020_0000;
/// `PCI_ERR_UNC_INTN`.
pub const PCI_ERR_UNC_INTN: u32 = 0x0040_0000;
/// `PCI_ERR_UNC_MCBTLP`.
pub const PCI_ERR_UNC_MCBTLP: u32 = 0x0080_0000;
/// `PCI_ERR_UNC_ATOMEG`.
pub const PCI_ERR_UNC_ATOMEG: u32 = 0x0100_0000;
/// `PCI_ERR_UNC_TLPPRE`.
pub const PCI_ERR_UNC_TLPPRE: u32 = 0x0200_0000;
/// `PCI_ERR_UNC_POISON_BLK`.
pub const PCI_ERR_UNC_POISON_BLK: u32 = 0x0400_0000;
/// `PCI_ERR_UNC_DMWR_BLK`.
pub const PCI_ERR_UNC_DMWR_BLK: u32 = 0x0800_0000;
/// `PCI_ERR_UNC_IDE_CHECK`.
pub const PCI_ERR_UNC_IDE_CHECK: u32 = 0x1000_0000;
/// `PCI_ERR_UNC_MISR_IDE`.
pub const PCI_ERR_UNC_MISR_IDE: u32 = 0x2000_0000;
/// `PCI_ERR_UNC_PCRC_CHECK`.
pub const PCI_ERR_UNC_PCRC_CHECK: u32 = 0x4000_0000;
/// `PCI_ERR_UNC_XLAT_BLK`.
pub const PCI_ERR_UNC_XLAT_BLK: u32 = 0x8000_0000;
/// `PCI_ERR_UNCOR_MASK`.
pub const PCI_ERR_UNCOR_MASK: u16 = 0x08;
/// `PCI_ERR_UNCOR_SEVER`.
pub const PCI_ERR_UNCOR_SEVER: u16 = 0x0c;
/// `PCI_ERR_COR_STATUS`.
pub const PCI_ERR_COR_STATUS: u16 = 0x10;
/// `PCI_ERR_COR_RCVR`.
pub const PCI_ERR_COR_RCVR: u32 = 0x0000_0001;
/// `PCI_ERR_COR_BAD_TLP`.
pub const PCI_ERR_COR_BAD_TLP: u32 = 0x0000_0040;
/// `PCI_ERR_COR_BAD_DLLP`.
pub const PCI_ERR_COR_BAD_DLLP: u32 = 0x0000_0080;
/// `PCI_ERR_COR_REP_ROLL`.
pub const PCI_ERR_COR_REP_ROLL: u32 = 0x0000_0100;
/// `PCI_ERR_COR_REP_TIMER`.
pub const PCI_ERR_COR_REP_TIMER: u32 = 0x0000_1000;
/// `PCI_ERR_COR_ADV_NFAT`.
pub const PCI_ERR_COR_ADV_NFAT: u32 = 0x0000_2000;
/// `PCI_ERR_COR_INTERNAL`.
pub const PCI_ERR_COR_INTERNAL: u32 = 0x0000_4000;
/// `PCI_ERR_COR_LOG_OVER`.
pub const PCI_ERR_COR_LOG_OVER: u32 = 0x0000_8000;
/// `PCI_ERR_COR_MASK`.
pub const PCI_ERR_COR_MASK: u16 = 0x14;
/// `PCI_ERR_CAP`.
pub const PCI_ERR_CAP: u16 = 0x18;
/// `PCI_ERR_CAP_FEP` mask: first error pointer.
pub const PCI_ERR_CAP_FEP_MASK: u32 = 0x1f;
/// `PCI_ERR_CAP_ECRC_GENC`.
pub const PCI_ERR_CAP_ECRC_GENC: u32 = 0x0000_0020;
/// `PCI_ERR_CAP_ECRC_GENE`.
pub const PCI_ERR_CAP_ECRC_GENE: u32 = 0x0000_0040;
/// `PCI_ERR_CAP_ECRC_CHKC`.
pub const PCI_ERR_CAP_ECRC_CHKC: u32 = 0x0000_0080;
/// `PCI_ERR_CAP_ECRC_CHKE`.
pub const PCI_ERR_CAP_ECRC_CHKE: u32 = 0x0000_0100;
/// `PCI_ERR_CAP_PREFIX_LOG_PRESENT`.
pub const PCI_ERR_CAP_PREFIX_LOG_PRESENT: u32 = 0x0000_0800;
/// `PCI_ERR_CAP_COMP_TIME_LOG`.
pub const PCI_ERR_CAP_COMP_TIME_LOG: u32 = 0x0000_1000;
/// `PCI_ERR_CAP_TLP_LOG_FLIT`.
pub const PCI_ERR_CAP_TLP_LOG_FLIT: u32 = 0x0004_0000;
/// `PCI_ERR_CAP_TLP_LOG_SIZE`.
pub const PCI_ERR_CAP_TLP_LOG_SIZE: u32 = 0x00f8_0000;
/// `PCI_ERR_HEADER_LOG`: 16 bytes.
pub const PCI_ERR_HEADER_LOG: u16 = 0x1c;
/// `PCI_ERR_ROOT_COMMAND`.
pub const PCI_ERR_ROOT_COMMAND: u16 = 0x2c;
/// `PCI_ERR_ROOT_CMD_COR_EN`.
pub const PCI_ERR_ROOT_CMD_COR_EN: u32 = 0x0000_0001;
/// `PCI_ERR_ROOT_CMD_NONFATAL_EN`.
pub const PCI_ERR_ROOT_CMD_NONFATAL_EN: u32 = 0x0000_0002;
/// `PCI_ERR_ROOT_CMD_FATAL_EN`.
pub const PCI_ERR_ROOT_CMD_FATAL_EN: u32 = 0x0000_0004;
/// `ROOT_PORT_INTR_ON_MESG_MASK` (`pcie/aer.c`).
pub const ROOT_PORT_INTR_ON_MESG_MASK: u32 =
    PCI_ERR_ROOT_CMD_COR_EN | PCI_ERR_ROOT_CMD_NONFATAL_EN | PCI_ERR_ROOT_CMD_FATAL_EN;
/// `PCI_ERR_ROOT_STATUS`.
pub const PCI_ERR_ROOT_STATUS: u16 = 0x30;
/// `PCI_ERR_ROOT_COR_RCV`.
pub const PCI_ERR_ROOT_COR_RCV: u32 = 0x0000_0001;
/// `PCI_ERR_ROOT_MULTI_COR_RCV`.
pub const PCI_ERR_ROOT_MULTI_COR_RCV: u32 = 0x0000_0002;
/// `PCI_ERR_ROOT_UNCOR_RCV`.
pub const PCI_ERR_ROOT_UNCOR_RCV: u32 = 0x0000_0004;
/// `PCI_ERR_ROOT_MULTI_UNCOR_RCV`.
pub const PCI_ERR_ROOT_MULTI_UNCOR_RCV: u32 = 0x0000_0008;
/// `PCI_ERR_ROOT_FIRST_FATAL`.
pub const PCI_ERR_ROOT_FIRST_FATAL: u32 = 0x0000_0010;
/// `PCI_ERR_ROOT_NONFATAL_RCV`.
pub const PCI_ERR_ROOT_NONFATAL_RCV: u32 = 0x0000_0020;
/// `PCI_ERR_ROOT_FATAL_RCV`.
pub const PCI_ERR_ROOT_FATAL_RCV: u32 = 0x0000_0040;
/// `PCI_ERR_ROOT_AER_IRQ`.
pub const PCI_ERR_ROOT_AER_IRQ: u32 = 0xf800_0000;
/// `AER_ERR_STATUS_MASK` (`pcie/aer.c`): the bits `aer_irq()` acts on.
pub const AER_ERR_STATUS_MASK: u32 = PCI_ERR_ROOT_UNCOR_RCV
    | PCI_ERR_ROOT_COR_RCV
    | PCI_ERR_ROOT_MULTI_COR_RCV
    | PCI_ERR_ROOT_MULTI_UNCOR_RCV;
/// `PCI_ERR_ROOT_ERR_SRC`.
pub const PCI_ERR_ROOT_ERR_SRC: u16 = 0x34;
/// `PCI_ERR_PREFIX_LOG`: up to 16 bytes.
pub const PCI_ERR_PREFIX_LOG: u16 = 0x38;
/// `PCIE_STD_NUM_TLP_HEADERLOG` (`drivers/pci/pci.h`).
pub const PCIE_STD_NUM_TLP_HEADERLOG: u8 = 4;
/// `PCIE_STD_MAX_TLP_HEADERLOG`.
pub const PCIE_STD_MAX_TLP_HEADERLOG: u8 = 18;
/// `PCIE_STD_MAX_TLP_PREFIXLOG`.
pub const PCIE_STD_MAX_TLP_PREFIXLOG: u8 = 4;

bitfield! {
    /// `PCI_ERR_ROOT_STATUS`.
    pub struct RootStatus(u32) {
        /// `PCI_ERR_ROOT_COR_RCV`.
        COR_RCV: [0],
        /// `PCI_ERR_ROOT_MULTI_COR_RCV`.
        MULTI_COR_RCV: [1],
        /// `PCI_ERR_ROOT_UNCOR_RCV`.
        UNCOR_RCV: [2],
        /// `PCI_ERR_ROOT_MULTI_UNCOR_RCV`.
        MULTI_UNCOR_RCV: [3],
        /// `PCI_ERR_ROOT_FIRST_FATAL`.
        FIRST_FATAL: [4],
        /// `PCI_ERR_ROOT_NONFATAL_RCV`.
        NONFATAL_RCV: [5],
        /// `PCI_ERR_ROOT_FATAL_RCV`.
        FATAL_RCV: [6],
        /// `PCI_ERR_ROOT_AER_IRQ`.
        AER_IRQ: [27..32],
    }
}

bitfield! {
    /// `PCI_ERR_CAP`: Advanced Error Capabilities and Control.
    pub struct ErrCap(u32) {
        /// `PCI_ERR_CAP_FEP`: first error pointer.
        FEP: [0..5],
        /// `PCI_ERR_CAP_ECRC_GENC`.
        ECRC_GENC: [5],
        /// `PCI_ERR_CAP_ECRC_GENE`.
        ECRC_GENE: [6],
        /// `PCI_ERR_CAP_ECRC_CHKC`.
        ECRC_CHKC: [7],
        /// `PCI_ERR_CAP_ECRC_CHKE`.
        ECRC_CHKE: [8],
        /// `PCI_ERR_CAP_PREFIX_LOG_PRESENT`.
        PREFIX_LOG_PRESENT: [11],
        /// `PCI_ERR_CAP_COMP_TIME_LOG`.
        COMP_TIME_LOG: [12],
        /// `PCI_ERR_CAP_TLP_LOG_FLIT`.
        TLP_LOG_FLIT: [18],
        /// `PCI_ERR_CAP_TLP_LOG_SIZE`.
        TLP_LOG_SIZE: [19..24],
    }
}

// ARI.
/// `PCI_ARI_CAP`.
pub const PCI_ARI_CAP: u16 = 0x04;
/// `PCI_ARI_CAP_MFVC`.
pub const PCI_ARI_CAP_MFVC: u16 = 0x0001;
/// `PCI_ARI_CAP_ACS`.
pub const PCI_ARI_CAP_ACS: u16 = 0x0002;
/// `PCI_ARI_CTRL`.
pub const PCI_ARI_CTRL: u16 = 0x06;
/// `PCI_ARI_CTRL_MFVC`.
pub const PCI_ARI_CTRL_MFVC: u16 = 0x0001;
/// `PCI_ARI_CTRL_ACS`.
pub const PCI_ARI_CTRL_ACS: u16 = 0x0002;
/// `PCI_EXT_CAP_ARI_SIZEOF`.
pub const PCI_EXT_CAP_ARI_SIZEOF: u16 = 8;

// SR-IOV.
/// `PCI_SRIOV_CAP`.
pub const PCI_SRIOV_CAP: u16 = 0x04;
/// `PCI_SRIOV_CAP_VFM`.
pub const PCI_SRIOV_CAP_VFM: u32 = 0x0000_0001;
/// `PCI_SRIOV_CTRL`.
pub const PCI_SRIOV_CTRL: u16 = 0x08;
/// `PCI_SRIOV_CTRL_VFE`.
pub const PCI_SRIOV_CTRL_VFE: u16 = 0x0001;
/// `PCI_SRIOV_CTRL_VFM`.
pub const PCI_SRIOV_CTRL_VFM: u16 = 0x0002;
/// `PCI_SRIOV_CTRL_INTR`.
pub const PCI_SRIOV_CTRL_INTR: u16 = 0x0004;
/// `PCI_SRIOV_CTRL_MSE`.
pub const PCI_SRIOV_CTRL_MSE: u16 = 0x0008;
/// `PCI_SRIOV_CTRL_ARI`.
pub const PCI_SRIOV_CTRL_ARI: u16 = 0x0010;
/// `PCI_SRIOV_STATUS`.
pub const PCI_SRIOV_STATUS: u16 = 0x0a;
/// `PCI_SRIOV_INITIAL_VF`.
pub const PCI_SRIOV_INITIAL_VF: u16 = 0x0c;
/// `PCI_SRIOV_TOTAL_VF`.
pub const PCI_SRIOV_TOTAL_VF: u16 = 0x0e;
/// `PCI_SRIOV_NUM_VF`.
pub const PCI_SRIOV_NUM_VF: u16 = 0x10;
/// `PCI_SRIOV_FUNC_LINK`.
pub const PCI_SRIOV_FUNC_LINK: u16 = 0x12;
/// `PCI_SRIOV_VF_OFFSET`.
pub const PCI_SRIOV_VF_OFFSET: u16 = 0x14;
/// `PCI_SRIOV_VF_STRIDE`.
pub const PCI_SRIOV_VF_STRIDE: u16 = 0x16;
/// `PCI_SRIOV_VF_DID`.
pub const PCI_SRIOV_VF_DID: u16 = 0x1a;
/// `PCI_SRIOV_SUP_PGSIZE`.
pub const PCI_SRIOV_SUP_PGSIZE: u16 = 0x1c;
/// `PCI_SRIOV_SYS_PGSIZE`.
pub const PCI_SRIOV_SYS_PGSIZE: u16 = 0x20;
/// `PCI_SRIOV_BAR`: VF BAR0.
pub const PCI_SRIOV_BAR: u16 = 0x24;
/// `PCI_SRIOV_NUM_BARS`.
pub const PCI_SRIOV_NUM_BARS: u8 = 6;
/// `PCI_EXT_CAP_SRIOV_SIZEOF`.
pub const PCI_EXT_CAP_SRIOV_SIZEOF: u16 = 0x40;

// ACS.
/// `PCI_ACS_CAP`.
pub const PCI_ACS_CAP: u16 = 0x04;
/// `PCI_ACS_SV`.
pub const PCI_ACS_SV: u16 = 0x0001;
/// `PCI_ACS_TB`.
pub const PCI_ACS_TB: u16 = 0x0002;
/// `PCI_ACS_RR`.
pub const PCI_ACS_RR: u16 = 0x0004;
/// `PCI_ACS_CR`.
pub const PCI_ACS_CR: u16 = 0x0008;
/// `PCI_ACS_UF`.
pub const PCI_ACS_UF: u16 = 0x0010;
/// `PCI_ACS_EC`.
pub const PCI_ACS_EC: u16 = 0x0020;
/// `PCI_ACS_DT`.
pub const PCI_ACS_DT: u16 = 0x0040;
/// `PCI_ACS_CTRL`.
pub const PCI_ACS_CTRL: u16 = 0x06;
/// `PCI_ACS_EGRESS_CTL_V`.
pub const PCI_ACS_EGRESS_CTL_V: u16 = 0x08;

// DPC.
/// `PCI_EXP_DPC_CAP`.
pub const PCI_EXP_DPC_CAP: u16 = 0x04;
/// `PCI_EXP_DPC_IRQ`.
pub const PCI_EXP_DPC_IRQ: u16 = 0x001f;
/// `PCI_EXP_DPC_CAP_RP_EXT`.
pub const PCI_EXP_DPC_CAP_RP_EXT: u16 = 0x0020;
/// `PCI_EXP_DPC_CAP_POISONED_TLP`.
pub const PCI_EXP_DPC_CAP_POISONED_TLP: u16 = 0x0040;
/// `PCI_EXP_DPC_CAP_SW_TRIGGER`.
pub const PCI_EXP_DPC_CAP_SW_TRIGGER: u16 = 0x0080;
/// `PCI_EXP_DPC_RP_PIO_LOG_SIZE`.
pub const PCI_EXP_DPC_RP_PIO_LOG_SIZE: u16 = 0x0f00;
/// `PCI_EXP_DPC_CAP_DL_ACTIVE`.
pub const PCI_EXP_DPC_CAP_DL_ACTIVE: u16 = 0x1000;
/// `PCI_EXP_DPC_RP_PIO_LOG_SIZE4`.
pub const PCI_EXP_DPC_RP_PIO_LOG_SIZE4: u16 = 0x2000;
/// `PCI_EXP_DPC_CTL`.
pub const PCI_EXP_DPC_CTL: u16 = 0x06;
/// `PCI_EXP_DPC_CTL_EN_FATAL`.
pub const PCI_EXP_DPC_CTL_EN_FATAL: u16 = 0x0001;
/// `PCI_EXP_DPC_CTL_EN_NONFATAL`.
pub const PCI_EXP_DPC_CTL_EN_NONFATAL: u16 = 0x0002;
/// `PCI_EXP_DPC_CTL_EN_MASK` (`pcie/dpc.c`).
pub const PCI_EXP_DPC_CTL_EN_MASK: u16 = PCI_EXP_DPC_CTL_EN_FATAL | PCI_EXP_DPC_CTL_EN_NONFATAL;
/// `PCI_EXP_DPC_CTL_INT_EN`.
pub const PCI_EXP_DPC_CTL_INT_EN: u16 = 0x0008;
/// `PCI_EXP_DPC_STATUS`.
pub const PCI_EXP_DPC_STATUS: u16 = 0x08;
/// `PCI_EXP_DPC_STATUS_TRIGGER`.
pub const PCI_EXP_DPC_STATUS_TRIGGER: u16 = 0x0001;
/// `PCI_EXP_DPC_STATUS_TRIGGER_RSN`.
pub const PCI_EXP_DPC_STATUS_TRIGGER_RSN: u16 = 0x0006;
/// `PCI_EXP_DPC_STATUS_TRIGGER_RSN_UNCOR`.
pub const PCI_EXP_DPC_STATUS_TRIGGER_RSN_UNCOR: u16 = 0x0000;
/// `PCI_EXP_DPC_STATUS_TRIGGER_RSN_NFE`.
pub const PCI_EXP_DPC_STATUS_TRIGGER_RSN_NFE: u16 = 0x0002;
/// `PCI_EXP_DPC_STATUS_TRIGGER_RSN_FE`.
pub const PCI_EXP_DPC_STATUS_TRIGGER_RSN_FE: u16 = 0x0004;
/// `PCI_EXP_DPC_STATUS_TRIGGER_RSN_IN_EXT`.
pub const PCI_EXP_DPC_STATUS_TRIGGER_RSN_IN_EXT: u16 = 0x0006;
/// `PCI_EXP_DPC_STATUS_INTERRUPT`.
pub const PCI_EXP_DPC_STATUS_INTERRUPT: u16 = 0x0008;
/// `PCI_EXP_DPC_RP_BUSY`.
pub const PCI_EXP_DPC_RP_BUSY: u16 = 0x0010;
/// `PCI_EXP_DPC_STATUS_TRIGGER_RSN_EXT`.
pub const PCI_EXP_DPC_STATUS_TRIGGER_RSN_EXT: u16 = 0x0060;
/// `PCI_EXP_DPC_STATUS_TRIGGER_RSN_RP_PIO`.
pub const PCI_EXP_DPC_STATUS_TRIGGER_RSN_RP_PIO: u16 = 0x0000;
/// `PCI_EXP_DPC_STATUS_TRIGGER_RSN_SW_TRIGGER`.
pub const PCI_EXP_DPC_STATUS_TRIGGER_RSN_SW_TRIGGER: u16 = 0x0020;
/// `PCI_EXP_DPC_RP_PIO_FEP`.
pub const PCI_EXP_DPC_RP_PIO_FEP: u16 = 0x1f00;
/// `PCI_EXP_DPC_SOURCE_ID`.
pub const PCI_EXP_DPC_SOURCE_ID: u16 = 0x0a;
/// `PCI_EXP_DPC_RP_PIO_STATUS`.
pub const PCI_EXP_DPC_RP_PIO_STATUS: u16 = 0x0c;
/// `PCI_EXP_DPC_RP_PIO_MASK`.
pub const PCI_EXP_DPC_RP_PIO_MASK: u16 = 0x10;
/// `PCI_EXP_DPC_RP_PIO_SEVERITY`.
pub const PCI_EXP_DPC_RP_PIO_SEVERITY: u16 = 0x14;
/// `PCI_EXP_DPC_RP_PIO_SYSERROR`.
pub const PCI_EXP_DPC_RP_PIO_SYSERROR: u16 = 0x18;
/// `PCI_EXP_DPC_RP_PIO_EXCEPTION`.
pub const PCI_EXP_DPC_RP_PIO_EXCEPTION: u16 = 0x1c;
/// `PCI_EXP_DPC_RP_PIO_HEADER_LOG`.
pub const PCI_EXP_DPC_RP_PIO_HEADER_LOG: u16 = 0x20;
/// `PCI_EXP_DPC_RP_PIO_IMPSPEC_LOG`.
pub const PCI_EXP_DPC_RP_PIO_IMPSPEC_LOG: u16 = 0x30;
/// `PCI_EXP_DPC_RP_PIO_TLPPREFIX_LOG`.
pub const PCI_EXP_DPC_RP_PIO_TLPPREFIX_LOG: u16 = 0x34;

bitfield! {
    /// `PCI_EXP_DPC_STATUS`.
    pub struct DpcStatus(u16) {
        /// `PCI_EXP_DPC_STATUS_TRIGGER`.
        TRIGGER: [0],
        /// `PCI_EXP_DPC_STATUS_TRIGGER_RSN`.
        TRIGGER_RSN: [1..3],
        /// `PCI_EXP_DPC_STATUS_INTERRUPT`.
        INTERRUPT: [3],
        /// `PCI_EXP_DPC_RP_BUSY`.
        RP_BUSY: [4],
        /// `PCI_EXP_DPC_STATUS_TRIGGER_RSN_EXT`.
        TRIGGER_RSN_EXT: [5..7],
        /// `PCI_EXP_DPC_RP_PIO_FEP`.
        RP_PIO_FEP: [8..13],
    }
}

bitfield! {
    /// `PCI_EXP_DPC_CAP`.
    pub struct DpcCap(u16) {
        /// `PCI_EXP_DPC_IRQ`.
        IRQ: [0..5],
        /// `PCI_EXP_DPC_CAP_RP_EXT`.
        RP_EXT: [5],
        /// `PCI_EXP_DPC_CAP_POISONED_TLP`.
        POISONED_TLP: [6],
        /// `PCI_EXP_DPC_CAP_SW_TRIGGER`.
        SW_TRIGGER: [7],
        /// `PCI_EXP_DPC_RP_PIO_LOG_SIZE`.
        RP_PIO_LOG_SIZE: [8..12],
        /// `PCI_EXP_DPC_CAP_DL_ACTIVE`.
        DL_ACTIVE: [12],
        /// `PCI_EXP_DPC_RP_PIO_LOG_SIZE4`.
        RP_PIO_LOG_SIZE4: [13],
    }
}

// PTM.
/// `PCI_PTM_CAP`.
pub const PCI_PTM_CAP: u16 = 0x04;
/// `PCI_PTM_CAP_REQ`.
pub const PCI_PTM_CAP_REQ: u32 = 0x0000_0001;
/// `PCI_PTM_CAP_RES`.
pub const PCI_PTM_CAP_RES: u32 = 0x0000_0002;
/// `PCI_PTM_CAP_ROOT`.
pub const PCI_PTM_CAP_ROOT: u32 = 0x0000_0004;
/// `PCI_PTM_GRANULARITY_MASK`.
pub const PCI_PTM_GRANULARITY_MASK: u32 = 0x0000_ff00;
/// `PCI_PTM_CTRL`.
pub const PCI_PTM_CTRL: u16 = 0x08;
/// `PCI_PTM_CTRL_ENABLE`.
pub const PCI_PTM_CTRL_ENABLE: u32 = 0x0000_0001;
/// `PCI_PTM_CTRL_ROOT`.
pub const PCI_PTM_CTRL_ROOT: u32 = 0x0000_0002;

// L1 PM Substates.
/// `PCI_L1SS_CAP`.
pub const PCI_L1SS_CAP: u16 = 0x04;
/// `PCI_L1SS_CAP_PCIPM_L1_2`.
pub const PCI_L1SS_CAP_PCIPM_L1_2: u32 = 0x0000_0001;
/// `PCI_L1SS_CAP_PCIPM_L1_1`.
pub const PCI_L1SS_CAP_PCIPM_L1_1: u32 = 0x0000_0002;
/// `PCI_L1SS_CAP_ASPM_L1_2`.
pub const PCI_L1SS_CAP_ASPM_L1_2: u32 = 0x0000_0004;
/// `PCI_L1SS_CAP_ASPM_L1_1`.
pub const PCI_L1SS_CAP_ASPM_L1_1: u32 = 0x0000_0008;
/// `PCI_L1SS_CAP_L1_PM_SS`.
pub const PCI_L1SS_CAP_L1_PM_SS: u32 = 0x0000_0010;
/// `PCI_L1SS_CAP_CM_RESTORE_TIME`.
pub const PCI_L1SS_CAP_CM_RESTORE_TIME: u32 = 0x0000_ff00;
/// `PCI_L1SS_CAP_P_PWR_ON_SCALE`.
pub const PCI_L1SS_CAP_P_PWR_ON_SCALE: u32 = 0x0003_0000;
/// `PCI_L1SS_CAP_P_PWR_ON_VALUE`.
pub const PCI_L1SS_CAP_P_PWR_ON_VALUE: u32 = 0x00f8_0000;
/// `PCI_L1SS_CTL1`.
pub const PCI_L1SS_CTL1: u16 = 0x08;
/// `PCI_L1SS_CTL1_PCIPM_L1_2`.
pub const PCI_L1SS_CTL1_PCIPM_L1_2: u32 = 0x0000_0001;
/// `PCI_L1SS_CTL1_PCIPM_L1_1`.
pub const PCI_L1SS_CTL1_PCIPM_L1_1: u32 = 0x0000_0002;
/// `PCI_L1SS_CTL1_ASPM_L1_2`.
pub const PCI_L1SS_CTL1_ASPM_L1_2: u32 = 0x0000_0004;
/// `PCI_L1SS_CTL1_ASPM_L1_1`.
pub const PCI_L1SS_CTL1_ASPM_L1_1: u32 = 0x0000_0008;
/// `PCI_L1SS_CTL1_L1_2_MASK`.
pub const PCI_L1SS_CTL1_L1_2_MASK: u32 = 0x0000_0005;
/// `PCI_L1SS_CTL1_L1SS_MASK`.
pub const PCI_L1SS_CTL1_L1SS_MASK: u32 = 0x0000_000f;
/// `PCI_L1SS_CTL1_CM_RESTORE_TIME`.
pub const PCI_L1SS_CTL1_CM_RESTORE_TIME: u32 = 0x0000_ff00;
/// `PCI_L1SS_CTL1_LTR_L12_TH_VALUE`.
pub const PCI_L1SS_CTL1_LTR_L12_TH_VALUE: u32 = 0x03ff_0000;
/// `PCI_L1SS_CTL1_LTR_L12_TH_SCALE`.
pub const PCI_L1SS_CTL1_LTR_L12_TH_SCALE: u32 = 0xe000_0000;
/// `PCI_L1SS_CTL2`.
pub const PCI_L1SS_CTL2: u16 = 0x0c;
/// `PCI_L1SS_CTL2_T_PWR_ON_SCALE`.
pub const PCI_L1SS_CTL2_T_PWR_ON_SCALE: u32 = 0x0000_0003;
/// `PCI_L1SS_CTL2_T_PWR_ON_VALUE`.
pub const PCI_L1SS_CTL2_T_PWR_ON_VALUE: u32 = 0x0000_00f8;

bitfield! {
    /// `PCI_L1SS_CAP`.
    pub struct L1ssCap(u32) {
        /// `PCI_L1SS_CAP_PCIPM_L1_2`.
        PCIPM_L1_2: [0],
        /// `PCI_L1SS_CAP_PCIPM_L1_1`.
        PCIPM_L1_1: [1],
        /// `PCI_L1SS_CAP_ASPM_L1_2`.
        ASPM_L1_2: [2],
        /// `PCI_L1SS_CAP_ASPM_L1_1`.
        ASPM_L1_1: [3],
        /// `PCI_L1SS_CAP_L1_PM_SS`.
        L1_PM_SS: [4],
        /// `PCI_L1SS_CAP_CM_RESTORE_TIME` (µs).
        CM_RESTORE_TIME: [8..16],
        /// `PCI_L1SS_CAP_P_PWR_ON_SCALE`.
        P_PWR_ON_SCALE: [16..18],
        /// `PCI_L1SS_CAP_P_PWR_ON_VALUE`.
        P_PWR_ON_VALUE: [19..24],
    }
}

bitfield! {
    /// `PCI_L1SS_CTL1`.
    pub struct L1ssCtl1(u32) {
        /// `PCI_L1SS_CTL1_PCIPM_L1_2`.
        PCIPM_L1_2: [0],
        /// `PCI_L1SS_CTL1_PCIPM_L1_1`.
        PCIPM_L1_1: [1],
        /// `PCI_L1SS_CTL1_ASPM_L1_2`.
        ASPM_L1_2: [2],
        /// `PCI_L1SS_CTL1_ASPM_L1_1`.
        ASPM_L1_1: [3],
        /// `PCI_L1SS_CTL1_CM_RESTORE_TIME`.
        CM_RESTORE_TIME: [8..16],
        /// `PCI_L1SS_CTL1_LTR_L12_TH_VALUE`.
        LTR_L12_TH_VALUE: [16..26],
        /// `PCI_L1SS_CTL1_LTR_L12_TH_SCALE`.
        LTR_L12_TH_SCALE: [29..32],
    }
}

bitfield! {
    /// `PCI_L1SS_CTL2`.
    pub struct L1ssCtl2(u32) {
        /// `PCI_L1SS_CTL2_T_PWR_ON_SCALE`.
        T_PWR_ON_SCALE: [0..2],
        /// `PCI_L1SS_CTL2_T_PWR_ON_VALUE`.
        T_PWR_ON_VALUE: [3..8],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ext_cap_header_roundtrips() {
        let h = ext_cap_header(PCI_EXT_CAP_ID_ERR, 2, 0x148);
        assert_eq!(ext_cap_id(h), PCI_EXT_CAP_ID_ERR);
        assert_eq!(ext_cap_ver(h), 2);
        assert_eq!(ext_cap_next(h), 0x148);
        // The next pointer is dword aligned: low bits dropped.
        assert_eq!(ext_cap_next(ext_cap_header(1, 1, 0x14b)), 0x148);
    }

    #[test]
    fn linux_masks_match_fields() {
        assert_eq!(DevCtl::PAYLOAD.mask(), PCI_EXP_DEVCTL_PAYLOAD);
        assert_eq!(DevCtl::READRQ.mask(), PCI_EXP_DEVCTL_READRQ);
        assert_eq!(LnkCap::MLW.mask(), PCI_EXP_LNKCAP_MLW);
        assert_eq!(LnkCap::L1EL.mask(), PCI_EXP_LNKCAP_L1EL);
        assert_eq!(LnkSta::NLW.mask(), PCI_EXP_LNKSTA_NLW);
        assert_eq!(SltCap::PSN.mask(), PCI_EXP_SLTCAP_PSN);
        assert_eq!(SltCtl::AIC.mask(), PCI_EXP_SLTCTL_AIC);
        assert_eq!(SltCtl::PIC.mask(), PCI_EXP_SLTCTL_PIC);
        assert_eq!(MsiFlags::MULTI_CAP.mask(), PCI_MSI_FLAGS_QMASK);
        assert_eq!(MsiFlags::MULTIPLE.mask(), PCI_MSI_FLAGS_QSIZE);
        assert_eq!(MsixFlags::QSIZE.mask(), PCI_MSIX_FLAGS_QSIZE);
        assert_eq!(Pmc::PME_SUPPORT.mask(), PCI_PM_CAP_PME_MASK);
        assert_eq!(Pmcsr::STATE.mask(), PCI_PM_CTRL_STATE_MASK);
        assert_eq!(
            L1ssCtl1::LTR_L12_TH_VALUE.mask(),
            PCI_L1SS_CTL1_LTR_L12_TH_VALUE
        );
        assert_eq!(
            L1ssCtl1::LTR_L12_TH_SCALE.mask(),
            PCI_L1SS_CTL1_LTR_L12_TH_SCALE
        );
        assert_eq!(L1ssCap::P_PWR_ON_VALUE.mask(), PCI_L1SS_CAP_P_PWR_ON_VALUE);
        assert_eq!(
            L1ssCtl2::T_PWR_ON_VALUE.mask(),
            PCI_L1SS_CTL2_T_PWR_ON_VALUE
        );
        assert_eq!(
            DpcStatus::TRIGGER_RSN.mask(),
            PCI_EXP_DPC_STATUS_TRIGGER_RSN
        );
        assert_eq!(DpcStatus::RP_PIO_FEP.mask(), PCI_EXP_DPC_RP_PIO_FEP);
        assert_eq!(DpcCap::RP_PIO_LOG_SIZE.mask(), PCI_EXP_DPC_RP_PIO_LOG_SIZE);
        assert_eq!(ErrCap::TLP_LOG_SIZE.mask(), PCI_ERR_CAP_TLP_LOG_SIZE);
        assert_eq!(RootStatus::AER_IRQ.mask(), PCI_ERR_ROOT_AER_IRQ);
        assert_eq!(ExpFlags::IRQ.mask(), PCI_EXP_FLAGS_IRQ);
        assert_eq!(DevCap::PWR_VAL.mask(), 0x03fc_0000);
    }
}

// ---------------------------------------------------------------------------
// The headers as register maps, for tracing an ECAM window
// ---------------------------------------------------------------------------

/// Functions an ECAM window addresses (256 buses × 32 devices × 8
/// functions), 4 KiB of configuration space each.
pub const ECAM_FUNCTIONS: usize = 256 * 32 * 8;

/// Rows repeated for every function of an ECAM window. Configuration
/// writes never publish memory to a device, so the rows are `unordered`
/// for the fence auditor, except `PCI_COMMAND` (bus mastering on lets the
/// function start reading memory).
macro_rules! ecam_map {
    ($($name:ident = $off:expr, $w:ident $(, $attr:ident)?;)*) => {
        &[$(
            RegInfo::new(stringify!($name), $off as usize, Width::$w, &[])
                .array(ECAM_FUNCTIONS, 0x1000)
                $(.$attr())?,
        )*]
    };
}

/// The type 0 (endpoint) header of every function behind an ECAM window,
/// for `probe::decode` over a traced [`Ecam`](crate::bus::Ecam) (`rd16
/// ecam.PCI_COMMAND[0x08]` is 00:01.0's command register). Use
/// [`ECAM_BRIDGE`] for a trace of bridges.
pub const ECAM: RegMap = ecam_map! {
    PCI_VENDOR_ID = PCI_VENDOR_ID, W16, unordered;
    PCI_DEVICE_ID = PCI_DEVICE_ID, W16, unordered;
    PCI_COMMAND = PCI_COMMAND, W16;
    PCI_STATUS = PCI_STATUS, W16, unordered;
    PCI_CLASS_REVISION = PCI_CLASS_REVISION, W32, unordered;
    PCI_CACHE_LINE_SIZE = PCI_CACHE_LINE_SIZE, W8, unordered;
    PCI_LATENCY_TIMER = PCI_LATENCY_TIMER, W8, unordered;
    PCI_HEADER_TYPE = PCI_HEADER_TYPE, W8, unordered;
    PCI_BIST = PCI_BIST, W8, unordered;
    PCI_BASE_ADDRESS_0 = PCI_BASE_ADDRESS_0, W32, unordered;
    PCI_BASE_ADDRESS_1 = PCI_BASE_ADDRESS_0 + 4, W32, unordered;
    PCI_BASE_ADDRESS_2 = PCI_BASE_ADDRESS_0 + 8, W32, unordered;
    PCI_BASE_ADDRESS_3 = PCI_BASE_ADDRESS_0 + 12, W32, unordered;
    PCI_BASE_ADDRESS_4 = PCI_BASE_ADDRESS_0 + 16, W32, unordered;
    PCI_BASE_ADDRESS_5 = PCI_BASE_ADDRESS_0 + 20, W32, unordered;
    PCI_CARDBUS_CIS = PCI_CARDBUS_CIS, W32, unordered;
    PCI_SUBSYSTEM_VENDOR_ID = PCI_SUBSYSTEM_VENDOR_ID, W16, unordered;
    PCI_SUBSYSTEM_ID = PCI_SUBSYSTEM_ID, W16, unordered;
    PCI_ROM_ADDRESS = PCI_ROM_ADDRESS, W32, unordered;
    PCI_CAPABILITY_LIST = PCI_CAPABILITY_LIST, W8, unordered;
    PCI_INTERRUPT_LINE = PCI_INTERRUPT_LINE, W8, unordered;
    PCI_INTERRUPT_PIN = PCI_INTERRUPT_PIN, W8, unordered;
    PCI_MIN_GNT = PCI_MIN_GNT, W8, unordered;
    PCI_MAX_LAT = PCI_MAX_LAT, W8, unordered;
};

/// [`ECAM`] for type 1 (bridge) headers.
pub const ECAM_BRIDGE: RegMap = ecam_map! {
    PCI_VENDOR_ID = PCI_VENDOR_ID, W16, unordered;
    PCI_DEVICE_ID = PCI_DEVICE_ID, W16, unordered;
    PCI_COMMAND = PCI_COMMAND, W16;
    PCI_STATUS = PCI_STATUS, W16, unordered;
    PCI_CLASS_REVISION = PCI_CLASS_REVISION, W32, unordered;
    PCI_CACHE_LINE_SIZE = PCI_CACHE_LINE_SIZE, W8, unordered;
    PCI_LATENCY_TIMER = PCI_LATENCY_TIMER, W8, unordered;
    PCI_HEADER_TYPE = PCI_HEADER_TYPE, W8, unordered;
    PCI_BIST = PCI_BIST, W8, unordered;
    PCI_BASE_ADDRESS_0 = PCI_BASE_ADDRESS_0, W32, unordered;
    PCI_BASE_ADDRESS_1 = PCI_BASE_ADDRESS_0 + 4, W32, unordered;
    PCI_PRIMARY_BUS = PCI_PRIMARY_BUS, W8, unordered;
    PCI_SECONDARY_BUS = PCI_SECONDARY_BUS, W8, unordered;
    PCI_SUBORDINATE_BUS = PCI_SUBORDINATE_BUS, W8, unordered;
    PCI_SEC_LATENCY_TIMER = PCI_SEC_LATENCY_TIMER, W8, unordered;
    PCI_IO_BASE = PCI_IO_BASE, W8, unordered;
    PCI_IO_LIMIT = PCI_IO_LIMIT, W8, unordered;
    PCI_SEC_STATUS = PCI_SEC_STATUS, W16, unordered;
    PCI_MEMORY_BASE = PCI_MEMORY_BASE, W16, unordered;
    PCI_MEMORY_LIMIT = PCI_MEMORY_LIMIT, W16, unordered;
    PCI_PREF_MEMORY_BASE = PCI_PREF_MEMORY_BASE, W16, unordered;
    PCI_PREF_MEMORY_LIMIT = PCI_PREF_MEMORY_LIMIT, W16, unordered;
    PCI_PREF_BASE_UPPER32 = PCI_PREF_BASE_UPPER32, W32, unordered;
    PCI_PREF_LIMIT_UPPER32 = PCI_PREF_LIMIT_UPPER32, W32, unordered;
    PCI_IO_BASE_UPPER16 = PCI_IO_BASE_UPPER16, W16, unordered;
    PCI_IO_LIMIT_UPPER16 = PCI_IO_LIMIT_UPPER16, W16, unordered;
    PCI_CAPABILITY_LIST = PCI_CAPABILITY_LIST, W8, unordered;
    PCI_ROM_ADDRESS1 = PCI_ROM_ADDRESS1, W32, unordered;
    PCI_INTERRUPT_LINE = PCI_INTERRUPT_LINE, W8, unordered;
    PCI_INTERRUPT_PIN = PCI_INTERRUPT_PIN, W8, unordered;
    PCI_BRIDGE_CONTROL = PCI_BRIDGE_CONTROL, W16, unordered;
};

#[cfg(test)]
mod map_tests {
    use super::*;
    use hw::regmap::lookup;

    #[test]
    fn ecam_maps_name_every_function() {
        // 01:00.0's command register, 02:03.1's BAR2, a bridge's buses.
        let at = |b: usize, d: usize, f: usize, off: u16| {
            (b << 20) | (d << 15) | (f << 12) | off as usize
        };
        let hit = lookup(ECAM, at(1, 0, 0, PCI_COMMAND)).unwrap();
        assert_eq!((hit.reg.name, hit.index), ("PCI_COMMAND", 256));
        assert!(hit.reg.ordered);
        let hit = lookup(ECAM, at(2, 3, 1, PCI_BASE_ADDRESS_0 + 8)).unwrap();
        assert_eq!(hit.reg.name, "PCI_BASE_ADDRESS_2");
        assert!(!hit.reg.ordered);
        let hit = lookup(ECAM_BRIDGE, at(0, 2, 0, PCI_SECONDARY_BUS)).unwrap();
        assert_eq!(hit.reg.name, "PCI_SECONDARY_BUS");
        // Rows never overlap within a header.
        for map in [ECAM, ECAM_BRIDGE] {
            for (i, a) in map.iter().enumerate() {
                for b in &map[i + 1..] {
                    let (ae, be) = (a.offset + a.width.bytes(), b.offset + b.width.bytes());
                    assert!(ae <= b.offset || be <= a.offset, "{} / {}", a.name, b.name);
                }
            }
        }
    }
}
