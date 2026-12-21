//! Where the model's registers live and the raw field encodings it uses.
//!
//! Register offsets come from the driver's `hw::regs!` maps
//! (`xhci::regs::XHCI_OP`, `XHCI_RT`, the port and interrupter strides),
//! one source for both. Bit fields, TRB and context encodings are written
//! from the specification (xHCI 1.2 chapters 5 and 6) with plain shifts and
//! masks, deliberately not through `xhci::wire` or the driver's
//! `bitfield!`s, so the driver's codec and the model's are independent
//! descriptions of the same layout and a symmetric mistake in one is
//! caught by the other.
#![allow(missing_docs)]

/// CAPLENGTH: operational registers start here.
pub const OP_BASE: usize = 0x20;
/// Port register sets start at operational offset 0x400.
pub const PORT_BASE: usize = OP_BASE + xhci::regs::PORT_REGS_BASE;
/// Bytes between port register sets.
pub const PORT_STRIDE: usize = xhci::regs::PORT_REGS_STRIDE;
/// Extended capabilities start here (dword offset 0x140 in HCCPARAMS1.XECP).
pub const XECP_BASE: usize = 0x500;
/// Runtime registers (RTSOFF).
pub const RT_BASE: usize = 0x1000;
/// Doorbell array (DBOFF).
pub const DB_BASE: usize = 0x2000;
/// Total register space.
pub const MMIO_LEN: usize = 0x2400;

// Capability register offsets.
pub const HC_CAPBASE: usize = xhci::regs::HC_CAPBASE.offset;
pub const HCSPARAMS1: usize = xhci::regs::HCSPARAMS1.offset;
pub const HCSPARAMS2: usize = xhci::regs::HCSPARAMS2.offset;
pub const HCSPARAMS3: usize = xhci::regs::HCSPARAMS3.offset;
pub const HCCPARAMS1: usize = xhci::regs::HCCPARAMS1.offset;
pub const DBOFF: usize = xhci::regs::DBOFF.offset;
pub const RTSOFF: usize = xhci::regs::RTSOFF.offset;
pub const HCCPARAMS2: usize = xhci::regs::HCCPARAMS2.offset;

// Port register set offsets (from the set's base).
pub const PORTSC: usize = xhci::regs::PortRegs::PORTSC.offset;
pub const PORTPMSC: usize = xhci::regs::PortRegs::PORTPMSC.offset;
pub const PORTHLPMC: usize = xhci::regs::PortRegs::PORTHLPMC.offset;
/// Bytes between doorbells.
pub const DB_STRIDE: usize = xhci::regs::doorbell_offset(1);

// Operational register offsets from OP_BASE.
pub const USBCMD: usize = xhci::regs::USBCMD.offset;
pub const USBSTS: usize = xhci::regs::USBSTS.offset;
pub const PAGESIZE: usize = xhci::regs::PAGESIZE.offset;
pub const DNCTRL: usize = xhci::regs::DNCTRL.offset;
pub const CRCR_LO: usize = xhci::regs::CRCR.offset;
pub const CRCR_HI: usize = xhci::regs::CRCR.offset + 4;
pub const DCBAAP_LO: usize = xhci::regs::DCBAAP.offset;
pub const DCBAAP_HI: usize = xhci::regs::DCBAAP.offset + 4;
pub const CONFIG: usize = xhci::regs::CONFIG.offset;

// USBCMD bits.
pub const CMD_RS: u32 = 1 << 0;
pub const CMD_CSS: u32 = 1 << 8;
pub const CMD_CRS: u32 = 1 << 9;
pub const CMD_HCRST: u32 = 1 << 1;
pub const CMD_INTE: u32 = 1 << 2;
pub const CMD_HSEE: u32 = 1 << 3;
/// Bits of USBCMD the model stores as plain read/write.
pub const CMD_RW_MASK: u32 = CMD_RS
    | CMD_INTE
    | CMD_HSEE
    | (1 << 7)
    | (1 << 10)
    | (1 << 11)
    | (1 << 13)
    | (1 << 14)
    | (1 << 15)
    | (1 << 16);

// USBSTS bits.
pub const STS_HCH: u32 = 1 << 0;
pub const STS_HSE: u32 = 1 << 2;
pub const STS_EINT: u32 = 1 << 3;
pub const STS_PCD: u32 = 1 << 4;
pub const STS_SSS: u32 = 1 << 8;
pub const STS_RSS: u32 = 1 << 9;
pub const STS_SRE: u32 = 1 << 10;
pub const STS_CNR: u32 = 1 << 11;
pub const STS_HCE: u32 = 1 << 12;
pub const STS_RW1C: u32 = STS_HSE | STS_EINT | STS_PCD | STS_SRE;

// CRCR bits.
pub const CRCR_RCS: u64 = 1 << 0;
pub const CRCR_CS: u64 = 1 << 1;
pub const CRCR_CA: u64 = 1 << 2;
pub const CRCR_CRR: u64 = 1 << 3;

// PORTSC bits (5.4.8).
pub const PORT_CCS: u32 = 1 << 0;
pub const PORT_PED: u32 = 1 << 1;
pub const PORT_OCA: u32 = 1 << 3;
pub const PORT_PR: u32 = 1 << 4;
pub const PORT_PLS_SHIFT: u32 = 5;
pub const PORT_PLS_MASK: u32 = 0xf << 5;
pub const PORT_PP: u32 = 1 << 9;
pub const PORT_SPEED_SHIFT: u32 = 10;
pub const PORT_SPEED_MASK: u32 = 0xf << 10;
pub const PORT_PIC_MASK: u32 = 0x3 << 14;
pub const PORT_LWS: u32 = 1 << 16;
pub const PORT_CSC: u32 = 1 << 17;
pub const PORT_PEC: u32 = 1 << 18;
pub const PORT_WRC: u32 = 1 << 19;
pub const PORT_OCC: u32 = 1 << 20;
pub const PORT_PRC: u32 = 1 << 21;
pub const PORT_PLC: u32 = 1 << 22;
pub const PORT_CEC: u32 = 1 << 23;
pub const PORT_CAS: u32 = 1 << 24;
pub const PORT_WAKE_MASK: u32 = 0x7 << 25;
pub const PORT_DR: u32 = 1 << 30;
pub const PORT_WPR: u32 = 1 << 31;
pub const PORT_CHANGE_MASK: u32 =
    PORT_CSC | PORT_PEC | PORT_WRC | PORT_OCC | PORT_PRC | PORT_PLC | PORT_CEC;

// Port link states.
pub const PLS_U0: u32 = 0;
pub const PLS_RESUME: u32 = 15;
pub const PLS_U3: u32 = 3;
pub const PLS_DISABLED: u32 = 4;
pub const PLS_RXDETECT: u32 = 5;
pub const PLS_POLLING: u32 = 7;

// Interrupter register set (runtime offset 0x20 + 0x20 * n).
pub const IR_BASE: usize = xhci::regs::IR_SET_BASE;
pub const IR_STRIDE: usize = xhci::regs::IR_SET_STRIDE;
pub const IMAN: usize = xhci::regs::InterrupterRegs::IMAN.offset;
pub const IMOD: usize = xhci::regs::InterrupterRegs::IMOD.offset;
pub const ERSTSZ: usize = xhci::regs::InterrupterRegs::ERSTSZ.offset;
pub const ERSTBA_LO: usize = xhci::regs::InterrupterRegs::ERSTBA.offset;
pub const ERSTBA_HI: usize = xhci::regs::InterrupterRegs::ERSTBA.offset + 4;
pub const ERDP_LO: usize = xhci::regs::InterrupterRegs::ERDP.offset;
pub const ERDP_HI: usize = xhci::regs::InterrupterRegs::ERDP.offset + 4;
pub const IMAN_IP: u32 = 1 << 0;
pub const IMAN_IE: u32 = 1 << 1;
pub const ERDP_EHB: u64 = 1 << 3;

// Extended capability IDs.
pub const CAP_LEGACY: u32 = 1;
pub const CAP_PROTOCOL: u32 = 2;
pub const LEGSUP_BIOS_OWNED: u32 = 1 << 16;
pub const LEGSUP_OS_OWNED: u32 = 1 << 24;

// TRB types (6.4.6 table 6-91).
pub const TRB_NORMAL: u32 = 1;
pub const TRB_SETUP: u32 = 2;
pub const TRB_DATA: u32 = 3;
pub const TRB_STATUS: u32 = 4;
pub const TRB_ISOCH: u32 = 5;
pub const TRB_LINK: u32 = 6;
pub const TRB_EVENT_DATA: u32 = 7;
pub const TRB_NOOP: u32 = 8;
pub const TRB_ENABLE_SLOT: u32 = 9;
pub const TRB_DISABLE_SLOT: u32 = 10;
pub const TRB_ADDRESS_DEVICE: u32 = 11;
pub const TRB_CONFIGURE_EP: u32 = 12;
pub const TRB_EVALUATE_CTX: u32 = 13;
pub const TRB_RESET_EP: u32 = 14;
pub const TRB_STOP_EP: u32 = 15;
pub const TRB_SET_TR_DEQ: u32 = 16;
pub const TRB_RESET_DEVICE: u32 = 17;
pub const TRB_FORCE_EVENT: u32 = 18;
pub const TRB_NEGOTIATE_BW: u32 = 19;
pub const TRB_SET_LTV: u32 = 20;
pub const TRB_GET_PORT_BW: u32 = 21;
pub const TRB_FORCE_HEADER: u32 = 22;
pub const TRB_NOOP_CMD: u32 = 23;
pub const TRB_TRANSFER_EVENT: u32 = 32;
pub const TRB_CMD_COMPLETION: u32 = 33;
pub const TRB_PORT_STATUS_CHANGE: u32 = 34;
pub const TRB_HC_EVENT: u32 = 37;

// Completion codes (6.4.5 table 6-90).
pub const CC_SUCCESS: u32 = 1;
pub const CC_BABBLE: u32 = 3;
pub const CC_USB_TRANSACTION_ERROR: u32 = 4;
pub const CC_TRB_ERROR: u32 = 5;
pub const CC_STALL: u32 = 6;
pub const CC_NO_SLOTS: u32 = 9;
pub const CC_SLOT_NOT_ENABLED: u32 = 11;
pub const CC_EP_NOT_ENABLED: u32 = 12;
pub const CC_SHORT_PACKET: u32 = 13;
pub const CC_PARAMETER_ERROR: u32 = 17;
pub const CC_CONTEXT_STATE_ERROR: u32 = 19;
pub const CC_EVENT_RING_FULL: u32 = 21;
pub const CC_MISSED_SERVICE: u32 = 23;
pub const CC_COMMAND_RING_STOPPED: u32 = 24;
pub const CC_COMMAND_ABORTED: u32 = 25;
pub const CC_STOPPED: u32 = 26;
pub const CC_STOPPED_LENGTH_INVALID: u32 = 27;
pub const CC_INVALID_STREAM_ID: u32 = 34;

// TRB control bits.
pub const TRB_C: u32 = 1 << 0;
pub const TRB_TC: u32 = 1 << 1;
pub const TRB_ISP: u32 = 1 << 2;
pub const TRB_CH: u32 = 1 << 4;
pub const TRB_IOC: u32 = 1 << 5;
pub const TRB_IDT: u32 = 1 << 6;
pub const TRB_BSR: u32 = 1 << 9;
pub const TRB_BEI: u32 = 1 << 9;
pub const TRB_SIA: u32 = 1 << 31;
pub const TRB_DC: u32 = 1 << 9;
pub const TRB_ED: u32 = 1 << 2;

/// Slot states (6.2.2.1).
pub const SLOT_ENABLED: u32 = 0;
pub const SLOT_DEFAULT: u32 = 1;
pub const SLOT_ADDRESSED: u32 = 2;
pub const SLOT_CONFIGURED: u32 = 3;

/// Endpoint states (6.2.3).
pub const EP_DISABLED: u32 = 0;
pub const EP_RUNNING: u32 = 1;
pub const EP_HALTED: u32 = 2;
pub const EP_STOPPED: u32 = 3;

/// TRB type of a control dword.
#[inline]
pub const fn trb_type(control: u32) -> u32 {
    (control >> 10) & 0x3f
}
/// Slot ID field of a command control dword.
#[inline]
pub const fn trb_slot(control: u32) -> u32 {
    (control >> 24) & 0xff
}
/// Endpoint ID field of a command control dword.
#[inline]
pub const fn trb_ep(control: u32) -> u32 {
    (control >> 16) & 0x1f
}
/// TRB Transfer Length of a transfer TRB's status dword.
#[inline]
pub const fn trb_len(status: u32) -> u32 {
    status & 0x1ffff
}
