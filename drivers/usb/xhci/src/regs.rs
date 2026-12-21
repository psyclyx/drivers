//! The xHCI register map (spec revision 1.2, chapter 5).
//!
//! Names and bit positions follow the specification and the Linux
//! definitions in `drivers/usb/host/xhci.h`, `xhci-caps.h`, `xhci-port.h`
//! and `xhci-ext-caps.h` so that a reader can cross-reference either.
//!
//! The controller's BAR is one [`Mmio`] region. The capability registers sit
//! at offset 0; the operational, runtime and doorbell register blocks are
//! found from `CAPLENGTH`, `RTSOFF` and `DBOFF` and are reached through
//! [`Window`]s. [`Capabilities::read`] does that once at probe time.
//!
//! Register access rules (spec 5.1): the operational, runtime and doorbell
//! registers are accessed as 32-bit words; 64-bit registers are written low
//! dword first (Linux `xhci_write_64` is `lo_hi_writeq`), which is what
//! [`Mmio::write64`]'s default does.

use hw::bitfield;
use hw::mmio::{Mmio, Reg, Window};

// ---------------------------------------------------------------------------
// Capability registers (5.3), offsets from the BAR base.
// ---------------------------------------------------------------------------

bitfield! {
    /// CAPLENGTH and HCIVERSION, read as one dword like Linux `hc_capbase`.
    pub struct Capbase(u32) {
        /// Capability Registers Length: offset of the operational registers.
        CAPLENGTH: [0..8],
        /// Interface Version Number, BCD (0x0100 = 1.0, 0x0110 = 1.1, 0x0120 = 1.2).
        HCIVERSION: [16..32],
    }
}

bitfield! {
    /// HCSPARAMS1, Structural Parameters 1 (5.3.3).
    pub struct Hcsparams1(u32) {
        /// Number of Device Slots (MaxSlots), 1..=255.
        MAX_SLOTS: [0..8],
        /// Number of Interrupters (MaxIntrs), 1..=1024.
        MAX_INTRS: [8..19],
        /// Number of Ports (MaxPorts), 1..=255.
        MAX_PORTS: [24..32],
    }
}

bitfield! {
    /// HCSPARAMS2, Structural Parameters 2 (5.3.4).
    pub struct Hcsparams2(u32) {
        /// Isochronous Scheduling Threshold value.
        IST_VALUE: [0..3],
        /// IST unit: 1 = frames, 0 = microframes.
        IST_UNIT: [3],
        /// Event Ring Segment Table Max: `2^ERST_MAX` entries.
        ERST_MAX: [4..8],
        /// Max Scratchpad Buffers, high 5 bits.
        MAX_SP_HI: [21..26],
        /// Scratchpad Restore.
        SPR: [26],
        /// Max Scratchpad Buffers, low 5 bits.
        MAX_SP_LO: [27..32],
    }
}

bitfield! {
    /// HCSPARAMS3, Structural Parameters 3 (5.3.5).
    pub struct Hcsparams3(u32) {
        /// U1 Device Exit Latency, microseconds.
        U1_LATENCY: [0..8],
        /// U2 Device Exit Latency, microseconds.
        U2_LATENCY: [16..32],
    }
}

bitfield! {
    /// HCCPARAMS1, Capability Parameters 1 (5.3.6).
    pub struct Hccparams1(u32) {
        /// 64-bit Addressing Capability.
        AC64: [0],
        /// BW Negotiation Capability.
        BNC: [1],
        /// Context Size: 1 = 64-byte contexts, 0 = 32-byte (Linux `HCC_64BYTE_CONTEXT`).
        CSZ: [2],
        /// Port Power Control.
        PPC: [3],
        /// Port Indicators.
        PIND: [4],
        /// Light HC Reset Capability.
        LHRC: [5],
        /// Latency Tolerance Messaging Capability.
        LTC: [6],
        /// No Secondary SID Support.
        NSS: [7],
        /// Parse All Event Data.
        PAE: [8],
        /// Stopped - Short Packet Capability.
        SPC: [9],
        /// Stopped EDTLA Capability.
        SEC: [10],
        /// Contiguous Frame ID Capability.
        CFC: [11],
        /// Maximum Primary Stream Array Size: `2^(MAX_PSA_SIZE + 1)` entries.
        MAX_PSA_SIZE: [12..16],
        /// xHCI Extended Capabilities Pointer, in dwords from the BAR base.
        XECP: [16..32],
    }
}

bitfield! {
    /// HCCPARAMS2, Capability Parameters 2 (5.3.9), xHCI 1.1+.
    pub struct Hccparams2(u32) {
        /// U3 Entry Capability.
        U3C: [0],
        /// Configure Endpoint Command Max Exit Latency Too Large Capability.
        CMC: [1],
        /// Force Save Context Capability.
        FSC: [2],
        /// Compliance Transition Capability.
        CTC: [3],
        /// Large ESIT Payload Capability.
        LEC: [4],
        /// Configuration Information Capability.
        CIC: [5],
        /// Extended TBC Capability.
        ETC: [6],
        /// Extended TBC TRB Status Capability.
        ETC_TSC: [7],
        /// Get/Set Extended Property Capability.
        GSC: [8],
        /// Virtualization Based Trusted I/O Capability.
        VTC: [9],
    }
}

hw::regs! {
    /// Capability registers (5.3), at the start of the BAR (Linux
    /// `struct xhci_cap_regs`).
    pub map XHCI_CAP {
        /// CAPLENGTH (byte 0) and HCIVERSION (bytes 2-3) as one dword.
        HC_CAPBASE: Capbase = 0x00;
        /// Structural Parameters 1.
        HCSPARAMS1: Hcsparams1 = 0x04;
        /// Structural Parameters 2.
        HCSPARAMS2: Hcsparams2 = 0x08;
        /// Structural Parameters 3.
        HCSPARAMS3: Hcsparams3 = 0x0c;
        /// Capability Parameters 1.
        HCCPARAMS1: Hccparams1 = 0x10;
        /// Doorbell Offset; bits 1:0 reserved (Linux `DBOFF_MASK`).
        DBOFF: u32 = 0x14;
        /// Runtime Register Space Offset; bits 4:0 reserved (Linux `RTSOFF_MASK`).
        RTSOFF: u32 = 0x18;
        /// Capability Parameters 2 (xHCI 1.1+).
        HCCPARAMS2: Hccparams2 = 0x1c;
    }
}

/// Mask applied to DBOFF (bits 31:2 are the offset).
pub const DBOFF_MASK: u32 = !0x3;
/// Mask applied to RTSOFF (bits 31:5 are the offset).
pub const RTSOFF_MASK: u32 = !0x1f;

// ---------------------------------------------------------------------------
// Operational registers (5.4), offsets from the operational base (CAPLENGTH).
// ---------------------------------------------------------------------------

bitfield! {
    /// USBCMD, USB Command Register (5.4.1).
    pub struct Usbcmd(u32) {
        /// Run/Stop (Linux `CMD_RUN`).
        RS: [0],
        /// Host Controller Reset (Linux `CMD_RESET`).
        HCRST: [1],
        /// Interrupter Enable (Linux `CMD_EIE`).
        INTE: [2],
        /// Host System Error Enable (Linux `CMD_HSEIE`).
        HSEE: [3],
        /// Light Host Controller Reset (Linux `CMD_LRESET`).
        LHCRST: [7],
        /// Controller Save State.
        CSS: [8],
        /// Controller Restore State.
        CRS: [9],
        /// Enable Wrap Event (Linux `CMD_EWE`).
        EWE: [10],
        /// Enable U3 MFINDEX Stop (Linux `CMD_PM_INDEX`).
        EU3S: [11],
        /// CEM Enable.
        CME: [13],
        /// Extended TBC Enable (Linux `CMD_ETE`).
        ETE: [14],
        /// Extended TBC TRB Status Enable.
        TSC_EN: [15],
        /// VTIO Enable.
        VTIOE: [16],
    }
}

impl Usbcmd {
    /// The interrupt enables Linux clears when quiescing (`XHCI_IRQS`):
    /// INTE | HSEE | EWE.
    pub const IRQS: u32 = (1 << 2) | (1 << 3) | (1 << 10);
}

bitfield! {
    /// USBSTS, USB Status Register (5.4.2). Bits HSE, EINT, PCD, SRE are RW1C.
    pub struct Usbsts(u32) {
        /// HCHalted (Linux `STS_HALT`).
        HCH: [0],
        /// Host System Error, RW1C (Linux `STS_FATAL`).
        HSE: [2],
        /// Event Interrupt, RW1C (Linux `STS_EINT`).
        EINT: [3],
        /// Port Change Detect, RW1C (Linux `STS_PORT`).
        PCD: [4],
        /// Save State Status.
        SSS: [8],
        /// Restore State Status.
        RSS: [9],
        /// Save/Restore Error, RW1C.
        SRE: [10],
        /// Controller Not Ready (Linux `STS_CNR`).
        CNR: [11],
        /// Host Controller Error (Linux `STS_HCE`).
        HCE: [12],
    }
}

bitfield! {
    /// CRCR, Command Ring Control Register (5.4.5).
    pub struct Crcr(u64) {
        /// Ring Cycle State (Linux `CMD_RING_CYCLE`).
        RCS: [0],
        /// Command Stop (Linux `CMD_RING_PAUSE`).
        CS: [1],
        /// Command Abort (Linux `CMD_RING_ABORT`).
        CA: [2],
        /// Command Ring Running (Linux `CMD_RING_RUNNING`).
        CRR: [3],
        /// Command Ring Pointer, bits 63:6 (Linux `CMD_RING_PTR_MASK`).
        PTR: [6..64],
    }
}

impl Crcr {
    /// Mask of the Command Ring Pointer bits.
    pub const PTR_MASK: u64 = !0x3f;
}

bitfield! {
    /// The low dword of CRCR, as Linux reads it with `readl()` when polling
    /// Command Ring Running in `xhci_abort_cmd_ring` ([`CRCR_LO`]).
    pub struct CrcrLo(u32) {
        /// Ring Cycle State.
        RCS: [0],
        /// Command Stop.
        CS: [1],
        /// Command Abort.
        CA: [2],
        /// Command Ring Running.
        CRR: [3],
    }
}

bitfield! {
    /// CONFIG, Configure Register (5.4.7).
    pub struct Config(u32) {
        /// Max Device Slots Enabled (Linux `MAX_DEVS`).
        MAX_SLOTS_EN: [0..8],
        /// U3 Entry Enable (Linux `CONFIG_U3E`).
        U3E: [8],
        /// Configuration Information Enable (Linux `CONFIG_CIE`).
        CIE: [9],
    }
}

hw::regs! {
    /// Operational registers (5.4), from the operational base (BAR +
    /// CAPLENGTH; Linux `struct xhci_op_regs`), with the port register sets
    /// (5.4.8, `struct xhci_port_regs`) at 0x400.
    pub map XHCI_OP {
        /// USB Command.
        USBCMD: Usbcmd = 0x00;
        /// USB Status. Writes only acknowledge (RW1C).
        USBSTS: Usbsts = 0x04, unordered;
        /// Page Size: bit n set means a page size of `2^(n+12)` is supported.
        PAGESIZE: u32 = 0x08;
        /// Device Notification Control: bit n enables notification type n.
        DNCTRL: u32 = 0x14, unordered;
        /// Command Ring Control.
        CRCR: Crcr = 0x18;
        /// Device Context Base Address Array Pointer, 64-byte aligned.
        DCBAAP: u64 = 0x30;
        /// Configure.
        CONFIG: Config = 0x38;
        /// Port Status and Control, per root port (index = port id - 1).
        PORTSC: Portsc = 0x400, array(255, 0x10), unordered;
        /// Port Power Management Status and Control.
        PORTPMSC: u32 = 0x404, array(255, 0x10), unordered;
        /// Port Link Info.
        PORTLI: Portli = 0x408, array(255, 0x10), unordered;
        /// Port Hardware LPM Control.
        PORTHLPMC: Porthlpmc = 0x40c, array(255, 0x10), unordered;
    }
}
/// The low dword of Command Ring Control (the 32-bit `CRR` poll).
pub const CRCR_LO: Reg<CrcrLo> = Reg::new(0x18);

/// The Device Notification Control bit Linux enables: Function Wake
/// (`DEV_NOTE_FWAKE`), needed for USB 3 remote wake from U3.
pub const DNCTRL_FWAKE: u32 = 1 << 1;
/// Mask of the valid DNCTRL bits (`DEV_NOTE_MASK`).
pub const DNCTRL_MASK: u32 = 0xffff;
/// Mask of the PAGESIZE register bits that are defined (`XHCI_PAGE_SIZE_MASK`).
pub const PAGESIZE_MASK: u32 = 0xffff;

// ---------------------------------------------------------------------------
// Port register sets (5.4.8 - 5.4.11): 0x10 bytes each from operational
// offset 0x400, one per port, numbered from 1.
// ---------------------------------------------------------------------------

/// Offset of port 1's register set from the operational base.
pub const PORT_REGS_BASE: usize = 0x400;
/// Stride between port register sets.
pub const PORT_REGS_STRIDE: usize = 0x10;

bitfield! {
    /// PORTSC, Port Status and Control (5.4.8). Attributes per bit are the
    /// ones [`Portsc::neutral`] encodes.
    pub struct Portsc(u32) {
        /// Current Connect Status, RO (Linux `PORT_CONNECT`).
        CCS: [0],
        /// Port Enabled/Disabled, RW1CS (Linux `PORT_PE`). Writing 1 disables.
        PED: [1],
        /// Over-current Active, RO (Linux `PORT_OC`).
        OCA: [3],
        /// Port Reset, RW1S (Linux `PORT_RESET`).
        PR: [4],
        /// Port Link State, RWS; written only with LWS (Linux `PORT_PLS_MASK`).
        PLS: [5..9],
        /// Port Power, RWS (Linux `PORT_POWER`).
        PP: [9],
        /// Port Speed, RO: a Protocol Speed ID (Linux `DEV_SPEED_MASK`).
        SPEED: [10..14],
        /// Port Indicator Control, RWS (Linux `PORT_LED_MASK`).
        PIC: [14..16],
        /// Port Link State Write Strobe, RW (Linux `PORT_LINK_STROBE`).
        LWS: [16],
        /// Connect Status Change, RW1CS (Linux `PORT_CSC`).
        CSC: [17],
        /// Port Enabled/Disabled Change, RW1CS (Linux `PORT_PEC`).
        PEC: [18],
        /// Warm Port Reset Change, RW1CS, USB3 only (Linux `PORT_WRC`).
        WRC: [19],
        /// Over-current Change, RW1CS (Linux `PORT_OCC`).
        OCC: [20],
        /// Port Reset Change, RW1CS (Linux `PORT_RC`).
        PRC: [21],
        /// Port Link State Change, RW1CS (Linux `PORT_PLC`).
        PLC: [22],
        /// Port Config Error Change, RW1CS, USB3 only (Linux `PORT_CEC`).
        CEC: [23],
        /// Cold Attach Status, RO (Linux `PORT_CAS`).
        CAS: [24],
        /// Wake on Connect Enable, RWS (Linux `PORT_WKCONN_E`).
        WCE: [25],
        /// Wake on Disconnect Enable, RWS (Linux `PORT_WKDISC_E`).
        WDE: [26],
        /// Wake on Over-current Enable, RWS (Linux `PORT_WKOC_E`).
        WOE: [27],
        /// Device Removable, RO (Linux `PORT_DEV_REMOVE`).
        DR: [30],
        /// Warm Port Reset, RW1S, USB3 only (Linux `PORT_WR`).
        WPR: [31],
    }
}

impl Portsc {
    /// A standard or warm port reset is still active. Change latches
    /// can remain set from an earlier reset.
    #[inline]
    #[must_use]
    pub const fn resetting(self) -> bool {
        self.is_set(Self::PR) || self.is_set(Self::WPR)
    }

    /// Form a single RW1S pulse, preserving wake and power settings.
    /// A reset that is already asserted cannot be changed in flight.
    #[must_use]
    pub const fn reset_request(self, warm: bool) -> Option<Self> {
        if self.resetting() {
            return None;
        }
        let bit = if warm { Self::WPR } else { Self::PR };
        Some(self.neutral().with(bit, 1))
    }

    /// Acknowledge only reset changes seen in this snapshot. Return
    /// `None` while the port is resetting or when nothing changed.
    #[must_use]
    pub fn reset_ack(self, usb3: bool) -> Option<Self> {
        let mask = Self::PRC.mask() | if usb3 { Self::WRC.mask() } else { 0 };
        let changes = self.0 & mask;
        if self.resetting() || changes == 0 {
            return None;
        }
        Some(Self(self.neutral().0 | changes))
    }

    /// Read-only bits: CCS, OCA, Port Speed, DR (Linux `XHCI_PORT_RO`).
    pub const RO: u32 = (1 << 0) | (1 << 3) | (0xf << 10) | (1 << 30);
    /// Read/write-set bits where 0 clears and 1 sets: PLS, PP, PIC, wake
    /// enables (Linux `XHCI_PORT_RWS`).
    pub const RWS: u32 = (0xf << 5) | (1 << 9) | (0x3 << 14) | (0x7 << 25);
    /// Write-1-to-set bits: PR (Linux `XHCI_PORT_RW1S`).
    pub const RW1S: u32 = 1 << 4;
    /// Write-1-to-clear bits: PED and the seven change bits
    /// (Linux `XHCI_PORT_RW1CS`).
    pub const RW1CS: u32 = (1 << 1) | (0x7f << 17);
    /// Every change bit (Linux `PORT_CHANGE_MASK`): CSC PEC WRC OCC PRC PLC CEC.
    pub const CHANGE_MASK: u32 = 0x7f << 17;

    /// The value that, written back, leaves the port in the state it was
    /// read in: keep RO and RWS bits, zero everything whose write has a side
    /// effect. Linux `xhci_port_state_to_neutral()`; every PORTSC write in
    /// this crate starts from it so that RW1S/RW1C bits are never set by
    /// accident.
    #[inline]
    #[must_use]
    pub const fn neutral(self) -> Self {
        Self(self.0 & (Self::RO | Self::RWS))
    }

    /// Current link state.
    #[inline]
    #[must_use]
    pub fn link_state(self) -> LinkState {
        LinkState::from_bits(self.get(Self::PLS) as u8)
    }

    /// Is a device connected and the port enabled (the state in which
    /// transfers can be scheduled, spec 4.19.1.1)?
    #[inline]
    #[must_use]
    pub fn is_enabled(self) -> bool {
        self.is_set(Self::CCS) && self.is_set(Self::PED)
    }

    /// Whether a retained slot may still refer to this root device.
    /// A reconnect can finish training before software wakes. Keep
    /// CSC latched across sleep until the owner retires the old slot.
    #[must_use]
    pub fn retains_slot(self) -> bool {
        self.is_enabled()
            && !self.is_set(Self::CSC)
            && !self.is_set(Self::CAS)
            && !self.is_set(Self::PR)
            && !self.is_set(Self::WPR)
            && !self.is_set(Self::WRC)
            && !self.is_set(Self::PRC)
            && !self.is_set(Self::OCA)
    }
}

/// Port Link State values (PORTSC.PLS, spec table 5-27; Linux `XDEV_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum LinkState {
    /// U0: link active.
    U0 = 0,
    /// U1.
    U1 = 1,
    /// U2.
    U2 = 2,
    /// U3: device suspended.
    U3 = 3,
    /// Disabled.
    Disabled = 4,
    /// RxDetect (USB3: waiting for a far-end receiver).
    RxDetect = 5,
    /// Inactive (USB3 link error).
    Inactive = 6,
    /// Polling (link training in progress).
    Polling = 7,
    /// Recovery.
    Recovery = 8,
    /// Hot Reset.
    HotReset = 9,
    /// Compliance Mode.
    ComplianceMode = 10,
    /// Test Mode (USB2).
    TestMode = 11,
    /// Resume (write-only request to resume; read on USB2 during resume).
    Resume = 15,
    /// A value the specification reserves.
    Reserved(u8),
}

impl LinkState {
    /// Decode a 4-bit PLS field.
    #[inline]
    #[must_use]
    pub const fn from_bits(v: u8) -> Self {
        match v {
            0 => Self::U0,
            1 => Self::U1,
            2 => Self::U2,
            3 => Self::U3,
            4 => Self::Disabled,
            5 => Self::RxDetect,
            6 => Self::Inactive,
            7 => Self::Polling,
            8 => Self::Recovery,
            9 => Self::HotReset,
            10 => Self::ComplianceMode,
            11 => Self::TestMode,
            15 => Self::Resume,
            v => Self::Reserved(v & 0xf),
        }
    }
    /// Encode to the 4-bit PLS field.
    #[inline]
    #[must_use]
    pub const fn bits(self) -> u8 {
        match self {
            Self::U0 => 0,
            Self::U1 => 1,
            Self::U2 => 2,
            Self::U3 => 3,
            Self::Disabled => 4,
            Self::RxDetect => 5,
            Self::Inactive => 6,
            Self::Polling => 7,
            Self::Recovery => 8,
            Self::HotReset => 9,
            Self::ComplianceMode => 10,
            Self::TestMode => 11,
            Self::Resume => 15,
            Self::Reserved(v) => v,
        }
    }
}

bitfield! {
    /// PORTPMSC for a USB3 port (5.4.9.1).
    pub struct PortpmscUsb3(u32) {
        /// U1 Timeout, microseconds; 0xff = disabled... see spec.
        U1_TIMEOUT: [0..8],
        /// U2 Timeout, in 256 microsecond units.
        U2_TIMEOUT: [8..16],
        /// Force Link PM Accept.
        FLA: [16],
    }
}

bitfield! {
    /// PORTPMSC for a USB2 port (5.4.9.2).
    pub struct PortpmscUsb2(u32) {
        /// L1 Status (Linux `PORT_L1S_MASK`).
        L1S: [0..3],
        /// Remote Wake Enable (Linux `PORT_RWE`).
        RWE: [3],
        /// Best Effort Service Latency / HIRD (Linux `PORT_HIRD_MASK`).
        BESL: [4..8],
        /// L1 Device Slot (Linux `PORT_L1DS_MASK`).
        L1_DEVICE_SLOT: [8..16],
        /// Hardware LPM Enable (Linux `PORT_HLE`).
        HLE: [16],
        /// Port Test Control (Linux `PORT_TEST_MODE_SHIFT`).
        TEST_MODE: [28..32],
    }
}

bitfield! {
    /// PORTLI for a USB3 port (5.4.10.1).
    pub struct Portli(u32) {
        /// Link Error Count (Linux `PORT_LEC`).
        LEC: [0..16],
        /// Rx Lane Count (Linux `PORT_RX_LANES`).
        RLC: [16..20],
        /// Tx Lane Count (Linux `PORT_TX_LANES`).
        TLC: [20..24],
    }
}

bitfield! {
    /// PORTHLPMC for a USB2 port (5.4.11.2).
    pub struct Porthlpmc(u32) {
        /// Host Initiated Resume Duration Mode (Linux `PORT_HIRDM`).
        HIRDM: [0..2],
        /// L1 Timeout, 128 microsecond units (Linux `PORT_L1_TIMEOUT`).
        L1_TIMEOUT: [2..10],
        /// Best Effort Service Latency Deep (Linux `PORT_BESLD`).
        BESLD: [10..14],
    }
}

/// Register set of one root hub port, as a window over the operational
/// registers. Build it with [`port_regs`].
#[derive(Debug, Clone, Copy)]
pub struct PortRegs;

impl PortRegs {
    /// Port Status and Control.
    pub const PORTSC: Reg<Portsc> = Reg::new(0x0);
    /// Port Power Management Status and Control (protocol-specific layout).
    pub const PORTPMSC: Reg<u32> = Reg::new(0x4);
    /// Port Link Info.
    pub const PORTLI: Reg<Portli> = Reg::new(0x8);
    /// Port Hardware LPM Control.
    pub const PORTHLPMC: Reg<Porthlpmc> = Reg::new(0xc);
}

/// Byte offset of port `port_id` (1-based, as in Port Status Change Events
/// and the slot context's Root Hub Port Number) from the operational base.
#[inline]
#[must_use]
pub const fn port_regs_offset(port_id: u8) -> usize {
    PORT_REGS_BASE + (port_id as usize - 1) * PORT_REGS_STRIDE
}

/// A window on port `port_id`'s register set.
#[inline]
pub fn port_regs<M: Mmio>(op: &M, port_id: u8) -> Window<&M> {
    op.window(port_regs_offset(port_id))
}

// ---------------------------------------------------------------------------
// Runtime registers (5.5), offsets from the runtime base (RTSOFF).
// ---------------------------------------------------------------------------

hw::regs! {
    /// Runtime registers (5.5), from the runtime base (RTSOFF; Linux
    /// `struct xhci_run_regs`), with the interrupter register sets (5.5.2,
    /// `struct xhci_intr_reg`) from 0x20.
    pub map XHCI_RT {
        /// Microframe Index, bits 13:0.
        MFINDEX: u32 = 0x00;
        /// Interrupter Management, per interrupter.
        IMAN: Iman = 0x20, array(1024, 0x20), unordered;
        /// Interrupter Moderation.
        IMOD: Imod = 0x24, array(1024, 0x20), unordered;
        /// Event Ring Segment Table Size.
        ERSTSZ: u32 = 0x28, array(1024, 0x20);
        /// Event Ring Segment Table Base Address.
        ERSTBA: u64 = 0x30, array(1024, 0x20);
        /// Event Ring Dequeue Pointer. `unordered`: it hands the controller
        /// back event ring space it wrote, never memory the CPU wrote, so no
        /// write fence need precede it (the CPU's reads of those events are
        /// done by then: `Interrupter` updates it after consuming them).
        ERDP: Erdp = 0x38, array(1024, 0x20), unordered;
    }
}
/// Offset of interrupter register set 0 from the runtime base.
pub const IR_SET_BASE: usize = 0x20;
/// Stride between interrupter register sets.
pub const IR_SET_STRIDE: usize = 0x20;

bitfield! {
    /// IMAN, Interrupter Management (5.5.2.1).
    pub struct Iman(u32) {
        /// Interrupt Pending, RW1C (Linux `IMAN_IP`).
        IP: [0],
        /// Interrupt Enable (Linux `IMAN_IE`).
        IE: [1],
    }
}

bitfield! {
    /// IMOD, Interrupter Moderation (5.5.2.2).
    pub struct Imod(u32) {
        /// Interrupt Moderation Interval, 250 ns units (Linux `IMODI_MASK`).
        IMODI: [0..16],
        /// Interrupt Moderation Counter (Linux `IMODC_MASK`).
        IMODC: [16..32],
    }
}

bitfield! {
    /// ERDP, Event Ring Dequeue Pointer (5.5.2.3.3).
    pub struct Erdp(u64) {
        /// Dequeue ERST Segment Index (Linux `ERST_DESI_MASK`).
        DESI: [0..3],
        /// Event Handler Busy, RW1C (Linux `ERST_EHB`).
        EHB: [3],
        /// Dequeue pointer, bits 63:4 (Linux `ERST_PTR_MASK`).
        PTR: [4..64],
    }
}

impl Erdp {
    /// Mask of the pointer bits.
    pub const PTR_MASK: u64 = !0xf;
}

/// One interrupter's register set, as a window over the runtime registers.
/// Build it with [`interrupter_regs`].
#[derive(Debug, Clone, Copy)]
pub struct InterrupterRegs;

impl InterrupterRegs {
    /// Interrupter Management.
    pub const IMAN: Reg<Iman> = Reg::new(0x00);
    /// Interrupter Moderation.
    pub const IMOD: Reg<Imod> = Reg::new(0x04);
    /// Event Ring Segment Table Size, bits 15:0 (Linux `ERST_SIZE_MASK`).
    pub const ERSTSZ: Reg<u32> = Reg::new(0x08);
    /// Event Ring Segment Table Base Address, 64-byte aligned.
    pub const ERSTBA: Reg<u64> = Reg::new(0x10);
    /// Event Ring Dequeue Pointer.
    pub const ERDP: Reg<Erdp> = Reg::new(0x18);
    /// Mask of the ERSTSZ count bits.
    pub const ERSTSZ_MASK: u32 = 0xffff;
    /// Mask of the ERSTBA address bits (Linux `ERST_BASE_ADDRESS_MASK`).
    pub const ERSTBA_MASK: u64 = !0x3f;
}

/// Byte offset of interrupter `n`'s register set from the runtime base.
#[inline]
#[must_use]
pub const fn interrupter_regs_offset(n: u16) -> usize {
    IR_SET_BASE + n as usize * IR_SET_STRIDE
}

/// A window on interrupter `n`'s register set.
#[inline]
pub fn interrupter_regs<M: Mmio>(rt: &M, n: u16) -> Window<&M> {
    rt.window(interrupter_regs_offset(n))
}

// ---------------------------------------------------------------------------
// Doorbell registers (5.6), offsets from the doorbell base (DBOFF).
// ---------------------------------------------------------------------------

bitfield! {
    /// A doorbell register value.
    pub struct Doorbell(u32) {
        /// DB Target: 0 = command ring (host doorbell), 1..=31 = endpoint
        /// DCI (Linux `DB_VALUE(ep_index, stream)` is `ep_index + 1`).
        TARGET: [0..8],
        /// DB Stream ID.
        STREAM_ID: [16..32],
    }
}

impl Doorbell {
    /// The value written to doorbell 0 to ring the command ring
    /// (Linux `DB_VALUE_HOST`).
    pub const HOST: Self = Self(0);

    /// The value ringing endpoint `dci` (1..=31) with `stream_id`.
    #[inline]
    #[must_use]
    pub const fn endpoint(dci: u8, stream_id: u16) -> Self {
        Self(dci as u32 | ((stream_id as u32) << 16))
    }
}

/// Byte offset of doorbell `slot` (0 = host controller) from the doorbell base.
#[inline]
#[must_use]
pub const fn doorbell_offset(slot: u8) -> usize {
    slot as usize * 4
}

/// Doorbell register for `slot`.
#[inline]
#[must_use]
pub const fn doorbell_reg(slot: u8) -> Reg<Doorbell> {
    Reg::new(doorbell_offset(slot))
}

hw::regs! {
    /// The doorbell array (5.6), from the doorbell base (DBOFF): doorbell 0
    /// is the host controller's (the command ring), doorbell n slot n's.
    /// A write publishes rings to the controller.
    pub map XHCI_DB {
        /// Doorbell register.
        DB: Doorbell = 0x00, array(256, 4);
    }
}

// ---------------------------------------------------------------------------
// Extended capabilities (7), found from HCCPARAMS1.XECP.
// ---------------------------------------------------------------------------

bitfield! {
    /// The first dword of every extended capability (7.1).
    pub struct ExtCapHeader(u32) {
        /// Capability ID (Linux `XHCI_EXT_CAPS_ID`).
        ID: [0..8],
        /// Next Capability Pointer, in dwords, relative (Linux `XHCI_EXT_CAPS_NEXT`).
        NEXT: [8..16],
        /// Capability-specific.
        VALUE: [16..32],
    }
}

/// Extended capability IDs (table 7-2; Linux `XHCI_EXT_CAPS_*`).
pub mod ext_cap_id {
    /// USB Legacy Support.
    pub const LEGACY: u32 = 1;
    /// Supported Protocol.
    pub const PROTOCOL: u32 = 2;
    /// Extended Power Management.
    pub const PM: u32 = 3;
    /// I/O Virtualization.
    pub const VIRT: u32 = 4;
    /// Message Interrupt.
    pub const MSI: u32 = 5;
    /// Local Memory.
    pub const LOCAL_MEM: u32 = 6;
    /// USB Debug Capability.
    pub const DEBUG: u32 = 10;
    /// Extended Message Interrupt.
    pub const MSIX: u32 = 17;
}

/// Linux caps the walk at 50 capabilities (`XHCI_MAX_EXT_CAPS`) to survive
/// a controller with a looping list.
pub const MAX_EXT_CAPS: usize = 50;

bitfield! {
    /// USBLEGSUP, USB Legacy Support Capability (7.1.1).
    pub struct Usblegsup(u32) {
        /// Capability ID.
        ID: [0..8],
        /// Next pointer.
        NEXT: [8..16],
        /// HC BIOS Owned Semaphore (Linux `XHCI_HC_BIOS_OWNED`).
        HC_BIOS_OWNED: [16],
        /// HC OS Owned Semaphore (Linux `XHCI_HC_OS_OWNED`).
        HC_OS_OWNED: [24],
    }
}

/// USBLEGCTLSTS, USB Legacy Support Control/Status (7.1.2), at +4 from
/// USBLEGSUP (Linux `XHCI_LEGACY_CONTROL_OFFSET`).
pub const USBLEGCTLSTS_OFFSET: usize = 0x04;
/// Bits of USBLEGCTLSTS to preserve when disabling SMIs: 3:1, 12:5, 19:17
/// (Linux `XHCI_LEGACY_DISABLE_SMI`). Everything else (the SMI enables) is
/// written as zero.
pub const USBLEGCTLSTS_DISABLE_SMI: u32 = (0x7 << 1) + (0xff << 5) + (0x7 << 17);
/// The RW1C SMI event bits 31:29 (Linux `XHCI_LEGACY_SMI_EVENTS`).
pub const USBLEGCTLSTS_SMI_EVENTS: u32 = 0x7 << 29;

/// Intel chipset port routing in the xHC's PCI configuration space
/// (Linux `pci-quirks.c`, `usb_enable_intel_xhci_ports()`): Panther Point
/// and later share ports between EHCI and xHCI.
pub mod intel_ports {
    /// `USB_INTEL_XUSB2PR`: xHC USB 2.0 Port Routing (1 = port on xHCI).
    pub const USB_INTEL_XUSB2PR: u16 = 0xD0;
    /// `USB_INTEL_USB2PRM`: which USB 2.0 ports the OS may route.
    pub const USB_INTEL_USB2PRM: u16 = 0xD4;
    /// `USB_INTEL_USB3_PSSEN`: USB 3.0 SuperSpeed termination enables.
    pub const USB_INTEL_USB3_PSSEN: u16 = 0xD8;
    /// `USB_INTEL_USB3PRM`: which SuperSpeed terminations the OS may enable.
    pub const USB_INTEL_USB3PRM: u16 = 0xDC;
}

/// The ASMedia ASM1042A indirect register write through PCI configuration
/// space (Linux `pci-quirks.c`, `usb_asmedia_modifyflowcontrol()`).
pub mod asmedia {
    /// `ASMT_DATA_WRITE0_REG`: command (or data) dword.
    pub const ASMT_DATA_WRITE0_REG: u16 = 0xF8;
    /// `ASMT_DATA_WRITE1_REG`: address (or pseudo data) dword.
    pub const ASMT_DATA_WRITE1_REG: u16 = 0xFC;
    /// `ASMT_CONTROL_REG`: the byte whose write bit starts a transfer and
    /// stays set while it is in progress.
    pub const ASMT_CONTROL_REG: u16 = 0xE0;
    /// `ASMT_CONTROL_WRITE_BIT`.
    pub const ASMT_CONTROL_WRITE_BIT: u8 = 0x02;
    /// `ASMT_WRITEREG_CMD`: "write register" command.
    pub const ASMT_WRITEREG_CMD: u32 = 0x10423;
    /// `ASMT_FLOWCTL_ADDR`: the internal flow-control register.
    pub const ASMT_FLOWCTL_ADDR: u32 = 0xFA30;
    /// `ASMT_FLOWCTL_DATA`: the value Linux writes there.
    pub const ASMT_FLOWCTL_DATA: u32 = 0xBA;
    /// `ASMT_PSEUDO_DATA`.
    pub const ASMT_PSEUDO_DATA: u32 = 0;
}

bitfield! {
    /// Supported Protocol Capability, dword 0 (7.2).
    pub struct ProtocolCap0(u32) {
        /// Capability ID (2).
        ID: [0..8],
        /// Next pointer.
        NEXT: [8..16],
        /// Minor Revision, BCD (Linux `XHCI_EXT_PORT_MINOR`).
        MINOR: [16..24],
        /// Major Revision, BCD: 2 or 3 (Linux `XHCI_EXT_PORT_MAJOR`).
        MAJOR: [24..32],
    }
}

bitfield! {
    /// Supported Protocol Capability, dword 2 (7.2).
    pub struct ProtocolCap2(u32) {
        /// Compatible Port Offset, 1-based (Linux `XHCI_EXT_PORT_OFF`).
        PORT_OFFSET: [0..8],
        /// Compatible Port Count (Linux `XHCI_EXT_PORT_COUNT`).
        PORT_COUNT: [8..16],
        /// Protocol Defined bits; for USB2 they hold HSO, IHI, HLC, BLC.
        PROTOCOL_DEFINED: [16..28],
        /// Protocol Speed ID Count (Linux `XHCI_EXT_PORT_PSIC`).
        PSIC: [28..32],
    }
}

impl ProtocolCap2 {
    /// USB2: Hardware LMP Capability (Linux `XHCI_HLC`).
    pub const HLC: u32 = 1 << 19;
    /// USB2: BESL LPM Capability (Linux `XHCI_BLC`).
    pub const BLC: u32 = 1 << 20;
    /// USB2 (xHCI 0.96): Link Power Management (Linux `XHCI_L1C`).
    pub const L1C: u32 = 1 << 16;
}

bitfield! {
    /// A Protocol Speed ID dword (7.2.1).
    pub struct Psi(u32) {
        /// Protocol Speed ID Value, the value PORTSC.Port Speed reports.
        PSIV: [0..4],
        /// Protocol Speed ID Exponent: bit rate unit, 10^(3*PSIE) b/s.
        PSIE: [4..6],
        /// PSI Type: 0 symmetric, 2 asymmetric Rx, 3 asymmetric Tx.
        PLT: [6..8],
        /// PSI Full-duplex.
        PFD: [8],
        /// Link Protocol (USB3.1+): 0 SuperSpeed, 1 SuperSpeedPlus.
        LP: [14..16],
        /// Protocol Speed ID Mantissa.
        PSIM: [16..32],
    }
}

impl Psi {
    /// Bit rate in bits per second this entry describes.
    #[inline]
    #[must_use]
    pub fn bits_per_second(self) -> u64 {
        let mantissa = u64::from(self.get(Self::PSIM));
        let exp = self.get(Self::PSIE);
        mantissa * 1000u64.pow(exp)
    }
}

/// Walk the extended capability list.
///
/// Yields `(byte offset, header)` for every capability, stopping at a zero
/// next pointer, an all-ones read (controller gone), or
/// [`MAX_EXT_CAPS`] entries. Linux `xhci_find_next_ext_cap()`.
#[derive(Debug, Clone)]
pub struct ExtCaps<'a, M> {
    mmio: &'a M,
    next: usize,
    seen: usize,
}

impl<'a, M: Mmio> ExtCaps<'a, M> {
    /// Start walking from `HCCPARAMS1.XECP` (a dword offset).
    pub fn new(mmio: &'a M, hccparams1: Hccparams1) -> Self {
        Self {
            mmio,
            next: (hccparams1.get(Hccparams1::XECP) as usize) << 2,
            seen: 0,
        }
    }

    /// Byte offset of the first capability with `id`, if any.
    pub fn find(mmio: &'a M, hccparams1: Hccparams1, id: u32) -> Option<usize> {
        Self::new(mmio, hccparams1)
            .find(|(_, h)| h.get(ExtCapHeader::ID) == id)
            .map(|(off, _)| off)
    }
}

impl<M: Mmio> Iterator for ExtCaps<'_, M> {
    type Item = (usize, ExtCapHeader);

    fn next(&mut self) -> Option<Self::Item> {
        if self.next == 0 || self.seen >= MAX_EXT_CAPS {
            return None;
        }
        let off = self.next;
        let header = ExtCapHeader(self.mmio.read32(off));
        if header.0 == u32::MAX {
            self.next = 0;
            return None;
        }
        self.seen += 1;
        let step = header.get(ExtCapHeader::NEXT) as usize;
        self.next = if step == 0 { 0 } else { off + (step << 2) };
        Some((off, header))
    }
}

// ---------------------------------------------------------------------------
// Parsed capabilities.
// ---------------------------------------------------------------------------

/// Everything the capability registers say, read once at probe time
/// (Linux `xhci_gen_setup()` caches `hcs_params*`/`hcc_params*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capabilities {
    /// CAPLENGTH: operational register base.
    pub caplength: u8,
    /// HCIVERSION, BCD.
    pub hci_version: u16,
    /// HCSPARAMS1.
    pub hcsparams1: Hcsparams1,
    /// HCSPARAMS2.
    pub hcsparams2: Hcsparams2,
    /// HCSPARAMS3.
    pub hcsparams3: Hcsparams3,
    /// HCCPARAMS1.
    pub hccparams1: Hccparams1,
    /// HCCPARAMS2, zero on controllers older than 1.1 (Linux only reads it
    /// when `hci_version > 0x100`).
    pub hccparams2: Hccparams2,
    /// DBOFF with the reserved bits masked: doorbell array base.
    pub dboff: u32,
    /// RTSOFF with the reserved bits masked: runtime register base.
    pub rtsoff: u32,
}

impl Capabilities {
    /// Read and parse the capability registers. Returns `None` if any
    /// register reads as all ones (controller not accessible).
    ///
    /// Register read order matches Linux `xhci_gen_setup()`: HC_CAPBASE,
    /// RTSOFF, HCSPARAMS1, HCSPARAMS2, HCSPARAMS3, HCCPARAMS1, [HCCPARAMS2].
    /// DBOFF is read later in `xhci_set_doorbell_ptr()`; we read it here
    /// because the layout is fixed for the life of the controller.
    pub fn read<M: Mmio>(mmio: &M) -> Option<Self> {
        let capbase = mmio.read(HC_CAPBASE);
        if capbase.0 == u32::MAX {
            return None;
        }
        let rtsoff = mmio.read(RTSOFF);
        let hcsparams1 = mmio.read(HCSPARAMS1);
        let hcsparams2 = mmio.read(HCSPARAMS2);
        let hcsparams3 = mmio.read(HCSPARAMS3);
        let hci_version = capbase.get(Capbase::HCIVERSION) as u16;
        let hccparams1 = mmio.read(HCCPARAMS1);
        let hccparams2 = if hci_version > 0x100 {
            mmio.read(HCCPARAMS2)
        } else {
            Hccparams2(0)
        };
        let dboff = mmio.read(DBOFF);
        // A removed device can otherwise manufacture an out-of-BAR
        // doorbell array or extended capability list before the first
        // status check. Check the unmasked values.
        if [
            rtsoff,
            hcsparams1.0,
            hcsparams2.0,
            hcsparams3.0,
            hccparams1.0,
            hccparams2.0,
            dboff,
        ]
        .contains(&u32::MAX)
        {
            return None;
        }
        Some(Self {
            caplength: capbase.get(Capbase::CAPLENGTH) as u8,
            hci_version,
            hcsparams1,
            hcsparams2,
            hcsparams3,
            hccparams1,
            hccparams2,
            dboff: dboff & DBOFF_MASK,
            rtsoff: rtsoff & RTSOFF_MASK,
        })
    }

    /// Number of device slots the controller supports (1..=255).
    #[inline]
    #[must_use]
    pub fn max_slots(&self) -> u8 {
        self.hcsparams1.get(Hcsparams1::MAX_SLOTS) as u8
    }
    /// Number of interrupters.
    #[inline]
    #[must_use]
    pub fn max_interrupters(&self) -> u16 {
        self.hcsparams1.get(Hcsparams1::MAX_INTRS) as u16
    }
    /// Number of root hub ports.
    #[inline]
    #[must_use]
    pub fn max_ports(&self) -> u8 {
        self.hcsparams1.get(Hcsparams1::MAX_PORTS) as u8
    }
    /// Maximum number of Event Ring Segment Table entries, `2^ERST_MAX`.
    #[inline]
    #[must_use]
    pub fn erst_max_entries(&self) -> u32 {
        1 << self.hcsparams2.get(Hcsparams2::ERST_MAX)
    }
    /// Number of scratchpad buffers the controller requires
    /// (Linux `HCS_MAX_SCRATCHPAD`).
    #[inline]
    #[must_use]
    pub fn max_scratchpad_buffers(&self) -> u32 {
        (self.hcsparams2.get(Hcsparams2::MAX_SP_HI) << 5)
            | self.hcsparams2.get(Hcsparams2::MAX_SP_LO)
    }
    /// 64-bit addressing capability (AC64). Callers with the
    /// `NO_64BIT_SUPPORT` quirk must treat this as false.
    #[inline]
    #[must_use]
    pub fn ac64(&self) -> bool {
        self.hccparams1.is_set(Hccparams1::AC64)
    }
    /// Device and input context element size.
    #[inline]
    #[must_use]
    pub fn context_size(&self) -> crate::wire::ContextSize {
        if self.hccparams1.is_set(Hccparams1::CSZ) {
            crate::wire::ContextSize::Bytes64
        } else {
            crate::wire::ContextSize::Bytes32
        }
    }
    /// Port Power Control: does PORTSC.PP do anything?
    #[inline]
    #[must_use]
    pub fn port_power_control(&self) -> bool {
        self.hccparams1.is_set(Hccparams1::PPC)
    }
    /// Maximum Primary Stream Array size, `2^(MaxPSASize + 1)`
    /// (Linux `GET_MAX_PSA_SIZE`).
    #[inline]
    #[must_use]
    pub fn max_psa_size(&self) -> u32 {
        1 << (self.hccparams1.get(Hccparams1::MAX_PSA_SIZE) + 1)
    }
    /// Byte offset of the operational registers.
    #[inline]
    #[must_use]
    pub fn op_base(&self) -> usize {
        self.caplength as usize
    }
    /// Byte offset of the runtime registers.
    #[inline]
    #[must_use]
    pub fn rt_base(&self) -> usize {
        self.rtsoff as usize
    }
    /// Byte offset of the doorbell array.
    #[inline]
    #[must_use]
    pub fn db_base(&self) -> usize {
        self.dboff as usize
    }
}

// ---------------------------------------------------------------------------
// Port protocol map.
// ---------------------------------------------------------------------------

/// Largest PSIC (4 bits).
pub const MAX_PSI: usize = 15;
/// Number of Supported Protocol capabilities we keep. Real controllers have
/// two to four (USB2, USB3, sometimes split by connector type).
pub const MAX_PROTOCOL_CAPS: usize = 8;

/// One Supported Protocol Capability (7.2), parsed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ProtocolCap {
    /// Major revision: 2 (USB 2.x) or 3 (USB 3.x).
    pub major: u8,
    /// Minor revision, BCD, after the Linux fix-up for hosts reporting a
    /// sub-minor digit (`xhci_add_in_port`: 0x01..0x09 become 0x10..0x90).
    pub minor: u8,
    /// Name string, normally `"USB "`.
    pub name: u32,
    /// First port (1-based) this capability describes.
    pub port_offset: u8,
    /// Number of consecutive ports it describes.
    pub port_count: u8,
    /// Dword 2 raw value, for the protocol-defined bits (HLC, BLC, ...).
    pub dword2: ProtocolCap2,
    /// Protocol Slot Type (dword 3 bits 4:0), used in Enable Slot.
    pub slot_type: u8,
    /// Number of valid entries in `psi`.
    pub psic: u8,
    /// Protocol Speed ID dwords.
    pub psi: [Psi; MAX_PSI],
}

impl ProtocolCap {
    /// Parse the capability at `offset`. `zhaoxin` applies the
    /// `XHCI_ZHAOXIN_HOST` minor-revision correction from `xhci_add_in_port`.
    pub fn read<M: Mmio>(mmio: &M, offset: usize, zhaoxin: bool) -> Self {
        let d0 = ProtocolCap0(mmio.read32(offset));
        let name = mmio.read32(offset + 4);
        let d2 = ProtocolCap2(mmio.read32(offset + 8));
        let d3 = mmio.read32(offset + 12);
        let major = d0.get(ProtocolCap0::MAJOR) as u8;
        let mut minor = d0.get(ProtocolCap0::MINOR) as u8;
        if major == 3 && minor > 0x00 && minor < 0x10 {
            // Some hosts put the sub-minor digit in the minor field
            // (0x02 for bcdUSB 0x320).
            minor <<= 4;
        }
        // Do not follow a bogus PSI array after surprise removal.
        let psic = if d2.0 == u32::MAX {
            0
        } else {
            (d2.get(ProtocolCap2::PSIC) as usize).min(MAX_PSI)
        };
        let mut psi = [Psi(0); MAX_PSI];
        let mut gen2_seen = false;
        for (i, slot) in psi.iter_mut().take(psic).enumerate() {
            *slot = Psi(mmio.read32(offset + 16 + i * 4));
            if slot.get(Psi::PSIV) >= 5 {
                gen2_seen = true;
            }
        }
        if zhaoxin && major == 3 && !gen2_seen {
            // Zhaoxin hosts follow the USB 3.1 capability layout but only
            // support Gen1: report them as 3.0 unless a Gen2 PSI exists.
            minor = 0;
        }
        Self {
            major,
            minor,
            name,
            port_offset: d2.get(ProtocolCap2::PORT_OFFSET) as u8,
            port_count: d2.get(ProtocolCap2::PORT_COUNT) as u8,
            dword2: d2,
            slot_type: (d3 & 0x1f) as u8,
            psic: psic as u8,
            psi,
        }
    }

    /// Does this capability describe root hub port `port_id` (1-based)?
    #[inline]
    #[must_use]
    pub fn covers(&self, port_id: u8) -> bool {
        port_id >= self.port_offset
            && (port_id as u16) < self.port_offset as u16 + self.port_count as u16
    }

    /// Decode a PORTSC Port Speed value using this capability's PSI table,
    /// or the default PSIV assignments (spec 7.2.2.1.1 table 7-13) when the
    /// capability has none.
    #[must_use]
    pub fn speed(&self, psiv: u8) -> Speed {
        if self.psic == 0 {
            return Speed::from_default_psiv(psiv);
        }
        self.psi[..self.psic as usize]
            .iter()
            .find(|p| p.get(Psi::PSIV) as u8 == psiv)
            .map_or(Speed::Undefined, |p| {
                Speed::from_bit_rate(p.bits_per_second())
            })
    }

    /// USB2 hardware LPM capability (Linux `xhci->hw_lpm_support` is set
    /// when a USB2 protocol cap on a 1.0+ host has HLC).
    #[inline]
    #[must_use]
    pub fn hardware_lpm(&self) -> bool {
        self.major != 3 && self.dword2.0 & ProtocolCap2::HLC != 0
    }
}

/// Device speed classes (USB speed; Linux `USB_SPEED_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Speed {
    /// The port has not completed a reset yet, or the PSIV is unknown.
    Undefined,
    /// 1.5 Mb/s.
    Low,
    /// 12 Mb/s.
    Full,
    /// 480 Mb/s.
    High,
    /// 5 Gb/s (USB 3.0 Gen1).
    Super,
    /// 10 Gb/s or more (USB 3.1+ Gen2, Gen2x2).
    SuperPlus,
}

impl Speed {
    /// Default Protocol Speed ID assignments (spec table 7-13; Linux
    /// `XDEV_FS`..`XDEV_SSP`): 1 FS, 2 LS, 3 HS, 4 SS, 5 SSP.
    #[inline]
    #[must_use]
    pub const fn from_default_psiv(psiv: u8) -> Self {
        match psiv {
            1 => Self::Full,
            2 => Self::Low,
            3 => Self::High,
            4 => Self::Super,
            5 => Self::SuperPlus,
            _ => Self::Undefined,
        }
    }

    /// The PSIV this speed has under the default assignments; what the slot
    /// context's Speed field carries (Linux `SLOT_SPEED_*`).
    #[inline]
    #[must_use]
    pub const fn default_psiv(self) -> u8 {
        match self {
            Self::Undefined => 0,
            Self::Full => 1,
            Self::Low => 2,
            Self::High => 3,
            Self::Super => 4,
            Self::SuperPlus => 5,
        }
    }

    /// Classify a bit rate from a PSI entry.
    #[inline]
    #[must_use]
    pub const fn from_bit_rate(bps: u64) -> Self {
        match bps {
            0 => Self::Undefined,
            1..=1_500_000 => Self::Low,
            1_500_001..=12_000_000 => Self::Full,
            12_000_001..=480_000_000 => Self::High,
            480_000_001..=5_000_000_000 => Self::Super,
            _ => Self::SuperPlus,
        }
    }

    /// Max packet size the default control endpoint has before the device
    /// descriptor is read (Linux `xhci_setup_addressable_virt_dev`: SSP/SS
    /// 512, HS 64, FS 64 as a guess, LS 8). FS devices may turn out to use
    /// 8, 16, 32 or 64 and need an Evaluate Context afterwards.
    #[inline]
    #[must_use]
    pub const fn ep0_max_packet(self) -> u16 {
        match self {
            Self::Super | Self::SuperPlus => 512,
            Self::High | Self::Full => 64,
            Self::Low => 8,
            Self::Undefined => 0,
        }
    }

    /// USB 3.x speeds.
    #[inline]
    #[must_use]
    pub const fn is_superspeed(self) -> bool {
        matches!(self, Self::Super | Self::SuperPlus)
    }
}

/// The controller's root hub ports and the protocols they speak, built
/// from the Supported Protocol capabilities (Linux `xhci_setup_port_arrays`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortMap {
    caps: [ProtocolCap; MAX_PROTOCOL_CAPS],
    len: u8,
    /// Byte offset of the USB Legacy Support capability, if present.
    pub legacy_offset: Option<usize>,
}

impl PortMap {
    /// Walk the extended capabilities, keeping protocol capabilities that
    /// describe ports within `1..=max_ports` (Linux `xhci_add_in_port`
    /// drops ones with a zero offset or a range past MaxPorts).
    pub fn read<M: Mmio>(mmio: &M, caps: &Capabilities, zhaoxin: bool) -> Self {
        const EMPTY: ProtocolCap = ProtocolCap {
            major: 0,
            minor: 0,
            name: 0,
            port_offset: 0,
            port_count: 0,
            dword2: ProtocolCap2(0),
            slot_type: 0,
            psic: 0,
            psi: [Psi(0); MAX_PSI],
        };
        let mut map = Self {
            caps: [EMPTY; MAX_PROTOCOL_CAPS],
            len: 0,
            legacy_offset: None,
        };
        let max_ports = u16::from(caps.max_ports());
        for (off, header) in ExtCaps::new(mmio, caps.hccparams1) {
            match header.get(ExtCapHeader::ID) {
                ext_cap_id::LEGACY => {
                    if map.legacy_offset.is_none() {
                        map.legacy_offset = Some(off);
                    }
                }
                ext_cap_id::PROTOCOL => {
                    let cap = ProtocolCap::read(mmio, off, zhaoxin);
                    let last = u16::from(cap.port_offset) + u16::from(cap.port_count);
                    let valid = (cap.major == 2 || cap.major == 3)
                        && cap.port_offset != 0
                        && cap.port_count != 0
                        && last - 1 <= max_ports;
                    if valid && (map.len as usize) < MAX_PROTOCOL_CAPS {
                        map.caps[map.len as usize] = cap;
                        map.len += 1;
                    }
                }
                _ => {}
            }
        }
        map
    }

    /// The protocol capabilities, in list order.
    #[inline]
    #[must_use]
    pub fn caps(&self) -> &[ProtocolCap] {
        &self.caps[..self.len as usize]
    }

    /// The capability describing root hub port `port_id` (1-based). The
    /// first match wins, as in Linux (duplicates are ignored).
    #[inline]
    #[must_use]
    pub fn protocol(&self, port_id: u8) -> Option<&ProtocolCap> {
        self.caps().iter().find(|c| c.covers(port_id))
    }

    /// Is `port_id` a USB 3.x port?
    #[inline]
    #[must_use]
    pub fn is_usb3(&self, port_id: u8) -> bool {
        self.protocol(port_id).is_some_and(|c| c.major == 3)
    }

    /// The Protocol Slot Type to use in Enable Slot for a device on
    /// `port_id` (dword 3 of its Supported Protocol capability; 0 for USB).
    #[inline]
    #[must_use]
    pub fn slot_type(&self, port_id: u8) -> u8 {
        self.protocol(port_id).map_or(0, |c| c.slot_type)
    }

    /// Decode the speed a port reports in PORTSC.
    #[inline]
    #[must_use]
    pub fn port_speed(&self, port_id: u8, portsc: Portsc) -> Speed {
        let psiv = portsc.get(Portsc::SPEED) as u8;
        self.protocol(port_id)
            .map_or(Speed::from_default_psiv(psiv), |c| c.speed(psiv))
    }

    /// Number of USB2 and USB3 ports described.
    #[must_use]
    pub fn port_counts(&self) -> (u8, u8) {
        let mut usb2 = 0u8;
        let mut usb3 = 0u8;
        for c in self.caps() {
            if c.major == 3 {
                usb3 = usb3.saturating_add(c.port_count);
            } else {
                usb2 = usb2.saturating_add(c.port_count);
            }
        }
        (usb2, usb3)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn neutral_keeps_only_ro_and_rws() {
        let v = Portsc(u32::MAX).neutral();
        assert_eq!(v.0, Portsc::RO | Portsc::RWS);
        assert!(!v.is_set(Portsc::PR));
        assert!(!v.is_set(Portsc::CSC));
        assert!(!v.is_set(Portsc::PED));
        assert!(v.is_set(Portsc::PP));
        assert!(v.is_set(Portsc::CCS));
    }

    #[test]
    fn link_state_roundtrip() {
        for v in 0u8..16 {
            assert_eq!(LinkState::from_bits(v).bits(), v);
        }
    }

    #[test]
    fn default_speeds() {
        assert_eq!(Speed::from_default_psiv(4), Speed::Super);
        assert_eq!(Speed::Super.default_psiv(), 4);
        assert_eq!(Speed::from_bit_rate(5_000_000_000), Speed::Super);
        assert_eq!(Speed::from_bit_rate(10_000_000_000), Speed::SuperPlus);
        assert_eq!(Speed::from_bit_rate(480_000_000), Speed::High);
        assert_eq!(Speed::from_bit_rate(12_000_000), Speed::Full);
        assert_eq!(Speed::from_bit_rate(1_500_000), Speed::Low);
        assert_eq!(Speed::High.ep0_max_packet(), 64);
        assert_eq!(Speed::Super.ep0_max_packet(), 512);
        assert_eq!(Speed::Low.ep0_max_packet(), 8);
    }

    #[test]
    fn psi_bit_rate() {
        // 5 Gb/s: PSIM = 5, PSIE = 3.
        let p = Psi(0)
            .with(Psi::PSIM, 5)
            .with(Psi::PSIE, 3)
            .with(Psi::PSIV, 4);
        assert_eq!(p.bits_per_second(), 5_000_000_000);
        // 480 Mb/s: PSIM = 480, PSIE = 2.
        let p = Psi(0).with(Psi::PSIM, 480).with(Psi::PSIE, 2);
        assert_eq!(p.bits_per_second(), 480_000_000);
    }

    #[test]
    fn doorbell_values() {
        assert_eq!(Doorbell::HOST.0, 0);
        assert_eq!(Doorbell::endpoint(1, 0).0, 1);
        assert_eq!(Doorbell::endpoint(3, 7).0, 3 | (7 << 16));
        assert_eq!(doorbell_offset(5), 20);
        assert_eq!(port_regs_offset(1), 0x400);
        assert_eq!(port_regs_offset(3), 0x420);
        assert_eq!(interrupter_regs_offset(0), 0x20);
        assert_eq!(interrupter_regs_offset(2), 0x60);
    }
}
