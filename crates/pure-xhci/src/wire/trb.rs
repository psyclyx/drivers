//! Transfer Request Blocks (spec 6.4; Linux `union xhci_trb` and the
//! `TRB_*` macros in `xhci.h`).
//!
//! A TRB is 16 bytes: a 64-bit parameter, a 32-bit status word and a 32-bit
//! control word whose bit 0 is the Cycle bit and bits 15:10 the TRB Type.
//! Everything else depends on the type. [`Trb`] is the raw form; the typed
//! structs below encode to and decode from it.

use pure_hw::bitfield;

use crate::wire::usb::SetupPacket;

/// A raw TRB: four little-endian dwords in host order.
///
/// `dw[0]`/`dw[1]` are the parameter (low, high), `dw[2]` the status,
/// `dw[3]` the control word.
#[derive(Clone, Copy, PartialEq, Eq, Default, Hash)]
#[repr(transparent)]
pub struct Trb {
    /// The four dwords.
    pub dw: [u32; 4],
}

impl core::fmt::Debug for Trb {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "Trb({:#010x} {:#010x} {:#010x} {:#010x})",
            self.dw[0], self.dw[1], self.dw[2], self.dw[3]
        )
    }
}

bitfield! {
    /// Control word bits common to most TRBs (spec 6.4.1.1 figure 6-6).
    /// Type-specific bits are added by the per-type control types.
    pub struct Control(u32) {
        /// Cycle bit (Linux `TRB_CYCLE`).
        C: [0],
        /// Evaluate Next TRB (Linux `TRB_ENT`).
        ENT: [1],
        /// Interrupt on Short Packet (Linux `TRB_ISP`).
        ISP: [2],
        /// No Snoop (Linux `TRB_NO_SNOOP`).
        NS: [3],
        /// Chain bit (Linux `TRB_CHAIN`).
        CH: [4],
        /// Interrupt On Completion (Linux `TRB_IOC`).
        IOC: [5],
        /// Immediate Data (Linux `TRB_IDT`).
        IDT: [6],
        /// Block Event Interrupt (Linux `TRB_BEI`).
        BEI: [9],
        /// TRB Type (Linux `TRB_TYPE_BITMASK`).
        TYPE: [10..16],
    }
}

bitfield! {
    /// Control word of a Setup Stage TRB (6.4.1.2.1).
    pub struct SetupControl(u32) {
        /// Cycle.
        C: [0],
        /// Interrupt On Completion.
        IOC: [5],
        /// Immediate Data; always 1 for Setup Stage.
        IDT: [6],
        /// TRB Type.
        TYPE: [10..16],
        /// Transfer Type: 0 no data, 2 OUT data, 3 IN data (Linux `TRB_TX_TYPE`).
        TRT: [16..18],
    }
}

bitfield! {
    /// Control word of a Data Stage or Status Stage TRB (6.4.1.2.2/3).
    pub struct StageControl(u32) {
        /// Cycle.
        C: [0],
        /// Evaluate Next TRB.
        ENT: [1],
        /// Interrupt on Short Packet.
        ISP: [2],
        /// No Snoop.
        NS: [3],
        /// Chain.
        CH: [4],
        /// Interrupt On Completion.
        IOC: [5],
        /// Immediate Data.
        IDT: [6],
        /// TRB Type.
        TYPE: [10..16],
        /// Direction: 1 = IN (Linux `TRB_DIR_IN`).
        DIR: [16],
    }
}

bitfield! {
    /// Control word of an Isoch TRB (6.4.1.3).
    pub struct IsochControl(u32) {
        /// Cycle.
        C: [0],
        /// Evaluate Next TRB.
        ENT: [1],
        /// Interrupt on Short Packet.
        ISP: [2],
        /// No Snoop.
        NS: [3],
        /// Chain.
        CH: [4],
        /// Interrupt On Completion.
        IOC: [5],
        /// Immediate Data.
        IDT: [6],
        /// Transfer Burst Count (Linux `TRB_TBC`).
        TBC: [7..9],
        /// Block Event Interrupt.
        BEI: [9],
        /// TRB Type.
        TYPE: [10..16],
        /// Transfer Last Burst Packet Count (Linux `TRB_TLBPC`).
        TLBPC: [16..20],
        /// Frame ID (Linux `TRB_FRAME_ID`).
        FRAME_ID: [20..31],
        /// Start Isoch ASAP (Linux `TRB_SIA`).
        SIA: [31],
    }
}

bitfield! {
    /// Control word of a Link TRB (6.4.4.1).
    pub struct LinkControl(u32) {
        /// Cycle.
        C: [0],
        /// Toggle Cycle (Linux `LINK_TOGGLE` / `TRB_TC`).
        TC: [1],
        /// Chain.
        CH: [4],
        /// Interrupt On Completion.
        IOC: [5],
        /// TRB Type.
        TYPE: [10..16],
    }
}

bitfield! {
    /// Status word of a transfer TRB (6.4.1.1).
    pub struct TransferStatus(u32) {
        /// TRB Transfer Length (Linux `TRB_LEN`).
        LENGTH: [0..17],
        /// TD Size (Linux `TRB_TD_SIZE`).
        TD_SIZE: [17..22],
        /// Interrupter Target (Linux `TRB_INTR_TARGET`).
        INTERRUPTER: [22..32],
    }
}

bitfield! {
    /// Control word of command TRBs (6.4.3).
    pub struct CommandControl(u32) {
        /// Cycle.
        C: [0],
        /// Address Device: Block Set Address Request (Linux `TRB_BSR`);
        /// Configure Endpoint: Deconfigure (`TRB_DC`); Reset Endpoint:
        /// Transfer State Preserve (`TRB_TSP`).
        FLAG9: [9],
        /// TRB Type.
        TYPE: [10..16],
        /// Endpoint ID (DCI) for endpoint commands (Linux `EP_ID_FOR_TRB`),
        /// or Slot Type for Enable Slot, or Device Speed for Get Port
        /// Bandwidth, or VF ID for Force Event.
        EP_ID: [16..21],
        /// Stop Endpoint: Suspend (Linux `SUSPEND_PORT_FOR_TRB`).
        SP: [23],
        /// Slot ID (Linux `SLOT_ID_FOR_TRB`).
        SLOT_ID: [24..32],
    }
}

bitfield! {
    /// Control word of event TRBs (6.4.2).
    pub struct EventControl(u32) {
        /// Cycle.
        C: [0],
        /// Transfer Event: Event Data (Linux `EVENT_DATA`).
        ED: [2],
        /// TRB Type.
        TYPE: [10..16],
        /// Transfer Event: Endpoint ID; Device Notification / Doorbell: VF ID
        /// in 23:16 (Linux `TRB_TO_EP_ID`, `TRB_TO_VF_ID`).
        EP_ID: [16..21],
        /// Slot ID (Linux `TRB_TO_SLOT_ID`).
        SLOT_ID: [24..32],
    }
}

bitfield! {
    /// Status word of event TRBs: a 24-bit parameter and a completion code
    /// (Linux `EVENT_TRB_LEN`, `COMP_PARAM`, `GET_COMP_CODE`).
    pub struct EventStatus(u32) {
        /// Transfer Event: TRB Transfer Length (residual); Command Completion:
        /// Command Completion Parameter.
        PARAM: [0..24],
        /// Completion Code.
        CODE: [24..32],
    }
}

impl Trb {
    /// Size of a TRB in bytes.
    pub const SIZE: usize = 16;

    /// Build from dwords.
    #[inline(always)]
    #[must_use]
    pub const fn new(dw0: u32, dw1: u32, dw2: u32, dw3: u32) -> Self {
        Self {
            dw: [dw0, dw1, dw2, dw3],
        }
    }

    /// From a 64-bit parameter, status and control word.
    #[inline(always)]
    #[must_use]
    pub const fn from_parts(parameter: u64, status: u32, control: u32) -> Self {
        Self::new(parameter as u32, (parameter >> 32) as u32, status, control)
    }

    /// Decode from 16 little-endian bytes.
    #[inline(always)]
    #[must_use]
    pub const fn from_bytes(b: &[u8; 16]) -> Self {
        Self::new(
            u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
            u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
            u32::from_le_bytes([b[12], b[13], b[14], b[15]]),
        )
    }

    /// Encode to 16 little-endian bytes.
    #[inline(always)]
    #[must_use]
    pub const fn to_bytes(self) -> [u8; 16] {
        let a = self.dw[0].to_le_bytes();
        let b = self.dw[1].to_le_bytes();
        let c = self.dw[2].to_le_bytes();
        let d = self.dw[3].to_le_bytes();
        [
            a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3], c[0], c[1], c[2], c[3], d[0], d[1],
            d[2], d[3],
        ]
    }

    /// The 64-bit parameter (dwords 0 and 1).
    #[inline(always)]
    #[must_use]
    pub const fn parameter(self) -> u64 {
        self.dw[0] as u64 | ((self.dw[1] as u64) << 32)
    }
    /// The status dword.
    #[inline(always)]
    #[must_use]
    pub const fn status(self) -> u32 {
        self.dw[2]
    }
    /// The control dword.
    #[inline(always)]
    #[must_use]
    pub const fn control(self) -> u32 {
        self.dw[3]
    }
    /// Raw TRB Type field (bits 15:10 of the control word).
    #[inline(always)]
    #[must_use]
    pub const fn type_raw(self) -> u8 {
        ((self.dw[3] >> 10) & 0x3f) as u8
    }
    /// TRB Type, if it is one the specification defines.
    #[inline(always)]
    #[must_use]
    pub const fn trb_type(self) -> Option<TrbType> {
        TrbType::from_raw(self.type_raw())
    }
    /// Cycle bit.
    #[inline(always)]
    #[must_use]
    pub const fn cycle(self) -> bool {
        self.dw[3] & 1 != 0
    }
    /// The same TRB with the cycle bit set to `c`.
    #[inline(always)]
    #[must_use]
    pub const fn with_cycle(mut self, c: bool) -> Self {
        self.dw[3] = (self.dw[3] & !1) | c as u32;
        self
    }
    /// Chain bit.
    #[inline(always)]
    #[must_use]
    pub const fn chain(self) -> bool {
        self.dw[3] & (1 << 4) != 0
    }
    /// The same TRB with the chain bit set to `ch`.
    #[inline(always)]
    #[must_use]
    pub const fn with_chain(mut self, ch: bool) -> Self {
        self.dw[3] = (self.dw[3] & !(1 << 4)) | ((ch as u32) << 4);
        self
    }
    /// Is this a Link TRB (Linux `trb_is_link`)?
    #[inline(always)]
    #[must_use]
    pub const fn is_link(self) -> bool {
        self.type_raw() == TrbType::Link as u8
    }
    /// Is this a transfer-ring No Op TRB (Linux `trb_is_noop`)?
    #[inline(always)]
    #[must_use]
    pub const fn is_noop(self) -> bool {
        self.type_raw() == TrbType::NoOp as u8
    }
    /// Turn a transfer or command TRB into a No Op of `noop_type`, keeping
    /// only its cycle bit (Linux `trb_to_noop`). Link TRBs are returned
    /// unchanged.
    #[inline]
    #[must_use]
    pub const fn to_noop(self, noop_type: TrbType) -> Self {
        if self.is_link() {
            return self;
        }
        Self::new(0, 0, 0, (self.dw[3] & 1) | ((noop_type as u32) << 10))
    }
    /// TRB Transfer Length field of a transfer TRB (bits 16:0 of status).
    #[inline(always)]
    #[must_use]
    pub const fn transfer_length(self) -> u32 {
        self.dw[2] & 0x1ffff
    }
}

/// TRB types (spec table 6-91; Linux `TRB_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum TrbType {
    /// Normal (transfer ring).
    Normal = 1,
    /// Setup Stage (control endpoints).
    SetupStage = 2,
    /// Data Stage.
    DataStage = 3,
    /// Status Stage.
    StatusStage = 4,
    /// Isoch.
    Isoch = 5,
    /// Link (command and transfer rings).
    Link = 6,
    /// Event Data.
    EventData = 7,
    /// No Op (transfer ring).
    NoOp = 8,
    /// Enable Slot Command.
    EnableSlot = 9,
    /// Disable Slot Command.
    DisableSlot = 10,
    /// Address Device Command.
    AddressDevice = 11,
    /// Configure Endpoint Command.
    ConfigureEndpoint = 12,
    /// Evaluate Context Command.
    EvaluateContext = 13,
    /// Reset Endpoint Command.
    ResetEndpoint = 14,
    /// Stop Endpoint Command.
    StopEndpoint = 15,
    /// Set TR Dequeue Pointer Command.
    SetTrDequeuePointer = 16,
    /// Reset Device Command.
    ResetDevice = 17,
    /// Force Event Command (optional, virtualization).
    ForceEvent = 18,
    /// Negotiate Bandwidth Command (optional).
    NegotiateBandwidth = 19,
    /// Set Latency Tolerance Value Command (optional).
    SetLatencyToleranceValue = 20,
    /// Get Port Bandwidth Command.
    GetPortBandwidth = 21,
    /// Force Header Command.
    ForceHeader = 22,
    /// No Op Command.
    NoOpCommand = 23,
    /// Get Extended Property Command (xHCI 1.1).
    GetExtendedProperty = 24,
    /// Set Extended Property Command (xHCI 1.1).
    SetExtendedProperty = 25,
    /// Transfer Event.
    TransferEvent = 32,
    /// Command Completion Event.
    CommandCompletionEvent = 33,
    /// Port Status Change Event.
    PortStatusChangeEvent = 34,
    /// Bandwidth Request Event.
    BandwidthRequestEvent = 35,
    /// Doorbell Event (virtualization).
    DoorbellEvent = 36,
    /// Host Controller Event.
    HostControllerEvent = 37,
    /// Device Notification Event.
    DeviceNotificationEvent = 38,
    /// MFINDEX Wrap Event.
    MfindexWrapEvent = 39,
}

impl TrbType {
    /// First vendor-defined type (48..=63; Linux `TRB_VENDOR_DEFINED_LOW`).
    pub const VENDOR_DEFINED_LOW: u8 = 48;
    /// NEC vendor command completion event (Linux `TRB_NEC_CMD_COMP`).
    pub const NEC_CMD_COMPLETION: u8 = 48;
    /// NEC get firmware revision command (Linux `TRB_NEC_GET_FW`).
    pub const NEC_GET_FW: u8 = 49;

    /// Decode a 6-bit type field. Reserved and vendor values give `None`.
    #[inline]
    #[must_use]
    pub const fn from_raw(v: u8) -> Option<Self> {
        Some(match v {
            1 => Self::Normal,
            2 => Self::SetupStage,
            3 => Self::DataStage,
            4 => Self::StatusStage,
            5 => Self::Isoch,
            6 => Self::Link,
            7 => Self::EventData,
            8 => Self::NoOp,
            9 => Self::EnableSlot,
            10 => Self::DisableSlot,
            11 => Self::AddressDevice,
            12 => Self::ConfigureEndpoint,
            13 => Self::EvaluateContext,
            14 => Self::ResetEndpoint,
            15 => Self::StopEndpoint,
            16 => Self::SetTrDequeuePointer,
            17 => Self::ResetDevice,
            18 => Self::ForceEvent,
            19 => Self::NegotiateBandwidth,
            20 => Self::SetLatencyToleranceValue,
            21 => Self::GetPortBandwidth,
            22 => Self::ForceHeader,
            23 => Self::NoOpCommand,
            24 => Self::GetExtendedProperty,
            25 => Self::SetExtendedProperty,
            32 => Self::TransferEvent,
            33 => Self::CommandCompletionEvent,
            34 => Self::PortStatusChangeEvent,
            35 => Self::BandwidthRequestEvent,
            36 => Self::DoorbellEvent,
            37 => Self::HostControllerEvent,
            38 => Self::DeviceNotificationEvent,
            39 => Self::MfindexWrapEvent,
            _ => return None,
        })
    }

    /// The control word with only this type set.
    #[inline(always)]
    #[must_use]
    pub const fn control(self) -> u32 {
        (self as u32) << 10
    }

    /// Is this a command TRB type?
    #[inline]
    #[must_use]
    pub const fn is_command(self) -> bool {
        let v = self as u8;
        v >= 9 && v <= 25
    }
    /// Is this an event TRB type?
    #[inline]
    #[must_use]
    pub const fn is_event(self) -> bool {
        self as u8 >= 32
    }
}

/// Completion codes (spec table 6-90; Linux `COMP_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum CompletionCode {
    /// 0, Invalid: the event was not written by the controller.
    #[default]
    Invalid,
    /// 1.
    Success,
    /// 2.
    DataBufferError,
    /// 3.
    BabbleDetectedError,
    /// 4.
    UsbTransactionError,
    /// 5.
    TrbError,
    /// 6.
    StallError,
    /// 7.
    ResourceError,
    /// 8.
    BandwidthError,
    /// 9.
    NoSlotsAvailableError,
    /// 10.
    InvalidStreamTypeError,
    /// 11.
    SlotNotEnabledError,
    /// 12.
    EndpointNotEnabledError,
    /// 13.
    ShortPacket,
    /// 14.
    RingUnderrun,
    /// 15.
    RingOverrun,
    /// 16.
    VfEventRingFullError,
    /// 17.
    ParameterError,
    /// 18.
    BandwidthOverrunError,
    /// 19.
    ContextStateError,
    /// 20.
    NoPingResponseError,
    /// 21.
    EventRingFullError,
    /// 22.
    IncompatibleDeviceError,
    /// 23.
    MissedServiceError,
    /// 24.
    CommandRingStopped,
    /// 25.
    CommandAborted,
    /// 26.
    Stopped,
    /// 27.
    StoppedLengthInvalid,
    /// 28.
    StoppedShortPacket,
    /// 29.
    MaxExitLatencyTooLargeError,
    /// 31.
    IsochBufferOverrun,
    /// 32.
    EventLostError,
    /// 33.
    UndefinedError,
    /// 34.
    InvalidStreamIdError,
    /// 35.
    SecondaryBandwidthError,
    /// 36.
    SplitTransactionError,
    /// 192..=223: vendor defined error.
    VendorDefinedError(u8),
    /// 224..=255: vendor defined informational; Linux treats these as
    /// success (`xhci_is_vendor_info_code`).
    VendorDefinedInfo(u8),
    /// Any other value.
    Reserved(u8),
}

impl CompletionCode {
    /// Decode an 8-bit completion code.
    #[inline]
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v {
            0 => Self::Invalid,
            1 => Self::Success,
            2 => Self::DataBufferError,
            3 => Self::BabbleDetectedError,
            4 => Self::UsbTransactionError,
            5 => Self::TrbError,
            6 => Self::StallError,
            7 => Self::ResourceError,
            8 => Self::BandwidthError,
            9 => Self::NoSlotsAvailableError,
            10 => Self::InvalidStreamTypeError,
            11 => Self::SlotNotEnabledError,
            12 => Self::EndpointNotEnabledError,
            13 => Self::ShortPacket,
            14 => Self::RingUnderrun,
            15 => Self::RingOverrun,
            16 => Self::VfEventRingFullError,
            17 => Self::ParameterError,
            18 => Self::BandwidthOverrunError,
            19 => Self::ContextStateError,
            20 => Self::NoPingResponseError,
            21 => Self::EventRingFullError,
            22 => Self::IncompatibleDeviceError,
            23 => Self::MissedServiceError,
            24 => Self::CommandRingStopped,
            25 => Self::CommandAborted,
            26 => Self::Stopped,
            27 => Self::StoppedLengthInvalid,
            28 => Self::StoppedShortPacket,
            29 => Self::MaxExitLatencyTooLargeError,
            31 => Self::IsochBufferOverrun,
            32 => Self::EventLostError,
            33 => Self::UndefinedError,
            34 => Self::InvalidStreamIdError,
            35 => Self::SecondaryBandwidthError,
            36 => Self::SplitTransactionError,
            192..=223 => Self::VendorDefinedError(v),
            224..=255 => Self::VendorDefinedInfo(v),
            v => Self::Reserved(v),
        }
    }

    /// Encode.
    #[inline]
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::Invalid => 0,
            Self::Success => 1,
            Self::DataBufferError => 2,
            Self::BabbleDetectedError => 3,
            Self::UsbTransactionError => 4,
            Self::TrbError => 5,
            Self::StallError => 6,
            Self::ResourceError => 7,
            Self::BandwidthError => 8,
            Self::NoSlotsAvailableError => 9,
            Self::InvalidStreamTypeError => 10,
            Self::SlotNotEnabledError => 11,
            Self::EndpointNotEnabledError => 12,
            Self::ShortPacket => 13,
            Self::RingUnderrun => 14,
            Self::RingOverrun => 15,
            Self::VfEventRingFullError => 16,
            Self::ParameterError => 17,
            Self::BandwidthOverrunError => 18,
            Self::ContextStateError => 19,
            Self::NoPingResponseError => 20,
            Self::EventRingFullError => 21,
            Self::IncompatibleDeviceError => 22,
            Self::MissedServiceError => 23,
            Self::CommandRingStopped => 24,
            Self::CommandAborted => 25,
            Self::Stopped => 26,
            Self::StoppedLengthInvalid => 27,
            Self::StoppedShortPacket => 28,
            Self::MaxExitLatencyTooLargeError => 29,
            Self::IsochBufferOverrun => 31,
            Self::EventLostError => 32,
            Self::UndefinedError => 33,
            Self::InvalidStreamIdError => 34,
            Self::SecondaryBandwidthError => 35,
            Self::SplitTransactionError => 36,
            Self::VendorDefinedError(v) | Self::VendorDefinedInfo(v) | Self::Reserved(v) => v,
        }
    }

    /// Success, or a vendor informational code Linux treats as success.
    #[inline]
    #[must_use]
    pub const fn is_success(self) -> bool {
        matches!(self, Self::Success | Self::VendorDefinedInfo(_))
    }

    /// Codes that mean the endpoint was stopped by a Stop Endpoint command
    /// rather than finishing the TRB (Linux `finish_td` leaves the TD for
    /// the Stop Endpoint completion to handle).
    #[inline]
    #[must_use]
    pub const fn is_stopped(self) -> bool {
        matches!(
            self,
            Self::Stopped | Self::StoppedLengthInvalid | Self::StoppedShortPacket
        )
    }
}

// ---------------------------------------------------------------------------
// Transfer TRBs (6.4.1).
// ---------------------------------------------------------------------------

/// Flags shared by Normal, Data Stage and Isoch TRBs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct NormalFlags {
    /// Evaluate Next TRB.
    pub ent: bool,
    /// Interrupt on Short Packet.
    pub isp: bool,
    /// No Snoop.
    pub ns: bool,
    /// Chain: more TRBs of this TD follow.
    pub chain: bool,
    /// Interrupt On Completion.
    pub ioc: bool,
    /// Immediate Data: the parameter holds up to 8 data bytes.
    pub idt: bool,
    /// Block Event Interrupt.
    pub bei: bool,
}

/// Normal TRB (6.4.1.1): bulk, interrupt and control data payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Normal {
    /// Data Buffer Pointer (or immediate data when `idt`).
    pub buffer: u64,
    /// TRB Transfer Length, 17 bits.
    pub length: u32,
    /// TD Size, 5 bits.
    pub td_size: u8,
    /// Interrupter Target, 10 bits.
    pub interrupter: u16,
    /// Control flags.
    pub flags: NormalFlags,
}

/// Transfer Type of a Setup Stage TRB (6.4.1.2.1 table 6-26).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
#[repr(u8)]
pub enum TransferType {
    /// No Data Stage.
    #[default]
    NoData = 0,
    /// OUT Data Stage.
    Out = 2,
    /// IN Data Stage.
    In = 3,
}

impl TransferType {
    /// Decode; the reserved value 1 is `None`.
    #[inline]
    #[must_use]
    pub const fn from_raw(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::NoData),
            2 => Some(Self::Out),
            3 => Some(Self::In),
            _ => None,
        }
    }
    /// For a request with `length` data bytes in direction `dir_in`
    /// (Linux `xhci_queue_ctrl_tx`).
    #[inline]
    #[must_use]
    pub const fn for_request(length: u16, dir_in: bool) -> Self {
        if length == 0 {
            Self::NoData
        } else if dir_in {
            Self::In
        } else {
            Self::Out
        }
    }
}

/// Setup Stage TRB (6.4.1.2.1). The setup packet rides as immediate data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct SetupStage {
    /// The 8-byte SETUP packet.
    pub setup: SetupPacket,
    /// Interrupter Target.
    pub interrupter: u16,
    /// Transfer Type (xHCI 1.0+; 0.96 hosts ignore it).
    pub trt: TransferType,
    /// Interrupt On Completion.
    pub ioc: bool,
}

/// Data Stage TRB (6.4.1.2.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct DataStage {
    /// Data Buffer Pointer.
    pub buffer: u64,
    /// TRB Transfer Length, 17 bits.
    pub length: u32,
    /// TD Size, 5 bits.
    pub td_size: u8,
    /// Interrupter Target.
    pub interrupter: u16,
    /// Direction: IN.
    pub dir_in: bool,
    /// Flags (`bei` is not used by Data Stage TRBs and is not encoded).
    pub flags: NormalFlags,
}

/// Status Stage TRB (6.4.1.2.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct StatusStage {
    /// Interrupter Target.
    pub interrupter: u16,
    /// Direction: IN. Spec table 7: IN when there was no data stage or the
    /// data stage was OUT; OUT after an IN data stage.
    pub dir_in: bool,
    /// Evaluate Next TRB.
    pub ent: bool,
    /// Chain (to an Event Data TRB).
    pub chain: bool,
    /// Interrupt On Completion.
    pub ioc: bool,
}

/// Isoch TRB (6.4.1.3). Queued by [`TransferRing::queue_isoch`](crate::xfer::TransferRing::queue_isoch),
/// one TD per call.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Isoch {
    /// Data Buffer Pointer.
    pub buffer: u64,
    /// TRB Transfer Length, 17 bits.
    pub length: u32,
    /// TD Size (or TBC when Extended TBC is enabled), 5 bits.
    pub td_size: u8,
    /// Interrupter Target.
    pub interrupter: u16,
    /// Transfer Burst Count, 2 bits.
    pub tbc: u8,
    /// Transfer Last Burst Packet Count, 4 bits.
    pub tlbpc: u8,
    /// Frame ID, 11 bits.
    pub frame_id: u16,
    /// Start Isoch ASAP.
    pub sia: bool,
    /// Flags.
    pub flags: NormalFlags,
}

/// Link TRB (6.4.4.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Link {
    /// Ring Segment Pointer, 16-byte aligned.
    pub segment: u64,
    /// Interrupter Target.
    pub interrupter: u16,
    /// Toggle Cycle.
    pub toggle_cycle: bool,
    /// Chain.
    pub chain: bool,
    /// Interrupt On Completion.
    pub ioc: bool,
}

/// Event Data TRB (6.4.4.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct EventData {
    /// Event Data: copied into the Transfer Event's parameter.
    pub data: u64,
    /// Interrupter Target.
    pub interrupter: u16,
    /// Evaluate Next TRB.
    pub ent: bool,
    /// Chain.
    pub chain: bool,
    /// Interrupt On Completion.
    pub ioc: bool,
    /// Block Event Interrupt.
    pub bei: bool,
}

/// No Op TRB for transfer rings (6.4.1.4).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct NoOp {
    /// Interrupter Target.
    pub interrupter: u16,
    /// Evaluate Next TRB.
    pub ent: bool,
    /// Chain.
    pub chain: bool,
    /// Interrupt On Completion.
    pub ioc: bool,
}

#[inline(always)]
fn transfer_status(length: u32, td_size: u8, interrupter: u16) -> u32 {
    TransferStatus(0)
        .with(TransferStatus::LENGTH, length)
        .with(TransferStatus::TD_SIZE, u32::from(td_size))
        .with(TransferStatus::INTERRUPTER, u32::from(interrupter))
        .0
}

#[inline(always)]
fn normal_control(ty: TrbType, f: NormalFlags, cycle: bool) -> Control {
    Control(ty.control())
        .with(Control::C, u32::from(cycle))
        .with(Control::ENT, u32::from(f.ent))
        .with(Control::ISP, u32::from(f.isp))
        .with(Control::NS, u32::from(f.ns))
        .with(Control::CH, u32::from(f.chain))
        .with(Control::IOC, u32::from(f.ioc))
        .with(Control::IDT, u32::from(f.idt))
        .with(Control::BEI, u32::from(f.bei))
}

#[inline(always)]
fn normal_flags(c: Control) -> NormalFlags {
    NormalFlags {
        ent: c.is_set(Control::ENT),
        isp: c.is_set(Control::ISP),
        ns: c.is_set(Control::NS),
        chain: c.is_set(Control::CH),
        ioc: c.is_set(Control::IOC),
        idt: c.is_set(Control::IDT),
        bei: c.is_set(Control::BEI),
    }
}

impl Normal {
    /// Encode with the given cycle bit.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self, cycle: bool) -> Trb {
        Trb::from_parts(
            self.buffer,
            transfer_status(self.length, self.td_size, self.interrupter),
            normal_control(TrbType::Normal, self.flags, cycle).0,
        )
    }
    /// Decode (the caller has checked the type).
    #[inline]
    #[must_use]
    pub fn decode(t: &Trb) -> Self {
        let s = TransferStatus(t.status());
        Self {
            buffer: t.parameter(),
            length: s.get(TransferStatus::LENGTH),
            td_size: s.get(TransferStatus::TD_SIZE) as u8,
            interrupter: s.get(TransferStatus::INTERRUPTER) as u16,
            flags: normal_flags(Control(t.control())),
        }
    }
}

impl SetupStage {
    /// Encode. TRB Transfer Length is always 8 (spec 6.4.1.2.1).
    #[inline]
    #[must_use]
    pub fn encode(&self, cycle: bool) -> Trb {
        let b = self.setup.to_bytes();
        let control = SetupControl(TrbType::SetupStage.control())
            .with(SetupControl::C, u32::from(cycle))
            .with(SetupControl::IOC, u32::from(self.ioc))
            .with(SetupControl::IDT, 1)
            .with(SetupControl::TRT, self.trt as u32);
        Trb::new(
            u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
            transfer_status(8, 0, self.interrupter),
            control.0,
        )
    }
    /// Decode; `None` if the Transfer Type is the reserved value.
    #[inline]
    #[must_use]
    pub fn decode(t: &Trb) -> Option<Self> {
        let c = SetupControl(t.control());
        let s = TransferStatus(t.status());
        let p = t.parameter().to_le_bytes();
        Some(Self {
            setup: SetupPacket::from_bytes(&p),
            interrupter: s.get(TransferStatus::INTERRUPTER) as u16,
            trt: TransferType::from_raw(c.get(SetupControl::TRT) as u8)?,
            ioc: c.is_set(SetupControl::IOC),
        })
    }
}

impl DataStage {
    /// Encode.
    #[inline]
    #[must_use]
    pub fn encode(&self, cycle: bool) -> Trb {
        let control = StageControl(TrbType::DataStage.control())
            .with(StageControl::C, u32::from(cycle))
            .with(StageControl::ENT, u32::from(self.flags.ent))
            .with(StageControl::ISP, u32::from(self.flags.isp))
            .with(StageControl::NS, u32::from(self.flags.ns))
            .with(StageControl::CH, u32::from(self.flags.chain))
            .with(StageControl::IOC, u32::from(self.flags.ioc))
            .with(StageControl::IDT, u32::from(self.flags.idt))
            .with(StageControl::DIR, u32::from(self.dir_in));
        Trb::from_parts(
            self.buffer,
            transfer_status(self.length, self.td_size, self.interrupter),
            control.0,
        )
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub fn decode(t: &Trb) -> Self {
        let c = StageControl(t.control());
        let s = TransferStatus(t.status());
        Self {
            buffer: t.parameter(),
            length: s.get(TransferStatus::LENGTH),
            td_size: s.get(TransferStatus::TD_SIZE) as u8,
            interrupter: s.get(TransferStatus::INTERRUPTER) as u16,
            dir_in: c.is_set(StageControl::DIR),
            flags: NormalFlags {
                ent: c.is_set(StageControl::ENT),
                isp: c.is_set(StageControl::ISP),
                ns: c.is_set(StageControl::NS),
                chain: c.is_set(StageControl::CH),
                ioc: c.is_set(StageControl::IOC),
                idt: c.is_set(StageControl::IDT),
                bei: false,
            },
        }
    }
}

impl StatusStage {
    /// Encode.
    #[inline]
    #[must_use]
    pub fn encode(&self, cycle: bool) -> Trb {
        let control = StageControl(TrbType::StatusStage.control())
            .with(StageControl::C, u32::from(cycle))
            .with(StageControl::ENT, u32::from(self.ent))
            .with(StageControl::CH, u32::from(self.chain))
            .with(StageControl::IOC, u32::from(self.ioc))
            .with(StageControl::DIR, u32::from(self.dir_in));
        Trb::from_parts(0, transfer_status(0, 0, self.interrupter), control.0)
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub fn decode(t: &Trb) -> Self {
        let c = StageControl(t.control());
        let s = TransferStatus(t.status());
        Self {
            interrupter: s.get(TransferStatus::INTERRUPTER) as u16,
            dir_in: c.is_set(StageControl::DIR),
            ent: c.is_set(StageControl::ENT),
            chain: c.is_set(StageControl::CH),
            ioc: c.is_set(StageControl::IOC),
        }
    }
}

impl Isoch {
    /// Encode.
    #[inline]
    #[must_use]
    pub fn encode(&self, cycle: bool) -> Trb {
        let f = self.flags;
        let control = IsochControl(TrbType::Isoch.control())
            .with(IsochControl::C, u32::from(cycle))
            .with(IsochControl::ENT, u32::from(f.ent))
            .with(IsochControl::ISP, u32::from(f.isp))
            .with(IsochControl::NS, u32::from(f.ns))
            .with(IsochControl::CH, u32::from(f.chain))
            .with(IsochControl::IOC, u32::from(f.ioc))
            .with(IsochControl::IDT, u32::from(f.idt))
            .with(IsochControl::TBC, u32::from(self.tbc))
            .with(IsochControl::BEI, u32::from(f.bei))
            .with(IsochControl::TLBPC, u32::from(self.tlbpc))
            .with(IsochControl::FRAME_ID, u32::from(self.frame_id))
            .with(IsochControl::SIA, u32::from(self.sia));
        Trb::from_parts(
            self.buffer,
            transfer_status(self.length, self.td_size, self.interrupter),
            control.0,
        )
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub fn decode(t: &Trb) -> Self {
        let c = IsochControl(t.control());
        let s = TransferStatus(t.status());
        Self {
            buffer: t.parameter(),
            length: s.get(TransferStatus::LENGTH),
            td_size: s.get(TransferStatus::TD_SIZE) as u8,
            interrupter: s.get(TransferStatus::INTERRUPTER) as u16,
            tbc: c.get(IsochControl::TBC) as u8,
            tlbpc: c.get(IsochControl::TLBPC) as u8,
            frame_id: c.get(IsochControl::FRAME_ID) as u16,
            sia: c.is_set(IsochControl::SIA),
            flags: NormalFlags {
                ent: c.is_set(IsochControl::ENT),
                isp: c.is_set(IsochControl::ISP),
                ns: c.is_set(IsochControl::NS),
                chain: c.is_set(IsochControl::CH),
                ioc: c.is_set(IsochControl::IOC),
                idt: c.is_set(IsochControl::IDT),
                bei: c.is_set(IsochControl::BEI),
            },
        }
    }
}

impl Link {
    /// Encode; the segment pointer's low 4 bits are masked off.
    #[inline]
    #[must_use]
    pub fn encode(&self, cycle: bool) -> Trb {
        let control = LinkControl(TrbType::Link.control())
            .with(LinkControl::C, u32::from(cycle))
            .with(LinkControl::TC, u32::from(self.toggle_cycle))
            .with(LinkControl::CH, u32::from(self.chain))
            .with(LinkControl::IOC, u32::from(self.ioc));
        Trb::from_parts(
            self.segment & !0xf,
            transfer_status(0, 0, self.interrupter),
            control.0,
        )
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub fn decode(t: &Trb) -> Self {
        let c = LinkControl(t.control());
        let s = TransferStatus(t.status());
        Self {
            segment: t.parameter() & !0xf,
            interrupter: s.get(TransferStatus::INTERRUPTER) as u16,
            toggle_cycle: c.is_set(LinkControl::TC),
            chain: c.is_set(LinkControl::CH),
            ioc: c.is_set(LinkControl::IOC),
        }
    }
}

impl EventData {
    /// Encode.
    #[inline]
    #[must_use]
    pub fn encode(&self, cycle: bool) -> Trb {
        let control = Control(TrbType::EventData.control())
            .with(Control::C, u32::from(cycle))
            .with(Control::ENT, u32::from(self.ent))
            .with(Control::CH, u32::from(self.chain))
            .with(Control::IOC, u32::from(self.ioc))
            .with(Control::BEI, u32::from(self.bei));
        Trb::from_parts(
            self.data,
            transfer_status(0, 0, self.interrupter),
            control.0,
        )
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub fn decode(t: &Trb) -> Self {
        let c = Control(t.control());
        let s = TransferStatus(t.status());
        Self {
            data: t.parameter(),
            interrupter: s.get(TransferStatus::INTERRUPTER) as u16,
            ent: c.is_set(Control::ENT),
            chain: c.is_set(Control::CH),
            ioc: c.is_set(Control::IOC),
            bei: c.is_set(Control::BEI),
        }
    }
}

impl NoOp {
    /// Encode.
    #[inline]
    #[must_use]
    pub fn encode(&self, cycle: bool) -> Trb {
        let control = Control(TrbType::NoOp.control())
            .with(Control::C, u32::from(cycle))
            .with(Control::ENT, u32::from(self.ent))
            .with(Control::CH, u32::from(self.chain))
            .with(Control::IOC, u32::from(self.ioc));
        Trb::from_parts(0, transfer_status(0, 0, self.interrupter), control.0)
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub fn decode(t: &Trb) -> Self {
        let c = Control(t.control());
        let s = TransferStatus(t.status());
        Self {
            interrupter: s.get(TransferStatus::INTERRUPTER) as u16,
            ent: c.is_set(Control::ENT),
            chain: c.is_set(Control::CH),
            ioc: c.is_set(Control::IOC),
        }
    }
}

/// Any TRB that can appear on a transfer ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TransferTrb {
    /// Normal.
    Normal(Normal),
    /// Setup Stage.
    SetupStage(SetupStage),
    /// Data Stage.
    DataStage(DataStage),
    /// Status Stage.
    StatusStage(StatusStage),
    /// Isoch.
    Isoch(Isoch),
    /// Link.
    Link(Link),
    /// Event Data.
    EventData(EventData),
    /// No Op.
    NoOp(NoOp),
}

impl TransferTrb {
    /// Decode a raw TRB; `None` for types that do not belong on a transfer
    /// ring or a Setup Stage with a reserved Transfer Type.
    #[inline]
    #[must_use]
    pub fn decode(t: &Trb) -> Option<Self> {
        Some(match t.trb_type()? {
            TrbType::Normal => Self::Normal(Normal::decode(t)),
            TrbType::SetupStage => Self::SetupStage(SetupStage::decode(t)?),
            TrbType::DataStage => Self::DataStage(DataStage::decode(t)),
            TrbType::StatusStage => Self::StatusStage(StatusStage::decode(t)),
            TrbType::Isoch => Self::Isoch(Isoch::decode(t)),
            TrbType::Link => Self::Link(Link::decode(t)),
            TrbType::EventData => Self::EventData(EventData::decode(t)),
            TrbType::NoOp => Self::NoOp(NoOp::decode(t)),
            _ => return None,
        })
    }

    /// Encode with the given cycle bit.
    #[inline]
    #[must_use]
    pub fn encode(&self, cycle: bool) -> Trb {
        match self {
            Self::Normal(x) => x.encode(cycle),
            Self::SetupStage(x) => x.encode(cycle),
            Self::DataStage(x) => x.encode(cycle),
            Self::StatusStage(x) => x.encode(cycle),
            Self::Isoch(x) => x.encode(cycle),
            Self::Link(x) => x.encode(cycle),
            Self::EventData(x) => x.encode(cycle),
            Self::NoOp(x) => x.encode(cycle),
        }
    }
}

// ---------------------------------------------------------------------------
// Command TRBs (6.4.3).
// ---------------------------------------------------------------------------

/// A command TRB (spec 6.4.3; Linux `xhci_queue_*` in `xhci-ring.c`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Command {
    /// No Op Command (6.4.3.1).
    NoOp,
    /// Enable Slot Command (6.4.3.2). `slot_type` comes from the port's
    /// Supported Protocol capability (0 for USB).
    EnableSlot {
        /// Slot Type.
        slot_type: u8,
    },
    /// Disable Slot Command (6.4.3.3).
    DisableSlot {
        /// Slot ID.
        slot_id: u8,
    },
    /// Address Device Command (6.4.3.4).
    AddressDevice {
        /// Input Context Pointer, 16-byte aligned.
        input_context: u64,
        /// Slot ID.
        slot_id: u8,
        /// Block Set Address Request: set up the slot without sending
        /// SET_ADDRESS (Linux `SETUP_CONTEXT_ONLY`).
        bsr: bool,
    },
    /// Configure Endpoint Command (6.4.3.5).
    ConfigureEndpoint {
        /// Input Context Pointer.
        input_context: u64,
        /// Slot ID.
        slot_id: u8,
        /// Deconfigure: drop every endpoint but the default control one.
        deconfigure: bool,
    },
    /// Evaluate Context Command (6.4.3.6).
    EvaluateContext {
        /// Input Context Pointer.
        input_context: u64,
        /// Slot ID.
        slot_id: u8,
    },
    /// Reset Endpoint Command (6.4.3.7).
    ResetEndpoint {
        /// Slot ID.
        slot_id: u8,
        /// Endpoint ID (DCI, 1..=31).
        ep_id: u8,
        /// Transfer State Preserve: a "soft" reset that keeps the data
        /// toggle / sequence number (Linux `EP_SOFT_RESET`).
        transfer_state_preserve: bool,
    },
    /// Stop Endpoint Command (6.4.3.8).
    StopEndpoint {
        /// Slot ID.
        slot_id: u8,
        /// Endpoint ID.
        ep_id: u8,
        /// Suspend: the endpoint is being stopped for a port suspend.
        suspend: bool,
    },
    /// Set TR Dequeue Pointer Command (6.4.3.9).
    SetTrDequeuePointer {
        /// Slot ID.
        slot_id: u8,
        /// Endpoint ID.
        ep_id: u8,
        /// Stream ID (0 without streams).
        stream_id: u16,
        /// New TR Dequeue Pointer, 16-byte aligned.
        pointer: u64,
        /// Dequeue Cycle State.
        dcs: bool,
        /// Stream Context Type, 3 bits (0 without streams).
        sct: u8,
    },
    /// Reset Device Command (6.4.3.10).
    ResetDevice {
        /// Slot ID.
        slot_id: u8,
    },
    /// Force Event Command (6.4.3.11), virtualization only.
    ForceEvent {
        /// Event TRB Pointer.
        event_trb: u64,
        /// VF Interrupter Target, 10 bits.
        vf_interrupter_target: u16,
        /// VF ID.
        vf_id: u8,
    },
    /// Negotiate Bandwidth Command (6.4.3.12).
    NegotiateBandwidth {
        /// Slot ID.
        slot_id: u8,
    },
    /// Set Latency Tolerance Value Command (6.4.3.13).
    SetLatencyToleranceValue {
        /// Best Effort Latency Tolerance Value, 12 bits.
        belt: u16,
    },
    /// Get Port Bandwidth Command (6.4.3.14).
    GetPortBandwidth {
        /// Port Bandwidth Context Pointer.
        context: u64,
        /// Dev Speed (PSIV).
        dev_speed: u8,
        /// Hub Slot ID (0 for the root hub).
        hub_slot_id: u8,
    },
    /// Force Header Command (6.4.3.15).
    ForceHeader {
        /// Header Info bits 127:5 packed as three dwords (bits 31:5 of dword
        /// 0, then dwords 1 and 2).
        header: [u32; 3],
        /// Packet Type, 5 bits.
        packet_type: u8,
        /// Root Hub Port Number.
        root_hub_port: u8,
    },
    /// Get Extended Property Command (6.4.3.16), xHCI 1.1.
    GetExtendedProperty {
        /// Extended Property Context Pointer.
        context: u64,
        /// Extended Capability Identifier.
        eci: u16,
        /// Sub Type, 3 bits.
        sub_type: u8,
        /// Endpoint ID.
        ep_id: u8,
        /// Slot ID.
        slot_id: u8,
    },
    /// Set Extended Property Command (6.4.3.17), xHCI 1.1.
    SetExtendedProperty {
        /// Extended Capability Identifier.
        eci: u16,
        /// Capability Parameter.
        capability_parameter: u8,
        /// Sub Type.
        sub_type: u8,
        /// Endpoint ID.
        ep_id: u8,
        /// Slot ID.
        slot_id: u8,
    },
}

#[inline(always)]
fn cmd_control(ty: TrbType, cycle: bool) -> CommandControl {
    CommandControl(ty.control()).with(CommandControl::C, u32::from(cycle))
}

impl Command {
    /// Encode with the given cycle bit.
    #[must_use]
    pub fn encode(&self, cycle: bool) -> Trb {
        use CommandControl as C;
        match *self {
            Self::NoOp => Trb::from_parts(0, 0, cmd_control(TrbType::NoOpCommand, cycle).0),
            Self::EnableSlot { slot_type } => Trb::from_parts(
                0,
                0,
                cmd_control(TrbType::EnableSlot, cycle)
                    .with(C::EP_ID, u32::from(slot_type))
                    .0,
            ),
            Self::DisableSlot { slot_id } => Trb::from_parts(
                0,
                0,
                cmd_control(TrbType::DisableSlot, cycle)
                    .with(C::SLOT_ID, u32::from(slot_id))
                    .0,
            ),
            Self::AddressDevice {
                input_context,
                slot_id,
                bsr,
            } => Trb::from_parts(
                input_context & !0xf,
                0,
                cmd_control(TrbType::AddressDevice, cycle)
                    .with(C::FLAG9, u32::from(bsr))
                    .with(C::SLOT_ID, u32::from(slot_id))
                    .0,
            ),
            Self::ConfigureEndpoint {
                input_context,
                slot_id,
                deconfigure,
            } => Trb::from_parts(
                input_context & !0xf,
                0,
                cmd_control(TrbType::ConfigureEndpoint, cycle)
                    .with(C::FLAG9, u32::from(deconfigure))
                    .with(C::SLOT_ID, u32::from(slot_id))
                    .0,
            ),
            Self::EvaluateContext {
                input_context,
                slot_id,
            } => Trb::from_parts(
                input_context & !0xf,
                0,
                cmd_control(TrbType::EvaluateContext, cycle)
                    .with(C::SLOT_ID, u32::from(slot_id))
                    .0,
            ),
            Self::ResetEndpoint {
                slot_id,
                ep_id,
                transfer_state_preserve,
            } => Trb::from_parts(
                0,
                0,
                cmd_control(TrbType::ResetEndpoint, cycle)
                    .with(C::FLAG9, u32::from(transfer_state_preserve))
                    .with(C::EP_ID, u32::from(ep_id))
                    .with(C::SLOT_ID, u32::from(slot_id))
                    .0,
            ),
            Self::StopEndpoint {
                slot_id,
                ep_id,
                suspend,
            } => Trb::from_parts(
                0,
                0,
                cmd_control(TrbType::StopEndpoint, cycle)
                    .with(C::EP_ID, u32::from(ep_id))
                    .with(C::SP, u32::from(suspend))
                    .with(C::SLOT_ID, u32::from(slot_id))
                    .0,
            ),
            Self::SetTrDequeuePointer {
                slot_id,
                ep_id,
                stream_id,
                pointer,
                dcs,
                sct,
            } => Trb::from_parts(
                (pointer & !0xf) | (u64::from(sct & 0x7) << 1) | u64::from(dcs),
                u32::from(stream_id) << 16,
                cmd_control(TrbType::SetTrDequeuePointer, cycle)
                    .with(C::EP_ID, u32::from(ep_id))
                    .with(C::SLOT_ID, u32::from(slot_id))
                    .0,
            ),
            Self::ResetDevice { slot_id } => Trb::from_parts(
                0,
                0,
                cmd_control(TrbType::ResetDevice, cycle)
                    .with(C::SLOT_ID, u32::from(slot_id))
                    .0,
            ),
            Self::ForceEvent {
                event_trb,
                vf_interrupter_target,
                vf_id,
            } => Trb::from_parts(
                event_trb & !0xf,
                u32::from(vf_interrupter_target & 0x3ff) << 22,
                cmd_control(TrbType::ForceEvent, cycle).0 | (u32::from(vf_id) << 16),
            ),
            Self::NegotiateBandwidth { slot_id } => Trb::from_parts(
                0,
                0,
                cmd_control(TrbType::NegotiateBandwidth, cycle)
                    .with(C::SLOT_ID, u32::from(slot_id))
                    .0,
            ),
            Self::SetLatencyToleranceValue { belt } => Trb::from_parts(
                0,
                0,
                cmd_control(TrbType::SetLatencyToleranceValue, cycle).0
                    | (u32::from(belt & 0xfff) << 16),
            ),
            Self::GetPortBandwidth {
                context,
                dev_speed,
                hub_slot_id,
            } => Trb::from_parts(
                context & !0xf,
                0,
                cmd_control(TrbType::GetPortBandwidth, cycle)
                    .with(C::EP_ID, u32::from(dev_speed & 0xf))
                    .with(C::SLOT_ID, u32::from(hub_slot_id))
                    .0,
            ),
            Self::ForceHeader {
                header,
                packet_type,
                root_hub_port,
            } => Trb::new(
                (header[0] & !0x1f) | u32::from(packet_type & 0x1f),
                header[1],
                header[2],
                cmd_control(TrbType::ForceHeader, cycle)
                    .with(C::SLOT_ID, u32::from(root_hub_port))
                    .0,
            ),
            Self::GetExtendedProperty {
                context,
                eci,
                sub_type,
                ep_id,
                slot_id,
            } => Trb::from_parts(
                context & !0xf,
                u32::from(eci),
                cmd_control(TrbType::GetExtendedProperty, cycle).0
                    | (u32::from(sub_type & 0x7) << 16)
                    | (u32::from(ep_id & 0x1f) << 19)
                    | (u32::from(slot_id) << 24),
            ),
            Self::SetExtendedProperty {
                eci,
                capability_parameter,
                sub_type,
                ep_id,
                slot_id,
            } => Trb::from_parts(
                0,
                u32::from(eci) | (u32::from(capability_parameter) << 16),
                cmd_control(TrbType::SetExtendedProperty, cycle).0
                    | (u32::from(sub_type & 0x7) << 16)
                    | (u32::from(ep_id & 0x1f) << 19)
                    | (u32::from(slot_id) << 24),
            ),
        }
    }

    /// Decode; `None` if the type is not a command.
    #[must_use]
    pub fn decode(t: &Trb) -> Option<Self> {
        use CommandControl as C;
        let c = C(t.control());
        let slot_id = c.get(C::SLOT_ID) as u8;
        let ep_id = c.get(C::EP_ID) as u8;
        let flag9 = c.is_set(C::FLAG9);
        let p = t.parameter();
        Some(match t.trb_type()? {
            TrbType::NoOpCommand => Self::NoOp,
            TrbType::EnableSlot => Self::EnableSlot { slot_type: ep_id },
            TrbType::DisableSlot => Self::DisableSlot { slot_id },
            TrbType::AddressDevice => Self::AddressDevice {
                input_context: p & !0xf,
                slot_id,
                bsr: flag9,
            },
            TrbType::ConfigureEndpoint => Self::ConfigureEndpoint {
                input_context: p & !0xf,
                slot_id,
                deconfigure: flag9,
            },
            TrbType::EvaluateContext => Self::EvaluateContext {
                input_context: p & !0xf,
                slot_id,
            },
            TrbType::ResetEndpoint => Self::ResetEndpoint {
                slot_id,
                ep_id,
                transfer_state_preserve: flag9,
            },
            TrbType::StopEndpoint => Self::StopEndpoint {
                slot_id,
                ep_id,
                suspend: c.is_set(C::SP),
            },
            TrbType::SetTrDequeuePointer => Self::SetTrDequeuePointer {
                slot_id,
                ep_id,
                stream_id: (t.status() >> 16) as u16,
                pointer: p & !0xf,
                dcs: p & 1 != 0,
                sct: ((p >> 1) & 0x7) as u8,
            },
            TrbType::ResetDevice => Self::ResetDevice { slot_id },
            TrbType::ForceEvent => Self::ForceEvent {
                event_trb: p & !0xf,
                vf_interrupter_target: (t.status() >> 22) as u16,
                vf_id: (t.control() >> 16) as u8,
            },
            TrbType::NegotiateBandwidth => Self::NegotiateBandwidth { slot_id },
            TrbType::SetLatencyToleranceValue => Self::SetLatencyToleranceValue {
                belt: ((t.control() >> 16) & 0xfff) as u16,
            },
            TrbType::GetPortBandwidth => Self::GetPortBandwidth {
                context: p & !0xf,
                dev_speed: ep_id & 0xf,
                hub_slot_id: slot_id,
            },
            TrbType::ForceHeader => Self::ForceHeader {
                header: [t.dw[0] & !0x1f, t.dw[1], t.dw[2]],
                packet_type: (t.dw[0] & 0x1f) as u8,
                root_hub_port: slot_id,
            },
            TrbType::GetExtendedProperty => Self::GetExtendedProperty {
                context: p & !0xf,
                eci: t.status() as u16,
                sub_type: ((t.control() >> 16) & 0x7) as u8,
                ep_id: ((t.control() >> 19) & 0x1f) as u8,
                slot_id,
            },
            TrbType::SetExtendedProperty => Self::SetExtendedProperty {
                eci: t.status() as u16,
                capability_parameter: (t.status() >> 16) as u8,
                sub_type: ((t.control() >> 16) & 0x7) as u8,
                ep_id: ((t.control() >> 19) & 0x1f) as u8,
                slot_id,
            },
            _ => return None,
        })
    }

    /// The Slot ID a command addresses, if it has one.
    #[inline]
    #[must_use]
    pub const fn slot_id(&self) -> Option<u8> {
        match *self {
            Self::DisableSlot { slot_id }
            | Self::AddressDevice { slot_id, .. }
            | Self::ConfigureEndpoint { slot_id, .. }
            | Self::EvaluateContext { slot_id, .. }
            | Self::ResetEndpoint { slot_id, .. }
            | Self::StopEndpoint { slot_id, .. }
            | Self::SetTrDequeuePointer { slot_id, .. }
            | Self::ResetDevice { slot_id }
            | Self::NegotiateBandwidth { slot_id }
            | Self::GetExtendedProperty { slot_id, .. }
            | Self::SetExtendedProperty { slot_id, .. } => Some(slot_id),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// Event TRBs (6.4.2).
// ---------------------------------------------------------------------------

/// Transfer Event (6.4.2.1; Linux `struct xhci_transfer_event`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct TransferEvent {
    /// TRB Pointer: bus address of the transfer TRB that generated the
    /// event, or the Event Data TRB's data when `event_data`.
    pub trb_pointer: u64,
    /// TRB Transfer Length: bytes *not* transferred of the TRB (or, with
    /// `event_data`, the EDTLA: bytes transferred for the TD), 24 bits.
    pub residual: u32,
    /// Completion Code.
    pub code: CompletionCode,
    /// Event Data: the pointer field is the Event Data TRB's payload.
    pub event_data: bool,
    /// Endpoint ID (DCI), 1..=31.
    pub ep_id: u8,
    /// Slot ID.
    pub slot_id: u8,
}

/// Command Completion Event (6.4.2.2; Linux `struct xhci_event_cmd`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct CommandCompletionEvent {
    /// Command TRB Pointer: bus address of the completed command TRB.
    pub trb_pointer: u64,
    /// Command Completion Parameter, 24 bits.
    pub parameter: u32,
    /// Completion Code.
    pub code: CompletionCode,
    /// VF ID.
    pub vf_id: u8,
    /// Slot ID: the one assigned by Enable Slot, or the command's slot.
    pub slot_id: u8,
}

/// Any event TRB (6.4.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Event {
    /// Transfer Event.
    Transfer(TransferEvent),
    /// Command Completion Event.
    CommandCompletion(CommandCompletionEvent),
    /// Port Status Change Event (6.4.2.3).
    PortStatusChange {
        /// Port ID, 1-based.
        port_id: u8,
        /// Completion Code, always Success.
        code: CompletionCode,
    },
    /// Bandwidth Request Event (6.4.2.4).
    BandwidthRequest {
        /// Slot ID.
        slot_id: u8,
        /// Completion Code.
        code: CompletionCode,
    },
    /// Doorbell Event (6.4.2.5), virtualization.
    Doorbell {
        /// DB Reason, 5 bits.
        reason: u8,
        /// VF ID.
        vf_id: u8,
        /// Slot ID.
        slot_id: u8,
        /// Completion Code.
        code: CompletionCode,
    },
    /// Host Controller Event (6.4.2.6): Event Ring Full, etc.
    HostController {
        /// Completion Code.
        code: CompletionCode,
    },
    /// Device Notification Event (6.4.2.7).
    DeviceNotification {
        /// Notification Type, 4 bits (1 = Function Wake).
        notification_type: u8,
        /// Device Notification Data, 56 bits.
        data: u64,
        /// Slot ID.
        slot_id: u8,
        /// Completion Code.
        code: CompletionCode,
    },
    /// MFINDEX Wrap Event (6.4.2.8).
    MfindexWrap {
        /// Completion Code.
        code: CompletionCode,
    },
    /// A vendor-defined event type (48..=63), returned raw.
    Vendor {
        /// The type field.
        trb_type: u8,
        /// The raw TRB.
        trb: Trb,
    },
}

#[inline(always)]
fn event_status(param: u32, code: CompletionCode) -> u32 {
    EventStatus(0)
        .with(EventStatus::PARAM, param)
        .with(EventStatus::CODE, u32::from(code.raw()))
        .0
}

#[inline(always)]
fn event_control(ty: TrbType, slot_id: u8, cycle: bool) -> EventControl {
    EventControl(ty.control())
        .with(EventControl::C, u32::from(cycle))
        .with(EventControl::SLOT_ID, u32::from(slot_id))
}

impl Event {
    /// Decode an event TRB. `nec_host` makes vendor type 48 decode as a
    /// Command Completion Event (Linux `handle_vendor_event` with
    /// `XHCI_NEC_HOST`). Returns `None` for a reserved type.
    #[inline]
    #[must_use]
    pub fn decode(t: &Trb, nec_host: bool) -> Option<Self> {
        let raw = t.type_raw();
        let Some(ty) = TrbType::from_raw(raw) else {
            if raw >= TrbType::VENDOR_DEFINED_LOW {
                if nec_host && raw == TrbType::NEC_CMD_COMPLETION {
                    return Some(Self::CommandCompletion(CommandCompletionEvent::decode(t)));
                }
                return Some(Self::Vendor {
                    trb_type: raw,
                    trb: *t,
                });
            }
            return None;
        };
        let c = EventControl(t.control());
        let s = EventStatus(t.status());
        let code = CompletionCode::from_raw(s.get(EventStatus::CODE) as u8);
        let slot_id = c.get(EventControl::SLOT_ID) as u8;
        Some(match ty {
            TrbType::TransferEvent => Self::Transfer(TransferEvent::decode(t)),
            TrbType::CommandCompletionEvent => {
                Self::CommandCompletion(CommandCompletionEvent::decode(t))
            }
            TrbType::PortStatusChangeEvent => Self::PortStatusChange {
                port_id: (t.dw[0] >> 24) as u8,
                code,
            },
            TrbType::BandwidthRequestEvent => Self::BandwidthRequest { slot_id, code },
            TrbType::DoorbellEvent => Self::Doorbell {
                reason: (t.dw[0] & 0x1f) as u8,
                vf_id: (t.control() >> 16) as u8,
                slot_id,
                code,
            },
            TrbType::HostControllerEvent => Self::HostController { code },
            TrbType::DeviceNotificationEvent => Self::DeviceNotification {
                notification_type: ((t.dw[0] >> 4) & 0xf) as u8,
                data: t.parameter() >> 8,
                slot_id,
                code,
            },
            TrbType::MfindexWrapEvent => Self::MfindexWrap { code },
            _ => return None,
        })
    }

    /// Encode with the given cycle bit (used by device models and tests).
    #[must_use]
    pub fn encode(&self, cycle: bool) -> Trb {
        match *self {
            Self::Transfer(e) => e.encode(cycle),
            Self::CommandCompletion(e) => e.encode(cycle),
            Self::PortStatusChange { port_id, code } => Trb::new(
                u32::from(port_id) << 24,
                0,
                event_status(0, code),
                event_control(TrbType::PortStatusChangeEvent, 0, cycle).0,
            ),
            Self::BandwidthRequest { slot_id, code } => Trb::new(
                0,
                0,
                event_status(0, code),
                event_control(TrbType::BandwidthRequestEvent, slot_id, cycle).0,
            ),
            Self::Doorbell {
                reason,
                vf_id,
                slot_id,
                code,
            } => Trb::new(
                u32::from(reason & 0x1f),
                0,
                event_status(0, code),
                event_control(TrbType::DoorbellEvent, slot_id, cycle).0 | (u32::from(vf_id) << 16),
            ),
            Self::HostController { code } => Trb::new(
                0,
                0,
                event_status(0, code),
                event_control(TrbType::HostControllerEvent, 0, cycle).0,
            ),
            Self::DeviceNotification {
                notification_type,
                data,
                slot_id,
                code,
            } => Trb::from_parts(
                ((data & ((1 << 56) - 1)) << 8) | (u64::from(notification_type & 0xf) << 4),
                event_status(0, code),
                event_control(TrbType::DeviceNotificationEvent, slot_id, cycle).0,
            ),
            Self::MfindexWrap { code } => Trb::new(
                0,
                0,
                event_status(0, code),
                event_control(TrbType::MfindexWrapEvent, 0, cycle).0,
            ),
            Self::Vendor { trb, .. } => trb.with_cycle(cycle),
        }
    }

    /// The completion code carried by the event.
    #[inline]
    #[must_use]
    pub fn code(&self) -> CompletionCode {
        match *self {
            Self::Transfer(e) => e.code,
            Self::CommandCompletion(e) => e.code,
            Self::PortStatusChange { code, .. }
            | Self::BandwidthRequest { code, .. }
            | Self::Doorbell { code, .. }
            | Self::HostController { code }
            | Self::DeviceNotification { code, .. }
            | Self::MfindexWrap { code } => code,
            Self::Vendor { trb, .. } => {
                CompletionCode::from_raw(EventStatus(trb.status()).get(EventStatus::CODE) as u8)
            }
        }
    }
}

impl TransferEvent {
    /// Decode (type already checked).
    #[inline(always)]
    #[must_use]
    pub fn decode(t: &Trb) -> Self {
        let c = EventControl(t.control());
        let s = EventStatus(t.status());
        Self {
            trb_pointer: t.parameter(),
            residual: s.get(EventStatus::PARAM),
            code: CompletionCode::from_raw(s.get(EventStatus::CODE) as u8),
            event_data: c.is_set(EventControl::ED),
            ep_id: c.get(EventControl::EP_ID) as u8,
            slot_id: c.get(EventControl::SLOT_ID) as u8,
        }
    }
    /// Encode.
    #[inline]
    #[must_use]
    pub fn encode(&self, cycle: bool) -> Trb {
        Trb::from_parts(
            self.trb_pointer,
            event_status(self.residual, self.code),
            event_control(TrbType::TransferEvent, self.slot_id, cycle)
                .with(EventControl::ED, u32::from(self.event_data))
                .with(EventControl::EP_ID, u32::from(self.ep_id))
                .0,
        )
    }
}

impl CommandCompletionEvent {
    /// Decode (type already checked).
    #[inline(always)]
    #[must_use]
    pub fn decode(t: &Trb) -> Self {
        let c = EventControl(t.control());
        let s = EventStatus(t.status());
        Self {
            trb_pointer: t.parameter(),
            parameter: s.get(EventStatus::PARAM),
            code: CompletionCode::from_raw(s.get(EventStatus::CODE) as u8),
            vf_id: (t.control() >> 16) as u8,
            slot_id: c.get(EventControl::SLOT_ID) as u8,
        }
    }
    /// Encode.
    #[inline]
    #[must_use]
    pub fn encode(&self, cycle: bool) -> Trb {
        Trb::from_parts(
            self.trb_pointer & !0xf,
            event_status(self.parameter, self.code),
            event_control(TrbType::CommandCompletionEvent, self.slot_id, cycle).0
                | (u32::from(self.vf_id) << 16),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;

    fn flags() -> impl Strategy<Value = NormalFlags> {
        (
            any::<bool>(),
            any::<bool>(),
            any::<bool>(),
            any::<bool>(),
            any::<bool>(),
            any::<bool>(),
            any::<bool>(),
        )
            .prop_map(|(ent, isp, ns, chain, ioc, idt, bei)| NormalFlags {
                ent,
                isp,
                ns,
                chain,
                ioc,
                idt,
                bei,
            })
    }

    fn setup() -> impl Strategy<Value = SetupPacket> {
        (
            any::<u8>(),
            any::<u8>(),
            any::<u16>(),
            any::<u16>(),
            any::<u16>(),
        )
            .prop_map(
                |(request_type, request, value, index, length)| SetupPacket {
                    request_type,
                    request,
                    value,
                    index,
                    length,
                },
            )
    }

    fn code() -> impl Strategy<Value = CompletionCode> {
        any::<u8>().prop_map(CompletionCode::from_raw)
    }

    fn transfer_trb() -> impl Strategy<Value = TransferTrb> {
        prop_oneof![
            (any::<u64>(), 0u32..(1 << 17), 0u8..32, 0u16..1024, flags()).prop_map(
                |(buffer, length, td_size, interrupter, flags)| TransferTrb::Normal(Normal {
                    buffer,
                    length,
                    td_size,
                    interrupter,
                    flags
                })
            ),
            (
                setup(),
                0u16..1024,
                prop_oneof![
                    Just(TransferType::NoData),
                    Just(TransferType::Out),
                    Just(TransferType::In)
                ],
                any::<bool>()
            )
                .prop_map(|(setup, interrupter, trt, ioc)| TransferTrb::SetupStage(
                    SetupStage {
                        setup,
                        interrupter,
                        trt,
                        ioc
                    }
                )),
            (
                any::<u64>(),
                0u32..(1 << 17),
                0u8..32,
                0u16..1024,
                any::<bool>(),
                flags()
            )
                .prop_map(
                    |(buffer, length, td_size, interrupter, dir_in, mut flags)| {
                        flags.bei = false;
                        TransferTrb::DataStage(DataStage {
                            buffer,
                            length,
                            td_size,
                            interrupter,
                            dir_in,
                            flags,
                        })
                    }
                ),
            (
                0u16..1024,
                any::<bool>(),
                any::<bool>(),
                any::<bool>(),
                any::<bool>()
            )
                .prop_map(|(interrupter, dir_in, ent, chain, ioc)| {
                    TransferTrb::StatusStage(StatusStage {
                        interrupter,
                        dir_in,
                        ent,
                        chain,
                        ioc,
                    })
                }),
            (
                any::<u64>(),
                0u32..(1 << 17),
                0u8..32,
                0u16..1024,
                0u8..4,
                0u8..16,
                0u16..2048,
                any::<bool>(),
                flags()
            )
                .prop_map(
                    |(buffer, length, td_size, interrupter, tbc, tlbpc, frame_id, sia, flags)| {
                        TransferTrb::Isoch(Isoch {
                            buffer,
                            length,
                            td_size,
                            interrupter,
                            tbc,
                            tlbpc,
                            frame_id,
                            sia,
                            flags,
                        })
                    }
                ),
            (
                any::<u64>(),
                0u16..1024,
                any::<bool>(),
                any::<bool>(),
                any::<bool>()
            )
                .prop_map(|(segment, interrupter, toggle_cycle, chain, ioc)| {
                    TransferTrb::Link(Link {
                        segment: segment & !0xf,
                        interrupter,
                        toggle_cycle,
                        chain,
                        ioc,
                    })
                }),
            (
                any::<u64>(),
                0u16..1024,
                any::<bool>(),
                any::<bool>(),
                any::<bool>(),
                any::<bool>()
            )
                .prop_map(|(data, interrupter, ent, chain, ioc, bei)| {
                    TransferTrb::EventData(EventData {
                        data,
                        interrupter,
                        ent,
                        chain,
                        ioc,
                        bei,
                    })
                }),
            (0u16..1024, any::<bool>(), any::<bool>(), any::<bool>()).prop_map(
                |(interrupter, ent, chain, ioc)| TransferTrb::NoOp(NoOp {
                    interrupter,
                    ent,
                    chain,
                    ioc
                })
            ),
        ]
    }

    fn command() -> impl Strategy<Value = Command> {
        let ptr = any::<u64>().prop_map(|p| p & !0xf);
        prop_oneof![
            Just(Command::NoOp),
            (0u8..32).prop_map(|slot_type| Command::EnableSlot { slot_type }),
            any::<u8>().prop_map(|slot_id| Command::DisableSlot { slot_id }),
            (ptr.clone(), any::<u8>(), any::<bool>()).prop_map(|(input_context, slot_id, bsr)| {
                Command::AddressDevice {
                    input_context,
                    slot_id,
                    bsr,
                }
            }),
            (ptr.clone(), any::<u8>(), any::<bool>()).prop_map(
                |(input_context, slot_id, deconfigure)| Command::ConfigureEndpoint {
                    input_context,
                    slot_id,
                    deconfigure
                }
            ),
            (ptr.clone(), any::<u8>()).prop_map(|(input_context, slot_id)| {
                Command::EvaluateContext {
                    input_context,
                    slot_id,
                }
            }),
            (any::<u8>(), 0u8..32, any::<bool>()).prop_map(
                |(slot_id, ep_id, transfer_state_preserve)| Command::ResetEndpoint {
                    slot_id,
                    ep_id,
                    transfer_state_preserve
                }
            ),
            (any::<u8>(), 0u8..32, any::<bool>()).prop_map(|(slot_id, ep_id, suspend)| {
                Command::StopEndpoint {
                    slot_id,
                    ep_id,
                    suspend,
                }
            }),
            (
                any::<u8>(),
                0u8..32,
                any::<u16>(),
                ptr.clone(),
                any::<bool>(),
                0u8..8
            )
                .prop_map(|(slot_id, ep_id, stream_id, pointer, dcs, sct)| {
                    Command::SetTrDequeuePointer {
                        slot_id,
                        ep_id,
                        stream_id,
                        pointer,
                        dcs,
                        sct,
                    }
                }),
            any::<u8>().prop_map(|slot_id| Command::ResetDevice { slot_id }),
            (ptr.clone(), 0u16..1024, any::<u8>()).prop_map(
                |(event_trb, vf_interrupter_target, vf_id)| Command::ForceEvent {
                    event_trb,
                    vf_interrupter_target,
                    vf_id
                }
            ),
            any::<u8>().prop_map(|slot_id| Command::NegotiateBandwidth { slot_id }),
            (0u16..4096).prop_map(|belt| Command::SetLatencyToleranceValue { belt }),
            (ptr.clone(), 0u8..16, any::<u8>()).prop_map(|(context, dev_speed, hub_slot_id)| {
                Command::GetPortBandwidth {
                    context,
                    dev_speed,
                    hub_slot_id,
                }
            }),
            (
                any::<u32>(),
                any::<u32>(),
                any::<u32>(),
                0u8..32,
                any::<u8>()
            )
                .prop_map(|(h0, h1, h2, packet_type, root_hub_port)| {
                    Command::ForceHeader {
                        header: [h0 & !0x1f, h1, h2],
                        packet_type,
                        root_hub_port,
                    }
                }),
            (ptr.clone(), any::<u16>(), 0u8..8, 0u8..32, any::<u8>()).prop_map(
                |(context, eci, sub_type, ep_id, slot_id)| Command::GetExtendedProperty {
                    context,
                    eci,
                    sub_type,
                    ep_id,
                    slot_id
                }
            ),
            (any::<u16>(), any::<u8>(), 0u8..8, 0u8..32, any::<u8>()).prop_map(
                |(eci, capability_parameter, sub_type, ep_id, slot_id)| {
                    Command::SetExtendedProperty {
                        eci,
                        capability_parameter,
                        sub_type,
                        ep_id,
                        slot_id,
                    }
                }
            ),
        ]
    }

    fn event() -> impl Strategy<Value = Event> {
        prop_oneof![
            (
                any::<u64>(),
                0u32..(1 << 24),
                code(),
                any::<bool>(),
                0u8..32,
                any::<u8>()
            )
                .prop_map(
                    |(trb_pointer, residual, code, event_data, ep_id, slot_id)| Event::Transfer(
                        TransferEvent {
                            trb_pointer,
                            residual,
                            code,
                            event_data,
                            ep_id,
                            slot_id
                        }
                    )
                ),
            (
                any::<u64>(),
                0u32..(1 << 24),
                code(),
                any::<u8>(),
                any::<u8>()
            )
                .prop_map(|(trb_pointer, parameter, code, vf_id, slot_id)| {
                    Event::CommandCompletion(CommandCompletionEvent {
                        trb_pointer: trb_pointer & !0xf,
                        parameter,
                        code,
                        vf_id,
                        slot_id,
                    })
                }),
            (any::<u8>(), code())
                .prop_map(|(port_id, code)| Event::PortStatusChange { port_id, code }),
            (any::<u8>(), code())
                .prop_map(|(slot_id, code)| Event::BandwidthRequest { slot_id, code }),
            (0u8..32, any::<u8>(), any::<u8>(), code()).prop_map(
                |(reason, vf_id, slot_id, code)| Event::Doorbell {
                    reason,
                    vf_id,
                    slot_id,
                    code
                }
            ),
            code().prop_map(|code| Event::HostController { code }),
            (0u8..16, any::<u64>(), any::<u8>(), code()).prop_map(
                |(notification_type, data, slot_id, code)| Event::DeviceNotification {
                    notification_type,
                    data: data & ((1 << 56) - 1),
                    slot_id,
                    code
                }
            ),
            code().prop_map(|code| Event::MfindexWrap { code }),
        ]
    }

    proptest! {
        #[test]
        fn trb_bytes_roundtrip(dw0: u32, dw1: u32, dw2: u32, dw3: u32) {
            let t = Trb::new(dw0, dw1, dw2, dw3);
            prop_assert_eq!(Trb::from_bytes(&t.to_bytes()), t);
            prop_assert_eq!(Trb::from_parts(t.parameter(), t.status(), t.control()), t);
        }

        #[test]
        fn transfer_trb_roundtrip(x in transfer_trb(), cycle: bool) {
            let t = x.encode(cycle);
            prop_assert_eq!(t.cycle(), cycle);
            prop_assert_eq!(TransferTrb::decode(&t), Some(x));
        }

        #[test]
        fn command_roundtrip(x in command(), cycle: bool) {
            let t = x.encode(cycle);
            prop_assert_eq!(t.cycle(), cycle);
            prop_assert!(t.trb_type().unwrap().is_command());
            prop_assert_eq!(Command::decode(&t), Some(x));
        }

        #[test]
        fn event_roundtrip(x in event(), cycle: bool) {
            let t = x.encode(cycle);
            prop_assert_eq!(t.cycle(), cycle);
            prop_assert_eq!(Event::decode(&t, false), Some(x));
            prop_assert_eq!(Event::decode(&t, false).unwrap().code(), x.code());
        }

        #[test]
        fn completion_code_roundtrip(v: u8) {
            prop_assert_eq!(CompletionCode::from_raw(v).raw(), v);
        }

        #[test]
        fn trb_type_roundtrip(v in 0u8..64) {
            if let Some(t) = TrbType::from_raw(v) {
                prop_assert_eq!(t as u8, v);
                prop_assert_eq!((t.control() >> 10) as u8, v);
            }
        }

        #[test]
        fn noop_keeps_only_cycle(dw0: u32, dw1: u32, dw2: u32, dw3: u32) {
            let t = Trb::new(dw0, dw1, dw2, dw3);
            let n = t.to_noop(TrbType::NoOpCommand);
            if t.is_link() {
                prop_assert_eq!(n, t);
            } else {
                prop_assert_eq!(n.cycle(), t.cycle());
                prop_assert_eq!(n.trb_type(), Some(TrbType::NoOpCommand));
                prop_assert_eq!(n.parameter(), 0);
                prop_assert_eq!(n.status(), 0);
            }
        }
    }

    #[test]
    fn linux_field_positions() {
        // Spot checks against the Linux macros.
        let t = Command::EnableSlot { slot_type: 0 }.encode(true);
        assert_eq!(t.control(), (9 << 10) | 1);
        let t = Command::StopEndpoint {
            slot_id: 3,
            ep_id: 5,
            suspend: true,
        }
        .encode(false);
        assert_eq!(t.control(), (15 << 10) | (5 << 16) | (1 << 23) | (3 << 24));
        let t = Command::AddressDevice {
            input_context: 0x1000,
            slot_id: 1,
            bsr: true,
        }
        .encode(false);
        assert_eq!(t.control(), (11 << 10) | (1 << 9) | (1 << 24));
        assert_eq!(t.parameter(), 0x1000);
        let e = TransferEvent {
            trb_pointer: 0x20,
            residual: 7,
            code: CompletionCode::ShortPacket,
            event_data: false,
            ep_id: 2,
            slot_id: 4,
        }
        .encode(true);
        assert_eq!(e.status(), 7 | (13 << 24));
        assert_eq!(e.control(), 1 | (32 << 10) | (2 << 16) | (4 << 24));
        let n = Normal {
            buffer: 0,
            length: 0x1ffff,
            td_size: 31,
            interrupter: 0,
            flags: NormalFlags {
                ioc: true,
                chain: true,
                isp: true,
                ..Default::default()
            },
        }
        .encode(true);
        assert_eq!(n.status(), 0x1ffff | (31 << 17));
        assert_eq!(n.control(), 1 | (1 << 2) | (1 << 4) | (1 << 5) | (1 << 10));
    }
}
