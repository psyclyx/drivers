//! Device, Input and Input Control contexts (spec 6.2; Linux
//! `struct xhci_slot_ctx`, `struct xhci_ep_ctx`,
//! `struct xhci_input_control_ctx` and the `xhci_get_*_ctx` helpers).
//!
//! A context element is 32 bytes, or 64 when HCCPARAMS1.CSZ is set; the
//! extra 32 bytes are reserved for the controller. A Device Context is 32
//! elements (slot + 31 endpoints indexed by DCI); an Input Context is the
//! Input Control Context followed by the same 32.

use hw::bitfield;

use crate::regs::Speed;
use crate::wire::usb::{EndpointDescriptor, SsEndpointCompanion, TransferKind};

/// Context element size, from HCCPARAMS1.CSZ (Linux `CTX_SIZE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum ContextSize {
    /// 32-byte contexts.
    Bytes32 = 32,
    /// 64-byte contexts.
    Bytes64 = 64,
}

impl ContextSize {
    /// Element size in bytes.
    #[inline(always)]
    #[must_use]
    pub const fn bytes(self) -> usize {
        self as usize
    }
}

/// Number of endpoint contexts in a device context (DCI 1..=31; Linux
/// `EP_CTX_PER_DEV`).
pub const EP_CONTEXTS: usize = 31;

/// Byte length of a Device Context: slot + 31 endpoints.
#[inline]
#[must_use]
pub const fn device_context_len(csz: ContextSize) -> usize {
    32 * csz.bytes()
}
/// Byte length of an Input Context: control + slot + 31 endpoints.
#[inline]
#[must_use]
pub const fn input_context_len(csz: ContextSize) -> usize {
    33 * csz.bytes()
}
/// Byte offset of context `dci` (0 = slot, 1..=31 = endpoint DCI) in a
/// Device Context (Linux `xhci_get_slot_ctx`/`xhci_get_ep_ctx` for
/// `XHCI_CTX_TYPE_DEVICE`).
#[inline]
#[must_use]
pub const fn device_context_offset(csz: ContextSize, dci: u8) -> usize {
    dci as usize * csz.bytes()
}
/// Byte offset of context `dci` in an Input Context (0 = slot), one element
/// past the Input Control Context (Linux `XHCI_CTX_TYPE_INPUT`).
#[inline]
#[must_use]
pub const fn input_context_offset(csz: ContextSize, dci: u8) -> usize {
    (dci as usize + 1) * csz.bytes()
}

/// Device Context Index of an endpoint (spec 4.5.1, Linux
/// `xhci_get_endpoint_index() + 1`): 1 for the default control endpoint,
/// `2 * number` for OUT, `2 * number + 1` for IN.
#[inline]
#[must_use]
pub const fn dci(ep_number: u8, dir_in: bool) -> u8 {
    if ep_number == 0 {
        1
    } else {
        (ep_number & 0xf) * 2 + dir_in as u8
    }
}
/// Linux's zero-based endpoint index for a DCI (`TRB_TO_EP_INDEX`).
#[inline]
#[must_use]
pub const fn ep_index(dci: u8) -> u8 {
    dci.saturating_sub(1)
}

bitfield! {
    /// Slot Context dword 0 (6.2.2 figure 6-7; Linux `dev_info`).
    pub struct SlotCtx0(u32) {
        /// Route String (Linux `ROUTE_STRING_MASK`).
        ROUTE_STRING: [0..20],
        /// Speed, a PSIV (Linux `DEV_SPEED`).
        SPEED: [20..24],
        /// Multi-TT (Linux `DEV_MTT`).
        MTT: [25],
        /// Hub (Linux `DEV_HUB`).
        HUB: [26],
        /// Context Entries: index of the last valid endpoint context
        /// (Linux `LAST_CTX`).
        CONTEXT_ENTRIES: [27..32],
    }
}

bitfield! {
    /// Slot Context dword 1 (Linux `dev_info2`).
    pub struct SlotCtx1(u32) {
        /// Max Exit Latency, microseconds (Linux `MAX_EXIT`).
        MAX_EXIT_LATENCY: [0..16],
        /// Root Hub Port Number (Linux `ROOT_HUB_PORT`).
        ROOT_HUB_PORT: [16..24],
        /// Number of Ports (hubs only; Linux `XHCI_MAX_PORTS`).
        NUM_PORTS: [24..32],
    }
}

bitfield! {
    /// Slot Context dword 2 (Linux `tt_info`).
    pub struct SlotCtx2(u32) {
        /// Parent Hub Slot ID (Linux `TT_SLOT`).
        TT_HUB_SLOT_ID: [0..8],
        /// Parent Port Number (Linux `TT_PORT`).
        TT_PORT_NUMBER: [8..16],
        /// TT Think Time (Linux `TT_THINK_TIME`).
        TTT: [16..18],
        /// Interrupter Target.
        INTERRUPTER_TARGET: [22..32],
    }
}

bitfield! {
    /// Slot Context dword 3 (Linux `dev_state`).
    pub struct SlotCtx3(u32) {
        /// USB Device Address, assigned by the controller (Linux `DEV_ADDR_MASK`).
        USB_DEVICE_ADDRESS: [0..8],
        /// Slot State (Linux `SLOT_STATE`).
        SLOT_STATE: [27..32],
    }
}

/// Slot State (6.2.2.1 table 6-7; Linux `SLOT_STATE_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SlotState {
    /// 0: Disabled (or Enabled; the controller does not distinguish).
    DisabledEnabled,
    /// 1: Default (after Address Device with BSR).
    Default,
    /// 2: Addressed.
    Addressed,
    /// 3: Configured.
    Configured,
    /// Reserved values.
    Reserved(u8),
}

impl SlotState {
    /// Decode a 5-bit field.
    #[inline]
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v {
            0 => Self::DisabledEnabled,
            1 => Self::Default,
            2 => Self::Addressed,
            3 => Self::Configured,
            v => Self::Reserved(v & 0x1f),
        }
    }
    /// Encode.
    #[inline]
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::DisabledEnabled => 0,
            Self::Default => 1,
            Self::Addressed => 2,
            Self::Configured => 3,
            Self::Reserved(v) => v,
        }
    }
}

/// Slot Context (6.2.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SlotContext {
    /// Route String, 20 bits (0 for a device on a root port).
    pub route_string: u32,
    /// Speed, a Protocol Speed ID (the PORTSC value; Linux `SLOT_SPEED_*`).
    pub speed: u8,
    /// Multi-TT.
    pub mtt: bool,
    /// Hub.
    pub hub: bool,
    /// Context Entries: index of the last valid endpoint context, 1..=31.
    pub context_entries: u8,
    /// Max Exit Latency, microseconds.
    pub max_exit_latency: u16,
    /// Root Hub Port Number, 1-based.
    pub root_hub_port: u8,
    /// Number of Ports (hubs).
    pub num_ports: u8,
    /// Parent Hub Slot ID (LS/FS device behind a HS hub).
    pub tt_hub_slot_id: u8,
    /// Parent Port Number.
    pub tt_port_number: u8,
    /// TT Think Time, 2 bits.
    pub ttt: u8,
    /// Interrupter Target, 10 bits.
    pub interrupter_target: u16,
    /// USB Device Address (output only).
    pub usb_device_address: u8,
    /// Slot State (output only).
    pub slot_state: SlotState,
}

impl Default for SlotContext {
    fn default() -> Self {
        Self {
            route_string: 0,
            speed: 0,
            mtt: false,
            hub: false,
            context_entries: 0,
            max_exit_latency: 0,
            root_hub_port: 0,
            num_ports: 0,
            tt_hub_slot_id: 0,
            tt_port_number: 0,
            ttt: 0,
            interrupter_target: 0,
            usb_device_address: 0,
            slot_state: SlotState::DisabledEnabled,
        }
    }
}

impl SlotContext {
    /// Only an xHC writing a device context owns the state and address
    /// fields (6.2.2). Clear them when copying output back to input.
    #[must_use]
    pub const fn for_input(self) -> Self {
        Self {
            usb_device_address: 0,
            slot_state: SlotState::DisabledEnabled,
            ..self
        }
    }

    /// Encode the 32 defined bytes (the rest of a 64-byte element is
    /// reserved and written as zero by the context writers).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; 32] {
        let d0 = SlotCtx0(0)
            .with(SlotCtx0::ROUTE_STRING, self.route_string)
            .with(SlotCtx0::SPEED, u32::from(self.speed))
            .with(SlotCtx0::MTT, u32::from(self.mtt))
            .with(SlotCtx0::HUB, u32::from(self.hub))
            .with(SlotCtx0::CONTEXT_ENTRIES, u32::from(self.context_entries));
        let d1 = SlotCtx1(0)
            .with(SlotCtx1::MAX_EXIT_LATENCY, u32::from(self.max_exit_latency))
            .with(SlotCtx1::ROOT_HUB_PORT, u32::from(self.root_hub_port))
            .with(SlotCtx1::NUM_PORTS, u32::from(self.num_ports));
        let d2 = SlotCtx2(0)
            .with(SlotCtx2::TT_HUB_SLOT_ID, u32::from(self.tt_hub_slot_id))
            .with(SlotCtx2::TT_PORT_NUMBER, u32::from(self.tt_port_number))
            .with(SlotCtx2::TTT, u32::from(self.ttt))
            .with(
                SlotCtx2::INTERRUPTER_TARGET,
                u32::from(self.interrupter_target),
            );
        let d3 = SlotCtx3(0)
            .with(
                SlotCtx3::USB_DEVICE_ADDRESS,
                u32::from(self.usb_device_address),
            )
            .with(SlotCtx3::SLOT_STATE, u32::from(self.slot_state.raw()));
        dwords_to_bytes([d0.0, d1.0, d2.0, d3.0, 0, 0, 0, 0])
    }

    /// Decode from the first 32 bytes of an element.
    #[must_use]
    pub fn from_bytes(b: &[u8; 32]) -> Self {
        let dw = bytes_to_dwords(b);
        let d0 = SlotCtx0(dw[0]);
        let d1 = SlotCtx1(dw[1]);
        let d2 = SlotCtx2(dw[2]);
        let d3 = SlotCtx3(dw[3]);
        Self {
            route_string: d0.get(SlotCtx0::ROUTE_STRING),
            speed: d0.get(SlotCtx0::SPEED) as u8,
            mtt: d0.is_set(SlotCtx0::MTT),
            hub: d0.is_set(SlotCtx0::HUB),
            context_entries: d0.get(SlotCtx0::CONTEXT_ENTRIES) as u8,
            max_exit_latency: d1.get(SlotCtx1::MAX_EXIT_LATENCY) as u16,
            root_hub_port: d1.get(SlotCtx1::ROOT_HUB_PORT) as u8,
            num_ports: d1.get(SlotCtx1::NUM_PORTS) as u8,
            tt_hub_slot_id: d2.get(SlotCtx2::TT_HUB_SLOT_ID) as u8,
            tt_port_number: d2.get(SlotCtx2::TT_PORT_NUMBER) as u8,
            ttt: d2.get(SlotCtx2::TTT) as u8,
            interrupter_target: d2.get(SlotCtx2::INTERRUPTER_TARGET) as u16,
            usb_device_address: d3.get(SlotCtx3::USB_DEVICE_ADDRESS) as u8,
            slot_state: SlotState::from_raw(d3.get(SlotCtx3::SLOT_STATE) as u8),
        }
    }

    /// The slot context for a device being addressed for the first time
    /// (Linux `xhci_setup_addressable_virt_dev()` steps 3 and 6): only the
    /// control endpoint is valid, speed from the port, root hub port, route
    /// string; `tt` is `(hub slot id, hub port, multi-TT)` for a LS/FS
    /// device behind a HS hub.
    #[must_use]
    pub fn for_new_device(
        route_string: u32,
        speed: Speed,
        root_hub_port: u8,
        tt: Option<(u8, u8, bool)>,
    ) -> Self {
        let mut ctx = Self {
            route_string: route_string & 0xf_ffff,
            speed: speed.default_psiv(),
            context_entries: 1,
            root_hub_port,
            ..Self::default()
        };
        if let Some((hub_slot, hub_port, multi_tt)) = tt {
            ctx.tt_hub_slot_id = hub_slot;
            ctx.tt_port_number = hub_port;
            ctx.mtt = multi_tt;
        }
        ctx
    }
}

/// Endpoint State (6.2.3 table 6-8; Linux `EP_STATE_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EpState {
    /// 0.
    Disabled,
    /// 1.
    Running,
    /// 2: halted; Reset Endpoint recovers it.
    Halted,
    /// 3: stopped by Stop Endpoint or after a Reset Endpoint.
    Stopped,
    /// 4: TRB Error.
    Error,
    /// Reserved values.
    Reserved(u8),
}

impl EpState {
    /// Decode a 3-bit field.
    #[inline]
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v {
            0 => Self::Disabled,
            1 => Self::Running,
            2 => Self::Halted,
            3 => Self::Stopped,
            4 => Self::Error,
            v => Self::Reserved(v & 0x7),
        }
    }
    /// Encode.
    #[inline]
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::Disabled => 0,
            Self::Running => 1,
            Self::Halted => 2,
            Self::Stopped => 3,
            Self::Error => 4,
            Self::Reserved(v) => v,
        }
    }
}

/// Endpoint Type (6.2.3 table 6-9; Linux `*_EP`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(u8)]
pub enum EpType {
    /// 0: Not Valid.
    #[default]
    NotValid = 0,
    /// 1.
    IsochOut = 1,
    /// 2.
    BulkOut = 2,
    /// 3.
    InterruptOut = 3,
    /// 4.
    Control = 4,
    /// 5.
    IsochIn = 5,
    /// 6.
    BulkIn = 6,
    /// 7.
    InterruptIn = 7,
}

impl EpType {
    /// Decode a 3-bit field.
    #[inline]
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v & 7 {
            1 => Self::IsochOut,
            2 => Self::BulkOut,
            3 => Self::InterruptOut,
            4 => Self::Control,
            5 => Self::IsochIn,
            6 => Self::BulkIn,
            7 => Self::InterruptIn,
            _ => Self::NotValid,
        }
    }
    /// From a descriptor's transfer kind and direction (Linux
    /// `xhci_get_endpoint_type`).
    #[inline]
    #[must_use]
    pub const fn from_kind(kind: TransferKind, dir_in: bool) -> Self {
        match (kind, dir_in) {
            (TransferKind::Control, _) => Self::Control,
            (TransferKind::Isochronous, false) => Self::IsochOut,
            (TransferKind::Isochronous, true) => Self::IsochIn,
            (TransferKind::Bulk, false) => Self::BulkOut,
            (TransferKind::Bulk, true) => Self::BulkIn,
            (TransferKind::Interrupt, false) => Self::InterruptOut,
            (TransferKind::Interrupt, true) => Self::InterruptIn,
        }
    }
    /// Is this an isochronous type?
    #[inline]
    #[must_use]
    pub const fn is_isoch(self) -> bool {
        matches!(self, Self::IsochIn | Self::IsochOut)
    }
    /// Is this an IN type (or control)?
    #[inline]
    #[must_use]
    pub const fn is_in(self) -> bool {
        matches!(
            self,
            Self::IsochIn | Self::BulkIn | Self::InterruptIn | Self::Control
        )
    }
}

bitfield! {
    /// Endpoint Context dword 0 (6.2.3 figure 6-9; Linux `ep_info`).
    pub struct EpCtx0(u32) {
        /// Endpoint State (Linux `EP_STATE_MASK`).
        EP_STATE: [0..3],
        /// Mult (Linux `EP_MULT`).
        MULT: [8..10],
        /// Max Primary Streams (Linux `EP_MAXPSTREAMS_MASK`).
        MAX_PSTREAMS: [10..15],
        /// Linear Stream Array (Linux `EP_HAS_LSA`).
        LSA: [15],
        /// Interval, `2^Interval * 125 us` (Linux `EP_INTERVAL`).
        INTERVAL: [16..24],
        /// Max ESIT Payload High (LEC hosts; Linux `EP_MAX_ESIT_PAYLOAD_HI`).
        MAX_ESIT_PAYLOAD_HI: [24..32],
    }
}

bitfield! {
    /// Endpoint Context dword 1 (Linux `ep_info2`).
    pub struct EpCtx1(u32) {
        /// Error Count (Linux `ERROR_COUNT`).
        CERR: [1..3],
        /// Endpoint Type (Linux `EP_TYPE`).
        EP_TYPE: [3..6],
        /// Host Initiate Disable.
        HID: [7],
        /// Max Burst Size (Linux `MAX_BURST`).
        MAX_BURST_SIZE: [8..16],
        /// Max Packet Size (Linux `MAX_PACKET`).
        MAX_PACKET_SIZE: [16..32],
    }
}

bitfield! {
    /// Endpoint Context dword 4 (Linux `tx_info`).
    pub struct EpCtx4(u32) {
        /// Average TRB Length (Linux `EP_AVG_TRB_LENGTH`).
        AVERAGE_TRB_LENGTH: [0..16],
        /// Max ESIT Payload Low (Linux `EP_MAX_ESIT_PAYLOAD_LO`).
        MAX_ESIT_PAYLOAD_LO: [16..32],
    }
}

/// Endpoint Context (6.2.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct EndpointContext {
    /// Endpoint State (output only).
    pub ep_state: EpState,
    /// Mult, 2 bits.
    pub mult: u8,
    /// Max Primary Streams, 5 bits.
    pub max_pstreams: u8,
    /// Linear Stream Array.
    pub lsa: bool,
    /// Interval exponent: service every `2^interval` microframes.
    pub interval: u8,
    /// Max ESIT Payload bits 23:16.
    pub max_esit_payload_hi: u8,
    /// Error Count, 2 bits (3 for everything but isoch).
    pub cerr: u8,
    /// Endpoint Type.
    pub ep_type: EpType,
    /// Host Initiate Disable (streams).
    pub hid: bool,
    /// Max Burst Size.
    pub max_burst_size: u8,
    /// Max Packet Size.
    pub max_packet_size: u16,
    /// TR Dequeue Pointer, 16-byte aligned.
    pub dequeue_pointer: u64,
    /// Dequeue Cycle State.
    pub dcs: bool,
    /// Average TRB Length.
    pub average_trb_length: u16,
    /// Max ESIT Payload bits 15:0.
    pub max_esit_payload_lo: u16,
}

impl Default for EndpointContext {
    fn default() -> Self {
        Self {
            ep_state: EpState::Disabled,
            mult: 0,
            max_pstreams: 0,
            lsa: false,
            interval: 0,
            max_esit_payload_hi: 0,
            cerr: 0,
            ep_type: EpType::NotValid,
            hid: false,
            max_burst_size: 0,
            max_packet_size: 0,
            dequeue_pointer: 0,
            dcs: false,
            average_trb_length: 0,
            max_esit_payload_lo: 0,
        }
    }
}

/// What `EndpointContext::from_descriptor` needs to know about the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HostInfo {
    /// HCIVERSION.
    pub hci_version: u16,
    /// HCCPARAMS2.LEC (Large ESIT Payload Capability).
    pub lec: bool,
    /// Interval clamps from the quirk table.
    pub limits: IntervalLimits,
}

/// Endpoint interval limits that some hosts need (Linux
/// `XHCI_LIMIT_ENDPOINT_INTERVAL_7` / `_9` in `xhci_endpoint_init`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IntervalLimits {
    /// Clamp periodic intervals of 9 (64 ms) and above to 8 (AMD, ATI).
    pub limit_9: bool,
    /// Clamp HS/SS periodic intervals of 7 and above to 6 (TI TUSB73x0).
    pub limit_7: bool,
}

impl EndpointContext {
    /// Encode the 32 defined bytes.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; 32] {
        let d0 = EpCtx0(0)
            .with(EpCtx0::EP_STATE, u32::from(self.ep_state.raw()))
            .with(EpCtx0::MULT, u32::from(self.mult))
            .with(EpCtx0::MAX_PSTREAMS, u32::from(self.max_pstreams))
            .with(EpCtx0::LSA, u32::from(self.lsa))
            .with(EpCtx0::INTERVAL, u32::from(self.interval))
            .with(
                EpCtx0::MAX_ESIT_PAYLOAD_HI,
                u32::from(self.max_esit_payload_hi),
            );
        let d1 = EpCtx1(0)
            .with(EpCtx1::CERR, u32::from(self.cerr))
            .with(EpCtx1::EP_TYPE, self.ep_type as u32)
            .with(EpCtx1::HID, u32::from(self.hid))
            .with(EpCtx1::MAX_BURST_SIZE, u32::from(self.max_burst_size))
            .with(EpCtx1::MAX_PACKET_SIZE, u32::from(self.max_packet_size));
        let deq = (self.dequeue_pointer & !0xf) | u64::from(self.dcs);
        let d4 = EpCtx4(0)
            .with(
                EpCtx4::AVERAGE_TRB_LENGTH,
                u32::from(self.average_trb_length),
            )
            .with(
                EpCtx4::MAX_ESIT_PAYLOAD_LO,
                u32::from(self.max_esit_payload_lo),
            );
        dwords_to_bytes([d0.0, d1.0, deq as u32, (deq >> 32) as u32, d4.0, 0, 0, 0])
    }

    /// Decode from the first 32 bytes of an element.
    #[must_use]
    pub fn from_bytes(b: &[u8; 32]) -> Self {
        let dw = bytes_to_dwords(b);
        let d0 = EpCtx0(dw[0]);
        let d1 = EpCtx1(dw[1]);
        let deq = u64::from(dw[2]) | (u64::from(dw[3]) << 32);
        let d4 = EpCtx4(dw[4]);
        Self {
            ep_state: EpState::from_raw(d0.get(EpCtx0::EP_STATE) as u8),
            mult: d0.get(EpCtx0::MULT) as u8,
            max_pstreams: d0.get(EpCtx0::MAX_PSTREAMS) as u8,
            lsa: d0.is_set(EpCtx0::LSA),
            interval: d0.get(EpCtx0::INTERVAL) as u8,
            max_esit_payload_hi: d0.get(EpCtx0::MAX_ESIT_PAYLOAD_HI) as u8,
            cerr: d1.get(EpCtx1::CERR) as u8,
            ep_type: EpType::from_raw(d1.get(EpCtx1::EP_TYPE) as u8),
            hid: d1.is_set(EpCtx1::HID),
            max_burst_size: d1.get(EpCtx1::MAX_BURST_SIZE) as u8,
            max_packet_size: d1.get(EpCtx1::MAX_PACKET_SIZE) as u16,
            dequeue_pointer: deq & !0xf,
            dcs: deq & 1 != 0,
            average_trb_length: d4.get(EpCtx4::AVERAGE_TRB_LENGTH) as u16,
            max_esit_payload_lo: d4.get(EpCtx4::MAX_ESIT_PAYLOAD_LO) as u16,
        }
    }

    /// The default control endpoint context for a newly addressed device
    /// (Linux `xhci_setup_addressable_virt_dev()` step 5): Control type,
    /// CErr 3, Max Burst 0, max packet by speed, Average TRB Length 8,
    /// dequeue at the start of the caller's EP0 ring with DCS = 1.
    #[must_use]
    pub fn for_ep0(max_packet: u16, ring_dequeue: u64, dcs: bool) -> Self {
        Self {
            ep_type: EpType::Control,
            cerr: 3,
            max_burst_size: 0,
            max_packet_size: max_packet,
            dequeue_pointer: ring_dequeue,
            dcs,
            average_trb_length: 8,
            ..Self::default()
        }
    }

    /// An endpoint context from its descriptor (Linux `xhci_endpoint_init()`
    /// without the allocation): interval per [`endpoint_interval`], Mult and
    /// Max Burst from the SuperSpeed companion (or the HS `wMaxPacketSize`
    /// multiplier), CErr 3 except for isoch, bulk max packet fixed to 512
    /// on HS and a power of two in `8..=64` on FS, Average TRB Length 8 for
    /// control on 1.0+ hosts and Max ESIT Payload otherwise.
    ///
    /// `host.lec` is HCCPARAMS2.LEC on a 1.1+ host (it only matters for isoch
    /// Mult).
    #[must_use]
    pub fn from_descriptor(
        desc: &EndpointDescriptor,
        companion: Option<&SsEndpointCompanion>,
        speed: Speed,
        host: HostInfo,
        ring_dequeue: u64,
        dcs: bool,
    ) -> Self {
        let HostInfo {
            hci_version,
            lec,
            limits,
        } = host;
        let kind = desc.kind();
        let ep_type = EpType::from_kind(kind, desc.is_in());
        let periodic = matches!(kind, TransferKind::Isochronous | TransferKind::Interrupt);
        let mut interval = endpoint_interval(speed, kind, desc.interval);
        if periodic {
            if limits.limit_9 && interval >= 9 {
                interval = 8;
            }
            if limits.limit_7 && speed >= Speed::High && interval >= 7 {
                interval = 6;
            }
        }
        let mut max_packet = desc.maxp();
        let max_burst = match (speed, companion) {
            (Speed::Super | Speed::SuperPlus, Some(c)) => c.max_burst,
            (Speed::High, _) if periodic => desc.maxp_mult() - 1,
            _ => 0,
        };
        // SuperSpeed isoch Mult lives in the companion unless the host has LEC.
        let mult = match (speed, companion) {
            (Speed::Super | Speed::SuperPlus, Some(c))
                if kind == TransferKind::Isochronous && !lec =>
            {
                c.attributes & 0x3
            }
            _ => 0,
        };
        if kind == TransferKind::Bulk {
            if speed == Speed::High {
                max_packet = 512;
            } else if speed == Speed::Full {
                max_packet = max_packet.max(1);
                let p = 1u16 << max_packet.ilog2();
                max_packet = p.clamp(8, 64);
            }
        }
        let max_esit_payload = max_esit_payload(desc, companion, speed);
        let avg_trb_len = if kind == TransferKind::Control && hci_version >= 0x100 {
            8
        } else {
            (max_esit_payload & 0xffff) as u16
        };
        Self {
            ep_state: EpState::Disabled,
            mult,
            max_pstreams: 0,
            lsa: false,
            interval,
            max_esit_payload_hi: (max_esit_payload >> 16) as u8,
            cerr: if kind == TransferKind::Isochronous {
                0
            } else {
                3
            },
            ep_type,
            hid: false,
            max_burst_size: max_burst,
            max_packet_size: max_packet,
            dequeue_pointer: ring_dequeue,
            dcs,
            average_trb_length: avg_trb_len,
            max_esit_payload_lo: (max_esit_payload & 0xffff) as u16,
        }
    }
}

/// Max ESIT Payload (spec 4.14.2; Linux `usb_endpoint_max_periodic_payload`):
/// bytes per service interval. Zero for non-periodic endpoints.
#[must_use]
pub fn max_esit_payload(
    desc: &EndpointDescriptor,
    companion: Option<&SsEndpointCompanion>,
    speed: Speed,
) -> u32 {
    if !matches!(
        desc.kind(),
        TransferKind::Isochronous | TransferKind::Interrupt
    ) {
        return 0;
    }
    match (speed, companion) {
        (Speed::Super | Speed::SuperPlus, Some(c)) => u32::from(c.bytes_per_interval),
        (Speed::Super | Speed::SuperPlus, None) => u32::from(desc.maxp()),
        _ => u32::from(desc.maxp()) * u32::from(desc.maxp_mult()),
    }
}

/// The Interval field for an endpoint (spec 6.2.3.6; Linux
/// `xhci_get_endpoint_interval()`), an exponent of 125 us microframes:
///
/// * HS/SS/SSP interrupt and isoch: `bInterval - 1`, clamped to `0..=15`;
/// * FS isoch: `bInterval - 1 + 3` (frames to microframes), capped at 15;
/// * FS interrupt and all LS periodic: `floor(log2(bInterval * 8))`
///   clamped to `3..=10`;
/// * HS control and bulk: the NAK rate `floor(log2(bInterval))` in `0..=15`,
///   0 when `bInterval` is 0;
/// * everything else 0.
#[must_use]
pub fn endpoint_interval(speed: Speed, kind: TransferKind, b_interval: u8) -> u8 {
    let periodic = matches!(kind, TransferKind::Isochronous | TransferKind::Interrupt);
    match speed {
        Speed::High if !periodic => {
            if b_interval == 0 {
                0
            } else {
                (7 - b_interval.leading_zeros() as u8).min(15)
            }
        }
        Speed::High | Speed::Super | Speed::SuperPlus if periodic => b_interval.clamp(1, 16) - 1,
        // Linux adds 3 without clamping, which can exceed the field's 0..=15
        // range for bInterval > 13; spec 6.2.3.6 limits Interval to 15.
        Speed::Full if kind == TransferKind::Isochronous => {
            (b_interval.clamp(1, 16) - 1 + 3).min(15)
        }
        Speed::Full | Speed::Low if periodic => {
            let uframes = u32::from(b_interval) * 8;
            let exp = if uframes == 0 { 0 } else { uframes.ilog2() };
            exp.clamp(3, 10) as u8
        }
        _ => 0,
    }
}

/// Input Control Context (6.2.5.1; Linux `struct xhci_input_control_ctx`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct InputControlContext {
    /// Drop Context flags: bit `dci` set drops endpoint `dci` (bits 0 and 1
    /// are reserved).
    pub drop_flags: u32,
    /// Add Context flags: bit 0 the slot context, bit `dci` endpoint `dci`
    /// (Linux `SLOT_FLAG`, `EP0_FLAG`, `ADD_EP`).
    pub add_flags: u32,
    /// Configuration Value (dword 7, xHCI 1.1 with CIC).
    pub configuration_value: u8,
    /// Interface Number.
    pub interface_number: u8,
    /// Alternate Setting.
    pub alternate_setting: u8,
}

impl InputControlContext {
    /// Add-flag for the slot context (Linux `SLOT_FLAG`).
    pub const SLOT_FLAG: u32 = 1 << 0;
    /// Add-flag for the default control endpoint (Linux `EP0_FLAG`).
    pub const EP0_FLAG: u32 = 1 << 1;

    /// The flag bit for endpoint `dci` (Linux `xhci_get_endpoint_flag`
    /// gives `1 << (ep_index + 1)` = `1 << dci`).
    #[inline]
    #[must_use]
    pub const fn ep_flag(dci: u8) -> u32 {
        1u32 << (dci & 0x1f)
    }

    /// Encode the 32 defined bytes.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; 32] {
        let d7 = u32::from(self.configuration_value)
            | (u32::from(self.interface_number) << 8)
            | (u32::from(self.alternate_setting) << 16);
        dwords_to_bytes([self.drop_flags & !0x3, self.add_flags, 0, 0, 0, 0, 0, d7])
    }

    /// Decode.
    #[must_use]
    pub fn from_bytes(b: &[u8; 32]) -> Self {
        let dw = bytes_to_dwords(b);
        Self {
            drop_flags: dw[0] & !0x3,
            add_flags: dw[1],
            configuration_value: dw[7] as u8,
            interface_number: (dw[7] >> 8) as u8,
            alternate_setting: (dw[7] >> 16) as u8,
        }
    }

    /// Context Entries after Configure Endpoint. The existing limit
    /// includes the last DCI itself. Add wins over drop when an endpoint
    /// is reconfigured. The slot and EP0 cannot be dropped (4.6.6).
    #[must_use]
    pub fn entries_after(current: u8, add: u32, drop: u32) -> u8 {
        let before = u32::MAX >> (31 - current.min(31));
        Self::last_valid_endpoint((before & !drop) | add)
    }

    /// Context Entries for a slot context given the add flags: the index of
    /// the highest added endpoint (Linux `xhci_last_valid_endpoint`), at
    /// least 1.
    #[inline]
    #[must_use]
    pub const fn last_valid_endpoint(add_flags: u32) -> u8 {
        let flags = add_flags & !Self::SLOT_FLAG;
        if flags == 0 { 1 } else { flags.ilog2() as u8 }
    }
}

#[inline(always)]
fn dwords_to_bytes(dw: [u32; 8]) -> [u8; 32] {
    let mut b = [0u8; 32];
    for (i, d) in dw.iter().enumerate() {
        b[i * 4..i * 4 + 4].copy_from_slice(&d.to_le_bytes());
    }
    b
}

#[inline(always)]
fn bytes_to_dwords(b: &[u8; 32]) -> [u32; 8] {
    let mut dw = [0u32; 8];
    for (i, d) in dw.iter_mut().enumerate() {
        *d = u32::from_le_bytes([b[i * 4], b[i * 4 + 1], b[i * 4 + 2], b[i * 4 + 3]]);
    }
    dw
}

/// Stream Context (6.2.4.1; Linux `struct xhci_stream_ctx`): one entry of
/// a Stream Context Array, 16 bytes. Entry 0 is reserved.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct StreamContext {
    /// TR Dequeue Pointer, 16-byte aligned (bits 63:4).
    pub dequeue: u64,
    /// Dequeue Cycle State (bit 0).
    pub dcs: bool,
    /// Stream Context Type (bits 3:1): [`StreamContext::SCT_PRIMARY_RING`]
    /// for a transfer ring in a primary array (Linux `SCT_PRI_TR`).
    pub sct: u8,
    /// Stopped EDTLA (dword 2, bits 23:0), written by the controller.
    pub stopped_edtla: u32,
}

impl StreamContext {
    /// Bytes per entry.
    pub const SIZE: usize = 16;
    /// SCT: Secondary Transfer Ring (Linux `SCT_SEC_TR`).
    pub const SCT_SECONDARY_RING: u8 = 0;
    /// SCT: Primary Transfer Ring (Linux `SCT_PRI_TR`).
    pub const SCT_PRIMARY_RING: u8 = 1;

    /// The entry for a primary transfer ring whose dequeue is
    /// `dequeue`/`dcs` (Linux `xhci_alloc_stream_info`: `first_seg->dma |
    /// SCT_FOR_CTX(SCT_PRI_TR) | cycle_state`).
    #[must_use]
    pub const fn primary_ring(dequeue: u64, dcs: bool) -> Self {
        Self {
            dequeue: dequeue & !0xf,
            dcs,
            sct: Self::SCT_PRIMARY_RING,
            stopped_edtla: 0,
        }
    }

    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; 16] {
        let lo = (self.dequeue & !0xf) | (u64::from(self.sct & 7) << 1) | u64::from(self.dcs);
        let mut b = [0u8; 16];
        b[..8].copy_from_slice(&lo.to_le_bytes());
        b[8..12].copy_from_slice(&(self.stopped_edtla & 0xff_ffff).to_le_bytes());
        b
    }

    /// Decode.
    #[must_use]
    pub fn from_bytes(b: &[u8; 16]) -> Self {
        let lo = u64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]);
        Self {
            dequeue: lo & !0xf,
            dcs: lo & 1 != 0,
            sct: ((lo >> 1) & 7) as u8,
            stopped_edtla: u32::from_le_bytes([b[8], b[9], b[10], b[11]]) & 0xff_ffff,
        }
    }
}

/// How many streams an endpoint set gets and the primary Stream Context
/// Array that holds them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct StreamSizing {
    /// Usable stream IDs, `1..=streams` (what `usb_alloc_streams` returns).
    pub streams: u16,
    /// Stream Context Array entries (a power of two, entry 0 reserved).
    pub entries: u32,
    /// The Endpoint Context's MaxPStreams: `entries == 2^(max_pstreams + 1)`.
    pub max_pstreams: u8,
}

/// Linux `xhci_alloc_streams` sizing: `requested` stream IDs, limited by
/// the companions (`companion_max`, the smallest `1 << MaxStreams` of the
/// endpoints; `xhci_calculate_streams_entry`) and by the host's primary
/// array size (`host_entries`, `GET_MAX_PSA_SIZE`;
/// `xhci_calculate_streams_entries`). `None` when the host cannot do
/// streams (fewer than 4 entries) or fewer than one stream would remain.
#[must_use]
pub const fn stream_sizing(
    requested: u16,
    companion_max: u32,
    host_entries: u32,
) -> Option<StreamSizing> {
    if host_entries < 4 || !host_entries.is_power_of_two() {
        return None;
    }
    // Stream 0 is the host's.
    let mut num = requested as u32 + 1;
    if companion_max < num - 1 {
        num = companion_max + 1;
    }
    if num <= 1 {
        return None;
    }
    let mut entries = num.next_power_of_two();
    if entries > host_entries {
        entries = host_entries;
        num = host_entries;
    }
    Some(StreamSizing {
        streams: (num - 1) as u16,
        entries,
        max_pstreams: (entries.trailing_zeros() - 1) as u8,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn speed() -> impl Strategy<Value = Speed> {
        prop_oneof![
            Just(Speed::Low),
            Just(Speed::Full),
            Just(Speed::High),
            Just(Speed::Super),
            Just(Speed::SuperPlus)
        ]
    }

    proptest! {
        #[test]
        fn slot_roundtrip(route in 0u32..(1 << 20), speed in 0u8..16, mtt: bool, hub: bool, entries in 0u8..32, mel: u16, port: u8, nports: u8, tt_slot: u8, tt_port: u8, ttt in 0u8..4, intr in 0u16..1024, addr: u8, state in 0u8..32) {
            let s = SlotContext { route_string: route, speed, mtt, hub, context_entries: entries, max_exit_latency: mel, root_hub_port: port, num_ports: nports, tt_hub_slot_id: tt_slot, tt_port_number: tt_port, ttt, interrupter_target: intr, usb_device_address: addr, slot_state: SlotState::from_raw(state) };
            prop_assert_eq!(SlotContext::from_bytes(&s.to_bytes()), s);
        }

        #[test]
        fn endpoint_roundtrip(state in 0u8..8, mult in 0u8..4, pstreams in 0u8..32, lsa: bool, interval: u8, hi: u8, cerr in 0u8..4, ty in 0u8..8, hid: bool, burst: u8, mps: u16, deq: u64, dcs: bool, avg: u16, lo: u16) {
            let e = EndpointContext { ep_state: EpState::from_raw(state), mult, max_pstreams: pstreams, lsa, interval, max_esit_payload_hi: hi, cerr, ep_type: EpType::from_raw(ty), hid, max_burst_size: burst, max_packet_size: mps, dequeue_pointer: deq & !0xf, dcs, average_trb_length: avg, max_esit_payload_lo: lo };
            prop_assert_eq!(EndpointContext::from_bytes(&e.to_bytes()), e);
        }

        #[test]
        fn icc_roundtrip(drop: u32, add: u32, cfg: u8, iface: u8, alt: u8) {
            let c = InputControlContext { drop_flags: drop & !3, add_flags: add, configuration_value: cfg, interface_number: iface, alternate_setting: alt };
            prop_assert_eq!(InputControlContext::from_bytes(&c.to_bytes()), c);
        }

        #[test]
        fn dci_is_bijective(n in 0u8..16, dir_in: bool) {
            let d = dci(n, dir_in);
            prop_assert!((1..=31).contains(&d));
            if n == 0 { prop_assert_eq!(d, 1); } else { prop_assert_eq!(d, 2 * n + u8::from(dir_in)); }
            prop_assert_eq!(ep_index(d) + 1, d);
        }

        #[test]
        fn offsets_fit(dci in 0u8..32, csz64: bool) {
            let csz = if csz64 { ContextSize::Bytes64 } else { ContextSize::Bytes32 };
            prop_assert!(device_context_offset(csz, dci) + csz.bytes() <= device_context_len(csz));
            prop_assert!(input_context_offset(csz, dci) + csz.bytes() <= input_context_len(csz));
            prop_assert_eq!(input_context_offset(csz, dci), device_context_offset(csz, dci) + csz.bytes());
        }

        #[test]
        fn interval_in_range(speed in speed(), kind in prop_oneof![Just(TransferKind::Control), Just(TransferKind::Isochronous), Just(TransferKind::Bulk), Just(TransferKind::Interrupt)], b: u8) {
            let i = endpoint_interval(speed, kind, b);
            prop_assert!(i <= 15, "interval {} out of range", i);
            let periodic = matches!(kind, TransferKind::Isochronous | TransferKind::Interrupt);
            match speed {
                Speed::High | Speed::Super | Speed::SuperPlus if periodic => prop_assert_eq!(i, b.clamp(1, 16) - 1),
                Speed::Full if kind == TransferKind::Isochronous => prop_assert_eq!(i, (b.clamp(1, 16) + 2).min(15)),
                Speed::Full | Speed::Low if periodic => { prop_assert!((3..=10).contains(&i)); }
                Speed::High => { if b == 0 { prop_assert_eq!(i, 0) } else { prop_assert_eq!(1u32 << i, (u32::from(b)).next_power_of_two() / if u32::from(b).is_power_of_two() { 1 } else { 2 }); } }
                _ => prop_assert_eq!(i, 0),
            }
        }

        #[test]
        fn stream_context_roundtrip(deq: u64, dcs: bool, sct in 0u8..8, edtla in 0u32..(1 << 24)) {
            let s = StreamContext { dequeue: deq & !0xf, dcs, sct, stopped_edtla: edtla };
            prop_assert_eq!(StreamContext::from_bytes(&s.to_bytes()), s);
        }

        #[test]
        fn stream_sizing_follows_xhci_alloc_streams(req: u16, comp_exp in 0u32..17, host_exp in 0u32..16) {
            let comp = if comp_exp == 0 { 0 } else { 1u32 << comp_exp };
            let host = 1u32 << (host_exp + 1);
            match stream_sizing(req, comp, host) {
                None => prop_assert!(host < 4 || req == 0 || comp == 0),
                Some(s) => {
                    prop_assert!(s.streams >= 1);
                    prop_assert!(u32::from(s.streams) <= u32::from(req).min(comp));
                    prop_assert!(s.entries.is_power_of_two() && s.entries <= host);
                    prop_assert!(u32::from(s.streams) < s.entries);
                    prop_assert_eq!(s.entries, 1u32 << (s.max_pstreams + 1));
                    // Nothing is lost unless a limit says so.
                    let want = u32::from(req).min(comp).min(host - 1);
                    if host > u32::from(req).min(comp) { prop_assert_eq!(u32::from(s.streams), want); }
                }
            }
        }

        #[test]
        fn entries_include_retained_endpoints(current:u8, add:u32, drop:u32) {
            let expected = (2..=31u8).rev().find(|&d| {
                let bit = 1u32 << d;
                add & bit != 0 || (d <= current && drop & bit == 0)
            }).unwrap_or(1);
            prop_assert_eq!(InputControlContext::entries_after(current, add, drop), expected);
        }

        #[test]
        fn last_valid_endpoint_is_highest_bit(add: u32) {
            let l = InputControlContext::last_valid_endpoint(add);
            prop_assert!((1..=31).contains(&l));
            let flags = add & !1;
            if flags != 0 { prop_assert_eq!(u32::from(l), flags.ilog2()); }
        }
    }

    #[test]
    fn linux_positions() {
        // LAST_CTX(1) | SLOT_SPEED_HS | ROUTE 0
        let s = SlotContext::for_new_device(0, Speed::High, 2, None);
        let b = s.to_bytes();
        let d0 = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        assert_eq!(d0, (1 << 27) | (3 << 20));
        let d1 = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
        assert_eq!(d1, 2 << 16);
        // EP0: EP_TYPE(CTRL_EP) | ERROR_COUNT(3) | MAX_PACKET(64)
        let e = EndpointContext::for_ep0(64, 0x1000, true);
        let b = e.to_bytes();
        let d1 = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
        assert_eq!(d1, (4 << 3) | (3 << 1) | (64 << 16));
        assert_eq!(u64::from_le_bytes(b[8..16].try_into().unwrap()), 0x1001);
        assert_eq!(u32::from_le_bytes([b[16], b[17], b[18], b[19]]), 8);
    }

    #[test]
    fn bulk_from_descriptor() {
        let d = EndpointDescriptor {
            address: 0x81,
            attributes: 2,
            max_packet_size: 1024,
            interval: 0,
        };
        let c = SsEndpointCompanion {
            max_burst: 15,
            attributes: 0,
            bytes_per_interval: 0,
        };
        let e = EndpointContext::from_descriptor(
            &d,
            Some(&c),
            Speed::Super,
            HostInfo {
                hci_version: 0x110,
                lec: true,
                limits: IntervalLimits::default(),
            },
            0x2000,
            true,
        );
        assert_eq!(e.ep_type, EpType::BulkIn);
        assert_eq!(e.max_packet_size, 1024);
        assert_eq!(e.max_burst_size, 15);
        assert_eq!(e.cerr, 3);
        assert_eq!(e.interval, 0);
        // HS bulk is forced to 512; FS bulk rounded down to a power of two in 8..=64.
        let hs = EndpointContext::from_descriptor(
            &EndpointDescriptor {
                address: 1,
                attributes: 2,
                max_packet_size: 64,
                interval: 0,
            },
            None,
            Speed::High,
            HostInfo {
                hci_version: 0x100,
                ..Default::default()
            },
            0,
            true,
        );
        assert_eq!(hs.max_packet_size, 512);
        let fs = EndpointContext::from_descriptor(
            &EndpointDescriptor {
                address: 1,
                attributes: 2,
                max_packet_size: 100,
                interval: 0,
            },
            None,
            Speed::Full,
            HostInfo {
                hci_version: 0x100,
                ..Default::default()
            },
            0,
            true,
        );
        assert_eq!(fs.max_packet_size, 64);
        // Interrupt interval quirks.
        let int = EndpointDescriptor {
            address: 0x82,
            attributes: 3,
            max_packet_size: 64,
            interval: 10,
        };
        let plain = EndpointContext::from_descriptor(
            &int,
            None,
            Speed::High,
            HostInfo {
                hci_version: 0x100,
                ..Default::default()
            },
            0,
            true,
        );
        assert_eq!(plain.interval, 9);
        let lim = EndpointContext::from_descriptor(
            &int,
            None,
            Speed::High,
            HostInfo {
                hci_version: 0x100,
                lec: false,
                limits: IntervalLimits {
                    limit_9: true,
                    limit_7: false,
                },
            },
            0,
            true,
        );
        assert_eq!(lim.interval, 8);
        let lim7 = EndpointContext::from_descriptor(
            &int,
            None,
            Speed::High,
            HostInfo {
                hci_version: 0x100,
                lec: false,
                limits: IntervalLimits {
                    limit_9: false,
                    limit_7: true,
                },
            },
            0,
            true,
        );
        assert_eq!(lim7.interval, 6);
    }
}
