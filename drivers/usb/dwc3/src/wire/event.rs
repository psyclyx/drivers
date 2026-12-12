//! Event buffer entries (`union dwc3_event`, databook 6.2.8): one 32-bit
//! word each. Bit 0 says whether the event is about an endpoint (`0`,
//! `struct dwc3_event_depevt`) or the device (`1` with type
//! `DWC3_EVENT_TYPE_DEV`, `struct dwc3_event_devt`).

/// `DWC3_DEPEVT_*`: what happened on an endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EpEvent {
    /// `DWC3_DEPEVT_XFERCOMPLETE`: the transfer finished (LST or a
    /// control stage).
    XferComplete,
    /// `DWC3_DEPEVT_XFERINPROGRESS`: a TRB with IOC (or a short packet)
    /// completed; the transfer goes on.
    XferInProgress,
    /// `DWC3_DEPEVT_XFERNOTREADY`: the host asked and no TRB was there.
    XferNotReady,
    /// `DWC3_DEPEVT_RXTXFIFOEVT`: FIFO under/overrun.
    RxTxFifo,
    /// `DWC3_DEPEVT_STREAMEVT`.
    Stream,
    /// `DWC3_DEPEVT_EPCMDCMPLT`: a command issued with `CMDIOC` finished.
    CmdComplete,
    /// A reserved type.
    Reserved(u8),
}

impl EpEvent {
    /// Decode the four-bit type.
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v & 0xf {
            1 => Self::XferComplete,
            2 => Self::XferInProgress,
            3 => Self::XferNotReady,
            4 => Self::RxTxFifo,
            6 => Self::Stream,
            7 => Self::CmdComplete,
            r => Self::Reserved(r),
        }
    }
    /// Encode.
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::XferComplete => 1,
            Self::XferInProgress => 2,
            Self::XferNotReady => 3,
            Self::RxTxFifo => 4,
            Self::Stream => 6,
            Self::CmdComplete => 7,
            Self::Reserved(r) => r & 0xf,
        }
    }
}

/// `DEPEVT_STATUS_BUSERR` (XferComplete / XferInProgress).
pub const DEPEVT_STATUS_BUSERR: u8 = 1 << 0;
/// `DEPEVT_STATUS_SHORT`.
pub const DEPEVT_STATUS_SHORT: u8 = 1 << 1;
/// `DEPEVT_STATUS_IOC`.
pub const DEPEVT_STATUS_IOC: u8 = 1 << 2;
/// `DEPEVT_STATUS_LST` (XferComplete) / `DEPEVT_STATUS_MISSED_ISOC`
/// (XferInProgress).
pub const DEPEVT_STATUS_LST: u8 = 1 << 3;
/// `DEPEVT_STATUS_MISSED_ISOC` (XferInProgress on an isochronous
/// endpoint: an interval was missed).
pub const DEPEVT_STATUS_MISSED_ISOC: u8 = 1 << 3;
/// `DEPEVT_STATUS_TRANSFER_ACTIVE` (XferNotReady).
pub const DEPEVT_STATUS_TRANSFER_ACTIVE: u8 = 1 << 3;
/// `DEPEVT_STREAMEVT_FOUND`: a StreamEvt status, the host took the stream.
pub const DEPEVT_STREAMEVT_FOUND: u8 = 1;
/// `DEPEVT_STREAMEVT_NOTFOUND`: a StreamEvt status, the host rejected it.
pub const DEPEVT_STREAMEVT_NOTFOUND: u8 = 2;
/// `DEPEVT_STREAM_PRIME`: a StreamEvt parameter, the host primed the
/// endpoint.
pub const DEPEVT_STREAM_PRIME: u16 = 0xfffe;
/// `DEPEVT_STREAM_NOSTREAM`: a StreamEvt parameter, NoStream (the host
/// had no active stream; "param value is 0 and not 0xFFFF").
pub const DEPEVT_STREAM_NOSTREAM: u16 = 0;
/// `DEPEVT_STATUS_CONTROL_DATA`: XferNotReady for a control data stage.
pub const DEPEVT_STATUS_CONTROL_DATA: u8 = 1;
/// `DEPEVT_STATUS_CONTROL_STATUS`: XferNotReady for a control status stage.
pub const DEPEVT_STATUS_CONTROL_STATUS: u8 = 2;

/// `struct dwc3_event_depevt`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DepEvt {
    /// `endpoint_number`: the physical endpoint (`0` ep0 OUT, `1` ep0 IN,
    /// `2n + dir` otherwise).
    pub ep: u8,
    /// `endpoint_event`.
    pub kind: EpEvent,
    /// `status` (four bits, meaning per kind).
    pub status: u8,
    /// `parameters`: the frame number (XferNotReady), the command
    /// (CmdComplete, bits 11:8) or a stream id.
    pub param: u16,
}

impl DepEvt {
    /// `DEPEVT_PARAMETER_CMD(n)`: which command a CmdComplete is for.
    #[must_use]
    pub const fn command(&self) -> u8 {
        ((self.param >> 8) & 0xf) as u8
    }
    /// `DEPEVT_STATUS_CONTROL_PHASE(n)`: for an ep0 XferNotReady.
    #[must_use]
    pub const fn control_phase(&self) -> u8 {
        self.status & 3
    }
}

/// `DWC3_DEVICE_EVENT_*`: what happened to the device.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DevEvent {
    /// `DWC3_DEVICE_EVENT_DISCONNECT`.
    Disconnect,
    /// `DWC3_DEVICE_EVENT_RESET`: USB bus reset.
    Reset,
    /// `DWC3_DEVICE_EVENT_CONNECT_DONE`: speed negotiated.
    ConnectDone,
    /// `DWC3_DEVICE_EVENT_LINK_STATUS_CHANGE`.
    LinkStatusChange,
    /// `DWC3_DEVICE_EVENT_WAKEUP`.
    Wakeup,
    /// `DWC3_DEVICE_EVENT_HIBER_REQ`.
    HibernationRequest,
    /// `DWC3_DEVICE_EVENT_SUSPEND` (End Of Periodic Frame before 2.30a).
    Suspend,
    /// `DWC3_DEVICE_EVENT_SOF`.
    Sof,
    /// `DWC3_DEVICE_EVENT_ERRATIC_ERROR`.
    ErraticError,
    /// `DWC3_DEVICE_EVENT_CMD_CMPL`: a generic command finished.
    CommandComplete,
    /// `DWC3_DEVICE_EVENT_OVERFLOW`: the event buffer overflowed.
    Overflow,
    /// Vendor device test LMP received (12).
    VendorTest,
    /// Any other value.
    Reserved(u8),
}

impl DevEvent {
    /// Decode the four-bit type.
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v & 0xf {
            0 => Self::Disconnect,
            1 => Self::Reset,
            2 => Self::ConnectDone,
            3 => Self::LinkStatusChange,
            4 => Self::Wakeup,
            5 => Self::HibernationRequest,
            6 => Self::Suspend,
            7 => Self::Sof,
            9 => Self::ErraticError,
            10 => Self::CommandComplete,
            11 => Self::Overflow,
            12 => Self::VendorTest,
            r => Self::Reserved(r),
        }
    }
    /// Encode.
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::Disconnect => 0,
            Self::Reset => 1,
            Self::ConnectDone => 2,
            Self::LinkStatusChange => 3,
            Self::Wakeup => 4,
            Self::HibernationRequest => 5,
            Self::Suspend => 6,
            Self::Sof => 7,
            Self::ErraticError => 9,
            Self::CommandComplete => 10,
            Self::Overflow => 11,
            Self::VendorTest => 12,
            Self::Reserved(r) => r & 0xf,
        }
    }
}

/// `struct dwc3_event_devt`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DevEvt {
    /// `type`.
    pub kind: DevEvent,
    /// `event_info` (nine bits): for a link status change, the new
    /// `enum dwc3_link_state` in bits 3:0 and bit 4 set for SuperSpeed.
    pub info: u16,
}

impl DevEvt {
    /// The link state of a LinkStatusChange / Suspend / Wakeup event.
    #[must_use]
    pub const fn link_state(&self) -> LinkState {
        LinkState::from_raw((self.info & 0xf) as u8)
    }
}

/// `DWC3_EVENT_TYPE_DEV`.
pub const EVENT_TYPE_DEV: u8 = 0;
/// `DWC3_EVENT_TYPE_CARKIT`.
pub const EVENT_TYPE_CARKIT: u8 = 3;
/// `DWC3_EVENT_TYPE_I2C`.
pub const EVENT_TYPE_I2C: u8 = 4;

/// One event buffer entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Event {
    /// An endpoint event.
    Endpoint(DepEvt),
    /// A device event.
    Device(DevEvt),
    /// A device-specific event of another type (carkit, I2C): Linux logs
    /// "UNKNOWN IRQ type" and drops it.
    Other(u32),
}

impl Event {
    /// Decode one word (`dwc3_process_event_entry()`). Total: every word
    /// is some event.
    #[must_use]
    pub const fn decode(raw: u32) -> Self {
        if raw & 1 == 0 {
            Self::Endpoint(DepEvt {
                ep: ((raw >> 1) & 0x1f) as u8,
                kind: EpEvent::from_raw(((raw >> 6) & 0xf) as u8),
                status: ((raw >> 12) & 0xf) as u8,
                param: (raw >> 16) as u16,
            })
        } else if (raw >> 1) & 0x7f == EVENT_TYPE_DEV as u32 {
            Self::Device(DevEvt {
                kind: DevEvent::from_raw(((raw >> 8) & 0xf) as u8),
                info: ((raw >> 16) & 0x1ff) as u16,
            })
        } else {
            Self::Other(raw)
        }
    }
    /// Encode (what a model writes into the event buffer).
    #[must_use]
    pub const fn encode(self) -> u32 {
        match self {
            Self::Endpoint(e) => {
                ((e.ep as u32 & 0x1f) << 1)
                    | ((e.kind.raw() as u32) << 6)
                    | ((e.status as u32 & 0xf) << 12)
                    | ((e.param as u32) << 16)
            }
            Self::Device(d) => 1 | ((d.kind.raw() as u32) << 8) | ((d.info as u32 & 0x1ff) << 16),
            Self::Other(raw) => raw,
        }
    }
}

/// `enum dwc3_link_state` (`DSTS.USBLNKST`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LinkState {
    /// `DWC3_LINK_STATE_U0` (HS: On).
    U0,
    /// `DWC3_LINK_STATE_U1`.
    U1,
    /// `DWC3_LINK_STATE_U2` (HS: Sleep).
    U2,
    /// `DWC3_LINK_STATE_U3` (HS: Suspend).
    U3,
    /// `DWC3_LINK_STATE_SS_DIS`.
    SsDisabled,
    /// `DWC3_LINK_STATE_RX_DET` (HS: Early Suspend).
    RxDetect,
    /// `DWC3_LINK_STATE_SS_INACT`.
    SsInactive,
    /// `DWC3_LINK_STATE_POLL`.
    Polling,
    /// `DWC3_LINK_STATE_RECOV`.
    Recovery,
    /// `DWC3_LINK_STATE_HRESET`.
    HotReset,
    /// `DWC3_LINK_STATE_CMPLY`.
    Compliance,
    /// `DWC3_LINK_STATE_LPBK`.
    Loopback,
    /// `DWC3_LINK_STATE_RESET`.
    Reset,
    /// `DWC3_LINK_STATE_RESUME`.
    Resume,
    /// A reserved value.
    Reserved(u8),
}

impl LinkState {
    /// Decode a four-bit link state.
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v & 0xf {
            0x0 => Self::U0,
            0x1 => Self::U1,
            0x2 => Self::U2,
            0x3 => Self::U3,
            0x4 => Self::SsDisabled,
            0x5 => Self::RxDetect,
            0x6 => Self::SsInactive,
            0x7 => Self::Polling,
            0x8 => Self::Recovery,
            0x9 => Self::HotReset,
            0xa => Self::Compliance,
            0xb => Self::Loopback,
            0xe => Self::Reset,
            0xf => Self::Resume,
            r => Self::Reserved(r),
        }
    }
    /// Encode.
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::U0 => 0x0,
            Self::U1 => 0x1,
            Self::U2 => 0x2,
            Self::U3 => 0x3,
            Self::SsDisabled => 0x4,
            Self::RxDetect => 0x5,
            Self::SsInactive => 0x6,
            Self::Polling => 0x7,
            Self::Recovery => 0x8,
            Self::HotReset => 0x9,
            Self::Compliance => 0xa,
            Self::Loopback => 0xb,
            Self::Reset => 0xe,
            Self::Resume => 0xf,
            Self::Reserved(r) => r & 0xf,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn known_words() {
        // A USB reset device event.
        assert_eq!(
            Event::decode(0x0000_0101),
            Event::Device(DevEvt {
                kind: DevEvent::Reset,
                info: 0
            })
        );
        // ep0 OUT XferComplete.
        assert_eq!(
            Event::decode(0x0000_0040),
            Event::Endpoint(DepEvt {
                ep: 0,
                kind: EpEvent::XferComplete,
                status: 0,
                param: 0
            })
        );
        // ep1 (ep0 IN) XferNotReady for the status stage.
        let e = Event::decode(0x0000_20c2);
        assert_eq!(
            e,
            Event::Endpoint(DepEvt {
                ep: 1,
                kind: EpEvent::XferNotReady,
                status: 2,
                param: 0
            })
        );
        // A carkit event is neither.
        assert!(matches!(Event::decode(0x7), Event::Other(7)));
    }

    proptest! {
        /// Decoding is total and re-encoding gives back the defined bits.
        #[test]
        fn decode_encode(raw: u32) {
            let e = Event::decode(raw);
            let back = e.encode();
            match e {
                Event::Endpoint(_) => prop_assert_eq!(back, raw & !(0x3 << 10)),
                Event::Device(_) => prop_assert_eq!(back, raw & 0x01ff_0f01),
                Event::Other(_) => prop_assert_eq!(back, raw),
            }
            prop_assert_eq!(Event::decode(back), e);
        }

        #[test]
        fn link_state_roundtrip(v in 0u8..16) {
            prop_assert_eq!(LinkState::from_raw(v).raw(), v);
        }
    }
}
