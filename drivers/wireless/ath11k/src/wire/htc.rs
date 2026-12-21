//! HTC framing (`htc.h`, shared by ath11k and ath12k): the 8-byte header
//! every Copy Engine message carries, the endpoint-0 control messages
//! (ready, connect service, its response, setup complete) and the credit
//! report records of the receive trailer. Pure; little-endian dwords.

use qca_fw::htc as common;

/// `HTC_HDR_ENDPOINTID` etc.: header size.
pub const HDR_LEN: usize = common::HDR_LEN;
/// `ATH11K_HTC_MAX_LEN`: a frame, header included, never exceeds this.
pub const MAX_LEN: usize = common::MAX_LEN;
/// `ATH11K_HTC_MAX_CTRL_MSG_LEN`.
pub const MAX_CTRL_MSG_LEN: usize = common::MAX_CTRL_MSG_LEN;
/// `ATH11K_HTC_EP_COUNT`.
pub const EP_COUNT: usize = common::EP_COUNT;

/// `ATH11K_HTC_FLAG_NEED_CREDIT_UPDATE` (transmit).
pub const FLAG_NEED_CREDIT_UPDATE: u8 = common::FLAG_NEED_CREDIT_UPDATE;
/// `ATH11K_HTC_FLAG_TRAILER_PRESENT` (receive).
pub const FLAG_TRAILER_PRESENT: u8 = common::FLAG_TRAILER_PRESENT;

/// `enum ath11k_htc_msg_id`.
pub mod msg {
    /// `ATH11K_HTC_MSG_READY_ID`.
    pub const READY: u16 = super::common::msg::READY;
    /// `ATH11K_HTC_MSG_CONNECT_SERVICE_ID`.
    pub const CONNECT_SERVICE: u16 = super::common::msg::CONNECT_SERVICE;
    /// `ATH11K_HTC_MSG_CONNECT_SERVICE_RESP_ID`.
    pub const CONNECT_SERVICE_RESP: u16 = super::common::msg::CONNECT_SERVICE_RESP;
    /// `ATH11K_HTC_MSG_SETUP_COMPLETE_ID`.
    pub const SETUP_COMPLETE: u16 = super::common::msg::SETUP_COMPLETE;
    /// `ATH11K_HTC_MSG_SETUP_COMPLETE_EX_ID`.
    pub const SETUP_COMPLETE_EX: u16 = super::common::msg::SETUP_COMPLETE_EX;
    /// `ATH11K_HTC_MSG_SEND_SUSPEND_COMPLETE`.
    pub const SEND_SUSPEND_COMPLETE: u16 = super::common::msg::SEND_SUSPEND_COMPLETE;
    /// `ATH11K_HTC_MSG_NACK_SUSPEND`.
    pub const NACK_SUSPEND: u16 = 7;
    /// `ATH11K_HTC_MSG_WAKEUP_FROM_SUSPEND_ID`.
    pub const WAKEUP_FROM_SUSPEND: u16 = 8;
}

/// `enum ath11k_htc_svc_id`: `(group << 8) | index`.
pub mod svc {
    /// `ATH11K_HTC_SVC_ID_RSVD_CTRL`: the pseudo control service on endpoint 0.
    pub const RSVD_CTRL: u16 = super::common::svc::RSVD_CTRL;
    /// `ATH11K_HTC_SVC_ID_WMI_CONTROL`.
    pub const WMI_CONTROL: u16 = super::common::svc::WMI_CONTROL;
    /// `ATH11K_HTC_SVC_ID_WMI_DATA_BE`.
    pub const WMI_DATA_BE: u16 = super::common::svc::WMI_DATA_BE;
    /// `ATH11K_HTC_SVC_ID_WMI_DATA_BK`.
    pub const WMI_DATA_BK: u16 = super::common::svc::WMI_DATA_BK;
    /// `ATH11K_HTC_SVC_ID_WMI_DATA_VI`.
    pub const WMI_DATA_VI: u16 = super::common::svc::WMI_DATA_VI;
    /// `ATH11K_HTC_SVC_ID_WMI_DATA_VO`.
    pub const WMI_DATA_VO: u16 = super::common::svc::WMI_DATA_VO;
    /// `ATH11K_HTC_SVC_ID_WMI_CONTROL_MAC1`.
    pub const WMI_CONTROL_MAC1: u16 = 0x0105;
    /// `ATH11K_HTC_SVC_ID_WMI_CONTROL_MAC2`.
    pub const WMI_CONTROL_MAC2: u16 = 0x0106;
    /// `ATH11K_HTC_SVC_ID_HTT_DATA_MSG`.
    pub const HTT_DATA_MSG: u16 = super::common::svc::HTT_DATA_MSG;
    /// `ATH11K_HTC_SVC_ID_IPA_TX`.
    pub const IPA_TX: u16 = 0x0500;
    /// `ATH11K_HTC_SVC_ID_PKT_LOG`.
    pub const PKT_LOG: u16 = super::common::svc::PKT_LOG;
    /// `ATH11K_HTC_SVC_ID_TEST_RAW_STREAMS`.
    pub const TEST_RAW_STREAMS: u16 = super::common::svc::TEST_RAW_STREAMS;

    /// Is this one of the WMI control services that get credit flow
    /// control (`ath11k_htc_connect_service()`)?
    #[must_use]
    pub const fn is_wmi_control(id: u16) -> bool {
        matches!(id, WMI_CONTROL | WMI_CONTROL_MAC1 | WMI_CONTROL_MAC2)
    }
}

/// `enum ath11k_htc_conn_svc_status`.
pub mod status {
    /// `ATH11K_HTC_CONN_SVC_STATUS_SUCCESS`.
    pub const SUCCESS: u8 = super::common::status::SUCCESS;
    /// `ATH11K_HTC_CONN_SVC_STATUS_NOT_FOUND`.
    pub const NOT_FOUND: u8 = super::common::status::NOT_FOUND;
    /// `ATH11K_HTC_CONN_SVC_STATUS_FAILED`.
    pub const FAILED: u8 = super::common::status::FAILED;
    /// `ATH11K_HTC_CONN_SVC_STATUS_NO_RESOURCES`.
    pub const NO_RESOURCES: u8 = super::common::status::NO_RESOURCES;
    /// `ATH11K_HTC_CONN_SVC_STATUS_NO_MORE_EP`.
    pub const NO_MORE_EP: u8 = super::common::status::NO_MORE_EP;
}

/// `ATH11K_HTC_CONN_FLAGS_DISABLE_CREDIT_FLOW_CTRL`.
pub const CONN_FLAGS_DISABLE_CREDIT_FLOW_CTRL: u16 = common::CONN_FLAGS_DISABLE_CREDIT_FLOW_CTRL;
/// `ATH11K_HTC_CONN_FLAGS_RECV_ALLOC` shift (bits 15..8).
pub const CONN_FLAGS_RECV_ALLOC_SHIFT: u16 = common::CONN_FLAGS_RECV_ALLOC_SHIFT;
/// `ATH11K_GLOBAL_DISABLE_CREDIT_FLOW`.
pub const GLOBAL_DISABLE_CREDIT_FLOW: u32 = 1 << 1;
/// `ATH11K_HTC_RECORD_CREDITS`.
pub const RECORD_CREDITS: u8 = common::RECORD_CREDITS;

/// Why a frame did not parse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HtcError {
    /// Shorter than the header or than the message it claims.
    Short {
        /// Bytes needed.
        need: usize,
        /// Bytes present.
        have: usize,
    },
    /// `payload_len + header > ATH11K_HTC_MAX_LEN` ("HTC rx frame too long").
    TooLong(usize),
    /// Endpoint id beyond `ATH11K_HTC_EP_COUNT`.
    BadEndpoint(u8),
    /// A trailer length below a record header or above the payload.
    BadTrailer(u8),
    /// A trailer record longer than what is left.
    BadRecord {
        /// Record id.
        id: u8,
        /// Its claimed length.
        len: u8,
    },
    /// An endpoint-0 message other than the one expected.
    UnexpectedMessage(u16),
}

impl core::fmt::Display for HtcError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match *self {
            Self::Short { need, have } => write!(f, "htc frame needs {need} bytes, has {have}"),
            Self::TooLong(n) => write!(f, "htc frame too long ({n} bytes)"),
            Self::BadEndpoint(e) => write!(f, "htc endpoint {e} out of range"),
            Self::BadTrailer(n) => write!(f, "htc trailer length {n} invalid"),
            Self::BadRecord { id, len } => write!(f, "htc record {id} of length {len} overruns"),
            Self::UnexpectedMessage(m) => write!(f, "unexpected htc control message {m}"),
        }
    }
}

const fn error(e: common::HtcError) -> HtcError {
    use common::HtcError as E;
    match e {
        E::Short { need, have } => HtcError::Short { need, have },
        E::TooLong(n) => HtcError::TooLong(n),
        E::BadEndpoint(ep) => HtcError::BadEndpoint(ep),
        E::BadTrailer(n) => HtcError::BadTrailer(n),
        E::BadRecord { id, len } => HtcError::BadRecord { id, len },
        E::UnexpectedMessage(id) => HtcError::UnexpectedMessage(id),
    }
}
/// `struct ath11k_htc_hdr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Header {
    /// `HTC_HDR_ENDPOINTID`.
    pub eid: u8,
    /// `HTC_HDR_FLAGS`.
    pub flags: u8,
    /// `HTC_HDR_PAYLOADLEN`.
    pub payload_len: u16,
    /// `HTC_HDR_CONTROLBYTES0`: the trailer length on receive.
    pub ctrl0: u8,
    /// `HTC_HDR_CONTROLBYTES1`: the sequence number on transmit.
    pub ctrl1: u8,
}

impl Header {
    const fn from_wire(h: common::Header) -> Self {
        Self {
            eid: h.eid,
            flags: h.flags,
            payload_len: h.payload_len,
            ctrl0: h.ctrl0,
            ctrl1: h.ctrl1,
        }
    }
    /// Encode.
    #[must_use]
    pub const fn encode(&self) -> [u8; HDR_LEN] {
        common::Header {
            eid: self.eid,
            flags: self.flags,
            payload_len: self.payload_len,
            ctrl0: self.ctrl0,
            ctrl1: self.ctrl1,
        }
        .encode()
    }
    /// Decode the first eight bytes.
    pub const fn decode(b: &[u8]) -> Result<Self, HtcError> {
        match common::Header::decode(b) {
            Ok(h) => Ok(Self::from_wire(h)),
            Err(e) => Err(error(e)),
        }
    }
}

/// A received frame split per `ath11k_htc_rx_completion_handler()`: the
/// endpoint, the payload range (header and trailer stripped), and the
/// trailer range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    /// The header.
    pub hdr: Header,
    /// Payload bytes `start..end` of the buffer.
    pub payload: (usize, usize),
    /// Trailer bytes `start..end` (empty when absent).
    pub trailer: (usize, usize),
}

impl Frame {
    /// Validate and split a received frame of `len` bytes beginning with
    /// `b` (at least the header).
    pub const fn parse(b: &[u8]) -> Result<Self, HtcError> {
        match common::Frame::parse(b) {
            Ok(f) => Ok(Self {
                hdr: Header::from_wire(f.hdr),
                payload: f.payload,
                trailer: f.trailer,
            }),
            Err(e) => Err(error(e)),
        }
    }
}

/// One credit report: `credits` more for endpoint `eid`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreditReport {
    /// Endpoint.
    pub eid: u8,
    /// Credits returned.
    pub credits: u8,
}

/// Walk a trailer (`ath11k_htc_process_trailer()`): call `f` for every
/// credit report; other record ids are skipped. An overrunning record is
/// an error (Linux stops at it too).
pub fn for_each_credit(trailer: &[u8], mut f: impl FnMut(CreditReport)) -> Result<(), HtcError> {
    // ath11k_htc_process_credit_report ignores partial trailing tuples.
    common::credits(trailer, true, |r| {
        f(CreditReport {
            eid: r.eid,
            credits: r.credits,
        });
    })
    .map_err(error)
}

/// The message id of an endpoint-0 message (`HTC_MSG_MESSAGEID`).
pub const fn message_id(payload: &[u8]) -> Result<u16, HtcError> {
    match common::message_id(payload) {
        Ok(m) => Ok(m),
        Err(e) => Err(error(e)),
    }
}

/// `struct ath11k_htc_ready` (+ `_extended`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ready {
    /// `HTC_READY_MSG_CREDITCOUNT`.
    pub credit_count: u16,
    /// `HTC_READY_MSG_CREDITSIZE`.
    pub credit_size: u16,
    /// `HTC_READY_MSG_MAXENDPOINTS`.
    pub max_endpoints: u8,
}

impl Ready {
    /// Size of the base message.
    pub const LEN: usize = 8;

    /// Decode (`ath11k_htc_wait_target()`).
    pub const fn decode(p: &[u8]) -> Result<Self, HtcError> {
        match common::Ready::decode(p) {
            Ok(m) => Ok(Self {
                credit_count: m.credit_count,
                credit_size: m.credit_size,
                max_endpoints: m.max_endpoints,
            }),
            Err(e) => Err(error(e)),
        }
    }

    /// Encode (the target side, for models).
    #[must_use]
    pub const fn encode(&self) -> [u8; 8] {
        common::Ready {
            credit_count: self.credit_count,
            credit_size: self.credit_size,
            max_endpoints: self.max_endpoints,
        }
        .encode()
    }
}

/// `struct ath11k_htc_conn_svc`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConnectService {
    /// `HTC_SVC_MSG_SERVICE_ID`.
    pub service: u16,
    /// `HTC_SVC_MSG_CONNECTIONFLAGS`.
    pub flags: u16,
}

impl ConnectService {
    /// Size.
    pub const LEN: usize = 8;

    /// Encode.
    #[must_use]
    pub const fn encode(&self) -> [u8; 8] {
        common::ConnectService {
            service: self.service,
            flags: self.flags,
        }
        .encode()
    }

    /// Decode (the target side).
    pub const fn decode(p: &[u8]) -> Result<Self, HtcError> {
        match common::ConnectService::decode(p) {
            Ok(m) => Ok(Self {
                service: m.service,
                flags: m.flags,
            }),
            Err(e) => Err(error(e)),
        }
    }

    /// `ATH11K_HTC_CONN_FLAGS_RECV_ALLOC`.
    #[must_use]
    pub const fn recv_alloc(&self) -> u8 {
        (self.flags >> CONN_FLAGS_RECV_ALLOC_SHIFT) as u8
    }
}

/// `struct ath11k_htc_conn_svc_resp`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConnectResponse {
    /// `HTC_SVC_RESP_MSG_SERVICEID`.
    pub service: u16,
    /// `HTC_SVC_RESP_MSG_STATUS` ([`status`]).
    pub status: u8,
    /// `HTC_SVC_RESP_MSG_ENDPOINTID`.
    pub eid: u8,
    /// `HTC_SVC_RESP_MSG_MAXMSGSIZE`.
    pub max_msg_size: u16,
}

impl ConnectResponse {
    /// Size.
    pub const LEN: usize = 12;

    /// Decode.
    pub const fn decode(p: &[u8]) -> Result<Self, HtcError> {
        if p.len() < Self::LEN {
            return Err(HtcError::Short {
                need: Self::LEN,
                have: p.len(),
            });
        }
        match common::ConnectResponse::decode(p) {
            Ok(m) => Ok(Self {
                service: m.service,
                status: m.status,
                eid: m.eid,
                max_msg_size: m.max_msg_size,
            }),
            Err(e) => Err(error(e)),
        }
    }

    /// Encode (the target side).
    #[must_use]
    pub const fn encode(&self) -> [u8; 12] {
        let b = common::ConnectResponse {
            service: self.service,
            status: self.status,
            eid: self.eid,
            max_msg_size: self.max_msg_size,
        }
        .encode();
        [b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], 0, 0, 0, 0]
    }
}

/// `struct ath11k_htc_setup_complete_extended`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetupComplete {
    /// `flags` (`ATH11K_GLOBAL_DISABLE_CREDIT_FLOW`).
    pub flags: u32,
}

impl SetupComplete {
    /// Size.
    pub const LEN: usize = 12;

    /// Encode.
    #[must_use]
    pub const fn encode(&self) -> [u8; 12] {
        common::SetupComplete { flags: self.flags }.encode()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    #[allow(unused_imports)]
    use std::{vec, vec::Vec};

    #[test]
    fn header_layout() {
        let h = Header {
            eid: 2,
            flags: 1,
            payload_len: 0x30,
            ctrl0: 0,
            ctrl1: 7,
        };
        assert_eq!(h.encode(), [2, 1, 0x30, 0, 0, 7, 0, 0]);
    }

    #[test]
    fn extended_reply_and_firmware_credit_padding() {
        let reply = ConnectResponse {
            service: svc::WMI_CONTROL_MAC1,
            status: 0,
            eid: 2,
            max_msg_size: 1024,
        }
        .encode();
        assert_eq!(
            ConnectResponse::decode(&reply[..8]),
            Err(HtcError::Short { need: 12, have: 8 })
        );
        assert_eq!(&reply[8..], &[0; 4]);
        let mut reports = vec![];
        for_each_credit(&[1, 5, 0, 0, 2, 1, 0, 0, 0], |v| reports.push(v)).unwrap();
        assert_eq!(reports, [CreditReport { eid: 2, credits: 1 }]);
    }

    #[test]
    fn trailer_credits() {
        // header: eid 1, trailer present, payload 12 bytes of which 8 are trailer
        let mut b = Header {
            eid: 1,
            flags: FLAG_TRAILER_PRESENT,
            payload_len: 12,
            ctrl0: 8,
            ctrl1: 0,
        }
        .encode()
        .to_vec();
        b.extend_from_slice(&[0xaa; 4]);
        b.extend_from_slice(&[RECORD_CREDITS, 4, 0, 0, 1, 3, 0, 0]);
        let f = Frame::parse(&b).unwrap();
        assert_eq!(f.payload, (8, 12));
        let mut got = vec![];
        for_each_credit(&b[f.trailer.0..f.trailer.1], |c| got.push(c)).unwrap();
        assert_eq!(got, [CreditReport { eid: 1, credits: 3 }]);
    }

    proptest! {
        #[test]
        fn header_round_trip(eid: u8, flags: u8, payload_len: u16, ctrl0: u8, ctrl1: u8) {
            let h = Header { eid, flags, payload_len, ctrl0, ctrl1 };
            prop_assert_eq!(Header::decode(&h.encode()), Ok(h));
        }
        #[test]
        fn parse_never_panics(b in proptest::collection::vec(any::<u8>(), 0..64)) {
            if let Ok(f) = Frame::parse(&b) {
                prop_assert!(f.payload.0 <= f.payload.1 && f.payload.1 <= f.trailer.1);
                prop_assert!(f.trailer.1 <= b.len());
                let _ = for_each_credit(&b[f.trailer.0..f.trailer.1], |_| {});
            }
        }
        #[test]
        fn control_round_trips(service: u16, st: u8, eid: u8, max: u16, credits: u16, size: u16, maxep: u8, flags: u16) {
            let r = ConnectResponse { service, status: st, eid, max_msg_size: max };
            prop_assert_eq!(ConnectResponse::decode(&r.encode()), Ok(r));
            let r = Ready { credit_count: credits, credit_size: size, max_endpoints: maxep };
            prop_assert_eq!(Ready::decode(&r.encode()), Ok(r));
            let c = ConnectService { service, flags };
            prop_assert_eq!(ConnectService::decode(&c.encode()), Ok(c));
        }
    }
}
