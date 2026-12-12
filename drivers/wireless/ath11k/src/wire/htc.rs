//! HTC framing (`htc.h`, shared by ath11k and ath12k): the 8-byte header
//! every Copy Engine message carries, the endpoint-0 control messages
//! (ready, connect service, its response, setup complete) and the credit
//! report records of the receive trailer. Pure; little-endian dwords.

/// `HTC_HDR_ENDPOINTID` etc.: header size.
pub const HDR_LEN: usize = 8;
/// `ATH11K_HTC_MAX_LEN`: a frame, header included, never exceeds this.
pub const MAX_LEN: usize = 4096;
/// `ATH11K_HTC_MAX_CTRL_MSG_LEN`.
pub const MAX_CTRL_MSG_LEN: usize = 256;
/// `ATH11K_HTC_EP_COUNT`.
pub const EP_COUNT: usize = 9;

/// `ATH11K_HTC_FLAG_NEED_CREDIT_UPDATE` (transmit).
pub const FLAG_NEED_CREDIT_UPDATE: u8 = 0x01;
/// `ATH11K_HTC_FLAG_TRAILER_PRESENT` (receive).
pub const FLAG_TRAILER_PRESENT: u8 = 0x02;

/// `enum ath11k_htc_msg_id`.
pub mod msg {
    /// `ATH11K_HTC_MSG_READY_ID`.
    pub const READY: u16 = 1;
    /// `ATH11K_HTC_MSG_CONNECT_SERVICE_ID`.
    pub const CONNECT_SERVICE: u16 = 2;
    /// `ATH11K_HTC_MSG_CONNECT_SERVICE_RESP_ID`.
    pub const CONNECT_SERVICE_RESP: u16 = 3;
    /// `ATH11K_HTC_MSG_SETUP_COMPLETE_ID`.
    pub const SETUP_COMPLETE: u16 = 4;
    /// `ATH11K_HTC_MSG_SETUP_COMPLETE_EX_ID`.
    pub const SETUP_COMPLETE_EX: u16 = 5;
    /// `ATH11K_HTC_MSG_SEND_SUSPEND_COMPLETE`.
    pub const SEND_SUSPEND_COMPLETE: u16 = 6;
    /// `ATH11K_HTC_MSG_NACK_SUSPEND`.
    pub const NACK_SUSPEND: u16 = 7;
    /// `ATH11K_HTC_MSG_WAKEUP_FROM_SUSPEND_ID`.
    pub const WAKEUP_FROM_SUSPEND: u16 = 8;
}

/// `enum ath11k_htc_svc_id`: `(group << 8) | index`.
pub mod svc {
    /// `ATH11K_HTC_SVC_ID_RSVD_CTRL`: the pseudo control service on endpoint 0.
    pub const RSVD_CTRL: u16 = 0x0001;
    /// `ATH11K_HTC_SVC_ID_WMI_CONTROL`.
    pub const WMI_CONTROL: u16 = 0x0100;
    /// `ATH11K_HTC_SVC_ID_WMI_DATA_BE`.
    pub const WMI_DATA_BE: u16 = 0x0101;
    /// `ATH11K_HTC_SVC_ID_WMI_DATA_BK`.
    pub const WMI_DATA_BK: u16 = 0x0102;
    /// `ATH11K_HTC_SVC_ID_WMI_DATA_VI`.
    pub const WMI_DATA_VI: u16 = 0x0103;
    /// `ATH11K_HTC_SVC_ID_WMI_DATA_VO`.
    pub const WMI_DATA_VO: u16 = 0x0104;
    /// `ATH11K_HTC_SVC_ID_WMI_CONTROL_MAC1`.
    pub const WMI_CONTROL_MAC1: u16 = 0x0105;
    /// `ATH11K_HTC_SVC_ID_WMI_CONTROL_MAC2`.
    pub const WMI_CONTROL_MAC2: u16 = 0x0106;
    /// `ATH11K_HTC_SVC_ID_HTT_DATA_MSG`.
    pub const HTT_DATA_MSG: u16 = 0x0300;
    /// `ATH11K_HTC_SVC_ID_IPA_TX`.
    pub const IPA_TX: u16 = 0x0500;
    /// `ATH11K_HTC_SVC_ID_PKT_LOG`.
    pub const PKT_LOG: u16 = 0x0600;
    /// `ATH11K_HTC_SVC_ID_TEST_RAW_STREAMS`.
    pub const TEST_RAW_STREAMS: u16 = 0xfe00;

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
    pub const SUCCESS: u8 = 0;
    /// `ATH11K_HTC_CONN_SVC_STATUS_NOT_FOUND`.
    pub const NOT_FOUND: u8 = 1;
    /// `ATH11K_HTC_CONN_SVC_STATUS_FAILED`.
    pub const FAILED: u8 = 2;
    /// `ATH11K_HTC_CONN_SVC_STATUS_NO_RESOURCES`.
    pub const NO_RESOURCES: u8 = 3;
    /// `ATH11K_HTC_CONN_SVC_STATUS_NO_MORE_EP`.
    pub const NO_MORE_EP: u8 = 4;
}

/// `ATH11K_HTC_CONN_FLAGS_DISABLE_CREDIT_FLOW_CTRL`.
pub const CONN_FLAGS_DISABLE_CREDIT_FLOW_CTRL: u16 = 0x8;
/// `ATH11K_HTC_CONN_FLAGS_RECV_ALLOC` shift (bits 15..8).
pub const CONN_FLAGS_RECV_ALLOC_SHIFT: u16 = 8;
/// `ATH11K_GLOBAL_DISABLE_CREDIT_FLOW`.
pub const GLOBAL_DISABLE_CREDIT_FLOW: u32 = 1 << 1;
/// `ATH11K_HTC_RECORD_CREDITS`.
pub const RECORD_CREDITS: u8 = 1;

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
    /// Encode.
    #[must_use]
    pub const fn encode(&self) -> [u8; HDR_LEN] {
        let a = (self.eid as u32 | (self.flags as u32) << 8 | (self.payload_len as u32) << 16)
            .to_le_bytes();
        let b = (self.ctrl0 as u32 | (self.ctrl1 as u32) << 8).to_le_bytes();
        [a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3]]
    }

    /// Decode the first eight bytes.
    pub const fn decode(b: &[u8]) -> Result<Self, HtcError> {
        if b.len() < HDR_LEN {
            return Err(HtcError::Short {
                need: HDR_LEN,
                have: b.len(),
            });
        }
        let a = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        let c = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
        Ok(Self {
            eid: a as u8,
            flags: (a >> 8) as u8,
            payload_len: (a >> 16) as u16,
            ctrl0: c as u8,
            ctrl1: (c >> 8) as u8,
        })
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
        let hdr = match Header::decode(b) {
            Ok(h) => h,
            Err(e) => return Err(e),
        };
        if hdr.eid as usize >= EP_COUNT {
            return Err(HtcError::BadEndpoint(hdr.eid));
        }
        let plen = hdr.payload_len as usize;
        if plen + HDR_LEN > MAX_LEN {
            return Err(HtcError::TooLong(plen + HDR_LEN));
        }
        if b.len() - HDR_LEN < plen {
            return Err(HtcError::Short {
                need: plen + HDR_LEN,
                have: b.len(),
            });
        }
        let end = HDR_LEN + plen;
        let mut tlen = 0;
        if hdr.flags & FLAG_TRAILER_PRESENT != 0 {
            tlen = hdr.ctrl0 as usize;
            if tlen < 4 || tlen > plen {
                return Err(HtcError::BadTrailer(hdr.ctrl0));
            }
        }
        Ok(Self {
            hdr,
            payload: (HDR_LEN, end - tlen),
            trailer: (end - tlen, end),
        })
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
    let mut rest = trailer;
    while !rest.is_empty() {
        if rest.len() < 4 {
            return Err(HtcError::Short {
                need: 4,
                have: rest.len(),
            });
        }
        let (id, len) = (rest[0], rest[1]);
        let body = rest.len() - 4;
        if len as usize > body {
            return Err(HtcError::BadRecord { id, len });
        }
        if id == RECORD_CREDITS {
            if (len as usize) < 4 {
                return Err(HtcError::BadRecord { id, len });
            }
            let (reports, _) = rest[4..4 + len as usize].as_chunks::<4>();
            for r in reports {
                f(CreditReport {
                    eid: r[0],
                    credits: r[1],
                });
            }
        }
        rest = &rest[4 + len as usize..];
    }
    Ok(())
}

/// The message id of an endpoint-0 message (`HTC_MSG_MESSAGEID`).
pub const fn message_id(payload: &[u8]) -> Result<u16, HtcError> {
    if payload.len() < 4 {
        return Err(HtcError::Short {
            need: 4,
            have: payload.len(),
        });
    }
    Ok(u16::from_le_bytes([payload[0], payload[1]]))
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
        if p.len() < Self::LEN {
            return Err(HtcError::Short {
                need: Self::LEN,
                have: p.len(),
            });
        }
        let a = u32::from_le_bytes([p[0], p[1], p[2], p[3]]);
        let b = u32::from_le_bytes([p[4], p[5], p[6], p[7]]);
        if a as u16 != msg::READY {
            return Err(HtcError::UnexpectedMessage(a as u16));
        }
        Ok(Self {
            credit_count: (a >> 16) as u16,
            credit_size: b as u16,
            max_endpoints: (b >> 16) as u8,
        })
    }

    /// Encode (the target side, for models).
    #[must_use]
    pub const fn encode(&self) -> [u8; 8] {
        let a = (msg::READY as u32 | (self.credit_count as u32) << 16).to_le_bytes();
        let b = (self.credit_size as u32 | (self.max_endpoints as u32) << 16).to_le_bytes();
        [a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3]]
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
        let a = (msg::CONNECT_SERVICE as u32 | (self.service as u32) << 16).to_le_bytes();
        let b = (self.flags as u32).to_le_bytes();
        [a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3]]
    }

    /// Decode (the target side).
    pub const fn decode(p: &[u8]) -> Result<Self, HtcError> {
        if p.len() < Self::LEN {
            return Err(HtcError::Short {
                need: Self::LEN,
                have: p.len(),
            });
        }
        let a = u32::from_le_bytes([p[0], p[1], p[2], p[3]]);
        let b = u32::from_le_bytes([p[4], p[5], p[6], p[7]]);
        if a as u16 != msg::CONNECT_SERVICE {
            return Err(HtcError::UnexpectedMessage(a as u16));
        }
        Ok(Self {
            service: (a >> 16) as u16,
            flags: b as u16,
        })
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
        let a = u32::from_le_bytes([p[0], p[1], p[2], p[3]]);
        let b = u32::from_le_bytes([p[4], p[5], p[6], p[7]]);
        if a as u16 != msg::CONNECT_SERVICE_RESP {
            return Err(HtcError::UnexpectedMessage(a as u16));
        }
        Ok(Self {
            service: (a >> 16) as u16,
            status: b as u8,
            eid: (b >> 8) as u8,
            max_msg_size: (b >> 16) as u16,
        })
    }

    /// Encode (the target side).
    #[must_use]
    pub const fn encode(&self) -> [u8; 12] {
        let a = (msg::CONNECT_SERVICE_RESP as u32 | (self.service as u32) << 16).to_le_bytes();
        let b = (self.status as u32 | (self.eid as u32) << 8 | (self.max_msg_size as u32) << 16)
            .to_le_bytes();
        [a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3], 0, 0, 0, 0]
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
        let a = (msg::SETUP_COMPLETE_EX as u32).to_le_bytes();
        let b = self.flags.to_le_bytes();
        [a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3], 0, 0, 0, 0]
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
