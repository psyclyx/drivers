//! Qualcomm MSM Interface service messages over QRTR.
//!
//! Decode one datagram with [`Message::parse`]. [`Builder`] appends
//! little-endian TLV fields to caller storage. The service owns its field
//! schema and tracks outstanding transactions separately per peer.
//! Use [`radio`] for typed methods and notices, and [`packed`] for
//! variable-length records in individual service schemas.
//!
//! linux: include/linux/soc/qcom/qmi.h, drivers/soc/qcom/qmi_encdec.c
//! and drivers/soc/qcom/qmi_interface.c.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod builder;
pub mod coresight;
pub mod data;
pub mod dfc;
pub mod dms;
pub mod dpm;
pub mod dsd;
pub mod ims;
pub mod imsa;
pub mod imsdcm;
pub mod imsp;
pub mod ipa;
pub mod loc;
pub mod memshare;
mod message;
pub mod nas;
pub mod packed;
pub mod pbm;
pub mod pdc;
pub mod pgs;
#[cfg(kani)]
mod proofs;
pub mod qos;
pub mod radio;
pub mod rmtfs;
mod service;
pub mod servreg;
pub mod slimbus;
pub mod ssctl;
pub mod thermal;
pub mod uim;
pub mod voice;
pub mod wda;
pub mod wds;
pub mod wlfw;
pub mod wms;
pub use builder::Builder;
pub use message::{Message, Tlv, Tlvs};
pub use service::{ServiceError, ServiceResult, respond, status};

/// Packed QMI header size. It excludes any QRTR envelope.
pub const HEADER: usize = 7;
/// TLV header size.
pub const TLV_HEADER: usize = 3;
/// Largest representable field stream.
pub const MAX_PAYLOAD: usize = u16::MAX as usize;
/// Tag for the common response structure.
pub const RESPONSE: u8 = 2;
/// Unrecognized tags starting here are optional.
pub const OPTIONAL: u8 = 0x10;

/// Malformed, ambiguous or unrepresentable service message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Truncated message header.
    Short,
    /// Unknown message type.
    Type(u8),
    /// Message length invalid.
    Length,
    /// Output buffer too small.
    Space,
    /// Truncated TLV.
    Field,
    /// Ambiguous repeated tag.
    Duplicate(u8),
    /// Unknown mandatory tag.
    Unknown(u8),
    /// Required tag missing.
    Missing(u8),
    /// Incorrect field length.
    Width(u8),
}

/// Codec result.
pub type Result<T> = core::result::Result<T, Error>;
/// QMI message type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// Client request.
    Request = 0,
    /// Server response.
    Response = 2,
    /// Server event.
    Indication = 4,
}

impl Kind {
    /// Decode the first byte of a QMI datagram.
    pub const fn parse(value: u8) -> Result<Self> {
        match value {
            0 => Ok(Self::Request),
            2 => Ok(Self::Response),
            4 => Ok(Self::Indication),
            n => Err(Error::Type(n)),
        }
    }
}

/// Message identity, excluding the encoded payload length.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Direction and type.
    pub kind: Kind,
    /// Transaction number within this peer.
    pub transaction: u16,
    /// Service-local message number.
    pub id: u16,
}

impl Header {
    /// Create a request. Transaction zero is valid.
    pub const fn request(transaction: u16, id: u16) -> Self {
        Self {
            kind: Kind::Request,
            transaction,
            id,
        }
    }
    /// An indication with transaction number zero. For cycling
    /// indications use [`Transactions::indication`].
    pub const fn indication(id: u16) -> Self {
        Self {
            kind: Kind::Indication,
            transaction: 0,
            id,
        }
    }
    /// Echo a request's transaction and message number in a response.
    pub const fn response(self) -> Self {
        Self {
            kind: Kind::Response,
            ..self
        }
    }
    /// Check that this is the response to a specific request.
    /// The caller checks that the QRTR source is the expected peer.
    pub const fn matches(self, request: Self) -> bool {
        matches!((self.kind, request.kind), (Kind::Response, Kind::Request))
            && self.transaction == request.transaction
            && self.id == request.id
    }
    /// Read the header and declared payload length. Use [`Message::parse`]
    /// to also validate the length and fields.
    pub fn parse(bytes: &[u8]) -> Result<(Self, usize)> {
        let &[kind, t0, t1, m0, m1, n0, n1, ..] = bytes else {
            return Err(Error::Short);
        };
        Ok((
            Self {
                kind: Kind::parse(kind)?,
                transaction: u16::from_le_bytes([t0, t1]),
                id: u16::from_le_bytes([m0, m1]),
            },
            usize::from(u16::from_le_bytes([n0, n1])),
        ))
    }
    /// Write a header in front of an existing payload. Validate the
    /// full destination and length before changing any bytes.
    pub fn write(self, dst: &mut [u8], len: usize) -> Result<usize> {
        let encoded = u16::try_from(len).map_err(|_| Error::Length)?;
        let total = HEADER + len;
        if dst.len() < total {
            return Err(Error::Space);
        }
        dst[0] = self.kind as u8;
        dst[1..3].copy_from_slice(&self.transaction.to_le_bytes());
        dst[3..5].copy_from_slice(&self.id.to_le_bytes());
        dst[5..7].copy_from_slice(&encoded.to_le_bytes());
        Ok(total)
    }
    /// Copy an already encoded payload and return the datagram length.
    pub fn encode(self, dst: &mut [u8], payload: &[u8]) -> Result<usize> {
        let total = self.write(dst, payload.len())?;
        dst[HEADER..total].copy_from_slice(payload);
        Ok(total)
    }
}

/// Nonzero transaction counter. Serialize calls or skip numbers that
/// remain outstanding when this counter wraps.
#[derive(Debug, Default)]
pub struct Transactions {
    last: u16,
}
impl Transactions {
    /// Start with transaction one.
    pub const fn new() -> Self {
        Self { last: 0 }
    }
    /// Last assigned transaction, zero before first use.
    pub const fn last(&self) -> u16 {
        self.last
    }
    /// Allocate a request.
    pub fn request(&mut self, id: u16) -> Header {
        self.last = self.last.wrapping_add(1).max(1);
        Header::request(self.last, id)
    }
    /// Allocate an unacknowledged server event.
    pub fn indication(&mut self, id: u16) -> Header {
        Header {
            kind: Kind::Indication,
            ..self.request(id)
        }
    }
}

/// QMI common response value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Zero on success.
    pub result: u16,
    /// Firmware or service error code.
    pub error: u16,
}

impl Status {
    /// Successful reply.
    pub const OK: Self = Self {
        result: 0,
        error: 0,
    };
    /// Failed reply.
    pub const fn failure(error: u16) -> Self {
        Self { result: 1, error }
    }
    /// Successful transaction. The error field is meaningful on failure.
    pub const fn is_ok(self) -> bool {
        self.result == 0
    }
    /// Packed little-endian response value.
    pub const fn encode(self) -> [u8; 4] {
        let [r0, r1] = self.result.to_le_bytes();
        let [e0, e1] = self.error.to_le_bytes();
        [r0, r1, e0, e1]
    }
}
/// Common QMI service error codes.
pub mod code {
    /// QMI_ERR_NONE_V01.
    pub const NONE: u16 = 0;
    /// QMI_ERR_MALFORMED_MSG_V01.
    pub const MALFORMED_MSG: u16 = 1;
    /// QMI_ERR_NO_MEMORY_V01.
    pub const NO_MEMORY: u16 = 2;
    /// QMI_ERR_INTERNAL_V01.
    pub const INTERNAL: u16 = 3;
    /// QMI_ERR_CLIENT_IDS_EXHAUSTED_V01.
    pub const CLIENT_IDS_EXHAUSTED: u16 = 5;
    /// QMI_ERR_INVALID_ID_V01.
    pub const INVALID_ID: u16 = 41;
    /// QMI_ERR_NETWORK_NOT_READY_V01.
    pub const NETWORK_NOT_READY: u16 = 53;
    /// QMI_ERR_ENCODING_V01.
    pub const ENCODING: u16 = 58;
    /// QMI_ERR_DISABLED_V01.
    pub const DISABLED: u16 = 69;
    /// QMI_ERR_INCOMPATIBLE_STATE_V01.
    pub const INCOMPATIBLE_STATE: u16 = 90;
    /// QMI_ERR_NOT_SUPPORTED_V01.
    pub const NOT_SUPPORTED: u16 = 94;
}
