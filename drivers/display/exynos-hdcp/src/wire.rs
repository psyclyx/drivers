//! Trusty HDCP command and reply metadata.
//!
//! linux: `hdcp/samsung/teeif.h` hci_message and `teeif.c`
//! hdcp_tee_comm_xchg_internal. All ABI integers are little endian.
//! The HCI union uses the 64-bit platform's natural field alignment.
use dp::hdcp::Version;

/// Header size of a request.
pub const REQUEST: usize = 8;
/// Header size of a reply.
pub const RESPONSE: usize = 12;
/// Fixed size of the protocol command union.
pub const HCI: usize = 1024;
/// Required receive capacity.
pub const MAX_PACKET: usize = RESPONSE + HCI;
/// Reply direction flag.
pub const REPLY: u32 = 1 << 31;

/// Trusted protocol operations, in ABI order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Operation {
    /// Transmitter random value and capabilities.
    Transmitter = 0,
    /// Verify the receiver certificate and capabilities.
    Certificate = 1,
    /// Obtain the encrypted exchange for a new pairing.
    Fresh = 2,
    /// Verify H prime.
    VerifyH = 3,
    /// Obtain a locality challenge.
    Challenge = 4,
    /// Verify L prime.
    VerifyL = 5,
    /// Obtain the session initialization vector.
    Vector = 6,
    /// Obtain the encrypted session exchange.
    Session = 7,
    /// Supply pairing information from the receiver.
    Pair = 8,
    /// Check for pairing information kept in the service.
    Lookup = 9,
    /// Verify receiver list and obtain the repeater acknowledgement.
    Receivers = 10,
    /// Request the SST stream management exchange.
    Streams = 11,
    /// Verify the stream response.
    VerifyM = 12,
    /// Supply a receiver selector and request the transmitter exchange.
    Selectors = 13,
    /// Verify a legacy link response.
    VerifyR = 14,
    /// Verify a legacy repeater response and list.
    VerifyV = 15,
}
/// Secure service protection levels. The service names level 5 HDCP_V2_3,
/// including for the 2.2 wire protocol.
pub const fn level(v: Option<Version>) -> u32 {
    match v {
        None => 0,
        Some(Version::V13) => 1,
        Some(Version::V22) => 5,
    }
}
/// A pending command, without any exchanged data.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    /// Execute one step of the trusted authentication protocol.
    Protocol(Operation),
    /// Change encryption through the service.
    Set(Option<Version>),
    /// Read back the active encryption level.
    Get,
    /// Notify a connection change.
    Connect(bool),
    /// Read the trusted content protection requirement.
    Demand,
}
impl Command {
    /// Command number.
    pub const fn id(self) -> u32 {
        match self {
            Self::Protocol(_) => 1,
            Self::Set(_) => 2,
            Self::Get => 3,
            Self::Connect(_) => 7,
            Self::Demand => 8,
        }
    }
    /// Number of bytes in the request packet.
    pub const fn request_len(self) -> usize {
        if matches!(self, Self::Protocol(_)) {
            REQUEST + HCI
        } else {
            REQUEST
        }
    }
    /// Number of bytes in a successful response.
    pub const fn response_len(self) -> usize {
        if matches!(self, Self::Protocol(_)) {
            MAX_PACKET
        } else {
            RESPONSE
        }
    }
    /// Serialize the scalar request fields.
    pub fn header(self) -> [u8; REQUEST] {
        let arg = match self {
            Self::Set(v) => level(v),
            Self::Connect(on) => u32::from(on),
            _ => 0,
        };
        let mut out = [0; REQUEST];
        out[..4].copy_from_slice(&self.id().to_le_bytes());
        out[4..].copy_from_slice(&arg.to_le_bytes());
        out
    }
    /// Check the exact frame size, direction, command, service status
    /// and protocol discriminator. Returns the scalar argument. The
    /// individual protocol operations also validate their result fields.
    pub fn reply(self, packet: &[u8]) -> gsa::Result<u32> {
        self.prefix(&packet[..prefix_len(packet.len())])
    }
    fn prefix(self, p: &[u8]) -> gsa::Result<u32> {
        if !matches!(p.len(), 12 | 16) || get(p, 0) != self.id() | REPLY {
            return Err(gsa::Fault::Reply.into());
        }
        let status = get(p, 4);
        if status != 0 {
            return Err(gsa::Fault::Status(status).into());
        }
        if p.len() != prefix_len(self.response_len()) {
            return Err(gsa::Fault::Reply.into());
        }
        if let Self::Protocol(op) = self
            && get(p, 12) != op as u32
        {
            return Err(gsa::Fault::Reply.into());
        }
        Ok(get(p, 8))
    }
}
/// Keep just the fixed header and protocol discriminator in the
/// exchange. The caller-owned frame retains the rest of the HCI body.
/// No other packet length is valid.
pub(crate) const fn prefix_len(len: usize) -> usize {
    match len {
        RESPONSE => RESPONSE,
        MAX_PACKET => RESPONSE + 4,
        _ => 0,
    }
}
pub(crate) fn get(b: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]])
}
pub(crate) fn put(b: &mut [u8], i: usize, v: u32) {
    b[i..i + 4].copy_from_slice(&v.to_le_bytes());
}

/// Header-only exchange codec. HCI storage stays in [`crate::Scratch`]
/// across cancellation and the two halves of the transport.
#[derive(Clone, Copy)]
pub(crate) struct Header;
impl gsa::Protocol for Header {
    type Request = Command;
    type Reply = u32;
    type Message = [u8; REQUEST];
    type Buffer = [u8; RESPONSE + 4];
    fn encode(self, cmd: Command) -> gsa::Result<Self::Message> {
        Ok(cmd.header())
    }
    fn buffer() -> Self::Buffer {
        [0; RESPONSE + 4]
    }
    fn decode(self, cmd: Command, prefix: &[u8]) -> gsa::Result<u32> {
        cmd.prefix(prefix)
    }
}
