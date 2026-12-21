//! GLINK native v1. linux: qcom_glink_native.c, struct glink_msg.
use crate::{Error, Fault, Invalid, Result, Unsupported};
/// Common header size.
pub const HEADER: usize = 8;
/// Data command header size.
pub const DATA_HEADER: usize = 16;
/// Maximum encoded channel name including NUL.
pub const NAME_SIZE: usize = 32;
/// Reusable receiver-advertised buffers.
pub const INTENT_REUSE: u32 = 1;
/// Native data terminal ready.
pub const DTR: u32 = 0x8000_0000;
/// Native clear to send.
pub const CTS: u32 = 0x4000_0000;
/// Native carrier detect.
pub const CD: u32 = 0x2000_0000;
/// Native ring indicator.
pub const RI: u32 = 0x1000_0000;
/// Largest fixed-size command for a local channel name.
pub const OPEN_SIZE: usize = HEADER + NAME_SIZE;
/// GLINK native version.
pub const VERSION: u16 = 1;
/// Command field of the common header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum Command {
    /// Advertise a version and feature mask.
    Version = 0,
    /// Accept or narrow that mask.
    VersionAck = 1,
    /// Offer a named channel.
    Open = 2,
    /// Withdraw a channel.
    Close = 3,
    /// Confirm the peer's channel ID.
    OpenAck = 4,
    /// Advertise one or more local receive buffers.
    Intent = 5,
    /// Release a single-use buffer.
    RxDone = 6,
    /// Ask the remote to provide a receive buffer.
    IntentRequest = 7,
    /// Grant or decline the request.
    IntentRequestAck = 8,
    /// Initial data fragment.
    Data = 9,
    /// Confirm that a channel was closed.
    CloseAck = 11,
    /// Subsequent data fragment.
    Continuation = 12,
    /// Request a doorbell when the consumer makes progress.
    ReadNotify = 13,
    /// Return a reusable buffer.
    RxDoneReuse = 14,
    /// Modem control lines.
    Signals = 15,
}
impl TryFrom<u16> for Command {
    type Error = Error;
    fn try_from(v: u16) -> Result<Self> {
        match v {
            0 => Ok(Self::Version),
            1 => Ok(Self::VersionAck),
            2 => Ok(Self::Open),
            3 => Ok(Self::Close),
            4 => Ok(Self::OpenAck),
            5 => Ok(Self::Intent),
            6 => Ok(Self::RxDone),
            7 => Ok(Self::IntentRequest),
            8 => Ok(Self::IntentRequestAck),
            9 => Ok(Self::Data),
            11 => Ok(Self::CloseAck),
            12 => Ok(Self::Continuation),
            13 => Ok(Self::ReadNotify),
            14 => Ok(Self::RxDoneReuse),
            15 => Ok(Self::Signals),
            _ => Err(Error::Unsupported(Unsupported::Command(v))),
        }
    }
}
/// A nonempty, terminated channel name. Trailing bytes are zeroed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Name {
    bytes: [u8; NAME_SIZE],
    length: u8,
}
impl Name {
    /// The caller supplies the name without its terminating NUL.
    pub fn new(name: &[u8]) -> Result<Self> {
        if name.is_empty() || name.len() >= NAME_SIZE || name.contains(&0) {
            return Err(Error::Invalid(Invalid::Name));
        }
        let mut bytes = [0; NAME_SIZE];
        bytes[..name.len()].copy_from_slice(name);
        Ok(Self {
            bytes,
            length: name.len() as u8,
        })
    }
    /// Require a single trailing NUL.
    pub fn decode(encoded: &[u8]) -> Result<Self> {
        match encoded.split_last() {
            Some((0, body)) => Self::new(body).map_err(|_| Error::Device(Fault::Frame)),
            _ => Err(Error::Device(Fault::Frame)),
        }
    }
    /// Name bytes without NUL.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.length)]
    }
    /// Terminated name for OPEN.
    pub fn encoded(&self) -> &[u8] {
        &self.bytes[..=usize::from(self.length)]
    }
}
/// Common GLINK command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Operation.
    pub command: Command,
    /// Channel ID or protocol version.
    pub id: u16,
    /// Intent, byte length, feature mask or signal state.
    pub arg: u32,
}

impl Header {
    /// Construct one control header.
    pub const fn new(command: Command, id: u16, arg: u32) -> Self {
        Self { command, id, arg }
    }
    /// Little-endian command header.
    #[inline]
    pub const fn bytes(self) -> [u8; 8] {
        let c = (self.command as u16).to_le_bytes();
        let id = self.id.to_le_bytes();
        let arg = self.arg.to_le_bytes();
        [c[0], c[1], id[0], id[1], arg[0], arg[1], arg[2], arg[3]]
    }
    /// Decode the fixed part. Data and intent sizes are validated separately.
    #[inline]
    pub fn decode(bytes: [u8; 8]) -> Result<Self> {
        Ok(Self {
            command: Command::try_from(u16::from_le_bytes([bytes[0], bytes[1]]))?,
            id: u16::from_le_bytes([bytes[2], bytes[3]]),
            arg: u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]),
        })
    }
}
/// Additional two dwords for INTENT and TX_DATA messages.
#[inline]
pub const fn pair(first: u32, second: u32) -> [u8; 8] {
    let a = first.to_le_bytes();
    let b = second.to_le_bytes();
    [a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3]]
}
/// Inverse of [pair].
#[inline]
pub const fn split(bytes: [u8; 8]) -> (u32, u32) {
    (
        u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]),
        u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]),
    )
}
/// Packet bytes, including header and FIFO padding.
#[inline]
pub const fn frame_size(header: usize, payload: usize) -> Option<usize> {
    match header.checked_add(payload) {
        Some(n) => n.checked_next_multiple_of(8),
        None => None,
    }
}
/// Wire signal bitmap. Low twelve bits carry line status with four
/// native modem flags at bits 28 through 31.
#[derive(Debug, Copy, Clone, Default, PartialEq, Eq)]
pub struct Signals(pub u32);
impl Signals {
    /// Map Linux TIOCM_DTR, RTS, CD and RI on transmit.
    pub const fn transmit(bits: u16) -> Self {
        let raw = (bits as u32) & 0xfff;
        let dtr = (raw & 2) << 30;
        let rts = (raw & 4) << 28;
        let cd = (raw & 0x40) << 23;
        let ri = (raw & 0x80) << 21;
        Self(raw | dtr | rts | cd | ri)
    }
    /// Report DTR as DSR and the other native modem inputs as CTS, CD, RI.
    pub const fn received(self) -> u16 {
        ((self.0 & 0xfff)
            | ((self.0 & DTR) >> 23)
            | ((self.0 & CTS) >> 25)
            | ((self.0 & CD) >> 23)
            | ((self.0 & RI) >> 21)) as u16
    }
}
