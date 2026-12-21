//! `struct rpmb_frame` in the 512-byte format. Integers are big endian.
//! No Debug implementation for payload-bearing values.
use crate::Medium;

/// Wire bytes per frame.
pub const SIZE: usize = 512;
/// User bytes per data frame.
pub const BLOCK: usize = 256;
/// Authenticated suffix length per frame.
pub const MAC_BYTES: usize = 284;
/// SHA-256 sized authenticator.
pub type Mac = [u8; 32];
/// A fresh caller-generated challenge.
pub type Nonce = [u8; 16];

/// Request codes and corresponding response codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum Message {
    /// Request the authenticated write counter.
    Counter = 2,
    /// Authenticated data write.
    Write = 3,
    /// Authenticated data read.
    Read = 4,
    /// Fetch the result of a previous write.
    Result = 5,
    /// Counter response.
    CounterReply = 0x0200,
    /// Write result.
    WriteReply = 0x0300,
    /// Read response.
    ReadReply = 0x0400,
}
impl Message {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u16) -> Option<Self> {
        Some(match value {
            2 => Self::Counter,
            3 => Self::Write,
            4 => Self::Read,
            5 => Self::Result,
            0x0200 => Self::CounterReply,
            0x0300 => Self::WriteReply,
            0x0400 => Self::ReadReply,
            _ => return None,
        })
    }
}

/// Caller-owned bytes. The MAC covers the concatenation of the suffixes
/// of all frames, in wire order. Only the last frame holds the MAC.
#[repr(transparent)]
#[derive(Clone, PartialEq, Eq)]
pub struct Frame(pub [u8; SIZE]);

impl Frame {
    /// Empty response storage.
    pub const EMPTY: Self = Self([0; SIZE]);
    /// Result-read request, sent without the reliable-write flag.
    pub const RESULT: Self = {
        let mut bytes = [0; SIZE];
        bytes[511] = Message::Result as u8;
        Self(bytes)
    };

    /// Encode header fields. Data and the MAC start at zero.
    #[must_use]
    pub fn new(
        op: Message,
        addr: u16,
        count: u16,
        nonce: Nonce,
        counter: u32,
        result: u16,
    ) -> Self {
        let mut b = [0; SIZE];
        b[484..500].copy_from_slice(&nonce);
        b[500..504].copy_from_slice(&counter.to_be_bytes());
        b[504..506].copy_from_slice(&addr.to_be_bytes());
        b[506..508].copy_from_slice(&count.to_be_bytes());
        b[508..510].copy_from_slice(&result.to_be_bytes());
        b[510..].copy_from_slice(&(op as u16).to_be_bytes());
        Self(b)
    }
    /// Query the counter with a fresh nonce.
    #[must_use]
    pub fn counter_request(nonce: Nonce) -> Self {
        Self::new(Message::Counter, 0, 0, nonce, 0, 0)
    }
    /// Read one or more blocks. UFS carries the count in the request
    /// frame. eMMC carries it in CMD23 before the read.
    #[must_use]
    pub fn read(medium: Medium, start: u16, count: u16, nonce: Nonce) -> Self {
        Self::new(Message::Read, start, medium.read_count(count), nonce, 0, 0)
    }
    /// Build one frame of a write. Repeat the same first address, total
    /// count and current counter for the entire group. Sign it afterwards.
    #[must_use]
    pub fn write(start: u16, count: u16, counter: u32, data: &[u8; BLOCK]) -> Self {
        let mut frame = Self::new(Message::Write, start, count, [0; 16], counter, 0);
        frame.set_data(data);
        frame
    }

    /// Authenticated bytes, from the first data byte to the end of the frame.
    #[must_use]
    pub fn authenticated(&self) -> &[u8] {
        &self.0[SIZE - MAC_BYTES..]
    }
    /// Data bytes. Treat incoming contents as untrusted until verified.
    #[must_use]
    pub fn data(&self) -> &[u8] {
        &self.0[228..484]
    }
    /// Replace the data field.
    pub fn set_data(&mut self, data: &[u8; BLOCK]) {
        self.0[228..484].copy_from_slice(data);
    }
    /// Set the MAC on the final frame.
    pub fn set_mac(&mut self, mac: &Mac) {
        self.0[196..228].copy_from_slice(mac);
    }
    /// MAC field. Earlier frames of a batch do not carry a MAC.
    #[must_use]
    pub fn mac(&self) -> Mac {
        let mut mac = [0; 32];
        mac.copy_from_slice(&self.0[196..228]);
        mac
    }
    /// Challenge or echo.
    #[must_use]
    pub fn nonce(&self) -> Nonce {
        let mut nonce = [0; 16];
        nonce.copy_from_slice(&self.0[484..500]);
        nonce
    }
    /// Counter value.
    #[must_use]
    pub const fn counter(&self) -> u32 {
        u32::from_be_bytes([self.0[500], self.0[501], self.0[502], self.0[503]])
    }
    /// Starting 256-byte block index.
    #[must_use]
    pub const fn address(&self) -> u16 {
        u16::from_be_bytes([self.0[504], self.0[505]])
    }
    /// Block-count field, zero where reserved.
    #[must_use]
    pub const fn count(&self) -> u16 {
        u16::from_be_bytes([self.0[506], self.0[507]])
    }
    /// Raw status, including the counter-expired bit.
    #[must_use]
    pub const fn result(&self) -> u16 {
        u16::from_be_bytes([self.0[508], self.0[509]])
    }
    /// Message type, excluding unsupported operations such as key programming.
    #[must_use]
    pub const fn message(&self) -> Option<Message> {
        Message::from_raw(u16::from_be_bytes([self.0[510], self.0[511]]))
    }
}
