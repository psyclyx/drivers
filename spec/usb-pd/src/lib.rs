//! USB Power Delivery framing for TCPCI and discrete PD PHYs.
//!
//! See Linux `include/linux/usb/pd.h`. The PHY owns preamble, framing,
//! CRC and GoodCRC. [`Message`] starts with the PD header and contains
//! exactly the bytes delivered through either controller's data window.
//! Use one [`Sequence`] per SOP destination. [`power`] handles PDOs
//! and RDOs. The caller owns source policy, timers and physical limits.
#![no_std]
#![forbid(unsafe_code)]
pub mod caps;
pub mod extended;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod status;
pub mod typec;
pub mod vdm;
/// Two header bytes and seven four-byte data objects.
pub const MAX_MESSAGE: usize = 30;
/// Control message types. A count of zero selects this namespace.
pub mod control {
    /// GoodCRC.
    pub const GOOD_CRC: u8 = 1;
    /// Reduce supply to the minimum requested operating point.
    pub const GOTO_MIN: u8 = 2;
    /// Accept.
    pub const ACCEPT: u8 = 3;
    /// Reject.
    pub const REJECT: u8 = 4;
    /// Power supply ready.
    pub const PS_RDY: u8 = 6;
    /// Request source capabilities.
    pub const GET_SOURCE_CAP: u8 = 7;
    /// Request sink capabilities.
    pub const GET_SINK_CAP: u8 = 8;
    /// Data role swap.
    pub const DR_SWAP: u8 = 9;
    /// Power role swap.
    pub const PR_SWAP: u8 = 10;
    /// Cable supply swap.
    pub const VCONN_SWAP: u8 = 11;
    /// Wait.
    pub const WAIT: u8 = 12;
    /// Soft reset.
    pub const SOFT_RESET: u8 = 13;
    /// Unsupported message.
    pub const NOT_SUPPORTED: u8 = 16;
    /// Fetch the identity and power limits in Source Capabilities Extended.
    pub const GET_SOURCE_CAP_EXT: u8 = 17;
    /// Fetch port status.
    pub const GET_STATUS: u8 = 18;
    /// Fast role swap.
    pub const FR_SWAP: u8 = 19;
    /// Fetch PPS status.
    pub const GET_PPS_STATUS: u8 = 20;
}
/// Data message types.
pub mod data {
    /// Source PDOs.
    pub const SOURCE_CAP: u8 = 1;
    /// Request data object.
    pub const REQUEST: u8 = 2;
    /// Built-in self-test.
    pub const BIST: u8 = 3;
    /// Sink PDOs.
    pub const SINK_CAP: u8 = 4;
    /// Battery status.
    pub const BATTERY_STATUS: u8 = 5;
    /// Alert data object.
    pub const ALERT: u8 = 6;
    /// Vendor defined message.
    pub const VDM: u8 = 15;
}
/// Framing and contract errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Unknown protocol revision, invalid ID or type.
    Header,
    /// Wrong object or byte count.
    Length,
    /// Unsupported frame destination.
    Target,
    /// Extended chunk metadata or sequence error.
    Chunk,
    /// Invalid structured vendor-defined object.
    Vdm,
    /// Invalid power data object.
    Offer,
    /// Inconsistent or out-of-range power request.
    Request,
}
/// A codec operation.
pub type Result<T> = core::result::Result<T, Error>;
/// SOP routing used by both controllers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Sop {
    /// Port partner.
    Partner,
    /// Near cable plug.
    Prime,
    /// Far cable plug.
    DoublePrime,
    /// Debug plug one.
    DebugPrime,
    /// Debug plug two.
    DebugDoublePrime,
}
impl Sop {
    /// Decode a receive frame tag.
    pub const fn decode(id: u8) -> Result<Self> {
        match id {
            0 => Ok(Self::Partner),
            1 => Ok(Self::Prime),
            2 => Ok(Self::DoublePrime),
            3 => Ok(Self::DebugPrime),
            4 => Ok(Self::DebugDoublePrime),
            _ => Err(Error::Target),
        }
    }
    /// Filter bit for this tag.
    pub const fn bit(self) -> u8 {
        1 << self as u8
    }
}
/// Special non-message signaling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reset {
    /// Reset the port contract.
    Hard,
    /// Reset cable electronics.
    Cable,
}
/// PHY transmit outcome.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Completion {
    /// Transmission acknowledged.
    Sent,
    /// Collision or pending receive.
    Discarded,
    /// Retry limit exceeded.
    Failed,
}
/// PD header revision. PD 3.1 uses the 3.0 wire encoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum Revision {
    /// Revision 1.0.
    R1,
    /// Revision 2.0.
    R2,
    /// Revision 3.0.
    R3,
}
impl Revision {
    /// Number of retries after the initial transmission.
    pub const fn retries(self) -> u8 {
        if matches!(self, Self::R3) { 2 } else { 3 }
    }
}
/// Roles used by the message header and GoodCRC generator.
/// For a cable message, source is the cable-plug bit and host is zero.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Roles {
    /// Source power role.
    pub source: bool,
    /// DFP data role.
    pub host: bool,
    /// Negotiated protocol revision.
    pub revision: Revision,
}
/// Header shared by control, data and extended messages.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// Five-bit message type.
    pub kind: u8,
    /// Three-bit message counter.
    pub id: u8,
    /// Sender roles and revision.
    pub roles: Roles,
}
impl Header {
    /// Encode the header with a validated data object count.
    pub const fn encode(self, count: u8, extended: bool) -> Result<u16> {
        if self.kind == 0
            || self.kind > 31
            || self.id > 7
            || count > 7
            || (extended && (count == 0 || !matches!(self.roles.revision, Revision::R3)))
        {
            return Err(Error::Header);
        }
        Ok(self.kind as u16
            | ((self.roles.host as u16) << 5)
            | ((self.roles.revision as u16) << 6)
            | ((self.roles.source as u16) << 8)
            | ((self.id as u16) << 9)
            | ((count as u16) << 12)
            | ((extended as u16) << 15))
    }
    /// Decode the header, object count and extended indicator.
    pub fn decode(word: u16) -> Result<(Self, u8, bool)> {
        let roles = Roles {
            source: word & 0x100 != 0,
            host: word & 32 != 0,
            revision: match (word >> 6) & 3 {
                0 => Revision::R1,
                1 => Revision::R2,
                2 => Revision::R3,
                _ => return Err(Error::Header),
            },
        };
        let header = Self {
            kind: (word & 31) as u8,
            id: ((word >> 9) & 7) as u8,
            roles,
        };
        let count = ((word >> 12) & 7) as u8;
        let extended = word & 0x8000 != 0;
        header.encode(count, extended)?;
        Ok((header, count, extended))
    }
}
/// One complete hardware packet. Trailing storage never appears on the wire.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message {
    header: Header,
    storage: [u8; MAX_MESSAGE],
}
impl Message {
    fn start(header: Header, count: u8, extended: bool) -> Result<Self> {
        let word = header.encode(count, extended)?;
        let mut storage = [0; MAX_MESSAGE];
        storage[..2].copy_from_slice(&word.to_le_bytes());
        Ok(Self { header, storage })
    }
    /// Control packet.
    pub fn control(header: Header) -> Result<Self> {
        Self::start(header, 0, false)
    }
    /// Data packet with one through seven objects in host order.
    pub fn data(header: Header, objects: &[u32]) -> Result<Self> {
        if !(1..=7).contains(&objects.len()) {
            return Err(Error::Length);
        }
        let mut m = Self::start(header, objects.len() as u8, false)?;
        for (dst, object) in m.storage[2..]
            .as_chunks_mut::<4>()
            .0
            .iter_mut()
            .zip(objects)
        {
            *dst = object.to_le_bytes();
        }
        Ok(m)
    }
    /// Validate the complete length before copying a received packet.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        let &[lo, hi, ..] = bytes else {
            return Err(Error::Length);
        };
        let (header, count, extended) = Header::decode(u16::from_le_bytes([lo, hi]))?;
        if bytes.len() != 2 + usize::from(count) * 4 {
            return Err(Error::Length);
        }
        let mut m = Self::start(header, count, extended)?;
        m.storage[..bytes.len()].copy_from_slice(bytes);
        if extended {
            m.chunk()?;
        }
        Ok(m)
    }
    /// Whole packet, including the two-byte header.
    pub fn bytes(&self) -> &[u8] {
        &self.storage[..2 + usize::from(self.count()) * 4]
    }
    /// Header fields.
    pub const fn header(&self) -> Header {
        self.header
    }
    /// Number of data objects.
    pub const fn count(&self) -> u8 {
        (self.storage[1] >> 4) & 7
    }
    /// Whether the payload starts with an extended header.
    pub const fn is_extended(&self) -> bool {
        self.storage[1] & 128 != 0
    }
    /// Match only ordinary control messages.
    pub const fn is_control(&self, kind: u8) -> bool {
        self.count() == 0 && self.header.kind == kind
    }
    /// Get an ordinary data object by zero-based index.
    pub fn object(&self, index: usize) -> Option<u32> {
        if self.is_extended() {
            return None;
        }
        self.bytes()[2..]
            .as_chunks::<4>()
            .0
            .get(index)
            .copied()
            .map(u32::from_le_bytes)
    }
}
/// Decoded frame and destination.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    /// SOP tag.
    pub target: Sop,
    /// Header and data.
    pub message: Message,
}
/// Independent ID state for one SOP destination. The caller serializes
/// transmissions and applies one completion per attempt.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Sequence {
    next: u8,
    last: Option<u8>,
}
impl Sequence {
    /// ID for the next outbound message or retry.
    pub const fn id(self) -> u8 {
        self.next
    }
    /// Advance only after GoodCRC.
    pub fn complete(&mut self, outcome: Completion) {
        if outcome == Completion::Sent {
            self.next = (self.next + 1) & 7;
        }
    }
    /// Filter a duplicate message, except for soft reset. GoodCRC is
    /// handled by hardware and is never delivered to policy.
    pub fn accept(&mut self, message: &Message) -> bool {
        if message.is_control(control::GOOD_CRC) {
            return false;
        }
        if message.is_control(control::SOFT_RESET) {
            self.reset();
            return true;
        }
        let id = Some(message.header.id);
        let fresh = self.last != id;
        self.last = id;
        fresh
    }
    /// Reset both counters on detach or reset.
    pub fn reset(&mut self) {
        *self = Self::default();
    }
}
