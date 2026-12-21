//! NFC Controller Interface control and data packets (NCI 1.x and 2.x).
//! Wire definitions follow include/net/nfc/nci.h. The caller owns all
//! packet and reassembly buffers, routing interleaved connections before
//! handing fragments to [`Assembly`].
#![no_std]
#![forbid(unsafe_code)]
pub mod connection;
pub mod ee;
pub mod init;
pub mod params;
pub mod rf;
pub mod routing;
mod stream;
pub use stream::{Command, Fragments, Response};

/// Largest single NCI packet, including the three-byte header.
pub const MAX_PACKET: usize = 258;
/// Control opcodes packed as group << 8 | operation.
pub mod op {
    /// Reset.
    pub const RESET: u16 = 0;
    /// Initialize.
    pub const INIT: u16 = 1;
    /// Configure.
    pub const SET_CONFIG: u16 = 2;
    /// Read configuration.
    pub const GET_CONFIG: u16 = 3;
    /// Create a logical connection.
    pub const CREATE: u16 = 4;
    /// Close a logical connection.
    pub const CLOSE: u16 = 5;
    /// Connection credits notification.
    pub const CREDITS: u16 = 6;
    /// Asynchronous controller error.
    pub const GENERIC_ERROR: u16 = 7;
    /// Error on one connection.
    pub const INTERFACE_ERROR: u16 = 8;
    /// NCI 2 power substate.
    pub const SET_POWER_SUB_STATE: u16 = 9;
    /// Protocol to RF interface mapping.
    pub const DISCOVER_MAP: u16 = 0x100;
    /// Replace listen mode routing.
    pub const SET_ROUTING: u16 = 0x101;
    /// Retrieve listen mode routing.
    pub const GET_ROUTING: u16 = 0x102;
    /// Start RF discovery.
    pub const DISCOVER: u16 = 0x103;
    /// Select discovered endpoint.
    pub const SELECT: u16 = 0x104;
    /// RF interface activated.
    pub const ACTIVATED: u16 = 0x105;
    /// Stop communication or discovery.
    pub const DEACTIVATE: u16 = 0x106;
    /// Remote RF field state.
    pub const FIELD: u16 = 0x107;
    /// Type 3 Tag polling.
    pub const T3T_POLL: u16 = 0x108;
    /// Action on an execution environment.
    pub const EE_ACTION: u16 = 0x109;
    /// NFCEE discovery requests.
    pub const EE_DISCOVERY_REQUEST: u16 = 0x10a;
    /// Update active RF link parameters.
    pub const PARAMETER_UPDATE: u16 = 0x10b;
    /// ISO-DEP presence check.
    pub const ISO_DEP_NAK: u16 = 0x110;
    /// Remote endpoint removal detection.
    pub const REMOVAL_DETECTION: u16 = 0x112;
    /// Find execution environments.
    pub const EE_DISCOVER: u16 = 0x200;
    /// Activate or deactivate a physical environment.
    pub const EE_MODE_SET: u16 = 0x201;
    /// Availability of one environment.
    pub const EE_STATUS: u16 = 0x202;
    /// Power/link control for one environment.
    pub const EE_POWER_LINK: u16 = 0x203;
}
/// NCI message type and routing key.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tag {
    /// Four-bit connection ID.
    Data(u8),
    /// Outgoing command opcode.
    Command(u16),
    /// Controller response opcode.
    Response(u16),
    /// Asynchronous event opcode.
    Notification(u16),
}
/// Parsed packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet<'a> {
    /// Type and routing.
    pub tag: Tag,
    /// More fragments follow.
    pub more: bool,
    /// Contents excluding the header.
    pub payload: &'a [u8],
}
/// Invalid wire input or output capacity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Reserved bits, MT, connection or opcode.
    Header,
    /// Length field or interface array mismatch.
    Length,
    /// Caller storage exhausted.
    Space,
    /// Unexpected continuation.
    Sequence,
    /// Credit unavailable or count would overflow.
    Credit,
}
impl Tag {
    /// Encode a single packet header.
    pub const fn header(self, more: bool, len: usize) -> Result<[u8; 3], Error> {
        if len > 255 {
            return Err(Error::Length);
        }
        let (mt, key) = match self {
            Self::Data(id) if id < 16 => (0, (id as u16) << 8),
            Self::Data(_) => return Err(Error::Header),
            Self::Command(v) => (1, v),
            Self::Response(v) => (2, v),
            Self::Notification(v) => (3, v),
        };
        if key & !0xf3f != 0 {
            return Err(Error::Header);
        }
        Ok([
            (mt << 5) | ((more as u8) << 4) | (key >> 8) as u8,
            key as u8,
            len as u8,
        ])
    }
    /// Parse a three-byte header without touching the payload.
    pub const fn decode(header: [u8; 3]) -> Result<Self, Error> {
        let [a, b, _] = header;
        if b & 0xc0 != 0 {
            return Err(Error::Header);
        }
        let k = ((a as u16 & 15) << 8) | b as u16;
        match a >> 5 {
            0 if b == 0 => Ok(Self::Data(a & 15)),
            1 => Ok(Self::Command(k)),
            2 => Ok(Self::Response(k)),
            3 => Ok(Self::Notification(k)),
            _ => Err(Error::Header),
        }
    }
}
impl<'a> Packet<'a> {
    /// Require exactly one packet.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, Error> {
        let (header, payload) = bytes.split_first_chunk::<3>().ok_or(Error::Length)?;
        if usize::from(header[2]) != payload.len() {
            return Err(Error::Length);
        }
        Ok(Self {
            tag: Tag::decode(*header)?,
            more: header[0] & 16 != 0,
            payload,
        })
    }
    /// Borrow the written prefix. Validate everything before mutation.
    pub fn encode(self, out: &mut [u8]) -> Result<&[u8], Error> {
        let h = self.tag.header(self.more, self.payload.len())?;
        let buf = out.get_mut(..3 + self.payload.len()).ok_or(Error::Space)?;
        buf[..3].copy_from_slice(&h);
        buf[3..].copy_from_slice(self.payload);
        Ok(buf)
    }
}
/// Per-stream fragment assembly.
pub struct Assembly<'a> {
    out: &'a mut [u8],
    used: usize,
    tag: Option<Tag>,
}
impl<'a> Assembly<'a> {
    /// Empty stream.
    pub const fn new(out: &'a mut [u8]) -> Self {
        Self {
            out,
            used: 0,
            tag: None,
        }
    }
    /// Routing key of an unfinished message, even if the first packet
    /// had an empty payload.
    pub const fn pending(&self) -> Option<Tag> {
        self.tag
    }
    /// Number of bytes accumulated so far.
    pub const fn used(&self) -> usize {
        self.used
    }
    /// Drop partial input after a transport error.
    pub fn clear(&mut self) {
        self.used = 0;
        self.tag = None;
    }
    /// Append a fragment. Mismatch or insufficient space preserves the
    /// previous fragments. A complete message borrows the written bytes.
    pub fn push(&mut self, p: Packet<'_>) -> Result<Option<&[u8]>, Error> {
        if self.tag.is_some_and(|t| t != p.tag) {
            return Err(Error::Sequence);
        }
        if p.payload.len() > self.out.len() - self.used {
            return Err(Error::Space);
        }
        let end = self.used + p.payload.len();
        self.out[self.used..end].copy_from_slice(p.payload);
        if p.more {
            self.tag = Some(p.tag);
            self.used = end;
            Ok(None)
        } else {
            self.clear();
            Ok(Some(&self.out[..end]))
        }
    }
}
/// Connection flow control. A value of 0xff at activation signals
/// no credit-based flow control.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Credits {
    available: u8,
    unlimited: bool,
}
impl Credits {
    /// Initial credits from connection creation or RF activation.
    pub const fn new(initial: u8) -> Self {
        Self {
            available: initial,
            unlimited: initial == 255,
        }
    }
    /// Number of packets ready to send, None for unlimited.
    pub const fn available(self) -> Option<u8> {
        if self.unlimited {
            None
        } else {
            Some(self.available)
        }
    }
    /// Reserve one before submitting a data packet.
    pub fn take(&mut self) -> Result<(), Error> {
        if !self.unlimited {
            self.available = self.available.checked_sub(1).ok_or(Error::Credit)?;
        }
        Ok(())
    }
    fn add(&mut self, n: u8) -> Result<(), Error> {
        if !self.unlimited {
            self.available = self.available.checked_add(n).ok_or(Error::Credit)?;
        }
        Ok(())
    }
    fn entries(notification: &[u8]) -> Result<&[[u8; 2]], Error> {
        let (&count, entries) = notification.split_first().ok_or(Error::Length)?;
        if entries.len() != usize::from(count) * 2 {
            return Err(Error::Length);
        }
        let entries = entries.as_chunks::<2>().0;
        if entries.iter().any(|entry| entry[0] >= 16) {
            return Err(Error::Header);
        }
        Ok(entries)
    }
    /// Apply a complete CORE_CONN_CREDITS_NTF payload atomically.
    pub fn replenish(&mut self, connection: u8, notification: &[u8]) -> Result<(), Error> {
        if connection >= 16 {
            return Err(Error::Length);
        }
        let mut next = *self;
        for &[id, credits] in Self::entries(notification)? {
            if id == connection {
                next.add(credits)?;
            }
        }
        *self = next;
        Ok(())
    }
}
/// Negotiated NCI parameters common to versions one and two.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Info {
    /// Major in high nibble, minor in low.
    pub version: u8,
    /// NFC Forum manufacturer identifier.
    pub manufacturer: u8,
    /// NFCC feature bits.
    pub features: u32,
    /// Dynamic logical connections.
    pub max_connections: u8,
    /// Routing table bytes.
    pub routing_size: u16,
    /// Maximum control packet payload.
    pub max_control: u8,
    /// Supported interface IDs 0 through 31.
    pub interfaces: u32,
}
impl Info {
    /// Decode CORE_INIT_RSP after successful reset. NCI 2 carries the
    /// manufacturer in CORE_RESET_NTF and interface extensions in INIT.
    pub fn parse(version: u8, manufacturer: u8, payload: &[u8]) -> Result<Self, Error> {
        Ok(init::Init::parse(version, manufacturer, payload)?.info)
    }
}
#[cfg(kani)]
mod proofs;
