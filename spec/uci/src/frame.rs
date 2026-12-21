//! Four-byte UCI HAL packets, aggregation and fragmentation.
//!
//! AOSP `uci_packets.pdl` UciPacketHal, UciControlPacketHal and
//! UciDataPacketHal. Linux `hsspi_uci.c` uses the wide length for
//! message types with bit seven set.
use crate::{Error, Result};

/// Wire packet header in bytes.
pub const HEADER: usize = 4;

/// Message type (MT).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Two-byte payload length.
    Data,
    /// Host request.
    Command,
    /// Controller reply.
    Response,
    /// Asynchronous report.
    Notification,
    /// Reserved or vendor message type 4..=7 with a wide length.
    Extended(u8),
}
impl Kind {
    const fn wire(self) -> u8 {
        match self {
            Self::Data => 0,
            Self::Command => 1,
            Self::Response => 2,
            Self::Notification => 3,
            Self::Extended(v) => v,
        }
    }
    const fn from_wire(value: u8) -> Self {
        match value {
            0 => Self::Data,
            1 => Self::Command,
            2 => Self::Response,
            3 => Self::Notification,
            v => Self::Extended(v),
        }
    }
    /// Maximum bytes in one payload.
    pub const fn limit(self) -> usize {
        match self {
            Self::Data | Self::Extended(_) => u16::MAX as usize,
            _ => u8::MAX as usize,
        }
    }
}
/// Identity shared by every fragment of a message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Id {
    /// Message type.
    pub kind: Kind,
    /// Group ID (GID) or data packet format.
    pub group: u8,
    /// Opcode (OID), zero for data. Opaque for extended packets.
    pub opcode: u8,
}
impl Id {
    /// Standard command.
    pub const fn command(group: u8, opcode: u8) -> Self {
        Self {
            kind: Kind::Command,
            group,
            opcode,
        }
    }
    /// Expected response to this command.
    pub const fn response(self) -> Self {
        Self {
            kind: Kind::Response,
            ..self
        }
    }
    /// Match a response against its request.
    pub fn matches(self, request: Self) -> bool {
        request.kind == Kind::Command && self == request.response()
    }
    /// Check representability, including RFU bits.
    pub fn validate(self) -> Result<()> {
        let valid = match self.kind {
            Kind::Data => self.opcode == 0,
            Kind::Extended(mt) => (4..=7).contains(&mt),
            _ => self.opcode < 64,
        };
        if self.group < 16 && valid {
            Ok(())
        } else {
            Err(Error::Field)
        }
    }
}
/// One complete logical message.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Message<'a> {
    /// Type, group and opcode.
    pub id: Id,
    /// Reassembled bytes, without the wire headers.
    pub payload: &'a [u8],
}
impl core::fmt::Debug for Message<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Message")
            .field("id", &self.id)
            .field("length", &self.payload.len())
            .finish_non_exhaustive()
    }
}
impl core::fmt::Debug for Frame<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Frame")
            .field("id", &self.id)
            .field("more", &self.more)
            .field("length", &self.payload.len())
            .finish_non_exhaustive()
    }
}
impl<'a> Message<'a> {
    /// Send a complete, single-packet message.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        Frame {
            id: self.id,
            more: false,
            payload: self.payload,
        }
        .encode(dst)
    }
    /// Split at the lesser of the link's payload limit and the wire
    /// length limit. Even an empty command yields one packet.
    pub fn fragments(self, limit: usize) -> Result<Fragments<'a>> {
        self.id.validate()?;
        if limit == 0 {
            return Err(Error::Length);
        }
        Ok(Fragments {
            id: self.id,
            remaining: Some(self.payload),
            limit: limit.min(self.id.kind.limit()),
        })
    }
}
/// One complete packet on the physical interface.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Frame<'a> {
    /// Message identity.
    pub id: Id,
    /// Packet boundary flag. More fragments follow when true.
    pub more: bool,
    /// Packet payload.
    pub payload: &'a [u8],
}
impl<'a> Frame<'a> {
    /// Read one packet and return the unconsumed bytes.
    pub fn split(raw: &'a [u8]) -> Result<(Self, &'a [u8])> {
        let (&[flags, opcode, b2, b3], rest) = raw.split_first_chunk().ok_or(Error::Short)?;
        let kind = Kind::from_wire(flags >> 5);
        let id = Id {
            kind,
            group: flags & 15,
            opcode,
        };
        id.validate()?;
        let len = match kind {
            Kind::Data | Kind::Extended(_) => usize::from(u16::from_le_bytes([b2, b3])),
            _ if b2 == 0 => usize::from(b3),
            _ => return Err(Error::Field),
        };
        let more = flags & 16 != 0;
        if more && len == 0 {
            return Err(Error::Length);
        }
        let (payload, tail) = rest.split_at_checked(len).ok_or(Error::Short)?;
        Ok((Self { id, more, payload }, tail))
    }
    /// Parse a buffer containing exactly one packet.
    pub fn parse(raw: &'a [u8]) -> Result<Self> {
        let (f, tail) = Self::split(raw)?;
        if tail.is_empty() {
            Ok(f)
        } else {
            Err(Error::Length)
        }
    }
    /// Validate and write one packet. On error no output is changed.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        let id = self.id;
        id.validate()?;
        let len = self.payload.len();
        if len > id.kind.limit() || self.more && len == 0 {
            return Err(Error::Length);
        }
        let [a, b] = match id.kind {
            Kind::Data | Kind::Extended(_) => (len as u16).to_le_bytes(),
            _ => [0, len as u8],
        };
        let flags = (id.kind.wire() << 5) | (u8::from(self.more) << 4) | id.group;
        let n = HEADER + len;
        let out = dst.get_mut(..n).ok_or(Error::Short)?;
        out[..HEADER].copy_from_slice(&[flags, id.opcode, a, b]);
        out[HEADER..].copy_from_slice(self.payload);
        Ok(n)
    }
}
/// Validated packets in a single transport block.
#[derive(Clone)]
pub struct Frames<'a>(&'a [u8]);

impl core::fmt::Debug for Frames<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Frames")
            .field("len", &self.0.len())
            .finish_non_exhaustive()
    }
}
impl<'a> Frames<'a> {
    /// Validate every packet before exposing any of them.
    pub fn new(bytes: &'a [u8]) -> Result<Self> {
        let mut raw = bytes;
        if raw.is_empty() {
            return Err(Error::Short);
        }
        while !raw.is_empty() {
            raw = Frame::split(raw)?.1;
        }
        Ok(Self(bytes))
    }
}
impl<'a> Iterator for Frames<'a> {
    type Item = Frame<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        let (frame, tail) = Frame::split(self.0).ok()?;
        self.0 = tail;
        Some(frame)
    }
}
impl core::iter::FusedIterator for Frames<'_> {}

/// Packets produced by [`Message::fragments`].
#[derive(Clone)]
pub struct Fragments<'a> {
    id: Id,
    remaining: Option<&'a [u8]>,
    limit: usize,
}

impl core::fmt::Debug for Fragments<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Fragments")
            .field("id", &self.id)
            .field("packets", &self.len())
            .field("limit", &self.limit)
            .finish_non_exhaustive()
    }
}
impl<'a> Iterator for Fragments<'a> {
    type Item = Frame<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        let rest = self.remaining?;
        let (payload, tail) = rest.split_at(rest.len().min(self.limit));
        let more = !tail.is_empty();
        self.remaining = more.then_some(tail);
        Some(Frame {
            id: self.id,
            more,
            payload,
        })
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = self
            .remaining
            .map_or(0, |r| r.len().div_ceil(self.limit).max(1));
        (n, Some(n))
    }
}
impl ExactSizeIterator for Fragments<'_> {}
impl core::iter::FusedIterator for Fragments<'_> {}

/// One reassembly stream in caller memory. Use separate assemblers for
/// concurrently interleaved control and data streams.
pub struct Assembler<'a> {
    bytes: &'a mut [u8],
    pos: usize,
    partial: Option<Id>,
}
impl<'a> Assembler<'a> {
    /// Empty reassembly context.
    pub const fn new(bytes: &'a mut [u8]) -> Self {
        Self {
            bytes,
            pos: 0,
            partial: None,
        }
    }
    /// Identity and number of buffered bytes.
    pub fn pending(&self) -> Option<(Id, usize)> {
        self.partial.map(|id| (id, self.pos))
    }
    /// Abandon an incomplete message after losing synchronization.
    pub const fn clear(&mut self) {
        self.partial = None;
        self.pos = 0;
    }
    /// Append one packet. Rejected packets leave the partial message
    /// unchanged. Returned bytes are valid until the next mutation.
    pub fn push(&mut self, frame: Frame<'_>) -> Result<Option<Message<'_>>> {
        frame.id.validate()?;
        if frame.payload.len() > frame.id.kind.limit() || frame.more && frame.payload.is_empty() {
            return Err(Error::Length);
        }
        if self.partial.is_some_and(|id| id != frame.id) {
            return Err(Error::Mismatch);
        }
        let end = self
            .pos
            .checked_add(frame.payload.len())
            .ok_or(Error::Length)?;
        self.bytes
            .get_mut(self.pos..end)
            .ok_or(Error::Short)?
            .copy_from_slice(frame.payload);
        if frame.more {
            self.pos = end;
            self.partial = Some(frame.id);
            return Ok(None);
        }
        self.clear();
        Ok(Some(Message {
            id: frame.id,
            payload: &self.bytes[..end],
        }))
    }
}
