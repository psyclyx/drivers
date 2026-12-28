use super::{Buffer, HEADER, Port};
use crate::{Error, Result};

/// Value of a packet together with its type tag.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Payload<'a> {
    /// No value.
    None,
    /// `HFI_PAYLOAD_U32`.
    Word(u32),
    /// `HFI_PAYLOAD_S32`.
    Signed(i32),
    /// Fixed point with sixteen fraction bits.
    Fixed(u32),
    /// `HFI_PAYLOAD_U32_ENUM`.
    Enum(u32),
    /// Several fields in one word.
    Packed(u32),
    /// `HFI_PAYLOAD_U64`, sent low word first.
    Long([u32; 2]),
    /// Several fields in two words.
    Packed64([u32; 2]),
    /// `HFI_PAYLOAD_U32_ARRAY`.
    Words(&'a [u32]),
    /// A buffer description.
    Buffer(Buffer),
}
impl Payload<'_> {
    const fn tag(&self) -> u32 {
        match self {
            Self::None => 0,
            Self::Word(_) => 1,
            Self::Signed(_) => 2,
            Self::Long(_) => 3,
            Self::Buffer(_) => 5,
            Self::Fixed(_) => 8,
            Self::Enum(_) => 9,
            Self::Packed(_) => 10,
            Self::Words(_) => 11,
            Self::Packed64(_) => 13,
        }
    }
    const fn words(&self) -> usize {
        match self {
            Self::None => 0,
            Self::Word(_) | Self::Signed(_) | Self::Fixed(_) | Self::Enum(_) | Self::Packed(_) => 1,
            Self::Long(_) | Self::Packed64(_) => 2,
            Self::Words(words) => words.len(),
            Self::Buffer(_) => Buffer::WORDS,
        }
    }
}

/// One packet of a message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request<'a> {
    /// Command or property number.
    pub code: u32,
    /// `host` bits.
    pub flags: u32,
    /// Addressed side.
    pub port: Port,
    /// Value.
    pub payload: Payload<'a>,
}
impl<'a> Request<'a> {
    /// A property without a reply.
    pub const fn set(code: u32, port: Port, payload: Payload<'a>) -> Self {
        Self {
            code,
            flags: 0,
            port,
            payload,
        }
    }
    /// A command with `host` bits.
    pub const fn command(code: u32, flags: u32, port: Port, payload: Payload<'a>) -> Self {
        Self {
            code,
            flags,
            port,
            payload,
        }
    }
}

/// Builds one message in caller scratch. The header is complete after each
/// packet, so [`Self::words`] is always a valid message.
pub struct Writer<'a> {
    words: &'a mut [u32],
    used: usize,
    // Number of the next packet, which the firmware echoes.
    next: u32,
}
impl<'a> Writer<'a> {
    /// Begin a message. Session zero addresses the core.
    /// linux: `hfi_create_header`.
    pub fn new(words: &'a mut [u32], session: u32, id: u32, packet: u32) -> Result<Self> {
        let header = words.get_mut(..HEADER).ok_or(Error::Space)?;
        header.copy_from_slice(&[HEADER as u32 * 4, session, id, 0, 0, 0, 0, 0]);
        Ok(Self {
            words,
            used: HEADER,
            next: packet,
        })
    }
    /// Append a packet and return its number. A packet that does not fit
    /// leaves the message as it was.
    /// linux: `hfi_create_packet`.
    pub fn push(&mut self, request: Request<'_>) -> Result<u32> {
        let len = request.payload.words();
        let end = self
            .used
            .checked_add(HEADER)
            .and_then(|n| n.checked_add(len))
            .filter(|n| *n <= crate::MESSAGE_BYTES as usize / 4)
            .ok_or(Error::Space)?;
        let packet = self.words.get_mut(self.used..end).ok_or(Error::Space)?;
        let (header, payload) = packet.split_at_mut(HEADER);
        header.copy_from_slice(&[
            (HEADER + len) as u32 * 4,
            request.code,
            request.flags,
            request.payload.tag(),
            request.port as u32,
            self.next,
            0,
            0,
        ]);
        match request.payload {
            Payload::None => {}
            Payload::Word(v) | Payload::Fixed(v) | Payload::Enum(v) | Payload::Packed(v) => {
                payload[0] = v;
            }
            Payload::Signed(v) => payload[0] = v.cast_unsigned(),
            Payload::Long(v) | Payload::Packed64(v) => payload.copy_from_slice(&v),
            Payload::Words(v) => payload.copy_from_slice(v),
            Payload::Buffer(v) => payload.copy_from_slice(&v.encode()),
        }
        let id = self.next;
        self.next = self.next.wrapping_add(1);
        self.used = end;
        self.words[0] = end as u32 * 4;
        self.words[7] += 1;
        Ok(id)
    }
    /// The message so far.
    pub fn words(&self) -> &[u32] {
        &self.words[..self.used]
    }
    /// Number of the next packet.
    pub const fn next(&self) -> u32 {
        self.next
    }
}
