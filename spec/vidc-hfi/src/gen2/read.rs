use super::{Buffer, HEADER, MESSAGE_BYTES, Port};
use crate::{Error, Result};

/// A received message whose packet sizes were all checked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Message<'a> {
    session: u32,
    id: u32,
    packets: &'a [u32],
}
impl<'a> Message<'a> {
    /// Check the header and walk every packet before any is used.
    /// linux: `validate_packets`.
    pub fn parse(words: &'a [u32]) -> Result<Self> {
        if words.len() < HEADER || words.len() > MESSAGE_BYTES as usize / 4 {
            return Err(Error::Length);
        }
        if words[0] as usize != words.len() * 4 {
            return Err(Error::Length);
        }
        let packets = &words[HEADER..];
        let mut rest = packets;
        for _ in 0..words[7] {
            rest = Packet::split(rest)?.1;
        }
        // Trailing data would hide a wrong packet count.
        if !rest.is_empty() {
            return Err(Error::Length);
        }
        Ok(Self {
            session: words[1],
            id: words[2],
            packets,
        })
    }
    /// Session number, zero for the core.
    pub const fn session(self) -> u32 {
        self.session
    }
    /// Number of the message.
    pub const fn id(self) -> u32 {
        self.id
    }
    /// All packets in order.
    pub const fn packets(self) -> Packets<'a> {
        Packets { rest: self.packets }
    }
}
/// Iterator over the packets of a checked message.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Packets<'a> {
    rest: &'a [u32],
}
impl<'a> Iterator for Packets<'a> {
    type Item = Packet<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        let (packet, rest) = Packet::split(self.rest).ok()?;
        self.rest = rest;
        Some(packet)
    }
}

/// Meaning of a packet by its number range.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    /// Reply to a command or an event of the same form.
    Command,
    /// Property value.
    Property,
    /// The session failed.
    SessionError,
    /// The core failed.
    SystemError,
    /// Notice about the stream.
    Information,
}
/// One packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet<'a> {
    /// Command, property, error or notice.
    pub code: u32,
    /// `firmware` bits.
    pub flags: u32,
    /// Side of the codec.
    pub port: Port,
    /// Number of the request this answers.
    pub id: u32,
    tag: u32,
    data: &'a [u32],
}
/// Decoded payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Content<'a> {
    /// No value.
    None,
    /// One word of any scalar type.
    Word(u32),
    /// Two words of any scalar type, low word first.
    Pair([u32; 2]),
    /// Structure, blob, string or array.
    Words(&'a [u32]),
}
impl<'a> Packet<'a> {
    fn split(words: &'a [u32]) -> Result<(Self, &'a [u32])> {
        let bytes = *words.first().ok_or(Error::Length)?;
        let len = bytes as usize / 4;
        if bytes & 3 != 0 || len < HEADER || len > words.len() {
            return Err(Error::Length);
        }
        let (packet, rest) = words.split_at(len);
        Ok((
            Self {
                code: packet[1],
                flags: packet[2],
                tag: packet[3],
                port: Port::from_raw(packet[4])?,
                id: packet[5],
                data: &packet[HEADER..],
            },
            rest,
        ))
    }
    /// Range the number belongs to.
    /// linux: the dispatch tables of `handle_system_response` and
    /// `handle_session_response`.
    pub const fn class(&self) -> Result<Class> {
        Ok(match self.code >> 24 {
            1 => Class::Command,
            3 => Class::Property,
            4 => Class::SessionError,
            5 => Class::SystemError,
            6 => Class::Information,
            _ => return Err(Error::Unknown),
        })
    }
    /// Payload as its tag describes it.
    pub const fn content(&self) -> Result<Content<'a>> {
        Ok(match self.tag {
            0 => Content::None,
            1 | 2 | 8 | 9 | 10 => match self.data {
                [word, ..] => Content::Word(*word),
                [] => return Err(Error::Length),
            },
            3 | 4 | 13 => match self.data {
                [low, high, ..] => Content::Pair([*low, *high]),
                _ => return Err(Error::Length),
            },
            5 | 6 | 7 | 11 | 12 | 14 | 15 => Content::Words(self.data),
            _ => return Err(Error::Value),
        })
    }
    /// A one-word value.
    pub const fn word(&self) -> Result<u32> {
        match self.content() {
            Ok(Content::Word(word)) => Ok(word),
            Ok(_) => Err(Error::Value),
            Err(error) => Err(error),
        }
    }
    /// A two-word value.
    pub const fn pair(&self) -> Result<[u32; 2]> {
        match self.content() {
            Ok(Content::Pair(pair)) => Ok(pair),
            Ok(_) => Err(Error::Value),
            Err(error) => Err(error),
        }
    }
    /// A returned buffer. A reply without payload only confirms receipt.
    /// linux: `handle_session_buffer`.
    pub const fn buffer(&self) -> Result<Option<Buffer>> {
        match self.tag {
            0 => Ok(None),
            5 => match Buffer::decode(self.data) {
                Ok(buffer) => Ok(Some(buffer)),
                Err(error) => Err(error),
            },
            _ => Err(Error::Value),
        }
    }
}
