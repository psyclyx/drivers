//! Google AoC little-endian service command envelope.
//!
//! The caller chooses the service, serializes command submission, owns
//! the wrapping counter and interprets each command's payload. Keep the
//! service packet length distinct from any transport queue slot header.
//!
//! linux: aoc-interface-zuma.h CONTAINER_HDR, CMD_HDR, AocCmdHdrSet
//! and AocCmdNoAckHdrSet.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod clock;
pub mod control;
/// Delivery path for AoC services that advertise paired queues.
/// linux: aoc_channel_dev.c.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Lane {
    /// Wake-capable service.
    Wake = 0,
    /// Non-wake service.
    NonWake = 1,
}
#[cfg(kani)]
mod proofs;
/// Length of the common envelope.
pub const CONTAINER: usize = 4;
/// Command header length including the common envelope.
pub const HEADER: usize = 8;
/// Maximum payload that fits a command.
pub const MAX_PAYLOAD: usize = u16::MAX as usize - HEADER;
/// Framing errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Not enough storage for the header or destination.
    Short,
    /// Invalid declared or actual packet length.
    Length,
    /// Unrecognized or incompatible container type.
    Kind(u8),
}

/// Result of an envelope operation.
pub type Result<T> = core::result::Result<T, Error>;
/// AoC container type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// Request or matching reply.
    Command = 0,
    /// Notification.
    Notification = 1,
    /// Signal.
    Signal = 2,
    /// Message.
    Message = 3,
    /// Command without a reply.
    NoAck = 4,
}

impl Kind {
    /// Decode DATA_TYPE.
    pub const fn parse(raw: u8) -> Result<Self> {
        match raw {
            0 => Ok(Self::Command),
            1 => Ok(Self::Notification),
            2 => Ok(Self::Signal),
            3 => Ok(Self::Message),
            4 => Ok(Self::NoAck),
            other => Err(Error::Kind(other)),
        }
    }
}
/// Four-byte prefix common to AoC containers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Container {
    /// Container type.
    pub kind: Kind,
    /// Wrapping sequence number.
    pub counter: u8,
    /// Total command length including header.
    pub len: u16,
}

impl Container {
    /// Decode only the prefix. Use `Packet::parse` to check the entire
    /// datagram and retrieve a command body.
    pub fn parse(src: &[u8]) -> Result<Self> {
        let &[kind, counter, lo, hi, ..] = src else {
            return Err(Error::Short);
        };
        let len = u16::from_le_bytes([lo, hi]);
        if (len as usize) < CONTAINER {
            return Err(Error::Length);
        }
        Ok(Self {
            kind: Kind::parse(kind)?,
            counter,
            len,
        })
    }
}
/// Command header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Container type.
    pub kind: Kind,
    /// Wrapping sequence number.
    pub counter: u8,
    /// Total command length including header.
    pub len: u16,
    /// Command identifier scoped to the service.
    pub id: u16,
    /// Signed firmware status.
    pub reply: i16,
}

impl Header {
    /// Construct a command with a zeroed reply word.
    pub const fn command(counter: u8, id: u16, payload_len: usize) -> Result<Self> {
        if payload_len > MAX_PAYLOAD {
            return Err(Error::Length);
        }
        Ok(Self {
            kind: Kind::Command,
            counter,
            len: (HEADER + payload_len) as u16,
            id,
            reply: 0,
        })
    }
    /// Parse the header of a command or no-ack command. The full
    /// payload may be separate. Use `Packet::parse` for a full packet.
    pub fn parse(src: &[u8]) -> Result<Self> {
        let container = Container::parse(src)?;
        if !matches!(container.kind, Kind::Command | Kind::NoAck) {
            return Err(Error::Kind(container.kind as u8));
        }
        let &[_, _, _, _, i, j, r, s, ..] = src else {
            return Err(Error::Short);
        };
        if (container.len as usize) < HEADER {
            return Err(Error::Length);
        }
        Ok(Self {
            kind: container.kind,
            counter: container.counter,
            len: container.len,
            id: u16::from_le_bytes([i, j]),
            reply: i16::from_le_bytes([r, s]),
        })
    }
    /// Write the header in caller-owned packet storage. Leave the payload
    /// unchanged. Return the total size of the command.
    pub fn write(self, dst: &mut [u8]) -> Result<usize> {
        let n = self.len as usize;
        if !matches!(self.kind, Kind::Command | Kind::NoAck) {
            return Err(Error::Kind(self.kind as u8));
        }
        if n < HEADER {
            return Err(Error::Length);
        }
        if dst.len() < n {
            return Err(Error::Short);
        }
        dst[0] = self.kind as u8;
        dst[1] = self.counter;
        dst[2..4].copy_from_slice(&self.len.to_le_bytes());
        dst[4..6].copy_from_slice(&self.id.to_le_bytes());
        dst[6..8].copy_from_slice(&self.reply.to_le_bytes());
        Ok(n)
    }
    /// Encode one complete packet. Failure leaves the destination intact.
    pub fn encode(self, dst: &mut [u8], payload: &[u8]) -> Result<usize> {
        if (self.len as usize).checked_sub(HEADER) != Some(payload.len()) {
            return Err(Error::Length);
        }
        let n = self.write(dst)?;
        dst[HEADER..n].copy_from_slice(payload);
        Ok(n)
    }
    /// Match the command ID and counter on the same service. A reply
    /// may have a different length. Check firmware status separately.
    pub fn matches(self, request: Self) -> bool {
        self.kind == Kind::Command
            && request.kind == Kind::Command
            && self.id == request.id
            && self.counter == request.counter
    }
}
/// Borrowed command or response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet<'a> {
    /// Validated command header.
    pub header: Header,
    /// Service-defined body.
    pub payload: &'a [u8],
}

impl<'a> Packet<'a> {
    /// Decode exactly one complete command or response.
    pub fn parse(src: &'a [u8]) -> Result<Self> {
        let header = Header::parse(src)?;
        if src.len() != header.len as usize {
            return Err(Error::Length);
        }
        Ok(Self {
            header,
            payload: &src[HEADER..],
        })
    }
}
