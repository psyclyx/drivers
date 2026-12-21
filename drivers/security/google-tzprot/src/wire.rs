//! Google Trusty media command ABI. linux: tzprot-ipc.h, tzprot.c.
use crate::{Error, Fault, Result};
/// Width of the command and largest request body.
pub const REQUEST: usize = 12;
/// Number of packed bin pairs returned by the service.
pub const WORDS: usize = 128;
/// Width of the response including the entire result union.
pub const RESPONSE: usize = 8 + WORDS * 4;
/// Direction flag.
pub const REPLY: u32 = 1 << 31;
/// A media service request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    /// Select the protection mode of an engine.
    Protection {
        /// Platform-provided protection ID.
        id: u32,
        /// Request protected operation.
        enabled: bool,
    },
    /// Request bins for a DQE histogram channel.
    Histogram {
        /// DQE instance.
        dqe: u8,
        /// Histogram instance.
        channel: u8,
    },
}
impl Request {
    /// Command word without direction.
    pub const fn command(self) -> u32 {
        match self {
            Self::Protection { .. } => 0,
            Self::Histogram { .. } => 1,
        }
    }
    /// Write a fully initialized request, including the inactive part of the union.
    #[inline]
    pub fn encode(self) -> [u8; REQUEST] {
        let mut b = [0; REQUEST];
        b[..4].copy_from_slice(&self.command().to_le_bytes());
        match self {
            Self::Protection { id, enabled } => {
                b[4..8].copy_from_slice(&id.to_le_bytes());
                b[8] = u8::from(enabled);
            }
            Self::Histogram { dqe, channel } => {
                b[4] = channel;
                b[5] = dqe;
            }
        }
        b
    }
    /// Parse a host request with reserved bytes checked.
    pub fn read(b: &[u8]) -> Option<Self> {
        let b: &[u8; REQUEST] = b.try_into().ok()?;
        let request = match word(b, 0) {
            0 => Self::Protection {
                id: word(b, 4),
                enabled: b[8] != 0,
            },
            1 => Self::Histogram {
                channel: b[4],
                dqe: b[5],
            },
            _ => return None,
        };
        (request.encode() == *b).then_some(request)
    }
    /// Validate the response length, direction, operation and signed error
    /// field before handling the payload. linux: trusty_protect_ip.
    #[inline]
    pub fn check(self, packet: &[u8]) -> Result<()> {
        if packet.len() != RESPONSE || word(packet, 0) != (self.command() | REPLY) {
            return Err(Error::Device(Fault::Reply));
        }
        let error = word(packet, 4);
        if error != 0 {
            return Err(Error::Device(Fault::Status(error)));
        }
        Ok(())
    }
}
fn word(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}
/// Validated response. Protection acknowledgements carry no histogram data.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Reply {
    /// Request that completed.
    pub request: Request,
    bins: [u16; WORDS * 2],
}
impl Reply {
    /// Bins in ascending intensity order for a successful histogram request.
    #[inline]
    pub const fn bins(&self) -> Option<&[u16; WORDS * 2]> {
        if matches!(self.request, Request::Histogram { .. }) {
            Some(&self.bins)
        } else {
            None
        }
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Media;
impl gsa::Protocol for Media {
    type Request = Request;
    type Message = [u8; REQUEST];
    type Buffer = [u8; RESPONSE];
    type Reply = Reply;
    fn encode(self, r: Request) -> Result<Self::Message> {
        Ok(r.encode())
    }
    fn buffer() -> Self::Buffer {
        [0; RESPONSE]
    }
    fn decode(self, r: Request, packet: &[u8]) -> Result<Reply> {
        r.check(packet)?;
        let mut reply = Reply {
            request: r,
            bins: [0; WORDS * 2],
        };
        if matches!(r, Request::Histogram { .. }) {
            for (dest, pair) in reply.bins.iter_mut().zip(packet[8..].as_chunks::<2>().0) {
                *dest = u16::from_le_bytes(*pair);
            }
        }
        Ok(reply)
    }
}
