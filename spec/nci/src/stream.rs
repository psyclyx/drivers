//! Complete NCI commands, response status and outgoing packet boundaries.
use crate::{Error, Packet, Tag};
use core::fmt;
/// A complete command. Pass [`Self::packets`] the maximum control
/// payload negotiated in CORE_INIT.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Command<'a> {
    /// Packed control operation.
    pub opcode: u16,
    /// Message including command parameters, excluding packet headers.
    pub payload: &'a [u8],
}
impl fmt::Debug for Command<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Command")
            .field("opcode", &self.opcode)
            .field("length", &self.payload.len())
            .finish_non_exhaustive()
    }
}
impl<'a> Command<'a> {
    /// Validate an opcode and bind borrowed parameters.
    pub const fn new(opcode: u16, payload: &'a [u8]) -> Result<Self, Error> {
        match Tag::Command(opcode).header(false, 0) {
            Ok(_) => Ok(Self { opcode, payload }),
            Err(e) => Err(e),
        }
    }
    /// Split at NCI packet boundaries. At least one packet even when empty.
    pub fn packets(self, limit: u8) -> Result<Fragments<'a>, Error> {
        Fragments::new(Tag::Command(self.opcode), self.payload, limit)
    }
}
/// A response carrying a leading NCI status byte.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Response<'a> {
    /// Zero on success.
    pub status: u8,
    /// Remaining fields, even for a rejected request.
    pub parameters: &'a [u8],
}
impl fmt::Debug for Response<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Response")
            .field("status", &self.status)
            .field("length", &self.parameters.len())
            .finish_non_exhaustive()
    }
}
impl<'a> Response<'a> {
    /// Split an assembled response. Vendor and loader protocols may
    /// carry a different status format.
    pub fn parse(message: &'a [u8]) -> Result<Self, Error> {
        let (&status, parameters) = message.split_first().ok_or(Error::Length)?;
        Ok(Self { status, parameters })
    }
}
/// Fragments for one control or data message.
#[derive(Clone, Debug)]
pub struct Fragments<'a> {
    tag: Tag,
    rest: Option<&'a [u8]>,
    limit: usize,
}
impl<'a> Fragments<'a> {
    /// Validate routing and maximum packet size up front.
    pub fn new(tag: Tag, message: &'a [u8], limit: u8) -> Result<Self, Error> {
        tag.header(false, 0)?;
        if limit == 0 {
            return Err(Error::Length);
        }
        Ok(Self {
            tag,
            rest: Some(message),
            limit: usize::from(limit),
        })
    }
}
impl<'a> Iterator for Fragments<'a> {
    type Item = Packet<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        let bytes = self.rest.take()?;
        let (payload, tail) = bytes.split_at(self.limit.min(bytes.len()));
        let more = !tail.is_empty();
        if more {
            self.rest = Some(tail);
        }
        Some(Packet {
            tag: self.tag,
            more,
            payload,
        })
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = self.rest.map_or(0, |b| b.len().div_ceil(self.limit).max(1));
        (n, Some(n))
    }
}
impl ExactSizeIterator for Fragments<'_> {}
impl core::iter::FusedIterator for Fragments<'_> {}
