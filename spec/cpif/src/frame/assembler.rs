//! One bounded fragment group.
use super::{Control, Frame, START};
use crate::{Error, Protocol, Result};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Active {
    channel: u8,
    protocol: Protocol,
    id: u8,
    remaining: Option<u8>,
}
/// One caller-owned reassembly slot. Route interleaved groups to
/// independent slots using the channel, protocol and [`Control::id`].
pub struct Assembler<'a> {
    storage: &'a mut [u8],
    len: usize,
    complete: Option<usize>,
    active: Option<Active>,
}
impl<'a> Assembler<'a> {
    /// Borrow a maximum-size message buffer.
    pub const fn new(storage: &'a mut [u8]) -> Self {
        Self {
            storage,
            len: 0,
            complete: None,
            active: None,
        }
    }
    /// Channel and packet key, if assembling a fragmented message.
    pub fn pending(&self) -> Option<(Protocol, u8, u8)> {
        self.active.map(|a| (a.protocol, a.channel, a.id))
    }
    /// Bytes accumulated for an incomplete message.
    pub const fn received(&self) -> usize {
        self.len
    }
    /// Maximum message size in bytes.
    pub const fn capacity(&self) -> usize {
        self.storage.len()
    }
    /// Most recently completed message. Retained until reset or the
    /// next successful push. This allows a mux to publish a slot
    /// without copying it into a second receive buffer.
    pub fn completed(&self) -> Option<&[u8]> {
        self.complete.map(|n| &self.storage[..n])
    }
    /// Drop any complete or unfinished message.
    pub fn reset(&mut self) {
        self.complete = None;
        self.len = 0;
        self.active = None;
    }
    /// Append one matching piece and borrow the complete payload on
    /// the final fragment. An error preserves all previously accepted bytes.
    pub fn push(&mut self, frame: Frame<'_>) -> Result<Option<&[u8]>> {
        let h = frame.header();
        let c = h.control();
        let incoming = c.id().map(|id| Active {
            channel: h.channel(),
            protocol: h.layout().protocol,
            id,
            remaining: c.remaining(),
        });
        if let Some(current) = self.active {
            if Some(current) != incoming {
                return Err(Error::Fragment);
            }
        } else if let Control::Sit { config, .. } = c
            && config & START == 0
        {
            return Err(Error::Fragment);
        }
        let end = self
            .len
            .checked_add(frame.body().len())
            .ok_or(Error::Length)?;
        self.storage
            .get_mut(self.len..end)
            .ok_or(Error::Short)?
            .copy_from_slice(frame.body());
        self.complete = None;
        if c.more() {
            self.active = incoming.map(|mut next| {
                next.remaining = next.remaining.map(|n| n - 1);
                next
            });
            self.len = end;
            Ok(None)
        } else {
            self.reset();
            self.complete = Some(end);
            Ok(Some(&self.storage[..end]))
        }
    }
}
