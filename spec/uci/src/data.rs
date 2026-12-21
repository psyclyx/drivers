//! UCI DATA_SND and DATA_RCV logical messages.
//!
//! AOSP `uci_packets.pdl` UciDataSnd and UciDataRcv.
use crate::{Cursor, Error, Id, Kind, Message, Result};

/// Application data. The sender addresses the destination, and the
/// receiver sees the source.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Data<'a> {
    /// Session token.
    pub token: u32,
    /// Peer MAC address.
    pub peer: u64,
    /// Sequence number used by transfer status notifications.
    pub sequence: u16,
    /// Application payload.
    pub bytes: &'a [u8],
}

impl core::fmt::Debug for Data<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Data")
            .field("token", &self.token)
            .field("sequence", &self.sequence)
            .field("len", &self.bytes.len())
            .finish_non_exhaustive()
    }
}
const TX: Id = Id {
    kind: Kind::Data,
    group: 1,
    opcode: 0,
};
const RX: Id = Id {
    kind: Kind::Data,
    group: 2,
    opcode: 0,
};
impl<'a> Data<'a> {
    /// Encode the logical SEND payload. Call [`Message::fragments`] if
    /// the resulting message exceeds the link limit.
    pub fn send(self, dst: &mut [u8]) -> Result<Message<'_>> {
        let n = u16::try_from(self.bytes.len()).map_err(|_| Error::Length)?;
        let out = dst.get_mut(..16 + usize::from(n)).ok_or(Error::Short)?;
        out[..4].copy_from_slice(&self.token.to_le_bytes());
        out[4..12].copy_from_slice(&self.peer.to_le_bytes());
        out[12..14].copy_from_slice(&self.sequence.to_le_bytes());
        out[14..16].copy_from_slice(&n.to_le_bytes());
        out[16..].copy_from_slice(self.bytes);
        Ok(Message {
            id: TX,
            payload: out,
        })
    }
    /// Validate and inspect an encoded SEND before submission.
    pub fn sent(message: Message<'a>) -> Result<Self> {
        if message.id != TX {
            return Err(Error::Mismatch);
        }
        let mut c = Cursor(message.payload);
        let token = c.u32()?;
        Self::body(token, c)
    }
    /// Parse RECEIVE, preserving the separate controller status.
    pub fn receive(message: Message<'a>) -> Result<(u8, Self)> {
        if message.id != RX {
            return Err(Error::Mismatch);
        }
        let mut c = Cursor(message.payload);
        let token = c.u32()?;
        let status = c.u8()?;
        Ok((status, Self::body(token, c)?))
    }
    fn body(token: u32, mut c: Cursor<'a>) -> Result<Self> {
        let peer = c.u64()?;
        let sequence = c.u16()?;
        let n = usize::from(c.u16()?);
        let bytes = c.take(n)?;
        c.finish()?;
        Ok(Self {
            token,
            peer,
            sequence,
            bytes,
        })
    }
}
