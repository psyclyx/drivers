//! USB PD 3.0 extended messages. One assembly per SOP destination.
use crate::{Error, Header, Message, Result, Roles};
/// Two bytes of each full payload belong to the extended header.
pub const CHUNK: usize = 26;
/// Maximum extended data size.
pub const MAX_DATA: usize = 260;
/// Parsed chunk, excluding padding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chunk<'a> {
    /// Chunk index.
    pub index: u8,
    /// Total data bytes.
    pub total: usize,
    /// Request this index from the sender.
    pub request: bool,
    /// Extended payload in this packet.
    pub data: &'a [u8],
}
impl Message {
    /// Emit a chunk of an extended payload. Split a full message without
    /// asking the caller to calculate counts or pad the final object.
    pub fn extended(header: Header, all: &[u8], index: u8) -> Result<Self> {
        let begin = usize::from(index) * CHUNK;
        if all.is_empty() || all.len() > MAX_DATA || begin >= all.len() {
            return Err(Error::Chunk);
        }
        let data = &all[begin..(begin + CHUNK).min(all.len())];
        let mut m = Self::start(header, (data.len() + 2).div_ceil(4) as u8, true)?;
        let word = 0x8000 | (u16::from(index) << 11) | all.len() as u16;
        m.storage[2..4].copy_from_slice(&word.to_le_bytes());
        m.storage[4..4 + data.len()].copy_from_slice(data);
        Ok(m)
    }
    /// Request the next extended chunk.
    pub fn request_chunk(header: Header, index: u8) -> Result<Self> {
        if index >= 10 {
            return Err(Error::Chunk);
        }
        let mut m = Self::start(header, 1, true)?;
        let word = 0x8400 | (u16::from(index) << 11);
        m.storage[2..4].copy_from_slice(&word.to_le_bytes());
        Ok(m)
    }
    /// Validate size, offset and object count. Only short unchunked
    /// packets fitting the ordinary seven-object window are represented.
    pub fn chunk(&self) -> Result<Chunk<'_>> {
        if !self.is_extended() {
            return Err(Error::Chunk);
        }
        let word = u16::from_le_bytes([self.storage[2], self.storage[3]]);
        let index = ((word >> 11) & 15) as u8;
        let total = usize::from(word & 0x1ff);
        let request = word & 0x400 != 0;
        let chunked = word & 0x8000 != 0;
        if index >= 10 || total > MAX_DATA || (!chunked && (request || index != 0 || total > CHUNK))
        {
            return Err(Error::Chunk);
        }
        let len = if request {
            if total != 0 {
                return Err(Error::Chunk);
            }
            0
        } else {
            let offset = usize::from(index) * CHUNK;
            if offset >= total {
                return Err(Error::Chunk);
            }
            (total - offset).min(CHUNK)
        };
        if (len + 2).div_ceil(4) != usize::from(self.count()) {
            return Err(Error::Length);
        }
        Ok(Chunk {
            index,
            total,
            request,
            data: &self.storage[4..4 + len],
        })
    }
}
/// Incremental reassembly in caller-provided storage.
pub struct Assembly<'a> {
    out: &'a mut [u8],
    pending: Option<(u8, Roles, usize, u8)>,
}
impl<'a> Assembly<'a> {
    /// Start with no in-flight message.
    pub fn new(out: &'a mut [u8]) -> Self {
        Self { out, pending: None }
    }
    /// Next expected chunk index.
    pub fn next_index(&self) -> Option<u8> {
        self.pending.map(|v| v.3)
    }
    /// Forget a partial assembly on a reset or timeout.
    pub fn reset(&mut self) {
        self.pending = None;
    }
    /// Consume one validated data chunk. A chunk at zero starts a new
    /// transfer. Other out-of-sequence chunks leave the transfer intact.
    pub fn push(&mut self, m: &Message) -> Result<Option<&[u8]>> {
        let c = m.chunk()?;
        let h = m.header();
        if c.request
            || c.total > self.out.len()
            || c.index != 0 && self.pending != Some((h.kind, h.roles, c.total, c.index))
        {
            return Err(Error::Chunk);
        }
        let begin = usize::from(c.index) * CHUNK;
        let end = begin + c.data.len();
        self.out[begin..end].copy_from_slice(c.data);
        if end == c.total {
            self.pending = None;
            return Ok(Some(&self.out[..end]));
        }
        self.pending = Some((h.kind, h.roles, c.total, c.index + 1));
        Ok(None)
    }
}
