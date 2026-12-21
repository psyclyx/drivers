//! Caller-owned message construction.
use crate::{Error, HEADER, Header, MAX_PAYLOAD, RESPONSE, Result, Status, TLV_HEADER};

/// Incremental TLV encoder. Failed additions leave the builder and
/// destination unchanged. The header is published at [`Self::finish`].
pub struct Builder<'a> {
    header: Header,
    dst: &'a mut [u8],
    used: usize,
}
impl<'a> Builder<'a> {
    /// Begin an empty message.
    pub fn new(dst: &'a mut [u8], header: Header) -> Result<Self> {
        if dst.len() < HEADER {
            return Err(Error::Space);
        }
        Ok(Self {
            header,
            dst,
            used: HEADER,
        })
    }
    /// Datagram length including the pending header.
    pub const fn size(&self) -> usize {
        self.used
    }
    /// Remaining payload bytes, including the next field's TLV header.
    pub fn remaining(&self) -> usize {
        (self.dst.len() - self.used).min(MAX_PAYLOAD - (self.used - HEADER))
    }
    /// Reserve a zeroed value for a packed structure or counted array.
    /// Unwritten bytes stay zero. Repeated tags are left to the schema.
    pub fn reserve(&mut self, tag: u8, n: usize) -> Result<&mut [u8]> {
        let len = u16::try_from(n).map_err(|_| Error::Length)?;
        if n + TLV_HEADER > MAX_PAYLOAD - (self.used - HEADER) {
            return Err(Error::Length);
        }
        let next = self.used + TLV_HEADER + n;
        let field = self.dst.get_mut(self.used..next).ok_or(Error::Space)?;
        field[0] = tag;
        field[1..3].copy_from_slice(&len.to_le_bytes());
        field[3..].fill(0);
        self.used = next;
        Ok(&mut field[TLV_HEADER..])
    }
    /// Append bytes verbatim as a single TLV.
    pub fn bytes(&mut self, tag: u8, value: &[u8]) -> Result<()> {
        self.reserve(tag, value.len())?.copy_from_slice(value);
        Ok(())
    }
    /// Append a packed `u8` field.
    pub fn u8(&mut self, tag: u8, value: u8) -> Result<()> {
        self.bytes(tag, &value.to_le_bytes())
    }
    /// Append a packed `u16` field.
    pub fn u16(&mut self, tag: u8, value: u16) -> Result<()> {
        self.bytes(tag, &value.to_le_bytes())
    }
    /// Append a packed `u32` field.
    pub fn u32(&mut self, tag: u8, value: u32) -> Result<()> {
        self.bytes(tag, &value.to_le_bytes())
    }
    /// Append a packed `u64` field.
    pub fn u64(&mut self, tag: u8, value: u64) -> Result<()> {
        self.bytes(tag, &value.to_le_bytes())
    }
    /// Append a packed `i16` field.
    pub fn i16(&mut self, tag: u8, value: i16) -> Result<()> {
        self.bytes(tag, &value.to_le_bytes())
    }
    /// Append a packed `i32` field.
    pub fn i32(&mut self, tag: u8, value: i32) -> Result<()> {
        self.bytes(tag, &value.to_le_bytes())
    }
    /// Append a packed `i64` field.
    pub fn i64(&mut self, tag: u8, value: i64) -> Result<()> {
        self.bytes(tag, &value.to_le_bytes())
    }
    /// Append the common result and error structure.
    pub fn status(&mut self, status: Status) -> Result<()> {
        self.bytes(RESPONSE, &status.encode())
    }
    /// Write the header and return the complete datagram length.
    pub fn finish(self) -> Result<usize> {
        self.header.write(self.dst, self.used - HEADER)
    }
}
