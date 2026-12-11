//! Building commands and reading responses in a caller's byte buffer
//! (Linux `struct tpm_buf`, `tpm-buf.c`).
//!
//! [`CmdWriter`] is `tpm_buf_reset()` + `tpm_buf_append_*()`: it writes
//! the header, appends big-endian fields and keeps `length` in the header
//! current; an append past the end marks the buffer invalid
//! (`TPM_BUF_INVALID`) and is reported once at the end as
//! [`BufError::Overflow`] rather than panicking. [`RespReader`] is
//! `tpm_buf_read_*()`: sequential big-endian reads bounded by the
//! response length, with [`BufError::Truncated`] where Linux returns
//! `-EFAULT`.

use super::header::{HEADER_SIZE, Header};

/// A buffer problem.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BufError {
    /// The command does not fit the caller's buffer (`tpm_buf: write
    /// overflow`).
    Overflow {
        /// Bytes the command needs.
        need: usize,
        /// Bytes the buffer has.
        have: usize,
    },
    /// The response ended before a field (`tpm_buf: read out of boundary`,
    /// `-EFAULT` in the callers).
    Truncated {
        /// Offset of the field.
        at: usize,
        /// Bytes available.
        len: usize,
    },
}

/// Appends a command into a caller slice, Linux's `tpm_buf` way.
#[derive(Debug)]
pub struct CmdWriter<'a> {
    buf: &'a mut [u8],
    len: usize,
    /// Bytes that would have been needed had every append fit.
    need: usize,
    handles: u8,
}

impl<'a> CmdWriter<'a> {
    /// `tpm_buf_reset(buf, tag, ordinal)`: start a command with `tag` and
    /// `code`. The buffer must hold at least a header.
    pub fn new(buf: &'a mut [u8], tag: u16, code: u32) -> Result<Self, BufError> {
        if buf.len() < HEADER_SIZE {
            return Err(BufError::Overflow {
                need: HEADER_SIZE,
                have: buf.len(),
            });
        }
        Header::new(tag, HEADER_SIZE as u32, code).write(buf);
        Ok(Self {
            buf,
            len: HEADER_SIZE,
            need: HEADER_SIZE,
            handles: 0,
        })
    }
    /// Bytes written so far (`tpm_buf_length`).
    #[inline]
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }
    /// Is only the header present?
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == HEADER_SIZE
    }
    /// Handles appended with [`append_handle`](Self::append_handle).
    #[inline]
    #[must_use]
    pub const fn handles(&self) -> u8 {
        self.handles
    }
    /// `tpm_buf_append`.
    #[inline]
    pub fn append(&mut self, bytes: &[u8]) -> &mut Self {
        self.need += bytes.len();
        if self.need <= self.buf.len() {
            self.buf[self.len..self.len + bytes.len()].copy_from_slice(bytes);
            self.len += bytes.len();
            self.buf[2..6].copy_from_slice(&(self.len as u32).to_be_bytes());
        }
        self
    }
    /// `tpm_buf_append_u8`.
    #[inline]
    pub fn append_u8(&mut self, v: u8) -> &mut Self {
        self.append(&[v])
    }
    /// `tpm_buf_append_u16` (big-endian).
    #[inline]
    pub fn append_u16(&mut self, v: u16) -> &mut Self {
        self.append(&v.to_be_bytes())
    }
    /// `tpm_buf_append_u32` (big-endian).
    #[inline]
    pub fn append_u32(&mut self, v: u32) -> &mut Self {
        self.append(&v.to_be_bytes())
    }
    /// `tpm_buf_append_handle`: a handle, counted so a caller can find
    /// the parameter area (`buf->handles * 4 + TPM_HEADER_SIZE`).
    #[inline]
    pub fn append_handle(&mut self, handle: u32) -> &mut Self {
        self.handles += 1;
        self.append_u32(handle)
    }
    /// Overwrite the tag (`tpm2_get_random` flips `TPM2_ST_SESSIONS` to
    /// `NO_SESSIONS` when no session was appended).
    #[inline]
    pub fn set_tag(&mut self, tag: u16) -> &mut Self {
        self.buf[0..2].copy_from_slice(&tag.to_be_bytes());
        self
    }
    /// The command length, or the overflow that happened.
    pub fn finish(self) -> Result<usize, BufError> {
        if self.need > self.buf.len() {
            Err(BufError::Overflow {
                need: self.need,
                have: self.buf.len(),
            })
        } else {
            Ok(self.len)
        }
    }
}

/// Sequential big-endian reads from a response.
#[derive(Debug, Clone)]
pub struct RespReader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> RespReader<'a> {
    /// Read `buf` (already cut to the response length) from its start.
    #[must_use]
    pub const fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }
    /// Read from `offset`.
    #[must_use]
    pub const fn at(buf: &'a [u8], offset: usize) -> Self {
        Self { buf, pos: offset }
    }
    /// The current offset.
    #[inline]
    #[must_use]
    pub const fn offset(&self) -> usize {
        self.pos
    }
    /// Bytes left.
    #[inline]
    #[must_use]
    pub const fn remaining(&self) -> usize {
        self.buf.len().saturating_sub(self.pos)
    }
    /// The next `n` bytes.
    #[inline]
    pub fn bytes(&mut self, n: usize) -> Result<&'a [u8], BufError> {
        let end = self.pos.checked_add(n).ok_or(BufError::Truncated {
            at: self.pos,
            len: self.buf.len(),
        })?;
        if end > self.buf.len() {
            return Err(BufError::Truncated {
                at: self.pos,
                len: self.buf.len(),
            });
        }
        let s = &self.buf[self.pos..end];
        self.pos = end;
        Ok(s)
    }
    /// `tpm_buf_read_u8`.
    #[inline]
    pub fn u8(&mut self) -> Result<u8, BufError> {
        Ok(self.bytes(1)?[0])
    }
    /// `tpm_buf_read_u16`.
    #[inline]
    pub fn u16(&mut self) -> Result<u16, BufError> {
        let b = self.bytes(2)?;
        Ok(u16::from_be_bytes([b[0], b[1]]))
    }
    /// `tpm_buf_read_u32`.
    #[inline]
    pub fn u32(&mut self) -> Result<u32, BufError> {
        let b = self.bytes(4)?;
        Ok(u32::from_be_bytes([b[0], b[1], b[2], b[3]]))
    }
    /// The header, from offset 0 regardless of position.
    #[inline]
    pub fn header(&self) -> Result<Header, BufError> {
        Header::parse(self.buf).ok_or(BufError::Truncated {
            at: 0,
            len: self.buf.len(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::header::{cc, st};
    use proptest::prelude::*;

    #[test]
    fn writer_tracks_length_and_overflow() {
        let mut b = [0u8; 16];
        let mut w = CmdWriter::new(&mut b, st::NO_SESSIONS, cc::GET_RANDOM).unwrap();
        assert!(w.is_empty());
        w.append_u16(0x1234).append_u32(0xdead_beef);
        assert_eq!(w.len(), 16);
        assert_eq!(w.finish().unwrap(), 16);
        assert_eq!(Header::parse(&b).unwrap().length, 16);
        assert_eq!(&b[10..16], &[0x12, 0x34, 0xde, 0xad, 0xbe, 0xef]);

        let mut w = CmdWriter::new(&mut b, st::SESSIONS, cc::PCR_EXTEND).unwrap();
        w.append_handle(7).append_u32(1).append_u8(9);
        assert_eq!(w.handles(), 1);
        assert_eq!(w.finish(), Err(BufError::Overflow { need: 19, have: 16 }));
        // The header length never exceeds what was actually written.
        assert_eq!(Header::parse(&b).unwrap().length, 14);
        assert!(matches!(
            CmdWriter::new(&mut b[..4], 0, 0),
            Err(BufError::Overflow { need: 10, have: 4 })
        ));
    }

    #[test]
    fn reader_bounds() {
        let b = [0x80, 0x01, 0, 0, 0, 14, 0, 0, 0, 0, 0xab, 0xcd, 0x01, 0x02];
        let mut r = RespReader::at(&b, HEADER_SIZE);
        assert_eq!(r.header().unwrap().length, 14);
        assert_eq!(r.u16().unwrap(), 0xabcd);
        assert_eq!(r.u8().unwrap(), 1);
        assert_eq!(r.remaining(), 1);
        assert_eq!(r.u32(), Err(BufError::Truncated { at: 13, len: 14 }));
        assert_eq!(r.offset(), 13);
        assert!(RespReader::new(&b[..3]).header().is_err());
    }

    proptest! {
        #[test]
        fn append_then_read_roundtrips(a: u8, b: u16, c: u32, d in prop::collection::vec(any::<u8>(), 0..40)) {
            let mut buf = [0u8; 64];
            let mut w = CmdWriter::new(&mut buf, st::NO_SESSIONS, 1).unwrap();
            w.append_u8(a).append_u16(b).append_u32(c).append(&d);
            let len = w.finish().unwrap();
            prop_assert_eq!(len, HEADER_SIZE + 7 + d.len());
            let mut r = RespReader::at(&buf[..len], HEADER_SIZE);
            prop_assert_eq!(r.u8().unwrap(), a);
            prop_assert_eq!(r.u16().unwrap(), b);
            prop_assert_eq!(r.u32().unwrap(), c);
            prop_assert_eq!(r.bytes(d.len()).unwrap(), &d[..]);
            prop_assert_eq!(r.remaining(), 0);
        }
    }
}
