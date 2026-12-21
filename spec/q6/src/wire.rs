//! Bounds-checked little-endian fields, including the unaligned u16
//! values in packed AFE and ADM payloads.
use crate::{Error, Result};
pub(crate) struct Writer<'a> {
    bytes: &'a mut [u8],
    offset: usize,
}
impl<'a> Writer<'a> {
    pub(crate) fn new(bytes: &'a mut [u8]) -> Self {
        Self { bytes, offset: 0 }
    }
    pub(crate) fn len(&self) -> usize {
        self.offset
    }
    pub(crate) fn block(&mut self, n: usize) -> Result<&mut [u8]> {
        let start = self.offset;
        let end = start.checked_add(n).ok_or(Error::Length)?;
        let b = self.bytes.get_mut(start..end).ok_or(Error::Short)?;
        self.offset = end;
        Ok(b)
    }
    pub(crate) fn bytes(&mut self, data: &[u8]) -> Result<()> {
        self.block(data.len())?.copy_from_slice(data);
        Ok(())
    }
    pub(crate) fn zero(&mut self, n: usize) -> Result<()> {
        self.block(n)?.fill(0);
        Ok(())
    }
    pub(crate) fn u16(&mut self, v: u16) -> Result<()> {
        self.bytes(&v.to_le_bytes())
    }
    pub(crate) fn u32(&mut self, v: u32) -> Result<()> {
        self.bytes(&v.to_le_bytes())
    }
    pub(crate) fn u64(&mut self, v: u64) -> Result<()> {
        self.bytes(&v.to_le_bytes())
    }
    pub(crate) fn pad(&mut self) -> Result<()> {
        self.zero(self.offset.wrapping_neg() & 3)
    }
    pub(crate) fn put16(&mut self, pos: usize, v: u16) -> Result<()> {
        self.bytes
            .get_mut(pos..)
            .and_then(<[u8]>::first_chunk_mut::<2>)
            .ok_or(Error::Short)?
            .copy_from_slice(&v.to_le_bytes());
        Ok(())
    }
    pub(crate) fn put32(&mut self, pos: usize, v: u32) -> Result<()> {
        self.bytes
            .get_mut(pos..)
            .and_then(<[u8]>::first_chunk_mut::<4>)
            .ok_or(Error::Short)?
            .copy_from_slice(&v.to_le_bytes());
        Ok(())
    }
}
pub(crate) fn get16(bytes: &[u8], offset: usize) -> Result<u16> {
    let b = bytes
        .get(offset..)
        .and_then(<[u8]>::first_chunk::<2>)
        .ok_or(Error::Length)?;
    Ok(u16::from_le_bytes(*b))
}
pub(crate) fn get32(bytes: &[u8], offset: usize) -> Result<u32> {
    let b = bytes
        .get(offset..)
        .and_then(<[u8]>::first_chunk::<4>)
        .ok_or(Error::Length)?;
    Ok(u32::from_le_bytes(*b))
}
pub(crate) fn get64(bytes: &[u8], offset: usize) -> Result<u64> {
    let b = bytes
        .get(offset..)
        .and_then(<[u8]>::first_chunk::<8>)
        .ok_or(Error::Length)?;
    Ok(u64::from_le_bytes(*b))
}
pub(crate) fn length16(n: usize) -> Result<u16> {
    u16::try_from(n).map_err(|_| Error::Length)
}
pub(crate) fn length32(n: usize) -> Result<u32> {
    u32::try_from(n).map_err(|_| Error::Length)
}
