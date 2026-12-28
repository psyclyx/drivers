//! Bounded little-endian writer and word reader.
use crate::{Error, Result};
/// Bytes of `apm_module_param_data`.
pub(crate) const PARAM: usize = 16;
pub(crate) struct Writer<'a> {
    out: &'a mut [u8],
    at: usize,
}
impl<'a> Writer<'a> {
    pub(crate) fn new(out: &'a mut [u8]) -> Self {
        Self { out, at: 0 }
    }
    pub(crate) const fn len(&self) -> usize {
        self.at
    }
    pub(crate) fn bytes(&mut self, b: &[u8]) -> Result<()> {
        let end = self.at.checked_add(b.len()).ok_or(Error::Range)?;
        self.out
            .get_mut(self.at..end)
            .ok_or(Error::Space)?
            .copy_from_slice(b);
        self.at = end;
        Ok(())
    }
    pub(crate) fn half(&mut self, v: u16) -> Result<()> {
        self.bytes(&v.to_le_bytes())
    }
    pub(crate) fn word(&mut self, v: u32) -> Result<()> {
        self.bytes(&v.to_le_bytes())
    }
    pub(crate) fn words(&mut self, v: &[u32]) -> Result<()> {
        v.iter().try_for_each(|w| self.word(*w))
    }
    pub(crate) fn count(&mut self, n: usize) -> Result<()> {
        self.word(u32::try_from(n).map_err(|_| Error::Range)?)
    }
    /// Lower word first.
    pub(crate) fn address(&mut self, a: u64) -> Result<()> {
        self.word(a as u32)?;
        self.word((a >> 32) as u32)
    }
    pub(crate) fn align(&mut self, n: usize) -> Result<()> {
        while !self.at.is_multiple_of(n) {
            self.bytes(&[0])?;
        }
        Ok(())
    }
    /// `apm_cmd_header` for an in-band payload. Close with `finish`.
    pub(crate) fn command(&mut self) -> Result<usize> {
        let mark = self.at;
        self.words(&[0; 4])?;
        Ok(mark)
    }
    pub(crate) fn finish(&mut self, mark: usize) -> Result<()> {
        self.patch(mark + 12, self.at - mark - 16)
    }
    /// `apm_module_param_data`. Close with `end`.
    pub(crate) fn begin(&mut self, instance: u32, id: u32) -> Result<usize> {
        let mark = self.at;
        self.words(&[instance, id, 0, 0])?;
        Ok(mark)
    }
    /// Pad the parameter and fill in its size, padding included.
    pub(crate) fn end(&mut self, mark: usize, align: usize) -> Result<()> {
        while !(self.at - mark).is_multiple_of(align) {
            self.bytes(&[0])?;
        }
        self.patch(mark + 8, self.at - mark - PARAM)
    }
    pub(crate) fn patch(&mut self, at: usize, value: usize) -> Result<()> {
        let v = u32::try_from(value).map_err(|_| Error::Range)?;
        self.out
            .get_mut(at..at + 4)
            .ok_or(Error::Space)?
            .copy_from_slice(&v.to_le_bytes());
        Ok(())
    }
}
pub(crate) fn word(b: &[u8], at: usize) -> Result<u32> {
    Ok(u32::from_le_bytes(
        *b.get(at..)
            .and_then(|b| b.first_chunk())
            .ok_or(Error::Short)?,
    ))
}
/// 64-bit value with its lower word first.
pub(crate) fn wide(b: &[u8], at: usize) -> Result<u64> {
    Ok(u64::from(word(b, at)?) | u64::from(word(b, at + 4)?) << 32)
}
