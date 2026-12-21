//! Signed, MSB-first samples aligned at the first data bit of a slot.
use crate::{Error, Frame, Result};

impl Frame {
    fn position(self, slot: u8, word: u8, len: usize) -> Result<usize> {
        if word > 32 || !self.fits(word) {
            return Err(Error::Geometry);
        }
        if len < self.bytes() {
            return Err(Error::Length);
        }
        Ok(usize::from(self.offset(slot)?))
    }
    /// Write a left-aligned two's-complement sample into a data frame.
    /// The frame starts at slot zero's first data bit, byte zero bit seven.
    /// Pad the rest of this slot with zero without disturbing adjacent bits.
    /// Only 1 through 32 valid bits are supported. Errors leave storage
    /// unchanged.
    pub fn write(self, dst: &mut [u8], slot: u8, word: u8, sample: i32) -> Result<()> {
        let pos = self.position(slot, word, dst.len())?;
        let bound = 1i64 << (word - 1);
        if !(-bound..bound).contains(&i64::from(sample)) {
            return Err(Error::Sample);
        }
        for bit in 0..self.width() {
            let index = pos + usize::from(bit);
            let mask = 0x80u8 >> (index % 8);
            let byte = &mut dst[index / 8];
            if bit < word && sample & (1i32 << (word - 1 - bit)) != 0 {
                *byte |= mask;
            } else {
                *byte &= !mask;
            }
        }
        Ok(())
    }
    /// Read and sign-extend the leading 1 through 32 sample bits from a
    /// slot. Ignore padding, even if driven by a wider transmitter.
    pub fn read(self, src: &[u8], slot: u8, word: u8) -> Result<i32> {
        let pos = self.position(slot, word, src.len())?;
        let mut value = 0u32;
        for index in pos..pos + usize::from(word) {
            let bit = src[index / 8] >> (7 - index % 8) & 1;
            value = value << 1 | u32::from(bit);
        }
        let shift = 32 - word;
        Ok((value << shift).cast_signed() >> shift)
    }
}
