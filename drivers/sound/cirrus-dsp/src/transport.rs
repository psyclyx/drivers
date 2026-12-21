//! Common Cirrus register operations over a driver-owned bus view.
use crate::Error;
use core::future::Future;
use hw::{Diag, Sleep};

/// Byte-addressed, big-endian 32-bit register.
pub type Register = hw::Reg<u32>;

/// A bound SPI or I²C target. One raw transfer must complete all bytes,
/// preserving packet boundaries. The implementing driver chooses how
/// image errors enter its error vocabulary.
pub trait Transport {
    /// Client-specific error, including bus errors.
    type Error;
    /// Lift a malformed image, missing symbol or out-of-range access.
    fn image_error(error: Error) -> Self::Error;
    /// Largest supported data payload (header excluded).
    fn max_payload(&self) -> usize;
    /// Read complete register words into a byte slice.
    fn read_raw<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: Register,
        data: &mut [u8],
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Write complete register words in bus order.
    fn write_raw<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: Register,
        data: &[u8],
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Read one register, including values such as all-ones IRQ masks.
    fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: Register,
    ) -> impl Future<Output = Result<u32, Self::Error>> {
        async move {
            let mut value = [0; 4];
            self.read_raw(h, reg, &mut value).await?;
            Ok(u32::from_be_bytes(value))
        }
    }
    /// Write one register.
    fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: Register,
        value: u32,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        async move { self.write_raw(h, reg, &value.to_be_bytes()).await }
    }
    /// Update stable writable fields. Never use on W1C or command registers.
    fn update<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: Register,
        mask: u32,
        value: u32,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        async move {
            let old = self.read(h, reg).await?;
            let new = (old & !mask) | (value & mask);
            if old != new {
                self.write(h, reg, new).await?;
            }
            Ok(())
        }
    }
    /// Read consecutive words in bounded bursts.
    fn read_block<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: Register,
        data: &mut [u8],
    ) -> impl Future<Output = Result<(), Self::Error>> {
        async move {
            let n = burst(reg, data.len(), self.max_payload()).map_err(Self::image_error)?;
            for (i, bytes) in data.chunks_mut(n).enumerate() {
                self.read_raw(h, reg.at(i, n), bytes).await?;
            }
            Ok(())
        }
    }
    /// Compare stable DSP RAM against an entire register-order byte
    /// slice. Read bounded bursts and return the first differing word.
    /// Ignore only the extension byte in unpacked X or Y. Do not call
    /// this for command registers, volatile or write-only controls.
    fn mismatch<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: Register,
        space: crate::Space,
        expected: &[u8],
    ) -> impl Future<Output = Result<Option<Register>, Self::Error>> {
        async move {
            let mut read = [0; 64];
            let n = burst(reg, expected.len(), self.max_payload().min(read.len()))
                .map_err(Self::image_error)?;
            for (i, chunk) in expected.chunks(n).enumerate() {
                let start = reg.at(i, n);
                let data = &mut read[..chunk.len()];
                self.read_raw(h, start, data).await?;
                let words = data.as_chunks::<4>().0;
                for (j, (&got, &want)) in words.iter().zip(chunk.as_chunks::<4>().0).enumerate() {
                    if !space.matches(got, want) {
                        return Ok(Some(start.at(j, 4)));
                    }
                }
            }
            Ok(None)
        }
    }
    /// Write consecutive words in bounded bursts. linux: cl_dsp_raw_write.
    fn write_block<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: Register,
        data: &[u8],
    ) -> impl Future<Output = Result<(), Self::Error>> {
        async move {
            let n = burst(reg, data.len(), self.max_payload()).map_err(Self::image_error)?;
            for (i, bytes) in data.chunks(n).enumerate() {
                self.write_raw(h, reg.at(i, n), bytes).await?;
            }
            Ok(())
        }
    }
}

/// Check the complete address span before a burst and return a whole-word
/// chunk length. Bit 31 belongs to the SPI read flag.
pub fn burst(reg: Register, len: usize, maximum: usize) -> crate::Result<usize> {
    if maximum < 4
        || len == 0
        || (reg.offset | len) & 3 != 0
        || reg.offset > 0x7fff_fffc
        || len > 0x8000_0000usize - reg.offset
    {
        return Err(Error::Range);
    }
    Ok(maximum & !3)
}
