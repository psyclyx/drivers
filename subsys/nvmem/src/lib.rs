//! Byte providers and little-endian NVMEM cells.
//! linux: drivers/nvmem/core.c, __nvmem_cell_read and
//! nvmem_shift_read_buffer_in_place. Byte offsets use each provider's
//! own address space. An unaligned 64-bit scalar may span nine bytes.
//! Access larger regions directly through [Reader::read_at] and
//! [Writer::write_at]. Only expose [Writer] on writable providers.
#![no_std]
#![forbid(unsafe_code)]
use core::future::Future;
use hw::{Diag, Kind, Sleep, error::BusError};
mod pair;
pub use pair::{Pair, Port, Span};
#[cfg(kani)]
mod proofs;
/// Diagnostic name.
pub const DEVICE: &str = "nvmem";
/// Read bytes over a caller-provided transport. A direct mapping uses
/// the unit transport. Validate the complete range before starting I/O.
/// On error or cancellation the output can be partially filled.
pub trait Reader<B: ?Sized = ()> {
    /// Provider or transport error.
    type Error: hw::error::BusError;
    /// Read a contiguous byte interval without altering the device.
    fn read_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        offset: u32,
        out: &mut [u8],
    ) -> impl Future<Output = Result<(), Self::Error>>;
}
/// Writable storage with the same address space as [Reader].
/// Serialize changes that touch the same bytes, including bit cells.
pub trait Writer<B: ?Sized = ()>: Reader<B> {
    /// Write a contiguous byte interval. A partial transfer may have
    /// reached storage on cancellation or error. The provider owns any
    /// write-cycle recovery and write protection.
    fn write_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        offset: u32,
        data: &[u8],
    ) -> impl Future<Output = Result<(), Self::Error>>;
}
/// Maximum number of source bytes for one scalar.
pub const MAX_BYTES: usize = 9;
/// Validated bit range, little-endian and counted from bit zero.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cell {
    offset: u32,
    first: u8,
    width: u8,
}
impl Cell {
    /// Scalar inside a described storage region. Normalize a bit index
    /// that skips entire bytes, then request only the bytes it touches.
    pub const fn bits(base: u32, bytes: u32, first: u32, width: u8) -> Option<Self> {
        if bytes == 0
            || width == 0
            || width > 64
            || first as u64 + width as u64 > bytes as u64 * 8
            || base.checked_add(bytes - 1).is_none()
        {
            return None;
        }
        Some(Self {
            offset: base + first / 8,
            first: (first % 8) as u8,
            width,
        })
    }
    /// Whole little-endian scalar of one to eight bytes.
    pub const fn bytes(base: u32, count: u8) -> Option<Self> {
        if count > 8 {
            return None;
        }
        Self::bits(base, count as u32, 0, count * 8)
    }
    /// First byte to fetch.
    pub const fn offset(self) -> u32 {
        self.offset
    }
    /// Number of bits in the value.
    pub const fn width(self) -> u8 {
        self.width
    }
    /// Required source byte count.
    pub const fn size(self) -> usize {
        (self.first as usize + self.width as usize).div_ceil(8)
    }
    /// Decode bytes beginning at [`Self::offset`].
    pub fn extract(self, data: &[u8]) -> Option<u64> {
        let src = data.get(..self.size())?;
        let mut bytes = [0; 16];
        bytes[..src.len()].copy_from_slice(src);
        Some(self.unpack(u128::from_le_bytes(bytes)))
    }
    const fn unpack(self, raw: u128) -> u64 {
        ((raw >> self.first) as u64) & (u64::MAX >> (64 - self.width))
    }
    const fn fits(self, value: u64) -> bool {
        value <= u64::MAX >> (64 - self.width)
    }
    const fn replace(self, raw: u128, value: u64) -> u128 {
        let mask = ((1u128 << self.width) - 1) << self.first;
        (raw & !mask) | (((value as u128) << self.first) & mask)
    }
    /// Set one scalar in bytes beginning at [Self::offset]. Reject
    /// short buffers or out-of-range values without modifying any byte.
    #[must_use]
    pub fn insert(self, data: &mut [u8], value: u64) -> bool {
        if !self.fits(value) {
            return false;
        }
        let Some(dst) = data.get_mut(..self.size()) else {
            return false;
        };
        let mut bytes = [0; 16];
        bytes[..dst.len()].copy_from_slice(dst);
        let result = self
            .replace(u128::from_le_bytes(bytes), value)
            .to_le_bytes();
        dst.copy_from_slice(&result[..self.size()]);
        true
    }
    /// Read and decode through a direct, I²C or SPMI provider.
    pub async fn read<B: ?Sized, H: Sleep + Diag + ?Sized, R: Reader<B> + ?Sized>(
        self,
        reader: &mut R,
        b: &mut B,
        h: &H,
    ) -> Result<u64, R::Error> {
        let mut data = [0; 16];
        reader
            .read_at(b, h, self.offset, &mut data[..self.size()])
            .await?;
        Ok(self.unpack(u128::from_le_bytes(data)))
    }

    /// Write a scalar. Preserve bits outside the cell in both edge
    /// bytes. Whole-byte cells do not require a read. The caller must
    /// keep exclusive ownership through the entire operation.
    /// linux: nvmem_cell_prepare_write_buffer and __nvmem_cell_write.
    pub async fn write<B: ?Sized, H: Sleep + Diag + ?Sized, W: Writer<B> + ?Sized>(
        self,
        writer: &mut W,
        b: &mut B,
        h: &H,
        value: u64,
    ) -> Result<(), Kind> {
        if !self.fits(value) {
            return Err(Kind::Invalid);
        }
        let mut data = [0; 16];
        if self.first != 0 || !self.width.is_multiple_of(8) {
            writer
                .read_at(b, h, self.offset, &mut data[..self.size()])
                .await
                .map_err(|e| e.bus_kind())?;
        }
        let next = self.replace(u128::from_le_bytes(data), value).to_le_bytes();
        writer
            .write_at(b, h, self.offset, &next[..self.size()])
            .await
            .map_err(|e| e.bus_kind())
    }
}
