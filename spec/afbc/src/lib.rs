//! AFBC superblock storage for packed display and image-engine surfaces.
//!
//! ## Layers
//!
//! [Block] determines the sampling grid. [Format] names effective
//! payload sizes after packing. [Layout] places a linear table of
//! 16-byte headers ahead of the body on a 128-byte boundary.
//!
//! ## Ownership
//!
//! Only the extent of a full allocation is checked. The producer owns
//! the header data and its body offsets. Consumers must agree with the
//! producer on block shape, channel order, padding, and compression mode.
//! Each engine separately validates addresses and image restrictions.
//!
//! linux: videodev2_exynos_media.h AFBC_8B_Y_SIZE and AFBC_10B_Y_SIZE,
//! g2d_command.c afbc_header_len and afbc_payload_len.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#[cfg(kani)]
mod proofs;

/// Diagnostic name.
pub const DEVICE: &str = "afbc";
/// Packed body alignment for this AFBC v1.2 producer.
pub const ALIGN: u32 = 128;
/// Each superblock has one fixed-size header.
pub const ENTRY: u32 = 16;

/// Superblock geometry. Values follow CAL RDMA_AFBC_PARAM.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Block {
    /// Sixteen by sixteen pixels.
    Square,
    /// Thirty-two by eight.
    Wide,
    /// Sixty-four by four.
    ExtraWide,
}

impl Block {
    /// Pixels per superblock along each axis.
    #[must_use]
    pub const fn dimensions(self) -> (u32, u32) {
        let n = self as u8;
        (16 << n, 16 >> n)
    }
}

/// Storage class, independent of color component order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// Two bytes per pixel.
    Rgb16,
    /// Four bytes per pixel, including packed ten-bit RGB.
    Rgb32,
    /// Eight-bit luma and chroma, sampled 4:2:0.
    Yuv420,
    /// Eight-bit luma and chroma, sampled 4:2:2.
    Yuv422,
    /// Ten-bit 4:2:0. AFBC rounds 15 bits per pixel to 16.
    P010,
    /// Ten-bit 4:2:2 stored in 20 bits per pixel.
    P210,
}
impl Format {
    /// Body allocation per superblock, in bytes.
    #[must_use]
    pub const fn bytes(self) -> u32 {
        match self {
            Self::Yuv420 => 384,
            Self::Rgb16 | Self::Yuv422 | Self::P010 => 512,
            Self::P210 => 640,
            Self::Rgb32 => 1024,
        }
    }
}

/// Invalid storage request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Either axis was empty.
    Empty,
    /// The allocation needs more than a 32-bit byte count.
    Overflow,
}

/// Extent of a contiguous header and payload pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Number of superblocks, including any partial row and column.
    pub blocks: u32,
    /// Byte length including padding up to the first body byte.
    pub header: u32,
    /// Bytes available for all payloads in the worst case.
    pub payload: u32,
    /// Minimum contiguous allocation length.
    pub total: u32,
}
impl Layout {
    /// Compute the allocation for stored pixel dimensions. Convert
    /// minus-one register dimensions to pixel counts before calling.
    #[inline]
    pub const fn new(format: Format, block: Block, width: u32, height: u32) -> Result<Self, Error> {
        if width == 0 || height == 0 {
            return Err(Error::Empty);
        }
        let (x, y) = block.dimensions();
        let Some(blocks) = width.div_ceil(x).checked_mul(height.div_ceil(y)) else {
            return Err(Error::Overflow);
        };
        // Even u32::MAX blocks and 1024 bytes per block fit in u64.
        let header = (blocks as u64 * ENTRY as u64).next_multiple_of(ALIGN as u64);
        let payload = blocks as u64 * format.bytes() as u64;
        let total = header + payload;
        if total > u32::MAX as u64 {
            return Err(Error::Overflow);
        }
        Ok(Self {
            blocks,
            header: header as u32,
            payload: payload as u32,
            total: total as u32,
        })
    }
}
