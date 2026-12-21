//! Uncompressed two-plane 4:2:2 storage and OTF routing.
//!
//! linux: `is_hw_dma_get_img_stride`, `is_hw_dma_get_bayer_format`
//! and `enum bayer_format` in Samsung's is-hw-common-dma API. Luma
//! and interleaved chroma each operate on width samples per row.

use crate::{Invalid, Result};
use blit::{Layout, Storage};

/// Full-frame, even extents in the common processing range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Size {
    width: u32,
    height: u32,
}
impl Size {
    /// Check dimensions against the line store and 14-bit DMA heights.
    pub fn new(width: u32, height: u32) -> Result<Self> {
        if !(16..=8192).contains(&width)
            || !(16..=16382).contains(&height)
            || (width | height) & 1 != 0
        {
            return Err(Invalid::Geometry.into());
        }
        Ok(Self { width, height })
    }
    /// Full line width in pixels.
    #[must_use]
    pub const fn width(self) -> u32 {
        self.width
    }
    /// Frame height in rows.
    #[must_use]
    pub const fn height(self) -> u32 {
        self.height
    }
    /// Width followed by height, also used by [crate::Detail].
    #[must_use]
    pub const fn dimensions(self) -> [u32; 2] {
        [self.width, self.height]
    }
    pub(crate) const fn packed(self) -> u32 {
        (self.width << 16) | self.height
    }
    pub(crate) const fn reversed(self) -> u32 {
        (self.height << 16) | self.width
    }
}

/// Unsigned sample encodings in the Bayer-format selector used by the two monochrome DMA lanes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Packing {
    /// One sample per byte.
    Bits8 = 0,
    /// Ten consecutive bits per sample.
    Packed10 = 4,
    /// Ten valid high bits of a little-endian word.
    Msb10 = 5,
    /// Ten valid low bits of a little-endian word.
    Lsb10 = 6,
    /// Twelve consecutive bits per sample.
    Packed12 = 8,
    /// Twelve valid high bits of a little-endian word.
    Msb12 = 9,
    /// Twelve valid low bits of a little-endian word.
    Lsb12 = 10,
}
impl Packing {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::Bits8,
            4 => Self::Packed10,
            5 => Self::Msb10,
            6 => Self::Lsb10,
            8 => Self::Packed12,
            9 => Self::Msb12,
            10 => Self::Lsb12,
            _ => return None,
        })
    }
}

impl Packing {
    /// Valid bits per component.
    #[must_use]
    pub const fn precision(self) -> u32 {
        match self {
            Self::Bits8 => 8,
            Self::Packed10 | Self::Msb10 | Self::Lsb10 => 10,
            Self::Packed12 | Self::Msb12 | Self::Lsb12 => 12,
        }
    }
    /// Unpacked lanes store one component per 16-bit word.
    #[must_use]
    pub const fn packed(self) -> bool {
        matches!(self, Self::Bits8 | Self::Packed10 | Self::Packed12)
    }

    /// Both lanes have the same byte pitch.
    #[must_use]
    pub const fn pitch(self, size: Size) -> u32 {
        let bits = if self.packed() { self.precision() } else { 16 };
        (size.width * bits).div_ceil(8).next_multiple_of(16)
    }

    /// Storage spans including final row padding.
    pub fn layout(self, size: Size) -> Result<Layout> {
        let pitch = self.pitch(size);
        let bytes = pitch * size.height;
        Layout::sequential([pitch, pitch, 0, 0], [bytes, bytes, 0, 0], [16, 16, 1, 1])
            .map_err(|e| Invalid::Buffer(e).into())
    }
}

/// Luma and interleaved CbCr with a single DMA format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Image {
    /// Two lanes stored consecutively or at independent addresses.
    pub storage: Storage,
    /// Sample representation on both lanes.
    pub packing: Packing,
}
impl Image {
    /// A consecutive pair at offset zero in a single buffer.
    #[must_use]
    pub const fn new(index: u8, packing: Packing) -> Self {
        Self {
            storage: Storage::one(index),
            packing,
        }
    }
}

/// Image input route.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Input {
    /// Synchronize with a live on-the-fly stream.
    Live,
    /// Read a complete frame from pinned storage.
    Memory(Image),
}
impl Input {
    /// True when an upstream producer supplies frame start.
    #[must_use]
    pub const fn live(self) -> bool {
        matches!(self, Self::Live)
    }
    /// Active DMA source.
    #[must_use]
    pub const fn image(self) -> Option<Image> {
        match self {
            Self::Live => None,
            Self::Memory(i) => Some(i),
        }
    }
}

/// A nonempty selection of image outputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Output {
    /// Drive only the live output.
    Live,
    /// Write a DMA pair without a live consumer.
    Memory(Image),
    /// Fan out to a live consumer and a DMA pair.
    Both(Image),
}
impl Output {
    /// True when a downstream FIFO is required.
    #[must_use]
    pub const fn live(self) -> bool {
        !matches!(self, Self::Memory(_))
    }
    /// Active DMA destination.
    #[must_use]
    pub const fn image(self) -> Option<Image> {
        match self {
            Self::Live => None,
            Self::Memory(i) | Self::Both(i) => Some(i),
        }
    }
}
