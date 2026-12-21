//! Per-port writeback layouts. See `is_scaler_set_wdma_format`,
//! `is_scaler_set_wdma_sbwc_config` and `is_hw_mcsc_check_format`.
use crate::{Invalid, Result, Unsupported, Yuv, geometry::check_output};
use blit::{Address, Layout, Storage};
use sbwc::{Depth, Padding, Sampling};
/// Hardware RGB packing selectors (MSB to LSB).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Rgb {
    /// RGBA, eight bits per channel.
    Rgba8888 = 1,
    /// ABGR, eight bits per channel.
    Abgr8888 = 2,
    /// ARGB, eight bits per channel.
    Argb8888 = 3,
    /// BGRA, eight bits per channel.
    Bgra8888 = 4,
    /// RGBA, ten-bit color and two-bit alpha.
    Rgba1010102 = 8,
    /// ABGR, two-bit alpha and ten-bit color.
    Abgr1010102 = 9,
}
impl Rgb {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            1 => Self::Rgba8888,
            2 => Self::Abgr8888,
            3 => Self::Argb8888,
            4 => Self::Bgra8888,
            8 => Self::Rgba1010102,
            9 => Self::Abgr1010102,
            _ => return None,
        })
    }
}

/// Writeback sample type. The MCSC DMA mask restricts the common
/// [Yuv] enum to packed, planar, two-plane and single-word 4:2:x forms.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pixel {
    /// Luma only.
    Gray8,
    /// Uncompressed pixel order, including the base format for SBWC.
    Yuv(Yuv),
    /// Shared YUV-to-RGB matrix followed by 32-bit writeback.
    Rgb(Rgb),
}
impl Pixel {
    /// True when output chroma has half the height of luma.
    #[must_use]
    pub const fn subsample(self) -> bool {
        matches!(self,Self::Yuv(y) if y.vertical()==2)
    }
    /// WDMA color selector, including RGB mode.
    #[must_use]
    pub const fn selector(self) -> u32 {
        match self {
            Self::Gray8 => Yuv::Nv21.field(),
            Self::Yuv(y) => y.field(),
            Self::Rgb(rgb) => 0x8000_0000 | ((rgb as u32) << 16),
        }
    }
    pub(crate) const fn dither(self) -> u32 {
        match self {
            Self::Rgb(r) => {
                if (r as u32) < 8 {
                    16
                } else {
                    0
                }
            }
            Self::Yuv(y) if (y as u32) >= 16 => 0,
            _ => 3,
        }
    }
    pub(crate) fn rows(self, width: u32) -> Result<[u32; 3]> {
        use Yuv as Y;
        Ok(match self {
            Self::Gray8 => [width, 0, 0],
            Self::Rgb(_) => [4 * width, 0, 0],
            Self::Yuv(Y::Yuyv | Y::Yvyu | Y::Uyvy | Y::Vyuy) => [2 * width, 0, 0],
            Self::Yuv(Y::Nv16 | Y::Nv61 | Y::Nv12 | Y::Nv21) => [width, width, 0],
            Self::Yuv(Y::Yuv422 | Y::Yuv420) => [width, width / 2, width / 2],
            Self::Yuv(Y::P210 | Y::P210Vu | Y::P010 | Y::P010Vu) => [2 * width, 2 * width, 0],
            Self::Yuv(Y::Nv16Packed10 | Y::Nv61Packed10 | Y::Nv12Packed10 | Y::Nv21Packed10) => {
                if !width.is_multiple_of(4) {
                    return Err(Invalid::Geometry.into());
                }
                [5 * width / 4, 5 * width / 4, 0]
            }
            Self::Yuv(_) => return Err(Unsupported::Format.into()),
        })
    }
}
/// Block alignment for the two lossless SBWC engines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Compression {
    /// Ordinary scanline storage.
    None,
    /// Lossless 32-byte block alignment.
    Lossless32,
    /// Lossless 64-byte block alignment.
    Lossless64,
}
impl Compression {
    pub(crate) const fn control(self) -> u32 {
        match self {
            Self::None => 0,
            Self::Lossless32 => 1,
            Self::Lossless64 => 9,
        }
    }
}
/// Packing, fixed or automatic pitch, and optional compression.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Format {
    /// Format of the image samples.
    pub pixel: Pixel,
    /// Byte pitches, zero for automatic. Compressed pitches are fixed.
    pub pitch: [u32; 3],
    /// Optional block storage, supported on W0 and W1.
    pub compression: Compression,
}
impl Format {
    /// Default aligned pitches without compression.
    #[must_use]
    pub const fn new(pixel: Pixel) -> Self {
        Self {
            pixel,
            pitch: [0; 3],
            compression: Compression::None,
        }
    }
    /// Checked storage requirements in DMA plane order. Compressed
    /// memory order is payload, header for each of Y, UV in turn.
    pub fn layout(self, port: u8, width: u32, height: u32) -> Result<Layout> {
        check_output(port, width, height)?;
        if self.compression != Compression::None {
            return self.compressed(port, width, height);
        }
        let rows = self.pixel.rows(width)?;
        let mut pitch = [0; 4];
        let mut bytes = [0; 4];
        for (i, row) in rows.into_iter().enumerate() {
            let p = if self.pitch[i] == 0 {
                row.next_multiple_of(16)
            } else {
                self.pitch[i]
            };
            if p < row || p > 0x7_ffff || !p.is_multiple_of(16) || (row == 0 && p != 0) {
                return Err(Invalid::Pitch.into());
            }
            pitch[i] = p;
            let lines = if i > 0 && self.pixel.subsample() {
                height / 2
            } else {
                height
            };
            bytes[i] = p.checked_mul(lines).ok_or(Invalid::Geometry)?;
        }
        Layout::sequential(pitch, bytes, [16; 4]).map_err(|e| Invalid::Buffer(e).into())
    }
    fn compressed(self, port: u8, width: u32, height: u32) -> Result<Layout> {
        if port > 1 {
            return Err(Unsupported::Compression.into());
        }
        if self.pitch != [0; 3] {
            return Err(Invalid::Pitch.into());
        }
        if width > 9216 {
            return Err(Invalid::Sram.into());
        }
        let depth = match self.pixel {
            Pixel::Yuv(Yuv::Nv12 | Yuv::Nv21) => Depth::Eight,
            Pixel::Yuv(Yuv::P010 | Yuv::P010Vu) => Depth::Ten,
            _ => return Err(Unsupported::Compression.into()),
        };
        let ty = sbwc::Format::lossless(depth, self.compression == Compression::Lossless64);
        let [y, c] = sbwc::Layout::new(ty, width, height, Sampling::Yuv420, 1, Padding::Tight)
            .map_err(Invalid::Compression)?
            .planes;
        let mut layout = Layout::sequential(
            [
                y.pitch.payload,
                y.pitch.header,
                c.pitch.payload,
                c.pitch.header,
            ],
            [y.payload, y.header, c.payload, c.header],
            [16; 4],
        )
        .map_err(Invalid::Buffer)?;
        for a in [&mut layout.pitch, &mut layout.bytes, &mut layout.offsets] {
            a.swap(1, 2);
        }
        Ok(layout)
    }
    /// Bind the two compressed payloads, placing each header immediately after its payload.
    pub fn compressed_pair(
        self,
        port: u8,
        width: u32,
        height: u32,
        y: Address,
        c: Address,
    ) -> Result<Storage> {
        if self.compression == Compression::None {
            return Err(Unsupported::Compression.into());
        }
        let l = self.layout(port, width, height)?;
        let header = |a: Address, i: usize| -> Result<Address> {
            Ok(Address::new(
                a.buffer,
                a.offset.checked_add(l.bytes[i]).ok_or(Invalid::Geometry)?,
            ))
        };
        Ok(Storage::Split([y, c, header(y, 0)?, header(c, 1)?]))
    }
}
