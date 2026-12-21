//! GDC YUV frame layouts. Linux `camerapp_hw_gdc_adjust_fmt`,
//! `camerapp_hw_gdc_calculate_stride` and `gdc_get_bufaddr`.
use crate::{Invalid, Result, Revision, Unsupported};
use blit::{Address, Layout, Storage};
use pablo_cmdq::dma::Yuv;
use sbwc::{Compression, Depth, Padding, Sampling, V27};

/// Formats shared by input and output. U precedes V unless marked VU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pixel {
    /// Single luma plane.
    Gray8,
    /// 8-bit 4:2:2 UV.
    Nv16,
    /// 8-bit 4:2:2 VU.
    Nv61,
    /// 8-bit 4:2:0 UV.
    Nv12,
    /// 8-bit 4:2:0 VU.
    Nv21,
    /// 10-bit in 16-bit words 4:2:2 UV.
    P210,
    /// 10-bit in 16-bit words 4:2:2 VU.
    P210Vu,
    /// Split 8+2 bits 4:2:2 UV.
    S10b422,
    /// Split 8+2 bits 4:2:2 VU.
    S10b422Vu,
    /// 10-bit in 16-bit words 4:2:0 UV.
    P010,
    /// 10-bit in 16-bit words 4:2:0 VU.
    P010Vu,
    /// Split 8+2 bits 4:2:0 UV.
    S10b420,
    /// Split 8+2 bits 4:2:0 VU.
    S10b420Vu,
}
impl Pixel {
    /// All supported sample layouts.
    pub const ALL: [Self; 13] = [
        Self::Gray8,
        Self::Nv16,
        Self::Nv61,
        Self::Nv12,
        Self::Nv21,
        Self::P210,
        Self::P210Vu,
        Self::S10b422,
        Self::S10b422Vu,
        Self::P010,
        Self::P010Vu,
        Self::S10b420,
        Self::S10b420Vu,
    ];
    /// DMA sample format. The GDC uses the packed selectors with
    /// separate low-bit pointers for the split formats.
    #[inline]
    #[must_use]
    pub const fn code(self) -> Yuv {
        match self {
            Self::Nv16 => Yuv::Nv16,
            Self::Nv61 => Yuv::Nv61,
            Self::Gray8 | Self::Nv12 => Yuv::Nv12,
            Self::Nv21 => Yuv::Nv21,
            Self::P210 => Yuv::P210,
            Self::P210Vu => Yuv::P210Vu,
            Self::S10b422 => Yuv::Nv16Packed10,
            Self::S10b422Vu => Yuv::Nv61Packed10,
            Self::P010 => Yuv::P010,
            Self::P010Vu => Yuv::P010Vu,
            Self::S10b420 => Yuv::Nv12Packed10,
            Self::S10b420Vu => Yuv::Nv21Packed10,
        }
    }
    /// Luma only.
    #[inline]
    #[must_use]
    pub const fn mono(self) -> bool {
        matches!(self, Self::Gray8)
    }
    /// GDC packing selector. Zero is 8 bits, one stores 10 bits
    /// in a word, and two uses separate low-bit surfaces.
    #[inline]
    #[must_use]
    pub const fn packing(self) -> u32 {
        match self {
            Self::P010 | Self::P010Vu | Self::P210 | Self::P210Vu => 1,
            Self::S10b420 | Self::S10b420Vu | Self::S10b422 | Self::S10b422Vu => 2,
            _ => 0,
        }
    }
}

/// Sample interpretation and optional padded pitch, independent of dimensions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Format {
    /// Component layout and depth.
    pub pixel: Pixel,
    /// Y and interleaved chroma bytes per line, zero for natural.
    /// Block compression always requires the natural stride.
    pub pitch: [u32; 2],
    /// Samsung block compression for NV12 or P010.
    pub compression: Option<Compression>,
}
impl Format {
    /// Natural uncompressed pitch.
    #[inline]
    #[must_use]
    pub const fn new(pixel: Pixel) -> Self {
        Self {
            pixel,
            pitch: [0; 2],
            compression: None,
        }
    }
    /// A block-compressed NV12 or P010 frame.
    #[inline]
    #[must_use]
    pub const fn compressed(format: sbwc::Format) -> Self {
        Self {
            pixel: match format.depth {
                Depth::Eight => Pixel::Nv12,
                Depth::Ten => Pixel::P010,
            },
            pitch: [0; 2],
            compression: Some(format.compression),
        }
    }

    /// Plane indices for the DMA API are Y, UV, Y side data, UV side data.
    /// Packed storage places each side plane directly after its payload.
    pub fn layout(self, revision: Revision, width: u32, height: u32) -> Result<Layout> {
        revision.dimensions(width, height)?;
        if let Some(c) = self.compression {
            return self.blocks(revision, width, height, c);
        }
        let mono = self.pixel.mono();
        if mono && self.pitch[1] != 0 {
            return Err(Invalid::Pitch.into());
        }
        let split = self.pixel.packing() == 2;
        if split && !width.is_multiple_of(4) {
            return Err(Invalid::Geometry.into());
        }
        let split = if split {
            let sampling = if self.pixel.code().vertical() == 1 {
                s10b::Sampling::Yuv422
            } else {
                s10b::Sampling::Yuv420
            };
            Some(
                s10b::Layout::new(width, height, sampling, s10b::Packing::Separate)
                    .map_err(|_| Invalid::Geometry)?,
            )
        } else {
            None
        };
        let natural = (width * if self.pixel.packing() == 1 { 2 } else { 1 }).next_multiple_of(16);
        let mut pitch = [0; 4];
        let mut bytes = [0; 4];
        for plane in 0..if mono { 1 } else { 2 } {
            let stride = match self.pitch[plane] {
                0 => natural,
                n if n >= natural && n < 1 << 19 && n.is_multiple_of(16) => n,
                _ => return Err(Invalid::Pitch.into()),
            };
            let divisor = if plane == 0 {
                1
            } else {
                self.pixel.code().vertical()
            };
            let i = 2 * plane;
            pitch[i] = stride;
            if let Some(layout) = split {
                if stride > layout.stride {
                    return Err(Invalid::Pitch.into());
                }
                pitch[i + 1] = layout.auxiliary;
                bytes[i] = layout.planes[plane].high;
                bytes[i + 1] = layout.planes[plane].low;
            } else {
                bytes[i] = stride.checked_mul(height / divisor).ok_or(Invalid::Pitch)?;
            }
        }
        order(pitch, bytes)
    }
    fn blocks(self, revision: Revision, width: u32, height: u32, c: Compression) -> Result<Layout> {
        if self.pitch != [0; 2] {
            return Err(Invalid::Pitch.into());
        }
        let format = self.sbwc(revision, c)?;
        if matches!(revision, Revision::V10Evt0 | Revision::V10Evt1)
            && (!width.is_multiple_of(32) || !height.is_multiple_of(4))
        {
            return Err(Invalid::Geometry.into());
        }
        let layout = if format == sbwc::Format::lossless(Depth::Ten, false) {
            sbwc::Layout::new(
                format,
                width,
                height,
                Sampling::Yuv420,
                16,
                Padding::Reserve10,
            )
        } else {
            sbwc::Layout::video(format, width, height)
        }
        .map_err(Invalid::Compression)?;
        let [y, uv] = layout.planes;
        order(
            [
                y.pitch.payload,
                y.pitch.header,
                uv.pitch.payload,
                uv.pitch.header,
            ],
            [y.payload, y.header, uv.payload, uv.header],
        )
    }
    fn sbwc(self, r: Revision, c: Compression) -> Result<sbwc::Format> {
        let depth = match self.pixel {
            Pixel::Nv12 => Depth::Eight,
            Pixel::P010 => Depth::Ten,
            _ => return Err(Unsupported::Compression.into()),
        };
        let allowed = match c {
            Compression::Lossless32 => !r.wide(),
            Compression::Bytes64 => !r.wide() && (depth == Depth::Eight || r != Revision::V10Evt0),
            Compression::Bytes96 => r == Revision::V10Evt0 && depth == Depth::Ten,
            Compression::V27(V27::Footprint) => r == Revision::V1120,
            Compression::V27(_) => r.wide(),
            Compression::Lossless64 | Compression::Bytes128 => false,
        };
        if !allowed {
            return Err(Unsupported::Compression.into());
        }
        Ok(sbwc::Format {
            depth,
            compression: c,
        })
    }
    /// Two caller-selected storage planes. Include each side surface
    /// in the allocation of its corresponding component.
    pub fn pair(
        self,
        revision: Revision,
        width: u32,
        height: u32,
        y: Address,
        uv: Address,
    ) -> Result<Storage> {
        let layout = self.layout(revision, width, height)?;
        let side = |a: Address, i: usize| -> Result<Address> {
            if layout.bytes[i + 2] == 0 {
                return Ok(a);
            }
            let offset = a
                .offset
                .checked_add(layout.offsets[i + 2] - layout.offsets[i])
                .ok_or(Invalid::Geometry)?;
            Ok(Address::new(a.buffer, offset))
        };
        Ok(Storage::Split([y, uv, side(y, 0)?, side(uv, 1)?]))
    }
    pub(crate) const fn compressor(self) -> u32 {
        match self.compression {
            None => 0,
            Some(c) if c.lossless() => 1,
            Some(_) => 2,
        }
    }
    pub(crate) const fn compression_control(self) -> u32 {
        match self.compression {
            Some(Compression::V27(V27::Quality64 | V27::Footprint)) => 10,
            _ => self.compressor(),
        }
    }
    pub(crate) const fn quality(self) -> u32 {
        match self.compression {
            Some(Compression::Bytes96) => 3,
            Some(Compression::Bytes64 | Compression::V27(V27::Footprint)) => 2,
            _ => 0,
        }
    }
}
fn order(pitch: [u32; 4], bytes: [u32; 4]) -> Result<Layout> {
    let mut layout = Layout::sequential(pitch, bytes, [16; 4]).map_err(Invalid::Buffer)?;
    for field in [&mut layout.pitch, &mut layout.bytes, &mut layout.offsets] {
        field.swap(1, 2);
    }
    Ok(layout)
}

/// A full allocation and crop. Output crops must cover the entire allocation.
pub type Image = blit::Image<Format>;
/// Output route. The caller connects any on-the-fly peer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Target {
    /// Regular memory writeback.
    Memory(Image),
    /// VOTF writeback with a backing allocation.
    Virtual(Image),
    /// Dedicated output FIFO on 11.x with no writeback DMA.
    Stream {
        /// Output packing with automatic pitch and no block compression.
        format: Format,
        /// Width in pixels.
        width: u32,
        /// Height in pixels.
        height: u32,
    },
}
impl Target {
    pub(crate) const fn image(&self) -> Image {
        match *self {
            Self::Memory(i) | Self::Virtual(i) => i,
            Self::Stream {
                format,
                width,
                height,
            } => Image::new(format, width, height, Storage::one(0)),
        }
    }
}
