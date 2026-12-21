//! Linux g2d_format.h, g2d_command.c and g2d_uapi_process.c.
//! Sizes refer to stored dimensions, even for partial-window jobs.
use crate::{Family, Invalid, MAX_DIMENSION, Result, Unsupported};
use blit::{Access, Address, Layout, Storage};
use scanout::{Matrix, Range};

/// Color mode without the memory modifier. Names use the high-to-low register order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Pixel {
    /// ARGB8888.
    Argb8888 = 0x0000_3210,
    /// ABGR8888.
    Abgr8888 = 0x0000_3012,
    /// XRGB8888.
    Xrgb8888 = 0x0000_5210,
    /// XBGR8888.
    Xbgr8888 = 0x0000_5012,
    /// RGB565.
    Rgb565 = 0x0001_5210,
    /// BGR565.
    Bgr565 = 0x0001_5012,
    /// ARGB4444.
    Argb4444 = 0x0002_3210,
    /// Packed RGB888.
    Rgb888 = 0x0003_5210,
    /// ARGB1555.
    Argb1555 = 0x0004_3210,
    /// ABGR with two high alpha bits.
    Abgr2101010 = 0x000e_3012,
    /// XBGR with ten bits per component.
    Xbgr2101010 = 0x000e_5012,
    /// ABGR with two low bits.
    Abgr1010102 = 0x000f_3012,
    /// Interleaved CbCr 4:2:0.
    Nv12 = 0x0108_3210,
    /// Interleaved CrCb 4:2:0.
    Nv21 = 0x0008_3210,
    /// Interleaved CbCr 4:2:2.
    Nv16 = 0x010b_3210,
    /// Interleaved CrCb 4:2:2.
    Nv61 = 0x000b_3210,
    /// Planar Y, Cb, Cr 4:2:0.
    Yuv420 = 0x0109_3210,
    /// Planar Y, Cr, Cb 4:2:0.
    Yvu420 = 0x0009_3210,
    /// Ten high bits with CbCr 4:2:0.
    P010 = 0x1108_3210,
    /// Ten high bits with CrCb 4:2:0.
    P010Vu = 0x1008_3210,
    /// Ten high bits with CbCr 4:2:2.
    P210 = 0x110b_3210,
    /// Ten high bits with CrCb 4:2:2.
    P210Vu = 0x100b_3210,
}
impl Pixel {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x0000_3210 => Self::Argb8888,
            0x0000_3012 => Self::Abgr8888,
            0x0000_5210 => Self::Xrgb8888,
            0x0000_5012 => Self::Xbgr8888,
            0x0001_5210 => Self::Rgb565,
            0x0001_5012 => Self::Bgr565,
            0x0002_3210 => Self::Argb4444,
            0x0003_5210 => Self::Rgb888,
            0x0004_3210 => Self::Argb1555,
            0x000e_3012 => Self::Abgr2101010,
            0x000e_5012 => Self::Xbgr2101010,
            0x000f_3012 => Self::Abgr1010102,
            0x0108_3210 => Self::Nv12,
            0x0008_3210 => Self::Nv21,
            0x010b_3210 => Self::Nv16,
            0x000b_3210 => Self::Nv61,
            0x0109_3210 => Self::Yuv420,
            0x0009_3210 => Self::Yvu420,
            0x1108_3210 => Self::P010,
            0x1008_3210 => Self::P010Vu,
            0x110b_3210 => Self::P210,
            0x100b_3210 => Self::P210Vu,
            _ => return None,
        })
    }

    /// Formats present in both modern source and writeback tables.
    pub const ALL: [Self; 22] = [
        Self::Argb8888,
        Self::Abgr8888,
        Self::Xrgb8888,
        Self::Xbgr8888,
        Self::Rgb565,
        Self::Bgr565,
        Self::Argb4444,
        Self::Rgb888,
        Self::Argb1555,
        Self::Abgr2101010,
        Self::Xbgr2101010,
        Self::Abgr1010102,
        Self::Nv12,
        Self::Nv21,
        Self::Nv16,
        Self::Nv61,
        Self::Yuv420,
        Self::Yvu420,
        Self::P010,
        Self::P010Vu,
        Self::P210,
        Self::P210Vu,
    ];
    /// Data format index.
    #[inline]
    pub const fn index(self) -> u32 {
        ((self as u32) >> 16) & 15
    }
    /// Chroma sampling factors.
    #[inline]
    pub const fn sampling(self) -> (u32, u32) {
        match self.index() {
            8 | 9 => (2, 2),
            11 => (2, 1),
            _ => (1, 1),
        }
    }
    /// YCbCr color path.
    #[inline]
    pub const fn yuv(self) -> bool {
        matches!(self.index(), 8 | 9 | 11)
    }
    /// Ten-bit semiplanar storage.
    #[inline]
    pub const fn p10(self) -> bool {
        (self as u32) & (1 << 28) != 0
    }
    /// Equivalent scanout component order, when the common vocabulary
    /// has an exact representation.
    #[inline]
    pub const fn scanout(self) -> Option<scanout::Format> {
        use fb::Format as Rgb;
        use scanout::Format as Scan;
        Some(match self {
            Self::Argb8888 => Scan::Rgb(Rgb::Argb8888),
            Self::Abgr8888 => Scan::Rgb(Rgb::Abgr8888),
            Self::Xrgb8888 => Scan::Rgb(Rgb::Xrgb8888),
            Self::Xbgr8888 => Scan::Rgb(Rgb::Xbgr8888),
            Self::Rgb565 => Scan::Rgb(Rgb::Rgb565),
            Self::Bgr565 => Scan::Rgb(Rgb::Bgr565),
            Self::Argb4444 => Scan::Rgb(Rgb::Argb4444),
            Self::Rgb888 => Scan::Rgb(Rgb::Rgb888),
            Self::Argb1555 => Scan::Rgb(Rgb::Argb1555),
            Self::Abgr2101010 => Scan::Rgb(Rgb::Abgr2101010),
            Self::Xbgr2101010 => Scan::Rgb(Rgb::Xbgr2101010),
            Self::Nv12 => Scan::Nv12,
            Self::Nv21 => Scan::Nv21,
            Self::Nv16 => Scan::Nv16,
            Self::Nv61 => Scan::Nv61,
            Self::Yuv420 => Scan::Yuv420,
            Self::Yvu420 => Scan::Yvu420,
            Self::P010 => Scan::P010,
            Self::Abgr1010102 | Self::P010Vu | Self::P210 | Self::P210Vu => return None,
        })
    }

    /// Uncompressed bits per luma pixel including chroma.
    #[inline]
    pub const fn bits(self) -> u32 {
        match self.index() {
            1 | 2 | 4 => 16,
            3 => 24,
            8 | 9 => {
                if self.p10() {
                    24
                } else {
                    12
                }
            }
            11 => {
                if self.p10() {
                    32
                } else {
                    16
                }
            }
            _ => 32,
        }
    }
    pub(crate) fn opaque(self) -> Result<Self> {
        Ok(match self {
            Self::Argb8888 => Self::Xrgb8888,
            Self::Abgr8888 => Self::Xbgr8888,
            Self::Abgr2101010 => Self::Xbgr2101010,
            Self::Abgr1010102 | Self::Argb1555 | Self::Argb4444 => {
                return Err(Unsupported::Format.into());
            }
            _ => self,
        })
    }
}

/// AFBC v1.2 superblock orientation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Block {
    /// 16 by 16.
    Square,
    /// 32 by 8.
    Wide,
}
impl Block {
    /// Pixels in each independent compression block.
    pub const fn dimensions(self) -> (u32, u32) {
        self.shape().dimensions()
    }
    /// Shared display-engine superblock selector.
    pub const fn shape(self) -> afbc::Block {
        match self {
            Self::Square => afbc::Block::Square,
            Self::Wide => afbc::Block::Wide,
        }
    }
}

/// Samsung block-wise compression modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sbwc {
    /// Full precision with a separate per-component header.
    Lossless,
    /// 64 bytes per 32 by 4 block.
    Bytes64,
    /// 96 bytes per 32 by 4 block.
    Bytes96,
    /// 128 bytes per block at ten bits.
    Bytes128,
}
impl Sbwc {
    /// Encoded lossy selector and size in 32-byte units.
    #[inline]
    pub const fn info(self) -> u32 {
        match self {
            Self::Lossless => 0,
            Self::Bytes64 => 0x21,
            Self::Bytes96 => 0x31,
            Self::Bytes128 => 0x41,
        }
    }
}

/// Arrangement of image data and metadata in memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Modifier {
    /// Ordinary linear storage.
    Linear,
    /// NV12 chroma origin after the padded MFC luma allocation.
    Mfc,
    /// Tiled RGB writeback with 16-byte stride alignment.
    UOrder,
    /// AFBC v1.2 packed header followed by payload.
    Afbc(Block),
    /// SBWC luma payload, luma header, chroma payload, chroma header.
    Sbwc(Sbwc),
}
impl Modifier {
    pub(crate) const fn bits(self) -> u32 {
        match self {
            Self::Linear | Self::Mfc => 0,
            Self::Afbc(_) => 1 << 20,
            Self::UOrder => 1 << 21,
            Self::Sbwc(_) => 1 << 22,
        }
    }
    /// Whether conventional raster addressing applies.
    pub const fn linear(self) -> bool {
        matches!(self, Self::Linear | Self::Mfc)
    }
}

/// Color encoding, memory organization and optional RGB padding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Format {
    /// Pixel order.
    pub pixel: Pixel,
    /// Memory arrangement.
    pub modifier: Modifier,
    /// RGB bytes per row, zero for automatic stride or YCbCr.
    pub stride: u32,
    /// YCbCr matrix, ignored for RGB.
    pub matrix: Matrix,
    /// YCbCr levels, ignored for RGB.
    pub range: Range,
}

/// Image and crop with a G2D-specific memory description.
pub type Image = blit::Image<Format>;

impl Format {
    /// Automatic stride with BT.709 studio levels for YCbCr.
    pub const fn new(pixel: Pixel, modifier: Modifier) -> Self {
        Self {
            pixel,
            modifier,
            stride: 0,
            matrix: Matrix::Bt709,
            range: Range::Limited,
        }
    }
    /// Unpadded linear image.
    pub const fn linear(pixel: Pixel) -> Self {
        Self::new(pixel, Modifier::Linear)
    }

    /// Hardware color mode. AFBC reverses the two 565 lane selectors.
    #[inline]
    pub const fn word(self) -> u32 {
        let p = match (self.modifier, self.pixel) {
            (Modifier::Afbc(_), Pixel::Rgb565) => Pixel::Bgr565,
            (Modifier::Afbc(_), Pixel::Bgr565) => Pixel::Rgb565,
            _ => self.pixel,
        };
        p as u32 | self.modifier.bits()
    }

    /// Full allocation footprint in hardware plane order. SBWC uses
    /// positions 0 and 2 for luma and chroma payloads. Header positions
    /// 1 and 3 are omitted in lossy mode. AFBC requires packed storage.
    pub fn layout(self, family: Family, access: Access, width: u32, height: u32) -> Result<Layout> {
        let (x, y) = self.pixel.sampling();
        if width == 0
            || height == 0
            || width > MAX_DIMENSION
            || height > MAX_DIMENSION
            || !width.is_multiple_of(x)
            || !height.is_multiple_of(y)
        {
            return Err(Invalid::Geometry.into());
        }
        if self.stride != 0 && (self.pixel.yuv() || !matches!(self.modifier, Modifier::Linear)) {
            return Err(Invalid::Geometry.into());
        }
        match self.modifier {
            Modifier::Linear if self.pixel.yuv() => self.yuv(width, height),
            Modifier::Linear | Modifier::UOrder => self.rgb(access, width, height),
            Modifier::Mfc => {
                if self.pixel != Pixel::Nv12 {
                    return Err(Unsupported::Format.into());
                }
                let y = width.next_multiple_of(64) * height.next_multiple_of(16);
                planes([width, width, 0, 0], [y, y / 2, 0, 0], [4, 16, 0, 0])
            }
            Modifier::Sbwc(mode) => self.sbwc(family, access, width, height, mode),
            Modifier::Afbc(block) => self.afbc(access, width, height, block),
        }
    }

    fn rgb(self, access: Access, w: u32, h: u32) -> Result<Layout> {
        let bytes = self.pixel.bits() / 8;
        let stride = if self.modifier == Modifier::UOrder {
            if access != Access::Write || self.pixel.index() >= 6 {
                return Err(Unsupported::Format.into());
            }
            (w * bytes).next_multiple_of(16)
        } else if self.stride == 0 {
            w * bytes
        } else {
            self.stride
        };
        if stride < w * bytes || stride > MAX_DIMENSION * bytes {
            return Err(Invalid::Geometry.into());
        }
        planes([stride, 0, 0, 0], [stride * h, 0, 0, 0], [4, 0, 0, 0])
    }
    fn yuv(self, w: u32, h: u32) -> Result<Layout> {
        if self.pixel.index() == 9 {
            let stride = (w / 2).next_multiple_of(16);
            let size = stride * (h / 2);
            return planes(
                [w, stride, stride, 0],
                [w * h, size, size, 0],
                [4, 16, 16, 0],
            );
        }
        let stride = if self.pixel.p10() { 2 * w } else { w };
        let size = stride * h;
        planes(
            [stride, stride, 0, 0],
            [size, size / self.pixel.sampling().1, 0, 0],
            [4, 16, 0, 0],
        )
    }
    fn afbc(self, access: Access, w: u32, h: u32, block: Block) -> Result<Layout> {
        let format = match self.pixel.index() {
            0 | 14 => afbc::Format::Rgb32,
            1 | 2 | 4 => afbc::Format::Rgb16,
            8 if self.pixel.p10() => afbc::Format::P010,
            8 => afbc::Format::Yuv420,
            11 if self.pixel.p10() => afbc::Format::P210,
            11 => afbc::Format::Yuv422,
            _ => return Err(Unsupported::Compression.into()),
        };
        let (x, y) = block.dimensions();
        if (access == Access::Write && (!w.is_multiple_of(x) || !h.is_multiple_of(y)))
            || (access == Access::Read && (w == 1 || h == 1))
        {
            return Err(Invalid::Geometry.into());
        }
        let packed =
            afbc::Layout::new(format, block.shape(), w, h).map_err(|_| Invalid::Geometry)?;
        planes(
            [0; 4],
            [packed.header, packed.payload, 0, 0],
            [afbc::ALIGN, afbc::ALIGN, 0, 0],
        )
    }
    fn sbwc(self, family: Family, access: Access, w: u32, h: u32, mode: Sbwc) -> Result<Layout> {
        let p = self.pixel;
        let sub = p.sampling().1;
        if !matches!(p.index(), 8 | 11)
            || (mode != Sbwc::Lossless && family == Family::Gs101)
            || (mode == Sbwc::Bytes128 && !p.p10())
        {
            return Err(Unsupported::Compression.into());
        }
        if !w.is_multiple_of(32)
            || !h.is_multiple_of(4)
            || (access == Access::Write && !h.is_multiple_of(4 * sub))
        {
            return Err(Invalid::Geometry.into());
        }
        let depth = sbwc::Depth::from_ten_bit(p.p10());
        let compression = match mode {
            Sbwc::Lossless => sbwc::Compression::Lossless32,
            Sbwc::Bytes64 => sbwc::Compression::Bytes64,
            Sbwc::Bytes96 => sbwc::Compression::Bytes96,
            Sbwc::Bytes128 => sbwc::Compression::Bytes128,
        };
        let format = sbwc::Format { depth, compression };
        let sampling = if sub == 2 {
            sbwc::Sampling::Yuv420
        } else {
            sbwc::Sampling::Yuv422
        };
        let (align, padding, alignment) = if mode == Sbwc::Lossless {
            let padding = if sub == 2 {
                sbwc::Padding::Guarded
            } else {
                sbwc::Padding::Tight
            };
            (4 * sub, padding, [32, 16, 16, 16])
        } else {
            (4, sbwc::Padding::Tight, [32, 0, 32, 0])
        };
        let [luma, chroma] = sbwc::Layout::new(format, w, h, sampling, align, padding)
            .map_err(|_| Invalid::Geometry)?
            .planes;
        planes(
            [
                luma.pitch.payload,
                luma.pitch.header,
                chroma.pitch.payload,
                chroma.pitch.header,
            ],
            [luma.payload, luma.header, chroma.payload, chroma.header],
            alignment,
        )
    }

    /// Describe packed linear writeback for a subsequent display read.
    /// Call after completion and synchronize the mapping with the consumer.
    /// Apply matrix and range to the scanout layer for YCbCr.
    pub fn scanout(
        self,
        family: Family,
        width: u32,
        height: u32,
        mapping: hw::Segment,
    ) -> Result<scanout::Image> {
        if !self.modifier.linear() {
            return Err(Unsupported::Format.into());
        }
        let format = self.pixel.scanout().ok_or(Unsupported::Format)?;
        let layout = self.layout(family, Access::Write, width, height)?;
        let mapped = layout.packed(mapping).map_err(Invalid::Buffer)?;
        let planes =
            core::array::from_fn(|i| scanout::Plane::new(mapped.segments[i], layout.pitch[i]));
        Ok(scanout::Image {
            width,
            height,
            format,
            planes,
        })
    }

    /// Describe one packed AFBC writeback allocation for display. Use
    /// both the image and the returned compression selector. The receiver
    /// must support that combination. Keep the entire mapping live until
    /// it has stopped fetching compressed pixels.
    pub fn afbc_scanout(
        self,
        family: Family,
        width: u32,
        height: u32,
        mapping: hw::Segment,
    ) -> Result<(scanout::Image, afbc::Block)> {
        let Modifier::Afbc(block) = self.modifier else {
            return Err(Unsupported::Compression.into());
        };
        let format = self.pixel.scanout().ok_or(Unsupported::Format)?;
        let layout = self.layout(family, Access::Write, width, height)?;
        let mapped = layout.packed(mapping).map_err(Invalid::Buffer)?;
        let whole = hw::Segment::new(mapped.segments[0].addr, layout.total);
        let mut planes = [scanout::Plane::EMPTY; 4];
        planes[0] = scanout::Plane::new(whole, 0);
        Ok((
            scanout::Image {
                width,
                height,
                format,
                planes,
            },
            block.shape(),
        ))
    }

    /// Split SBWC across two allocations, with each header adjacent
    /// to its own payload. Offsets are relative to the pool mappings.
    pub fn sbwc_storage(
        self,
        family: Family,
        access: Access,
        size: (u32, u32),
        y: Address,
        c: Address,
    ) -> Result<Storage> {
        if !matches!(self.modifier, Modifier::Sbwc(_)) {
            return Err(Unsupported::Compression.into());
        }
        let l = self.layout(family, access, size.0, size.1)?;
        let header = |a: Address, i: usize| -> Result<Address> {
            Ok(Address::new(
                a.buffer,
                a.offset.checked_add(l.bytes[i]).ok_or(Invalid::Geometry)?,
            ))
        };
        Ok(Storage::Split([y, header(y, 0)?, c, header(c, 2)?]))
    }
}
fn planes(pitch: [u32; 4], bytes: [u32; 4], align: [u32; 4]) -> Result<Layout> {
    Layout::sequential(pitch, bytes, align).map_err(|e| Invalid::Buffer(e).into())
}

pub(crate) fn checked(family: Family, img: &Image, access: Access) -> Result<Layout> {
    let fmt = img.format;
    img.check(MAX_DIMENSION, fmt.pixel.sampling())
        .map_err(|_| Invalid::Geometry)?;
    if matches!(fmt.modifier, Modifier::Afbc(_)) && matches!(img.storage, Storage::Split(_)) {
        return Err(Invalid::Geometry.into());
    }
    if access == Access::Write {
        let r = img.crop;
        if let Modifier::Afbc(block) = fmt.modifier {
            let (x, y) = block.dimensions();
            if !(r.x1.cast_unsigned() | r.x2.cast_unsigned()).is_multiple_of(x)
                || !(r.y1.cast_unsigned() | r.y2.cast_unsigned()).is_multiple_of(y)
            {
                return Err(Invalid::Geometry.into());
            }
        }
        if matches!(fmt.modifier, Modifier::Sbwc(_))
            && r != blit::Rect::from_size(img.width, img.height)
        {
            return Err(Invalid::Geometry.into());
        }
    }
    let layout = fmt.layout(family, access, img.width, img.height)?;
    if let (Modifier::Sbwc(Sbwc::Lossless), Storage::Split(parts)) = (fmt.modifier, img.storage) {
        for i in [0, 2] {
            if parts[i].buffer != parts[i + 1].buffer
                || parts[i].offset.checked_add(layout.bytes[i]) != Some(parts[i + 1].offset)
            {
                return Err(Invalid::Geometry.into());
            }
        }
    }
    Ok(layout)
}
