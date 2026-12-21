//! Component layouts for the R3 source and writeback ports.
//! linux: sde_rotator_formats.c, sde_rotator_r3.c and sde_rotator_util.c.

use crate::{Capabilities, Invalid, Result, Unsupported};
use blit::Layout;
use scanout::Format as Scan;
use venus::{Layout as Venus, Tile};

/// Maximum height and width of either surface (MAX_IMG_WIDTH).
pub const MAX_DIMENSION: u32 = 0x3fff;
/// Component order. RGB mnemonics read from most to least significant
/// field in the little-endian pixel word. X denotes a filler field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pixel {
    /// ARGB, 8888.
    Argb8888,
    /// XRGB, 8888.
    Xrgb8888,
    /// ABGR, 8888.
    Abgr8888,
    /// XBGR, 8888.
    Xbgr8888,
    /// RGBA, 8888.
    Rgba8888,
    /// RGBX, 8888.
    Rgbx8888,
    /// BGRA, 8888.
    Bgra8888,
    /// BGRX, 8888.
    Bgrx8888,
    /// ARGB, 1555.
    Argb1555,
    /// XRGB, 1555.
    Xrgb1555,
    /// ABGR, 1555.
    Abgr1555,
    /// XBGR, 1555.
    Xbgr1555,
    /// RGBA, 5551.
    Rgba5551,
    /// RGBX, 5551.
    Rgbx5551,
    /// BGRA, 5551.
    Bgra5551,
    /// BGRX, 5551.
    Bgrx5551,
    /// ARGB, 4444.
    Argb4444,
    /// XRGB, 4444.
    Xrgb4444,
    /// ABGR, 4444.
    Abgr4444,
    /// XBGR, 4444.
    Xbgr4444,
    /// RGBA, 4444.
    Rgba4444,
    /// RGBX, 4444.
    Rgbx4444,
    /// BGRA, 4444.
    Bgra4444,
    /// BGRX, 4444.
    Bgrx4444,
    /// ARGB, 2101010.
    Argb2101010,
    /// XRGB, 2101010.
    Xrgb2101010,
    /// ABGR, 2101010.
    Abgr2101010,
    /// XBGR, 2101010.
    Xbgr2101010,
    /// RGBA, 1010102.
    Rgba1010102,
    /// RGBX, 1010102.
    Rgbx1010102,
    /// BGRA, 1010102.
    Bgra1010102,
    /// BGRX, 1010102.
    Bgrx1010102,
    /// Three bytes with blue first.
    Rgb888,
    /// Three bytes with red first.
    Bgr888,
    /// 5R, 6G and 5B from most to least significant bit.
    Rgb565,
    /// 5B, 6G and 5R from most to least significant bit.
    Bgr565,
    /// 4:2:0, CbCr.
    Nv12,
    /// 4:2:0, CrCb.
    Nv21,
    /// 4:2:2, CbCr.
    Nv16,
    /// 4:2:2, CrCb.
    Nv61,
    /// 4:4:0, CbCr.
    Nv12Vertical,
    /// 4:4:0, CrCb.
    Nv21Vertical,
    /// 4:2:0 with high-aligned ten-bit samples in 16-bit lanes.
    P010,
    /// 4:2:0 with three ten-bit samples per dword.
    Tp10,
    /// Three 4:2:0 planes in Y, Cb, Cr order.
    Yuv420,
    /// Three 4:2:0 planes in Y, Cr, Cb order.
    Yvu420,
    /// Interleaved Cr, Y0, Cb, Y1.
    Vyuy,
}
use Pixel::{
    Abgr1555, Abgr4444, Abgr8888, Abgr2101010, Argb1555, Argb4444, Argb8888, Argb2101010, Bgr565,
    Bgr888, Bgra4444, Bgra5551, Bgra8888, Bgra1010102, Bgrx4444, Bgrx5551, Bgrx8888, Bgrx1010102,
    Nv12, Nv12Vertical, Nv16, Nv21, Nv21Vertical, Nv61, P010, Rgb565, Rgb888, Rgba4444, Rgba5551,
    Rgba8888, Rgba1010102, Rgbx4444, Rgbx5551, Rgbx8888, Rgbx1010102, Tp10, Vyuy, Xbgr1555,
    Xbgr4444, Xbgr8888, Xbgr2101010, Xrgb1555, Xrgb4444, Xrgb8888, Xrgb2101010, Yuv420, Yvu420,
};
impl Pixel {
    /// All component orders, including source-only formats.
    pub const ALL: [Self; 47] = [
        Self::Argb8888,
        Self::Xrgb8888,
        Self::Abgr8888,
        Self::Xbgr8888,
        Self::Rgba8888,
        Self::Rgbx8888,
        Self::Bgra8888,
        Self::Bgrx8888,
        Self::Argb1555,
        Self::Xrgb1555,
        Self::Abgr1555,
        Self::Xbgr1555,
        Self::Rgba5551,
        Self::Rgbx5551,
        Self::Bgra5551,
        Self::Bgrx5551,
        Self::Argb4444,
        Self::Xrgb4444,
        Self::Abgr4444,
        Self::Xbgr4444,
        Self::Rgba4444,
        Self::Rgbx4444,
        Self::Bgra4444,
        Self::Bgrx4444,
        Self::Argb2101010,
        Self::Xrgb2101010,
        Self::Abgr2101010,
        Self::Xbgr2101010,
        Self::Rgba1010102,
        Self::Rgbx1010102,
        Self::Bgra1010102,
        Self::Bgrx1010102,
        Self::Rgb888,
        Self::Bgr888,
        Self::Rgb565,
        Self::Bgr565,
        Self::Nv12,
        Self::Nv21,
        Self::Nv16,
        Self::Nv61,
        Self::Nv12Vertical,
        Self::Nv21Vertical,
        Self::P010,
        Self::Tp10,
        Self::Yuv420,
        Self::Yvu420,
        Self::Vyuy,
    ];
    /// Number of adjacent pixels sharing a chroma sample.
    pub const fn subsampling(self) -> (u32, u32) {
        match self {
            Vyuy | Nv16 | Nv61 => (2, 1),
            Nv12Vertical | Nv21Vertical => (1, 2),
            P010 | Tp10 | Nv12 | Nv21 | Yuv420 | Yvu420 => (2, 2),
            _ => (1, 1),
        }
    }
    /// True for luma/chroma storage.
    pub const fn yuv(self) -> bool {
        let (x, y) = self.subsampling();
        x * y != 1
    }
    /// Component locations, filled from the low byte. G/Y is 0,
    /// B/Cb is 1, R/Cr is 2 and alpha or filler is 3.
    const fn pattern(self) -> u32 {
        match self {
            Argb8888 | Xrgb8888 | Argb1555 | Xrgb1555 | Argb4444 | Xrgb4444 | Argb2101010
            | Xrgb2101010 => 0x0302_0001,
            Abgr8888 | Xbgr8888 | Abgr1555 | Xbgr1555 | Abgr4444 | Xbgr4444 | Abgr2101010
            | Xbgr2101010 => 0x0301_0002,
            Rgba8888 | Rgbx8888 | Rgba5551 | Rgbx5551 | Rgba4444 | Rgbx4444 | Rgba1010102
            | Rgbx1010102 => 0x0200_0103,
            Bgra8888 | Bgrx8888 | Bgra5551 | Bgrx5551 | Bgra4444 | Bgrx4444 | Bgra1010102
            | Bgrx1010102 => 0x0100_0203,
            Rgb888 | Rgb565 => 0x0002_0001,
            Bgr888 | Bgr565 | Vyuy => 0x0001_0002,
            Yuv420 | Nv21 | Nv61 | Nv21Vertical => 0x0102,
            Yvu420 | P010 | Tp10 | Nv12 | Nv16 | Nv12Vertical => 0x0201,
        }
    }
    /// Active alpha field at the input.
    pub const fn alpha(self) -> bool {
        matches!(
            self,
            Argb8888
                | Abgr8888
                | Rgba8888
                | Bgra8888
                | Argb1555
                | Abgr1555
                | Rgba5551
                | Bgra5551
                | Argb4444
                | Abgr4444
                | Rgba4444
                | Bgra4444
                | Argb2101010
                | Abgr2101010
                | Rgba1010102
                | Bgra1010102
        )
    }
    /// Ten-bit component coding.
    pub const fn ten(self) -> bool {
        matches!(
            self,
            P010 | Tp10
                | Argb2101010
                | Xrgb2101010
                | Abgr2101010
                | Xbgr2101010
                | Rgba1010102
                | Rgbx1010102
                | Bgra1010102
                | Bgrx1010102
        )
    }
    const fn fields(self) -> Fields {
        match self {
            Rgb565 | Bgr565 => Fields::rgb(0x16, 2, 3),
            Rgb888 | Bgr888 => Fields::rgb(0x3f, 3, 3),
            Argb1555 | Xrgb1555 | Abgr1555 | Xbgr1555 | Rgba5551 | Rgbx5551 | Bgra5551
            | Bgrx5551 => Fields::rgb(0x15, 2, 4),
            Argb4444 | Xrgb4444 | Abgr4444 | Xbgr4444 | Rgba4444 | Rgbx4444 | Bgra4444
            | Bgrx4444 => Fields::rgb(0x40, 2, 4),
            Yuv420 | Yvu420 => Fields {
                bits: 0x3f,
                fetch: 1,
                bpp: 1,
                count: 1,
            },
            Vyuy => Fields {
                bits: 0x3f,
                fetch: 0,
                bpp: 2,
                count: 4,
            },
            P010 | Tp10 | Nv12 | Nv21 | Nv16 | Nv61 | Nv12Vertical | Nv21Vertical => Fields {
                bits: 0x3f,
                fetch: 2,
                bpp: 2,
                count: 2,
            },
            _ => Fields::rgb(0xff, 4, 4),
        }
    }
    pub(crate) const fn bpp(self) -> u32 {
        self.fields().bpp
    }
    /// Equivalent scanout order where both engines share unambiguous
    /// lane semantics. Packed 16-bit RGB uses distinct SSPP conventions.
    pub const fn scanout(self) -> Option<Scan> {
        use fb::Format as Rgb;
        Some(match self {
            Argb8888 => Scan::Rgb(Rgb::Argb8888),
            Xrgb8888 => Scan::Rgb(Rgb::Xrgb8888),
            Abgr8888 => Scan::Rgb(Rgb::Abgr8888),
            Xbgr8888 => Scan::Rgb(Rgb::Xbgr8888),
            Rgba8888 => Scan::Rgb(Rgb::Rgba8888),
            Rgbx8888 => Scan::Rgb(Rgb::Rgbx8888),
            Bgra8888 => Scan::Rgb(Rgb::Bgra8888),
            Bgrx8888 => Scan::Rgb(Rgb::Bgrx8888),
            Argb2101010 => Scan::Rgb(Rgb::Argb2101010),
            Xrgb2101010 => Scan::Rgb(Rgb::Xrgb2101010),
            Abgr2101010 => Scan::Rgb(Rgb::Abgr2101010),
            Xbgr2101010 => Scan::Rgb(Rgb::Xbgr2101010),
            Rgb888 => Scan::Rgb(Rgb::Rgb888),
            Bgr888 => Scan::Rgb(Rgb::Bgr888),
            Rgba1010102 => Scan::Rgba1010102,
            Bgra1010102 => Scan::Bgra1010102,
            Nv12 => Scan::Nv12,
            Nv21 => Scan::Nv21,
            Nv16 => Scan::Nv16,
            Nv61 => Scan::Nv61,
            P010 => Scan::P010,
            Yuv420 => Scan::Yuv420,
            Yvu420 => Scan::Yvu420,
            _ => return None,
        })
    }
}

#[derive(Clone, Copy)]
struct Fields {
    bits: u32,
    fetch: u32,
    bpp: u32,
    count: u32,
}
impl Fields {
    const fn rgb(bits: u32, bpp: u32, count: u32) -> Self {
        Self {
            bits,
            bpp,
            count,
            fetch: 0,
        }
    }
}

/// Memory organization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Modifier {
    /// Consecutive unpadded lines.
    Linear,
    /// Linear Venus NV12/NV21 with 512-byte pitch alignment, or P010.
    Venus,
    /// Separate Cr and Cb planes with 16-byte luma and chroma alignment.
    Aligned16,
    /// A5X tiles without compression metadata.
    Tiled,
    /// A5X tiles and separate compression metadata.
    Ubwc,
}
impl Modifier {
    /// The five available organizations.
    pub const ALL: [Self; 5] = [
        Self::Linear,
        Self::Venus,
        Self::Aligned16,
        Self::Tiled,
        Self::Ubwc,
    ];
    /// A5X pixel storage.
    pub const fn tiled(self) -> bool {
        matches!(self, Self::Tiled | Self::Ubwc)
    }
}
/// Surface format independent of dimensions, crop and allocation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Format {
    /// Component coding.
    pub pixel: Pixel,
    /// Row and tile organization.
    pub modifier: Modifier,
}
/// Source or writeback format and order fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packing {
    /// SSPP_SRC_FORMAT or WB_DST_FORMAT, before rotation or solid fill.
    pub format: u32,
    /// SSPP_SRC_UNPACK_PATTERN or WB_DST_PACK_PATTERN.
    pub pattern: u32,
    /// Bit zero of the associated operation mode.
    pub compressed: bool,
}
impl Format {
    /// Pair an order with its storage. Validation occurs in
    /// [Self::layout], [Self::supported] and [Self::packing].
    pub const fn new(pixel: Pixel, modifier: Modifier) -> Self {
        Self { pixel, modifier }
    }
    /// Tightly pitched storage.
    pub const fn linear(pixel: Pixel) -> Self {
        Self::new(pixel, Modifier::Linear)
    }
    /// A5X storage with metadata.
    pub const fn compressed(self) -> bool {
        matches!(self.modifier, Modifier::Ubwc)
    }
    /// Hardware-defined format combination independent of version.
    pub const fn valid(self) -> bool {
        match self.modifier {
            Modifier::Linear => !matches!(self.pixel, Tp10),
            Modifier::Aligned16 => matches!(self.pixel, Yvu420),
            Modifier::Venus => matches!(self.pixel, Nv12 | Nv21 | P010),
            Modifier::Tiled => {
                self.pixel.fields().bits == 0xff || matches!(self.pixel, Nv12 | Nv21 | P010 | Tp10)
            }
            Modifier::Ubwc => matches!(
                self.pixel,
                Bgr565 | Abgr8888 | Xbgr8888 | Abgr2101010 | Xbgr2101010 | Nv12 | P010 | Tp10
            ),
        }
    }
    /// Hardware direction and mode filter. See `sde_hw_rotator_v[345]_{in,out}pixfmts`.
    pub fn supported(self, caps: Capabilities, write: bool, inline: bool) -> bool {
        use Modifier::{Linear, Tiled, Ubwc};
        if !self.valid()
            || self.compressed() && caps.ubwc() == 0
            || write && matches!(self.pixel, Yuv420 | Yvu420 | Vyuy)
        {
            return false;
        }
        if inline {
            return caps.inline()
                && match self.modifier {
                    Tiled => matches!(self.pixel, Nv12 | P010 | Tp10),
                    Linear => !write && matches!(self.pixel, Nv12 | Nv21 | P010),
                    Ubwc => !write && matches!(self.pixel, Nv12 | P010 | Tp10),
                    _ => false,
                };
        }
        if caps.legacy() {
            return (self.modifier != Tiled || self.pixel == Tp10)
                && !(self.pixel == P010 && self.modifier != Linear)
                && !(write
                    && matches!(
                        self.pixel,
                        Rgba1010102 | Rgbx1010102 | Bgra1010102 | Bgrx1010102
                    ));
        }
        true
    }
    /// UBWC write origin granularity in pixels (metadata macrotiles).
    pub const fn origin(self) -> (u32, u32) {
        if !self.compressed() {
            return (1, 1);
        }
        match self.pixel {
            Pixel::Nv12 => (512, 128),
            Pixel::P010 => (512, 64),
            Pixel::Tp10 => (768, 64),
            _ => (256, 64),
        }
    }
    /// Register packing. Writeback substitutes zero for X and sets
    /// PACK_DX_FORMAT at bit 21. Fetch selects UNPACK_DX_FORMAT at bit 14.
    pub fn packing(self, write: bool) -> Result<Packing> {
        if !self.valid()
            || write && matches!(self.pixel, Pixel::Yuv420 | Pixel::Yvu420 | Pixel::Vyuy)
        {
            return Err(Unsupported::Format.into());
        }
        let p = self.pixel;
        let f = p.fields();
        let (h, v) = p.subsampling();
        let sample = (h - 1) | ((v - 1) << 1);
        let fill = write && !p.yuv() && f.count == 4 && !p.alpha();
        let mut format = f.bits
            | (u32::from(fill || p.alpha()) << 8)
            | ((f.bpp - 1) << 9)
            | ((f.count - 1) << 12)
            | (u32::from(fill) << 14)
            | (u32::from(p.yuv()) << 15)
            | (u32::from(p != Pixel::P010) << 17)
            | (u32::from(p == Pixel::P010) << 18)
            | (f.fetch << 19)
            | (sample << 23)
            | (u32::from(self.modifier.tiled()) << 31);
        if p.ten() {
            format |= if write { 1 << 21 } else { 1 << 14 };
        }
        Ok(Packing {
            format,
            pattern: p.pattern(),
            compressed: self.compressed(),
        })
    }
    pub(crate) fn compatible(self, out: Self, rotate: bool) -> bool {
        let (input, output) = (self.pixel, out.pixel);
        let (src_bits, dst_bits) = (input.fields().bits, output.fields().bits);
        let (x, y) = input.subsampling();
        let sampling = if rotate { (y, x) } else { (x, y) };
        input.yuv() == output.yuv()
            && input.ten() == output.ten()
            && (input == Pixel::P010) == (output == Pixel::P010)
            && (src_bits == dst_bits
                || (!input.yuv() && !output.alpha() && src_bits & 0x3f == dst_bits & 0x3f))
            && sampling == output.subsampling()
    }

    /// Byte ranges for the four hardware plane registers, equivalent
    /// to sde_mdp_get_plane_sizes and sde_mdp_a5x_data_check.
    pub fn layout(self, width: u32, height: u32) -> Result<Layout> {
        if !self.valid() {
            return Err(Unsupported::Format.into());
        }
        let (hsub, vsub) = self.pixel.subsampling();
        if !(1..=MAX_DIMENSION).contains(&width)
            || !(1..=MAX_DIMENSION).contains(&height)
            || !width.is_multiple_of(hsub)
            || !height.is_multiple_of(vsub)
        {
            return Err(Invalid::Geometry.into());
        }
        if self.modifier.tiled() || self.modifier == Modifier::Venus {
            let tile = match self.pixel {
                Pixel::Nv12 | Pixel::Nv21 => Tile::Nv12,
                Pixel::Tp10 => Tile::Tp10,
                Pixel::P010 => Tile::P010,
                Pixel::Bgr565 => Tile::Rgb565,
                _ => Tile::Rgb32,
            };
            let layout = match self.modifier {
                Modifier::Tiled => Venus::Tiled(tile),
                Modifier::Ubwc => Venus::Ubwc(tile),
                _ if tile == Tile::P010 => Venus::P010,
                _ => Venus::Nv12Wide,
            };
            let grid =
                venus::Grid::calculate(layout, width, height).map_err(|_| Invalid::Geometry)?;
            if grid.pitch.iter().any(|p| *p > 0xffff) {
                return Err(Invalid::Geometry.into());
            }
            let (total, align) = if self.modifier.tiled() {
                (grid.total, [4096; 4])
            } else {
                (grid.bytes[0] + grid.bytes[1], [128; 4])
            };
            return Ok(Layout {
                pitch: grid.pitch,
                bytes: grid.bytes,
                offsets: grid.offsets,
                align,
                total,
            });
        }
        let fields = self.pixel.fields();
        let pitch = match fields.fetch {
            0 => [width * fields.bpp, 0, 0, 0],
            1 => {
                let granule = if self.modifier == Modifier::Aligned16 {
                    16
                } else {
                    1
                };
                let chroma = (width / hsub).next_multiple_of(granule);
                [width.next_multiple_of(granule), chroma, chroma, 0]
            }
            _ if self.pixel == Pixel::P010 => [2 * width, 2 * width, 0, 0],
            _ => [width, (width / hsub) * 2, 0, 0],
        };
        let bytes = [
            pitch[0] * height,
            pitch[1] * (height / vsub),
            pitch[2] * (height / vsub),
            0,
        ];
        let align = match self.modifier {
            Modifier::Aligned16 => 16,
            _ if self.pixel == Pixel::P010 => 2,
            _ => 1,
        };
        Ok(Layout::sequential(pitch, bytes, [align; 4]).map_err(Invalid::Buffer)?)
    }
    /// Describe a contiguous completed allocation for scanout. Supply
    /// the corresponding modifier to the display engine. The caller keeps
    /// the mapping pinned and excludes reuse until scanout retirement.
    pub fn scanout(self, width: u32, height: u32, mapping: hw::Segment) -> Result<scanout::Image> {
        let layout = self.layout(width, height)?;
        let order = match (self.pixel, self.modifier) {
            (Pixel::Tp10, Modifier::Ubwc) => Scan::P010,
            (Pixel::Bgr565, Modifier::Ubwc) => Scan::Rgb(fb::Format::Bgr565),
            _ => self.pixel.scanout().ok_or(Unsupported::Format)?,
        };
        let mapped = layout.packed(mapping).map_err(Invalid::Buffer)?;
        let mut planes = [scanout::Plane::EMPTY; 4];
        if self.modifier.tiled() {
            planes[0] = scanout::Plane::new(mapping, layout.pitch[0]);
        } else {
            for (i, plane) in planes.iter_mut().enumerate() {
                *plane = scanout::Plane::new(mapped.segments[i], layout.pitch[i]);
            }
        }
        Ok(scanout::Image {
            width,
            height,
            format: order,
            planes,
        })
    }
}
