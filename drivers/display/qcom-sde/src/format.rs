//! Pixel packing, component order and UBWC 2.0 memory layouts.
//! linux: sde_formats.c, sde_hw_sspp.c and media/mmm_color_fmt.h.
use crate::{Error, Invalid, Result, Unsupported};
use fb::Format as Rgb;
use scanout::{Format, Image};
const BAD: Error = Error::Invalid(Invalid::Mapping);
const LAST: u64 = u32::MAX as u64;
pub(crate) fn layer_error(e: scanout::Invalid) -> Error {
    Error::Invalid(Invalid::Layer(e))
}

/// Source buffer modifier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// Independent pitched planes.
    Linear,
    /// Macro-tiled surface without metadata.
    Tiled,
    /// Universal bandwidth compression.
    Ubwc,
    /// Packed ten-bit 4:2:0 with UBWC metadata.
    Tp10,
}

impl Layout {
    /// Header planes are present.
    #[must_use]
    pub const fn compressed(self) -> bool {
        matches!(self, Self::Ubwc | Self::Tp10)
    }
}
/// Fetch and unpack register values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packing {
    /// SSPP_SRC_FORMAT.
    pub format: u32,
    /// SSPP_SRC_UNPACK_PATTERN.
    pub unpack: u32,
}

fn rgb(f: Rgb, tiled: bool) -> Result<(u32, u32, u32, bool)> {
    // Fields are A, R, B and G. The unpack order uses component
    // numbers G=0, B=1, R=2 and A=3 starting in the low byte.
    Ok(match f {
        Rgb::Argb8888 | Rgb::Xrgb8888 => (0xff, 0x0302_0001, 4, false),
        Rgb::Abgr8888 | Rgb::Xbgr8888 => (0xff, 0x0301_0002, 4, false),
        Rgb::Rgba8888 | Rgb::Rgbx8888 => (0xff, 0x0200_0103, 4, false),
        Rgb::Bgra8888 | Rgb::Bgrx8888 => (0xff, 0x0100_0203, 4, false),
        Rgb::Rgb888 => (0x3f, 0x0002_0001, 3, false),
        Rgb::Bgr888 => (0x3f, 0x0001_0002, 3, false),
        Rgb::Rgb565 => (0x16, 0x0001_0002, 3, false),
        Rgb::Bgr565 => (
            0x16,
            if tiled { 0x0001_0002 } else { 0x0002_0001 },
            3,
            false,
        ),
        Rgb::Argb1555 | Rgb::Xrgb1555 => (0x15, 0x0100_0203, 4, false),
        Rgb::Rgba5551 | Rgb::Rgbx5551 => (0x15, 0x0301_0002, 4, false),
        Rgb::Argb4444 => (0x40, 0x0100_0203, 4, false),
        Rgb::Argb2101010 | Rgb::Xrgb2101010 => (0xff, 0x0302_0001, 4, true),
        Rgb::Abgr2101010 | Rgb::Xbgr2101010 => (0xff, 0x0301_0002, 4, true),
        _ => return Err(Error::Unsupported(Unsupported::Format)),
    })
}
fn tiled_format(f: Format, layout: Layout) -> bool {
    match layout {
        Layout::Linear => true,
        Layout::Tp10 => f == Format::P010,
        Layout::Tiled => {
            matches!(
                f,
                Format::Nv21
                    | Format::Rgb(
                        Rgb::Argb8888
                            | Rgb::Xrgb8888
                            | Rgb::Rgba8888
                            | Rgb::Rgbx8888
                            | Rgb::Bgra8888
                            | Rgb::Bgrx8888
                    )
            ) || tiled_format(f, Layout::Ubwc)
        }
        Layout::Ubwc => matches!(
            f,
            Format::Nv12
                | Format::P010
                | Format::Rgb(
                    Rgb::Bgr565
                        | Rgb::Abgr8888
                        | Rgb::Xbgr8888
                        | Rgb::Abgr2101010
                        | Rgb::Xbgr2101010
                )
        ),
    }
}
impl Packing {
    /// Encoding used by sde_hw_sspp_setup_format.
    pub fn calculate(f: Format, layout: Layout) -> Result<Self> {
        if !tiled_format(f, layout) {
            return Err(Error::Unsupported(Unsupported::Layout));
        }
        let tiled = layout != Layout::Linear;
        let (bits, unpack, count, dx) = match f {
            Format::Rgb(c) => rgb(c, tiled)?,
            Format::Rgba1010102 => (0xff, 0x0200_0103, 4, true),
            Format::Bgra1010102 => (0xff, 0x0100_0203, 4, true),
            Format::Nv12 | Format::Nv16 | Format::P010 => (0x3f, 0x0201, 2, f == Format::P010),
            Format::Nv21 | Format::Nv61 => (0x3f, 0x0102, 2, false),
            Format::Yuyv => (0x3f, 0x0200_0100, 4, false),
            Format::Uyvy => (0x3f, 0x0002_0001, 4, false),
            Format::Yuv420 => (0x3f, 0x0102, 1, false),
            Format::Yvu420 => (0x3f, 0x0201, 1, false),
            _ => return Err(Error::Unsupported(Unsupported::Format)),
        };
        let (planes, bpp) = match f.planes() {
            1 => (0, f.cpp()),
            2 => (2, 2),
            _ => (1, 1),
        };
        let chroma = match f.subsampling() {
            (2, 2) => 3,
            (2, 1) => 1,
            _ => 0,
        };
        let loose = f == Format::P010 && layout != Layout::Tp10;
        let format = bits
            | (u32::from(f.alpha()) << 8)
            | ((bpp - 1) << 9)
            | ((count - 1) << 12)
            | (u32::from(dx) << 14)
            | (u32::from(f.yuv()) << 15)
            | (u32::from(!loose) << 17)
            | (u32::from(loose) << 18)
            | (planes << 19)
            | (chroma << 23)
            | (u32::from(tiled) << 31);
        Ok(Self { format, unpack })
    }
}
/// Macro-tile pitch and sizes in fetch register order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Footprint {
    /// Row strides.
    pub pitch: [u32; 4],
    /// Plane lengths rounded up to a page.
    pub bytes: [u32; 4],
    /// Minimum contiguous payload length.
    pub total: u32,
}

impl Footprint {
    /// Derive luma, chroma and metadata extents from visible dimensions.
    pub fn calculate(f: Format, layout: Layout, width: u32, height: u32) -> Result<Self> {
        let grid = Self::grid(f, layout, width, height)?;
        Ok(Self {
            pitch: grid.pitch,
            bytes: grid.bytes,
            total: grid.total,
        })
    }
    fn grid(f: Format, layout: Layout, width: u32, height: u32) -> Result<venus::Grid> {
        use venus::{Layout as Storage, Tile};
        if layout == Layout::Linear || !tiled_format(f, layout) {
            return Err(Error::Unsupported(Unsupported::Layout));
        }
        if !(1..=16383).contains(&width)
            || !(1..=16383).contains(&height)
            || f.yuv() && (width | height) & 1 != 0
        {
            return Err(BAD);
        }
        let tile = match (f, layout) {
            (_, Layout::Tp10) => Tile::Tp10,
            (Format::P010, _) => Tile::P010,
            (Format::Nv12 | Format::Nv21, _) => Tile::Nv12,
            _ if f.cpp() == 2 => Tile::Rgb565,
            _ => Tile::Rgb32,
        };
        let storage = if layout.compressed() {
            Storage::Ubwc(tile)
        } else {
            Storage::Tiled(tile)
        };
        let grid = venus::Grid::calculate(storage, width, height).map_err(|_| BAD)?;
        if grid.pitch[0] > 0xffff {
            return Err(BAD);
        }
        Ok(grid)
    }
}
/// Validated DMA address and row-stride registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Memory {
    /// Pixel planes zero and one, then metadata.
    pub addresses: [u32; 4],
    /// Two pitches per register.
    pub strides: [u32; 2],
}

impl Memory {
    /// For modified buffers supply one contiguous segment in plane zero.
    /// For linear buffers supply each plane separately.
    pub fn calculate(image: &Image, layout: Layout) -> Result<Self> {
        let mut addresses = [0; 4];
        let mut pitch = [0; 4];
        if layout == Layout::Linear {
            image.check_linear(LAST).map_err(layer_error)?;
            for i in 0..image.format.planes() {
                let p = image.planes[i];
                if p.pitch > 0xffff {
                    return Err(BAD);
                }
                pitch[i] = p.pitch;
                addresses[i] = p.data.addr.0 as u32;
            }
        } else {
            let grid = Footprint::grid(image.format, layout, image.width, image.height)?;
            let p = image.planes[0];
            p.check(u64::from(grid.total), LAST).map_err(layer_error)?;
            addresses = grid
                .addresses(hw::Segment::new(p.data.addr, grid.total))
                .map_err(|_| BAD)?;
            pitch = grid.pitch;
        }
        Ok(Self {
            addresses,
            strides: [pitch[0] | (pitch[1] << 16), pitch[2] | (pitch[3] << 16)],
        })
    }
}
