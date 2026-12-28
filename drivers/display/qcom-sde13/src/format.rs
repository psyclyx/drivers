//! Packed RGB buffers, linear or with UBWC metadata.
//! linux: sde_formats.c and sde_hw_sspp_v1.c sde_hw_sspp_setup_format_v1.
use crate::{Error, Invalid, Result, Unsupported};
use fb::Format as Rgb;
use scanout::{Format, Image};
const BAD: Error = Error::Invalid(Invalid::Mapping);

/// Source buffer modifier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// Pitched rows.
    Linear,
    /// Macro tiles with compression metadata.
    Ubwc,
}

/// Fetch register values of one buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packing {
    /// SSPP_REC_SRC_FORMAT.
    pub format: u32,
    /// SSPP_REC_SRC_UNPACK_PATTERN.
    pub unpack: u32,
    /// SSPP_REC_UBWC_STATIC_CTRL, used for compressed buffers.
    pub decoder: u32,
}

impl Packing {
    /// Encode a linear destination. Alpha is written as a constant.
    /// linux: sde_hw_wb_setup_format.
    pub fn write(f: Format) -> Result<Self> {
        let source = Self::calculate(f, Layout::Linear)?;
        let deep = source.format >> 14 & 1;
        let wide = u32::from(f.cpp() == 4);
        Ok(Self {
            format: source.format & !(1 << 8 | 1 << 14) | (wide * (1 << 8 | 1 << 14)) | deep << 21,
            unpack: source.unpack,
            decoder: 0,
        })
    }
    /// Encode a pixel format. Color components are eight or ten bits wide.
    pub fn calculate(f: Format, layout: Layout) -> Result<Self> {
        // The unpack order uses component numbers G=0, B=1, R=2 and A=3
        // starting in the low byte.
        let (bits, unpack, count, deep) = match f {
            Format::Rgb(Rgb::Argb8888 | Rgb::Xrgb8888) => (0xff, 0x0302_0001, 4, false),
            Format::Rgb(Rgb::Abgr8888 | Rgb::Xbgr8888) => (0xff, 0x0301_0002, 4, false),
            Format::Rgb(Rgb::Rgba8888 | Rgb::Rgbx8888) => (0xff, 0x0200_0103, 4, false),
            Format::Rgb(Rgb::Bgra8888 | Rgb::Bgrx8888) => (0xff, 0x0100_0203, 4, false),
            Format::Rgb(Rgb::Rgb565) => (0x16, 0x0001_0002, 3, false),
            Format::Rgb(Rgb::Argb2101010 | Rgb::Xrgb2101010) => (0xff, 0x0302_0001, 4, true),
            Format::Rgb(Rgb::Abgr2101010 | Rgb::Xbgr2101010) => (0xff, 0x0301_0002, 4, true),
            _ => return Err(Error::Unsupported(Unsupported::Format)),
        };
        let tiled = layout == Layout::Ubwc;
        if tiled
            && !matches!(
                f,
                Format::Rgb(Rgb::Abgr8888 | Rgb::Xbgr8888 | Rgb::Abgr2101010 | Rgb::Xbgr2101010)
            )
        {
            return Err(Error::Unsupported(Unsupported::Layout));
        }
        Ok(Self {
            format: bits
                | (u32::from(f.alpha()) << 8)
                | ((f.cpp() - 1) << 9)
                | ((count - 1) << 12)
                | (u32::from(deep) << 14)
                | (1 << 17)
                | (u32::from(tiled) << 31),
            unpack,
            // linux: sde_hw_sspp_setup_ubwc_v1, decoder generation five on.
            decoder: if deep { 1 << 30 } else { 3 << 30 },
        })
    }
}

/// Storage of a compressed buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Footprint {
    /// Pitches in fetch register order.
    pub pitch: [u32; 4],
    /// Contiguous payload length.
    pub total: u32,
}

impl Footprint {
    fn grid(width: u32, height: u32) -> Result<venus::Grid> {
        if !(1..=16383).contains(&width) || !(1..=16383).contains(&height) {
            return Err(BAD);
        }
        let grid = venus::Grid::calculate(venus::Layout::Ubwc(venus::Tile::Rgb32), width, height)
            .map_err(|_| BAD)?;
        if grid.pitch.iter().any(|p| *p > 0xffff) {
            return Err(BAD);
        }
        Ok(grid)
    }
    /// Metadata and tiles of a 32-bit RGB image.
    pub fn calculate(width: u32, height: u32) -> Result<Self> {
        Self::grid(width, height).map(|g| Self {
            pitch: g.pitch,
            total: g.total,
        })
    }
}

/// Validated DMA addresses and pitches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Memory {
    pub addresses: [u32; 4],
    pub strides: [u32; 2],
}

impl Memory {
    /// A compressed buffer is one contiguous segment in plane zero.
    pub(crate) fn calculate(image: &Image, layout: Layout) -> Result<Self> {
        let layer = |e| Error::Invalid(Invalid::Layer(e));
        let last = u64::from(u32::MAX);
        let plane = image.planes[0];
        let (addresses, pitch) = if layout == Layout::Linear {
            image.check_linear(last).map_err(layer)?;
            if plane.pitch > 0xffff {
                return Err(BAD);
            }
            ([plane.data.addr.0 as u32, 0, 0, 0], [plane.pitch, 0, 0, 0])
        } else {
            let grid = Footprint::grid(image.width, image.height)?;
            plane.check(u64::from(grid.total), last).map_err(layer)?;
            let area = hw::Segment::new(plane.data.addr, grid.total);
            (grid.addresses(area).map_err(|_| BAD)?, grid.pitch)
        };
        // linux: sde_hw_sspp_setup_rects_v1 pairs planes 0 and 2, 1 and 3.
        Ok(Self {
            addresses,
            strides: [pitch[0] | (pitch[2] << 16), pitch[1] | (pitch[3] << 16)],
        })
    }
}
