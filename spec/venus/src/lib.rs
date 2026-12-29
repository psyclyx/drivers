//! # halos-venus
//!
//! Qualcomm linear, tiled and UBWC picture memory layouts. Formulas
//! follow Linux `vidc/media/msm_media_info.h` (the `VENUS_*` helpers)
//! and `sde_rotator_util.c` (`sde_mdp_get_a5x_plane_size`).
//!
//! ## Layers
//!
//! [`Layout`] describes the memory format. [`Grid`] sizes pitch, rows
//! and offsets. [`Surface`] accounts for interlaced fields and the
//! larger allocation a decoder can require for either field layout.
//!
//! ## Who owns what
//!
//! All results are value types. The caller supplies the DMA segment and
//! decides where it may be mapped. Compression and decompression are
//! performed by hardware.
//!
//! ## Lifecycle
//!
//! Plan the surface before allocating. Then validate each DMA mapping
//! with [`Grid::addresses`] or [`Surface::addresses`].
//!
//! ## Wiring it into a kernel
//!
//! Pass hardware plane addresses in slot order. In a contiguous UBWC
//! allocation metadata precedes the matching data plane. Check any
//! additional device-specific constraints, including even YUV sizes,
//! narrower stride fields and supported tile generations.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hw::Segment;
#[cfg(kani)]
mod proofs;

/// Diagnostic name.
pub const DEVICE: &str = "venus";

/// Tile geometry independent of component ordering.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tile {
    /// 8-bit semiplanar 4:2:0.
    Nv12,
    /// 10-bit semiplanar 4:2:0 in 16-bit words.
    P010,
    /// Three packed 10-bit samples per dword.
    Tp10,
    /// Two-byte RGB.
    Rgb565,
    /// Four-byte RGB including 10:10:10:2.
    Rgb32,
}
/// Storage format for one picture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// NV12 or NV21 with a 128-byte stride multiple.
    Nv12,
    /// Wide alignment, including the VIDC default NV12 and NV21.
    Nv12Wide,
    /// P010 linear.
    P010,
    /// Four-byte RGB linear.
    Rgba,
    /// Tile data without compression metadata.
    Tiled(Tile),
    /// Tile data with UBWC metadata.
    Ubwc(Tile),
}
/// Failure to size or map a picture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Width or height outside 1 through 16384.
    Dimensions,
    /// Field-separated layout unavailable at the requested format or size.
    Fields,
    /// Unaligned, short or out-of-aperture DMA mapping.
    Mapping,
}
/// Result of a geometry or mapping calculation.
pub type Result<T> = core::result::Result<T, Error>;

/// One field or frame. Hardware slots are luma or RGB, chroma,
/// luma or RGB metadata, chroma metadata. Missing slots are zero.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct Grid {
    /// Strides in bytes.
    pub pitch: [u32; 4],
    /// Number of allocated rows per slot.
    pub rows: [u32; 4],
    /// Size of each plane including plane padding.
    pub bytes: [u32; 4],
    /// Byte offset of each plane in the allocation.
    pub offsets: [u32; 4],
    /// Total size in bytes including final page padding.
    pub total: u32,
}
/// Frame geometry and allocation size for firmware that can switch
/// between progressive and interlaced storage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct Surface {
    /// Active field or progressive picture layout.
    pub grid: Grid,
    /// Number of consecutive copies of the grid, one per field.
    pub fields: u8,
    /// Allocation including the alternative field organization.
    pub allocation: u32,
}
impl Layout {
    /// True for UBWC with separate metadata.
    pub const fn compressed(self) -> bool {
        matches!(self, Self::Ubwc(_))
    }
    /// True for two-plane YUV, with or without metadata.
    pub const fn yuv(self) -> bool {
        !matches!(
            self,
            Self::Rgba
                | Self::Tiled(Tile::Rgb565 | Tile::Rgb32)
                | Self::Ubwc(Tile::Rgb565 | Tile::Rgb32)
        )
    }
    /// NV12 UBWC interlace envelope in the Venus media header.
    pub const fn can_interlace(self, width: u32, height: u32) -> bool {
        matches!(self, Self::Ubwc(Tile::Nv12))
            && width != 0
            && height != 0
            && width <= 1920
            && height <= 1920
            && width * height / 256 <= 8160
    }
    /// Pitch, luma and chroma row granularity, metadata tile shape.
    fn geometry(self, width: u32) -> (u32, u32, u32, u32, u32) {
        match self {
            Self::Nv12 => (width.next_multiple_of(128), 32, 16, 0, 0),
            Self::Nv12Wide => (width.next_multiple_of(512), 512, 256, 0, 0),
            Self::P010 => ((width * 2).next_multiple_of(256), 32, 16, 0, 0),
            Self::Rgba => ((width * 4).next_multiple_of(128), 32, 0, 0, 0),
            Self::Tiled(t) | Self::Ubwc(t) => match t {
                Tile::Nv12 => (width.next_multiple_of(128), 32, 32, 32, 8),
                Tile::P010 => ((width * 2).next_multiple_of(256), 16, 16, 32, 4),
                Tile::Tp10 => (width.div_ceil(192) * 256, 16, 16, 48, 4),
                Tile::Rgb565 => ((width * 2).next_multiple_of(256), 16, 0, 16, 4),
                Tile::Rgb32 => ((width * 4).next_multiple_of(256), 16, 0, 16, 4),
            },
        }
    }
}
impl Grid {
    /// Plan a single progressive frame or an individual field.
    #[inline]
    pub fn calculate(layout: Layout, width: u32, height: u32) -> Result<Self> {
        if !(1..=16384).contains(&width) || !(1..=16384).contains(&height) {
            return Err(Error::Dimensions);
        }
        let (stride, y_align, uv_align, tile_w, tile_h) = layout.geometry(width);
        let mut pitch = [0; 4];
        let mut rows = [0; 4];
        let mut bytes = [0; 4];
        let mut offsets = [0; 4];
        let tiled = matches!(layout, Layout::Tiled(_) | Layout::Ubwc(_));
        let mut total = 0;
        for (i, align) in [y_align, uv_align].into_iter().enumerate() {
            if align == 0 {
                continue;
            }
            let h = if i == 0 { height } else { height.div_ceil(2) };
            // Hardware indexes data first but memory has metadata first.
            if layout.compressed() {
                pitch[i + 2] = width.div_ceil(tile_w).next_multiple_of(64);
                rows[i + 2] = h.div_ceil(tile_h).next_multiple_of(16);
                bytes[i + 2] = (pitch[i + 2] * rows[i + 2]).next_multiple_of(4096);
                offsets[i + 2] = total;
                total += bytes[i + 2];
            }
            pitch[i] = stride;
            rows[i] = h.next_multiple_of(align);
            let n = pitch[i] * rows[i];
            bytes[i] = if tiled { n.next_multiple_of(4096) } else { n };
            offsets[i] = total;
            total += bytes[i];
        }
        Ok(Self {
            pitch,
            rows,
            bytes,
            offsets,
            total: total.next_multiple_of(4096),
        })
    }

    /// Derive hardware addresses in a contiguous page-aligned 32-bit mapping.
    pub fn addresses(&self, mapping: Segment) -> Result<[u32; 4]> {
        let base = base(mapping, self.total)?;
        let mut out = [0; 4];
        for (i, address) in out.iter_mut().enumerate() {
            if self.bytes[i] != 0 {
                if self.offsets[i] >= self.total || self.bytes[i] > self.total - self.offsets[i] {
                    return Err(Error::Mapping);
                }
                *address = base + self.offsets[i];
            }
        }
        Ok(out)
    }
}
impl Surface {
    /// Size both organizations and select the active layout. When
    /// allocating a decoder destination, use [`Self::allocation`] even
    /// if the stream currently reports a progressive picture.
    pub fn calculate(layout: Layout, width: u32, height: u32, interlaced: bool) -> Result<Self> {
        let frame = Grid::calculate(layout, width, height)?;
        let field = if layout.can_interlace(width, height) {
            Some(Grid::calculate(layout, width, height.div_ceil(2))?)
        } else {
            None
        };
        let allocation = field.map_or(frame.total, |f| frame.total.max(f.total * 2));
        let grid = if interlaced {
            field.ok_or(Error::Fields)?
        } else {
            frame
        };
        Ok(Self {
            grid,
            fields: if interlaced { 2 } else { 1 },
            allocation,
        })
    }
    /// Active bytes, including plane padding.
    pub const fn used(&self) -> u32 {
        self.grid.total.saturating_mul(self.fields as u32)
    }

    /// Map one active field in a full decoder allocation. Progressive
    /// pictures use field zero.
    pub fn addresses(&self, mapping: Segment, field: u8) -> Result<[u32; 4]> {
        base(mapping, self.allocation)?;
        if field >= self.fields {
            return Err(Error::Fields);
        }
        let offset = self
            .grid
            .total
            .checked_mul(u32::from(field))
            .ok_or(Error::Mapping)?;
        if offset >= self.allocation || self.grid.total > self.allocation - offset {
            return Err(Error::Mapping);
        }
        self.grid.addresses(Segment::new(
            hw::BusAddr(mapping.addr.0 + u64::from(offset)),
            self.grid.total,
        ))
    }
}
fn base(mapping: Segment, bytes: u32) -> Result<u32> {
    if bytes == 0
        || mapping.len < bytes
        || !mapping.addr.is_aligned(4096)
        || mapping.addr.0 > u64::from(u32::MAX)
        || mapping.end() > 1u64 << 32
    {
        return Err(Error::Mapping);
    }
    Ok(mapping.addr.0 as u32)
}
