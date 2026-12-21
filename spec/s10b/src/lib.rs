//! Samsung split 8+2 storage for semiplanar ten-bit images.
//!
//! ## Layers
//!
//! [Layout] computes aligned line pitches and per-plane sizes from
//! `videodev2_exynos_media.h`. [Plane::regions] resolves a component's
//! two spans in an existing mapping. No memory is read or written.
//!
//! ## Ownership
//!
//! The caller selects a 4:2:0 or 4:2:2 layout and the allocation
//! convention. The embedding still owns mapping lifetimes. Each engine
//! applies its own sampling and address limits and register order.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hw::Segment;

/// Diagnostic name.
pub const DEVICE: &str = "s10b";
/// Rejected geometry or mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Empty image.
    Empty,
    /// Pitch, extent or component exceeds 32-bit storage.
    Overflow,
    /// Truncated or wrapping DMA allocation.
    Mapping,
}
/// Checked storage result.
pub type Result<T> = core::result::Result<T, Error>;
/// Chroma sampling. The component order does not affect the sizes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sampling {
    /// Half-height interleaved chroma.
    Yuv420,
    /// Full-height interleaved chroma.
    Yuv422,
}
/// Allocation and padding convention.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Packing {
    /// NV12N-style contiguous Y and UV. The low-bit guard is 64 bytes.
    Single,
    /// NV12M or NV16M. Each subplane has a 256-byte guard.
    Separate,
}
/// High and low storage for one component, including guard bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plane {
    /// Main, eight-bit byte count.
    pub high: u32,
    /// Low two-bit byte count.
    pub low: u32,
}
impl Plane {
    #[inline]
    fn new(stride: u32, auxiliary: u32, rows: u32, packing: Packing) -> Result<Self> {
        let guarded = |line: u32, guard: u32| {
            line.checked_mul(rows)
                .and_then(|bytes| bytes.checked_add(guard))
                .ok_or(Error::Overflow)
        };
        let high = guarded(stride, 256)?;
        let low = guarded(
            auxiliary,
            match packing {
                Packing::Single => 64,
                Packing::Separate => 256,
            },
        )?;
        high.checked_add(low).ok_or(Error::Overflow)?;
        Ok(Self { high, low })
    }
    /// Bytes in both spans.
    #[inline]
    pub fn bytes(self) -> Result<u32> {
        self.high.checked_add(self.low).ok_or(Error::Overflow)
    }
    /// Resolve the two spans, with the low two bits following the main
    /// plane's guard. Excess mapping bytes remain outside both spans.
    #[inline]
    pub fn regions(self, area: Segment) -> Result<[Segment; 2]> {
        let bytes = self.bytes()?;
        if self.high == 0
            || self.low == 0
            || bytes > area.len
            || area.addr.0.checked_add(u64::from(bytes)).is_none()
        {
            return Err(Error::Mapping);
        }
        Ok([
            Segment::new(area.addr, self.high),
            Segment::new(area.addr.offset(u64::from(self.high)), self.low),
        ])
    }
}
/// Storage geometry shared by both components.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// High eight-bit bytes per row, aligned to 64.
    pub stride: u32,
    /// Low-bit bytes per row, aligned to 16.
    pub auxiliary: u32,
    /// Luma and interleaved chroma, in that order.
    pub planes: [Plane; 2],
}
impl Layout {
    /// Round the height before chroma subsampling. Round incomplete
    /// four-pixel groups up before aligning the low-bit stride, as in
    /// `S10B_2B_STRIDE`, so partial rows retain their last samples.
    #[inline]
    pub fn new(width: u32, height: u32, sampling: Sampling, packing: Packing) -> Result<Self> {
        if width == 0 || height == 0 {
            return Err(Error::Empty);
        }
        let stride = width.checked_next_multiple_of(64).ok_or(Error::Overflow)?;
        let auxiliary = width.div_ceil(4).next_multiple_of(16);
        let rows = height.checked_next_multiple_of(16).ok_or(Error::Overflow)?;
        let chroma = if sampling == Sampling::Yuv420 {
            rows / 2
        } else {
            rows
        };
        let y = Plane::new(stride, auxiliary, rows, packing)?;
        let c = Plane::new(stride, auxiliary, chroma, packing)?;
        let layout = Self {
            stride,
            auxiliary,
            planes: [y, c],
        };
        if packing == Packing::Single {
            layout.bytes()?;
        }
        Ok(layout)
    }
    /// Total storage when both components are placed contiguously.
    #[inline]
    pub fn bytes(self) -> Result<u32> {
        self.planes[0]
            .bytes()?
            .checked_add(self.planes[1].bytes()?)
            .ok_or(Error::Overflow)
    }

    /// Contiguous allocation in device address order Y, UV, Y low, UV low.
    pub fn packed(self, area: Segment) -> Result<[Segment; 4]> {
        let bytes = self.bytes()?;
        if bytes > area.len || area.addr.0.checked_add(u64::from(bytes)).is_none() {
            return Err(Error::Mapping);
        }
        let [y, y_low] = self.planes[0].regions(area)?;
        let split = self.planes[0].bytes()?;
        let uv_area = Segment::new(area.addr.offset(u64::from(split)), area.len - split);
        let [uv, uv_low] = self.planes[1].regions(uv_area)?;
        Ok([y, uv, y_low, uv_low])
    }
}
#[cfg(kani)]
mod proofs;
