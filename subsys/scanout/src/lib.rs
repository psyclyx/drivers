//! Common inputs to display DMA engines and compositors.
//!
//! ## Layers
//!
//! [Image] and [Plane] describe memory. [Layer] pairs a crop with a
//! destination on screen. [Blend] describes how a mixer consumes alpha.
//! Rectangles are half-open as in Linux `drm_rect`.
//!
//! ## Who owns what
//!
//! Supply contiguous device-visible [Segment]s, one per memory plane.
//! The caller keeps them mapped until the display engine retires the frame.
//! For noncoherent memory [Plane::prepare] and [Plane::complete] handle
//! cache ownership at the edge of the caller's allocator.
//!
//! ## Wiring it into a kernel
//!
//! Build a packed [Image::rgb] from a framebuffer or supply the plane
//! offsets and pitches from a multi-planar framebuffer. A driver validates
//! the layer, layout and chip limits before programming any registers.
//! Tiled and compressed storage is checked by the relevant hardware driver.
#![no_std]
#![forbid(unsafe_code)]
pub use fb::Rect;
use hw::{BusAddr, DmaBuffer, Segment};
#[cfg(kani)]
mod proofs;
/// Invalid scanout request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Invalid {
    /// A size is zero or outside rectangle coordinates.
    Extent,
    /// The source crop or destination is empty or outside its bounds.
    Bounds,
    /// Subsampled components would straddle an edge.
    Chroma,
    /// A row crosses the row stride.
    Pitch,
    /// The required bytes exceed the mapped segment.
    Mapping,
    /// The bus address would wrap or exceed the address mask.
    Address,
    /// The requested scale is outside the allowed interval.
    Scale,
}

/// Pixel order in memory, using DRM fourcc names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// Packed framebuffer.
    Rgb(fb::Format),
    /// Red in bits 31 to 22, alpha in bits 1 to 0.
    Rgba1010102,
    /// Blue in bits 31 to 22, alpha in bits 1 to 0.
    Bgra1010102,
    /// Four half floats with alpha most significant.
    Argb16161616f,
    /// Reversed red and blue half floats.
    Abgr16161616f,
    /// Luma and interleaved CbCr, 4:2:0.
    Nv12,
    /// Luma and interleaved CrCb, 4:2:0.
    Nv21,
    /// Luma and interleaved CbCr, 4:2:2.
    Nv16,
    /// Luma and interleaved CrCb, 4:2:2.
    Nv61,
    /// Left-aligned 10-bit Y and CbCr in 16-bit words, 4:2:0.
    P010,
    /// Interleaved Y0 Cb Y1 Cr.
    Yuyv,
    /// Interleaved Cb Y0 Cr Y1.
    Uyvy,
    /// Separate Y, Cb and Cr planes, 4:2:0.
    Yuv420,
    /// Separate Y, Cr and Cb planes, 4:2:0.
    Yvu420,
}

impl Format {
    /// Number of adjacent pixels sharing a chroma sample on each axis.
    #[must_use]
    pub const fn subsampling(self) -> (u32, u32) {
        match self {
            Self::Nv12 | Self::Nv21 | Self::P010 | Self::Yuv420 | Self::Yvu420 => (2, 2),
            Self::Nv16 | Self::Nv61 | Self::Yuyv | Self::Uyvy => (2, 1),
            _ => (1, 1),
        }
    }
    /// Whether to use a YUV color conversion matrix.
    #[must_use]
    pub const fn yuv(self) -> bool {
        self.subsampling().0 != 1
    }
    /// Per-pixel alpha is defined by the producer.
    #[must_use]
    pub const fn alpha(self) -> bool {
        match self {
            Self::Rgb(f) => f.info().has_alpha,
            Self::Rgba1010102 | Self::Bgra1010102 | Self::Argb16161616f | Self::Abgr16161616f => {
                true
            }
            _ => false,
        }
    }
    /// Bytes for a single pixel of the first linear plane.
    #[must_use]
    pub const fn cpp(self) -> u32 {
        match self {
            Self::Rgb(f) => f.cpp() as u32,
            Self::Rgba1010102 | Self::Bgra1010102 => 4,
            Self::Argb16161616f | Self::Abgr16161616f => 8,
            Self::Yuyv | Self::Uyvy | Self::P010 => 2,
            _ => 1,
        }
    }
    /// Number of memory planes for uncompressed linear storage.
    #[must_use]
    pub const fn planes(self) -> usize {
        match self {
            Self::Yuv420 | Self::Yvu420 => 3,
            Self::Nv12 | Self::Nv21 | Self::Nv16 | Self::Nv61 | Self::P010 => 2,
            _ => 1,
        }
    }
}
/// Contiguous mapping for a component or group of components.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plane {
    /// Device-visible range.
    pub data: Segment,
    /// Bytes between row starts.
    pub pitch: u32,
}

impl Plane {
    /// Unused plane.
    pub const EMPTY: Self = Self {
        data: Segment::new(BusAddr(0), 0),
        pitch: 0,
    };
    /// Bind a mapping with a byte stride.
    #[must_use]
    pub const fn new(data: Segment, pitch: u32) -> Self {
        Self { data, pitch }
    }
    /// Synchronize an allocator's mapping for device access.
    pub fn prepare(
        d: &impl DmaBuffer,
        offset: usize,
        len: u32,
        pitch: u32,
    ) -> Result<Self, Invalid> {
        if len == 0 || offset.checked_add(len as usize).is_none_or(|n| n > d.len()) {
            return Err(Invalid::Mapping);
        }
        let addr = d
            .bus_addr()
            .0
            .checked_add(offset as u64)
            .ok_or(Invalid::Address)?;
        let plane = Self::new(Segment::new(BusAddr(addr), len), pitch);
        plane.check(u64::from(len), u64::MAX)?;
        d.sync_for_device(offset, len as usize);
        Ok(plane)
    }
    /// Return this range to the CPU after the driver's writeback completion fence.
    pub fn complete(&self, d: &impl DmaBuffer) -> Result<(), Invalid> {
        let off = self
            .data
            .addr
            .0
            .checked_sub(d.bus_addr().0)
            .and_then(|v| usize::try_from(v).ok())
            .ok_or(Invalid::Mapping)?;
        if self.data.is_empty()
            || off
                .checked_add(self.data.len as usize)
                .is_none_or(|n| n > d.len())
        {
            return Err(Invalid::Mapping);
        }
        self.check(u64::from(self.data.len), u64::MAX)?;
        d.sync_for_cpu(off, self.data.len as usize);
        Ok(())
    }
    /// Verify a contiguous footprint including padding, through its last byte.
    #[inline]
    pub const fn check(&self, bytes: u64, last: u64) -> Result<(), Invalid> {
        if bytes == 0 || bytes > self.data.len as u64 {
            return Err(Invalid::Mapping);
        }
        if bytes - 1 > last || self.data.addr.0 > last - (bytes - 1) {
            return Err(Invalid::Address);
        }
        Ok(())
    }
    /// Validate pitch, full padded row extent and addressability.
    #[inline]
    pub fn rows(&self, width_bytes: u64, rows: u32, last: u64) -> Result<(), Invalid> {
        if width_bytes == 0 || rows == 0 {
            return Err(Invalid::Extent);
        }
        if width_bytes > u64::from(self.pitch) {
            return Err(Invalid::Pitch);
        }
        self.check(u64::from(self.pitch) * u64::from(rows), last)
    }
}
/// Framebuffer geometry and DMA mappings in logical plane order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Image {
    /// Visible pixels per line before cropping.
    pub width: u32,
    /// Lines before cropping.
    pub height: u32,
    /// Component order.
    pub format: Format,
    /// Color components followed by any layout-specific auxiliary planes.
    pub planes: [Plane; 4],
}

impl Image {
    /// Packed framebuffer including any end-of-line padding.
    #[must_use]
    pub const fn rgb(geometry: fb::Geometry, data: Segment) -> Self {
        Self {
            width: geometry.width(),
            height: geometry.height(),
            format: Format::Rgb(geometry.format()),
            planes: [
                Plane::new(data, geometry.stride()),
                Plane::EMPTY,
                Plane::EMPTY,
                Plane::EMPTY,
            ],
        }
    }
    /// Bounds in uncropped pixel coordinates.
    #[must_use]
    pub const fn bounds(&self) -> Rect {
        Rect::from_size(self.width, self.height)
    }
    /// Validate geometry independently of tiling or compression.
    pub fn check_crop(&self, crop: Rect) -> Result<(), Invalid> {
        if self.width == 0
            || self.height == 0
            || self.width > i32::MAX as u32
            || self.height > i32::MAX as u32
        {
            return Err(Invalid::Extent);
        }
        if crop.intersect(&self.bounds()) != Some(crop) {
            return Err(Invalid::Bounds);
        }
        let (x, y) = self.format.subsampling();
        if !(self.width | crop.x1.cast_unsigned() | crop.x2.cast_unsigned()).is_multiple_of(x)
            || !(self.height | crop.y1.cast_unsigned() | crop.y2.cast_unsigned()).is_multiple_of(y)
        {
            return Err(Invalid::Chroma);
        }
        Ok(())
    }
    /// Validate each pitched linear memory plane, including chroma planes.
    pub fn check_linear(&self, last: u64) -> Result<(), Invalid> {
        self.check_crop(self.bounds())?;
        let bytes = u64::from(self.format.cpp()) * u64::from(self.width);
        self.planes[0].rows(bytes, self.height, last)?;
        let count = self.format.planes();
        let (x, y) = self.format.subsampling();
        for plane in &self.planes[1..count] {
            plane.rows(
                if count == 3 {
                    bytes / u64::from(x)
                } else {
                    bytes
                },
                self.height / y,
                last,
            )?;
        }
        Ok(())
    }
}
/// YUV conversion standard.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Matrix {
    /// Standard definition.
    Bt601,
    /// High definition.
    Bt709,
    /// Ultra high definition.
    Bt2020,
    /// Digital cinema.
    DciP3,
}

/// Quantization range.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Range {
    /// Studio levels.
    Limited,
    /// Full swing.
    Full,
}

/// Per-pixel alpha interpretation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Alpha {
    /// Ignore per-pixel alpha.
    Opaque,
    /// Color components already multiplied by pixel alpha.
    Premultiplied,
    /// Straight color components.
    Coverage,
}

/// Porter-Duff source over destination.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Blend {
    /// Pixel convention.
    pub alpha: Alpha,
    /// Global alpha from zero through 255.
    pub opacity: u8,
}

impl Blend {
    /// Completely replace the destination.
    pub const OPAQUE: Self = Self {
        alpha: Alpha::Opaque,
        opacity: 255,
    };
}
/// DRM source reflections followed by a quarter turn counterclockwise.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transform {
    /// Reverse column order.
    pub reflect_x: bool,
    /// Reverse row order.
    pub reflect_y: bool,
    /// Rotate 90 degrees.
    pub rotate: bool,
}

impl Transform {
    /// Identity mapping.
    pub const IDENTITY: Self = Self {
        reflect_x: false,
        reflect_y: false,
        rotate: false,
    };
    /// Size presented to the scaler.
    #[must_use]
    pub const fn size(self, crop: Rect) -> (u32, u32) {
        if self.rotate {
            (crop.height(), crop.width())
        } else {
            (crop.width(), crop.height())
        }
    }
}
/// One display plane before blending.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layer {
    /// Mapped source image.
    pub image: Image,
    /// Crop in memory coordinates.
    pub src: Rect,
    /// Destination in mixer coordinates.
    pub dst: Rect,
    /// Applied after cropping.
    pub transform: Transform,
    /// YUV conversion.
    pub matrix: Matrix,
    /// YUV input range.
    pub range: Range,
}

impl Layer {
    /// One-to-one scanout from the full image at the origin.
    #[must_use]
    pub const fn full(image: Image) -> Self {
        Self {
            image,
            src: image.bounds(),
            dst: image.bounds(),
            transform: Transform::IDENTITY,
            matrix: Matrix::Bt601,
            range: Range::Limited,
        }
    }
    /// Validate both rectangles and the horizontal and vertical scale limits.
    /// A limit of one disallows scaling in that direction.
    pub fn check(&self, screen: Rect, up: u32, down: u32) -> Result<(), Invalid> {
        self.image.check_crop(self.src)?;
        if self.dst.x1 < 0 || self.dst.y1 < 0 || self.dst.intersect(&screen) != Some(self.dst) {
            return Err(Invalid::Bounds);
        }
        let (w, h) = self.transform.size(self.src);
        for (s, d) in [(w, self.dst.width()), (h, self.dst.height())] {
            if s > d.saturating_mul(down) || d > s.saturating_mul(up) {
                return Err(Invalid::Scale);
            }
        }
        Ok(())
    }
}
