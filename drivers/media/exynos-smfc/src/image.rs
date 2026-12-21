//! Pixel packing, alignment and padded plane storage.
//! linux: exynos/smfc/smfc-v4l2-ioctls.c, smfc_image_formats,
//! __smfc_check_image_size and smfc_calc_crop.

use crate::{Invalid, Result, Sampling, Unsupported, regs as r};
use hw::{Mmio, Segment};

/// Smallest accepted axis, in luma samples.
pub const MIN: u16 = 8;
/// Largest accepted axis, in luma samples.
pub const MAX: u16 = 16368;

/// Image memory formats, before JPEG subsampling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    /// 8-bit luma.
    Gray,
    /// RGB565, red in the most significant five bits.
    Rgb565,
    /// BGR565.
    Bgr565,
    /// RGB byte order.
    Rgb24,
    /// BGR byte order.
    Bgr24,
    /// BGRA byte order.
    Bgra32,
    /// RGBA byte order.
    Rgba32,
    /// Packed 4:2:2, Y0 U Y1 V.
    Yuyv,
    /// Packed 4:2:2, Y0 V Y1 U.
    Yvyu,
    /// Packed 4:2:2, U Y0 V Y1.
    Uyvy,
    /// Packed 4:2:2, V Y0 U Y1.
    Vyuy,
    /// 4:2:0 with UV plane.
    Nv12,
    /// 4:2:0 with VU plane.
    Nv21,
    /// 4:2:2 with UV plane.
    Nv16,
    /// 4:2:2 with VU plane.
    Nv61,
    /// Planar 4:2:0, Y U V.
    Yuv420,
    /// Planar 4:2:0, Y V U.
    Yvu420,
    /// Planar 4:2:2, Y U V.
    Yuv422,
    /// Planar 4:4:4, Y U V.
    Yuv444,
}

struct Spec {
    bits: u32,
    bytes: u8,
    planes: u8,
    h: u8,
    v: u8,
}

impl Format {
    /// Supported packing choices in register table order.
    pub const ALL: [Self; 19] = [
        Self::Gray,
        Self::Rgb565,
        Self::Bgr565,
        Self::Rgb24,
        Self::Bgr24,
        Self::Bgra32,
        Self::Rgba32,
        Self::Yuyv,
        Self::Yvyu,
        Self::Uyvy,
        Self::Vyuy,
        Self::Nv12,
        Self::Nv21,
        Self::Nv16,
        Self::Nv61,
        Self::Yuv420,
        Self::Yvu420,
        Self::Yuv422,
        Self::Yuv444,
    ];

    #[inline]
    const fn spec(self) -> Spec {
        let (bits, bytes, planes, h, v) = match self {
            Self::Gray => (4 << 3, 1, 1, 1, 1),
            Self::Rgb565 => (1 | (4 << 6), 2, 1, 1, 1),
            Self::Bgr565 => (1 | (4 << 6) | (1 << 30), 2, 1, 1, 1),
            Self::Rgb24 => (1 | (6 << 6), 3, 1, 1, 1),
            Self::Bgr24 => (1 | (6 << 6) | (1 << 30), 3, 1, 1, 1),
            Self::Bgra32 => (1 | (5 << 6), 4, 1, 1, 1),
            Self::Rgba32 => (1 | (5 << 6) | (1 << 30), 4, 1, 1, 1),
            Self::Yuyv => (3 | (4 << 12), 2, 1, 2, 1),
            Self::Yvyu => (3 | (4 << 12) | (1 << 28), 2, 1, 2, 1),
            Self::Uyvy => (3 | (4 << 12) | (2 << 28), 2, 1, 2, 1),
            Self::Vyuy => (3 | (4 << 12) | (3 << 28), 2, 1, 2, 1),
            Self::Nv12 => (4 | (4 << 15), 1, 2, 2, 2),
            Self::Nv21 => (4 | (4 << 15) | (1 << 27), 1, 2, 2, 2),
            Self::Nv16 => (3 | (5 << 12), 1, 2, 2, 1),
            Self::Nv61 => (3 | (5 << 12) | (1 << 27), 1, 2, 2, 1),
            Self::Yuv420 => (4 | (5 << 15), 1, 3, 2, 2),
            Self::Yvu420 => (4 | (5 << 15) | (1 << 27), 1, 3, 2, 2),
            Self::Yuv422 => (3 | (6 << 12), 1, 3, 2, 1),
            Self::Yuv444 => (2 | (5 << 9), 1, 3, 1, 1),
        };
        Spec {
            bits,
            bytes,
            planes,
            h,
            v,
        }
    }

    /// Raw image format bits, excluding JPEG sampling.
    #[inline]
    pub const fn bits(self) -> u32 {
        self.spec().bits
    }

    /// Number of separately addressable planes.
    #[inline]
    pub const fn planes(self) -> usize {
        self.spec().planes as usize
    }

    /// Horizontal and vertical alignment in luma samples.
    #[inline]
    pub const fn alignment(self) -> (u8, u8) {
        (self.spec().h, self.spec().v)
    }

    /// Camera handshake supports packed 4:2:2 and two-plane 4:2:0.
    #[inline]
    pub const fn camera(self) -> bool {
        matches!(
            self,
            Self::Yuyv | Self::Yvyu | Self::Uyvy | Self::Vyuy | Self::Nv12 | Self::Nv21
        )
    }

    /// Native camera sampling and minimum encoder decimation.
    #[inline]
    pub const fn sampling(self) -> Sampling {
        match self {
            Self::Gray => Sampling::Gray,
            Self::Nv12 | Self::Nv21 | Self::Yuv420 | Self::Yvu420 => Sampling::Y420,
            Self::Yuyv
            | Self::Yvyu
            | Self::Uyvy
            | Self::Vyuy
            | Self::Nv16
            | Self::Nv61
            | Self::Yuv422 => Sampling::Y422,
            _ => Sampling::Y444,
        }
    }

    /// Verify that compression requires no chroma upsampling. Gray
    /// compression needs the gray DHT configuration and input format.
    #[inline]
    pub fn check_sampling(self, requested: Sampling) -> Result<()> {
        let (x, y) = requested.factors();
        let (h, v) = self.alignment();
        if (self == Self::Gray) != (requested == Sampling::Gray) || x < h || y < v {
            return Err(Unsupported::Sampling.into());
        }
        Ok(())
    }

    fn check_rect(self, r: Rect) -> Result<()> {
        let s = self.spec();
        if !(MIN..=MAX).contains(&r.width)
            || !(MIN..=MAX).contains(&r.height)
            || !r.left.is_multiple_of(u16::from(s.h))
            || !r.width.is_multiple_of(u16::from(s.h))
            || !r.top.is_multiple_of(u16::from(s.v))
            || !r.height.is_multiple_of(u16::from(s.v))
        {
            return Err(Invalid::Geometry.into());
        }
        Ok(())
    }

    // Widths and horizontal offsets are bytes. Heights are plane rows.
    fn units(self, i: usize) -> (u32, u32, u32) {
        let s = self.spec();
        if i == 0 {
            (1, 1, u32::from(s.bytes))
        } else {
            (
                u32::from(s.h),
                u32::from(s.v),
                if s.planes == 2 { 2 } else { 1 },
            )
        }
    }

    /// Active bytes per row and row count for one plane.
    pub fn dimensions(self, width: u16, height: u16, plane: usize) -> Result<(u32, u32)> {
        self.check_rect(Rect::full(width, height))?;
        if plane >= self.planes() {
            return Err(Invalid::Geometry.into());
        }
        let (h, v, bytes) = self.units(plane);
        Ok((u32::from(width) / h * bytes, u32::from(height) / v))
    }
}

/// JPEG sampling selector within the image format word.
#[inline]
pub const fn sampling_bits(s: Sampling) -> u32 {
    let index = match s {
        Sampling::Gray => 0,
        Sampling::Y444 => 1,
        Sampling::Y422 => 2,
        Sampling::Y420 => 3,
        Sampling::Y422V => 4,
        Sampling::Y411 => 5,
    };
    index << 24
}

/// Cropped region in luma coordinates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rect {
    /// First sample.
    pub left: u16,
    /// First row.
    pub top: u16,
    /// Visible width.
    pub width: u16,
    /// Visible height.
    pub height: u16,
}

impl Rect {
    /// Region starting at the origin.
    pub const fn full(width: u16, height: u16) -> Self {
        Self {
            left: 0,
            top: 0,
            width,
            height,
        }
    }
}

/// A plane in a contiguous IOVA arena.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Plane {
    /// Byte offset in the arena.
    pub offset: u32,
    /// Byte distance between adjacent rows.
    pub stride: u32,
}

/// The raw image, before selecting a crop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Image {
    /// Image memory packing.
    pub format: Format,
    /// Uncropped width.
    pub width: u16,
    /// Uncropped height.
    pub height: u16,
    /// Active planes in hardware order, unused entries zero.
    pub planes: [Plane; 3],
}

/// Validated per-plane register values.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Address {
    /// Start of the uncropped plane in the IOVA arena.
    pub offset: u32,
    /// First active sample relative to the plane base (PO).
    pub initial: u32,
    /// Bytes to skip after one cropped row (SO).
    pub skip: u32,
    /// Number of active bytes per cropped row.
    pub row: u32,
    /// Number of active rows.
    pub rows: u32,
    /// Span of the full padded plane in bytes.
    pub span: u32,
}

impl Image {
    /// Adjacent, unpadded planes in one arena.
    pub fn packed(format: Format, width: u16, height: u16, offset: u32) -> Result<Self> {
        let mut planes = [Plane::default(); 3];
        let mut at = offset;
        for (i, p) in planes[..format.planes()].iter_mut().enumerate() {
            let (stride, rows) = format.dimensions(width, height, i)?;
            *p = Plane { offset: at, stride };
            at = at.checked_add(stride * rows).ok_or(Invalid::Buffer)?;
        }
        Ok(Self {
            format,
            width,
            height,
            planes,
        })
    }

    /// Crop covering every active sample.
    #[inline]
    pub const fn full(self) -> Rect {
        Rect::full(self.width, self.height)
    }

    /// Preflight crop alignment, stride, plane independence and capacity.
    /// Padding contributes to the first-row offset and every row step.
    pub fn addresses(&self, crop: Rect, capacity: u32) -> Result<[Address; 3]> {
        self.format.check_rect(crop)?;
        if crop
            .left
            .checked_add(crop.width)
            .is_none_or(|x| x > self.width)
            || crop
                .top
                .checked_add(crop.height)
                .is_none_or(|y| y > self.height)
        {
            return Err(Invalid::Geometry.into());
        }
        let mut addresses = [Address::default(); 3];
        let n = self.format.planes();
        for (i, p) in self.planes[..n].iter().enumerate() {
            let (full, lines) = self.format.dimensions(self.width, self.height, i)?;
            let (row, rows) = self.format.dimensions(crop.width, crop.height, i)?;
            let (h, v, b) = self.format.units(i);
            if p.stride < full || p.stride - full > 255 {
                return Err(Invalid::Geometry.into());
            }
            // At most (4*16368+255)*16368 bytes per plane.
            let span = p.stride * lines;
            let end = p.offset.checked_add(span).ok_or(Invalid::Buffer)?;
            if end > capacity {
                return Err(Invalid::Buffer.into());
            }
            if addresses[..i]
                .iter()
                .any(|a| p.offset < a.offset + a.span && a.offset < end)
            {
                return Err(Invalid::Overlap.into());
            }
            let initial = u32::from(crop.top) / v * p.stride + u32::from(crop.left) / h * b;
            addresses[i] = Address {
                offset: p.offset,
                initial,
                skip: p.stride - row,
                row,
                rows,
                span,
            };
        }
        if self.planes[n..].iter().any(|p| *p != Plane::default()) {
            return Err(Invalid::Geometry.into());
        }
        Ok(addresses)
    }
}

#[derive(Clone, Copy)]
pub(crate) struct Raw {
    pub(crate) arena: Segment,
    pub(crate) rect: Rect,
    pub(crate) fmt: u32,
    pub(crate) addr: [Address; 3],
}

impl Raw {
    pub(crate) fn new(arena: Segment, i: Image, rect: Rect, s: Sampling) -> Result<Self> {
        Ok(Self {
            arena,
            rect,
            fmt: i.format.bits() | sampling_bits(s),
            addr: i.addresses(rect, arena.len)?,
        })
    }

    // linux: smfc_hwconfigure_image and smfc_hwconfigure_2nd_image.
    pub(crate) fn program(&self, m: &impl Mmio, second: bool) {
        let (size, base, po, so, fmt) = if second {
            (
                r::SEC_IMAGE_SIZE,
                r::SEC_IMAGE_BASE,
                r::SEC_IMAGE_PO_PLANE,
                r::SEC_IMAGE_SO_PLANE,
                r::SEC_IMAGE_FORMAT,
            )
        } else {
            (
                r::MAIN_IMAGE_SIZE,
                r::MAIN_IMAGE_BASE,
                r::MAIN_IMAGE_PO_PLANE,
                r::MAIN_IMAGE_SO_PLANE,
                r::MAIN_IMAGE_FORMAT,
            )
        };
        m.write(
            size,
            u32::from(self.rect.width) | u32::from(self.rect.height) << 16,
        );
        for (i, p) in self.addr.iter().enumerate() {
            if p.span != 0 {
                m.write(base.at(i, 12), self.arena.addr.0 as u32 + p.offset);
                m.write(po.at(i, 12), p.initial);
                m.write(so.at(i, 12), p.skip);
            }
        }
        m.write(fmt, self.fmt);
    }
}
