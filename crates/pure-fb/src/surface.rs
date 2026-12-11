//! A linear framebuffer: its [`Geometry`] (validated once) and the byte
//! buffer it describes ([`Surface`] to draw, [`SurfaceRef`] to read).
//!
//! The geometry is what `struct drm_framebuffer` (`width`, `height`,
//! `pitches[0]`, `format`) and `fb_fix_screeninfo.line_length` carry. Its
//! one invariant, checked in [`Geometry::new`], makes every later access
//! safe to compute: `height * stride` fits a slice, and the stride holds a
//! line of `width` pixels, so pixel `(x, y)` with `x < width`, `y < height`
//! occupies bytes `offset(x, y) .. offset(x, y) + cpp`, all below
//! [`Geometry::size`] (`proofs::geometry_offsets_in_bounds`).

use crate::error::Invalid;
use crate::format::Format;
use crate::pixel::{load, store};
use crate::rect::Rect;

/// Width, height, stride and format of a linear framebuffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    width: u32,
    height: u32,
    stride: u32,
    format: Format,
}

/// The largest buffer a slice can describe (`isize::MAX`).
const MAX_BYTES: u64 = isize::MAX as u64;

impl Geometry {
    /// Validate a description: nonzero size, a stride of at least
    /// `drm_format_info_min_pitch(format, width)`, and `height * stride`
    /// addressable.
    pub const fn new(
        width: u32,
        height: u32,
        stride: u32,
        format: Format,
    ) -> Result<Self, Invalid> {
        if width == 0 || height == 0 {
            return Err(Invalid::ZeroSize);
        }
        let need = format.min_pitch(width);
        if need > stride as u64 {
            return Err(Invalid::Pitch { need, have: stride });
        }
        let size = height as u64 * stride as u64;
        if size > MAX_BYTES || size > usize::MAX as u64 {
            return Err(Invalid::TooLarge);
        }
        Ok(Self {
            width,
            height,
            stride,
            format,
        })
    }

    /// [`new`](Self::new) with the tightest stride.
    pub const fn packed(width: u32, height: u32, format: Format) -> Result<Self, Invalid> {
        let pitch = format.min_pitch(width);
        if pitch > u32::MAX as u64 {
            return Err(Invalid::TooLarge);
        }
        Self::new(width, height, pitch as u32, format)
    }

    /// Pixels per line.
    #[inline]
    #[must_use]
    pub const fn width(&self) -> u32 {
        self.width
    }
    /// Lines.
    #[inline]
    #[must_use]
    pub const fn height(&self) -> u32 {
        self.height
    }
    /// Bytes from one line to the next (`pitches[0]`, `line_length`).
    #[inline]
    #[must_use]
    pub const fn stride(&self) -> u32 {
        self.stride
    }
    /// The pixel format.
    #[inline]
    #[must_use]
    pub const fn format(&self) -> Format {
        self.format
    }
    /// Bytes per pixel.
    #[inline]
    #[must_use]
    pub const fn cpp(&self) -> usize {
        self.format.cpp()
    }
    /// Bytes the framebuffer spans: `height * stride` (what
    /// `simpledrm`/`sysfb` check against the memory resource).
    #[inline]
    #[must_use]
    pub const fn size(&self) -> usize {
        self.height as usize * self.stride as usize
    }
    /// Bytes of pixels in one line (`width * cpp`).
    #[inline]
    #[must_use]
    pub const fn line_bytes(&self) -> usize {
        self.width as usize * self.cpp()
    }
    /// The whole framebuffer as a rectangle.
    #[inline]
    #[must_use]
    pub const fn bounds(&self) -> Rect {
        Rect::from_size(self.width, self.height)
    }
    /// `drm_fb_clip_offset()`: the byte offset of pixel `(x, y)`,
    /// `y * stride + x * cpp`. In bounds for `x < width`, `y < height`.
    #[inline]
    #[must_use]
    pub const fn offset(&self, x: u32, y: u32) -> usize {
        y as usize * self.stride as usize + x as usize * self.cpp()
    }
}

/// A framebuffer to draw into: a geometry over the caller's bytes (VRAM
/// mapped write-combined, a shadow buffer, a `Vec`).
#[derive(Debug)]
pub struct Surface<'a> {
    pub(crate) buf: &'a mut [u8],
    pub(crate) geom: Geometry,
}

/// A framebuffer to read from.
#[derive(Debug, Clone, Copy)]
pub struct SurfaceRef<'a> {
    pub(crate) buf: &'a [u8],
    pub(crate) geom: Geometry,
}

const fn check_len(geom: &Geometry, have: usize) -> Result<(), Invalid> {
    if have < geom.size() {
        return Err(Invalid::BufferTooSmall {
            need: geom.size() as u64,
            have,
        });
    }
    Ok(())
}

impl<'a> Surface<'a> {
    /// Describe `buf` as `geom`; it must hold at least
    /// [`Geometry::size`] bytes (extra bytes are left alone).
    pub const fn new(buf: &'a mut [u8], geom: Geometry) -> Result<Self, Invalid> {
        match check_len(&geom, buf.len()) {
            Ok(()) => Ok(Self { buf, geom }),
            Err(e) => Err(e),
        }
    }
    /// The geometry.
    #[inline]
    #[must_use]
    pub const fn geometry(&self) -> &Geometry {
        &self.geom
    }
    /// A read-only view.
    #[inline]
    #[must_use]
    pub fn as_ref(&self) -> SurfaceRef<'_> {
        SurfaceRef {
            buf: self.buf,
            geom: self.geom,
        }
    }
    /// The bytes.
    #[inline]
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        self.buf
    }
    /// The bytes, mutably.
    #[inline]
    pub fn bytes_mut(&mut self) -> &mut [u8] {
        self.buf
    }
    /// The raw value of pixel `(x, y)`, `None` outside the framebuffer.
    #[inline]
    #[must_use]
    pub fn pixel(&self, x: u32, y: u32) -> Option<u32> {
        self.as_ref().pixel(x, y)
    }
    /// Store a raw pixel value; `false` (and nothing written) outside.
    #[inline]
    pub fn put_pixel(&mut self, x: u32, y: u32, value: u32) -> bool {
        if x >= self.geom.width || y >= self.geom.height {
            return false;
        }
        let o = self.geom.offset(x, y);
        let cpp = self.geom.cpp();
        store(&mut self.buf[o..o + cpp], value);
        true
    }
    /// The pixels of line `y` (`width * cpp` bytes); `None` past the end.
    #[inline]
    pub fn row_mut(&mut self, y: u32) -> Option<&mut [u8]> {
        if y >= self.geom.height {
            return None;
        }
        let o = self.geom.offset(0, y);
        let n = self.geom.line_bytes();
        Some(&mut self.buf[o..o + n])
    }
}

impl<'a> SurfaceRef<'a> {
    /// Describe `buf` as `geom`.
    pub const fn new(buf: &'a [u8], geom: Geometry) -> Result<Self, Invalid> {
        match check_len(&geom, buf.len()) {
            Ok(()) => Ok(Self { buf, geom }),
            Err(e) => Err(e),
        }
    }
    /// The geometry.
    #[inline]
    #[must_use]
    pub const fn geometry(&self) -> &Geometry {
        &self.geom
    }
    /// The bytes.
    #[inline]
    #[must_use]
    pub const fn bytes(&self) -> &'a [u8] {
        self.buf
    }
    /// The raw value of pixel `(x, y)`, `None` outside the framebuffer.
    #[inline]
    #[must_use]
    pub fn pixel(&self, x: u32, y: u32) -> Option<u32> {
        if x >= self.geom.width || y >= self.geom.height {
            return None;
        }
        let o = self.geom.offset(x, y);
        Some(load(&self.buf[o..o + self.geom.cpp()]))
    }
    /// The pixels of line `y`; `None` past the end.
    #[inline]
    #[must_use]
    pub fn row(&self, y: u32) -> Option<&'a [u8]> {
        if y >= self.geom.height {
            return None;
        }
        let o = self.geom.offset(0, y);
        Some(&self.buf[o..o + self.geom.line_bytes()])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geometry_validation() {
        assert_eq!(
            Geometry::new(0, 1, 4, Format::Xrgb8888),
            Err(Invalid::ZeroSize)
        );
        assert_eq!(
            Geometry::new(10, 1, 39, Format::Xrgb8888),
            Err(Invalid::Pitch { need: 40, have: 39 })
        );
        let g = Geometry::new(10, 3, 48, Format::Rgb888).unwrap();
        assert_eq!(g.size(), 144);
        assert_eq!(g.line_bytes(), 30);
        assert_eq!(g.offset(9, 2), 96 + 27);
        assert_eq!(
            Geometry::packed(u32::MAX, 1, Format::Xrgb8888),
            Err(Invalid::TooLarge)
        );
    }

    #[test]
    fn surface_needs_the_bytes() {
        let g = Geometry::packed(4, 4, Format::Rgb565).unwrap();
        let mut small = [0u8; 31];
        assert_eq!(
            Surface::new(&mut small, g).unwrap_err(),
            Invalid::BufferTooSmall { need: 32, have: 31 }
        );
        let mut buf = [0u8; 32];
        let mut s = Surface::new(&mut buf, g).unwrap();
        assert!(s.put_pixel(3, 3, 0xbeef));
        assert!(!s.put_pixel(4, 0, 1));
        assert_eq!(s.pixel(3, 3), Some(0xbeef));
        assert_eq!(s.pixel(0, 4), None);
        assert_eq!(&buf[30..], &[0xef, 0xbe]);
    }
}
