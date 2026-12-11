//! Drawing into a [`Surface`]: the three fbdev acceleration hooks every
//! simple driver falls back to (`cfb_fillrect`, `cfb_copyarea`,
//! `cfb_imageblit` over `fb_fillrect.h`, `fb_copyarea.h`,
//! `fb_imageblit.h`) and the DRM shadow-plane damage copy
//! (`drm_fb_memcpy`, `drm_fb_xrgb8888_to_*`, `drm_fb_swab` over
//! `drm_fb_xfrm()`).
//!
//! Semantics are Linux's for byte-sized pixels; what differs is the
//! mechanics. Linux walks the framebuffer in `unsigned long` words with
//! bit offsets so it can serve 1–32 bpp in either bit order; every format
//! here is whole bytes per pixel, so a line is a byte slice and the work is
//! slice copies the compiler turns into vector stores. Rectangles are
//! clipped to the surface first (fbcon clips before calling the cfb
//! helpers; here the clip is part of the operation), and each operation
//! returns the destination rectangle it touched so a caller can damage it.

use crate::error::{Error, Invalid, Unsupported};
use crate::format::Format;
use crate::pixel::{argb8888_to_argb4444, store};
use crate::rect::Rect;
use crate::surface::{Surface, SurfaceRef};

/// The raster operation of `struct fb_fillrect` (`ROP_COPY`, `ROP_XOR`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Rop {
    /// `ROP_COPY`: store the colour.
    #[default]
    Copy,
    /// `ROP_XOR`: exclusive-or the colour into what is there (fbcon's
    /// software cursor).
    Xor,
}

/// A 1-bit-per-pixel image (`struct fb_image` with `depth == 1`): lines of
/// `ceil(width / 8)` bytes, most significant bit leftmost
/// (`fb_bitmap_image()`'s `bit = ~i & 7`). The font glyphs fbcon draws.
#[derive(Debug, Clone, Copy)]
pub struct MonoImage<'a> {
    /// Pixels per line.
    pub width: u32,
    /// Lines.
    pub height: u32,
    /// The bits.
    pub data: &'a [u8],
}

impl MonoImage<'_> {
    /// Bytes per line, `BITS_TO_BYTES(width)`.
    #[inline]
    #[must_use]
    pub const fn pitch(&self) -> usize {
        (self.width as usize).div_ceil(8)
    }
    /// Is pixel `(x, y)` set? `false` outside the image.
    #[inline]
    #[must_use]
    pub fn bit(&self, x: u32, y: u32) -> bool {
        if x >= self.width || y >= self.height {
            return false;
        }
        let i = y as usize * self.pitch() + (x / 8) as usize;
        self.data
            .get(i)
            .is_some_and(|b| (b >> (7 - (x & 7))) & 1 != 0)
    }
}

/// A pattern block that holds a whole number of pixels for every cpp in
/// 1..=4 (96 = lcm(3, 32)), so a line can be filled with block copies.
const PAT: usize = 96;

#[inline(always)]
fn pattern(pixel: u32, cpp: usize) -> [u8; PAT] {
    let b = pixel.to_le_bytes();
    let mut p = [0u8; PAT];
    for (i, v) in p.iter_mut().enumerate() {
        *v = b[i % cpp];
    }
    p
}

#[inline(always)]
fn fill_line(line: &mut [u8], pat: &[u8; PAT]) {
    let (blocks, rem) = line.as_chunks_mut::<PAT>();
    for blk in blocks {
        *blk = *pat;
    }
    let n = rem.len();
    rem.copy_from_slice(&pat[..n]);
}

#[inline(always)]
fn xor_line(line: &mut [u8], pat: &[u8; PAT]) {
    let (blocks, rem) = line.as_chunks_mut::<PAT>();
    for blk in blocks {
        for (b, p) in blk.iter_mut().zip(pat) {
            *b ^= p;
        }
    }
    for (b, p) in rem.iter_mut().zip(pat) {
        *b ^= p;
    }
}

/// `(x, y)` of a rectangle already clipped to a surface (so non-negative).
#[inline(always)]
const fn origin(r: &Rect) -> (u32, u32) {
    (r.x1.cast_unsigned(), r.y1.cast_unsigned())
}

/// Clip a copy of `src_rect` (in `src_bounds`) to `(dx, dy)` (in
/// `dst_bounds`): the source and destination rectangles that remain, the
/// same size. Computed in `i64` so no translation overflows.
fn clip_copy(
    src_rect: Rect,
    src_bounds: Rect,
    dx: i32,
    dy: i32,
    dst_bounds: Rect,
) -> Option<(Rect, Rect)> {
    let s = src_rect.intersect(&src_bounds)?;
    let sx = i64::from(dx) - i64::from(src_rect.x1);
    let sy = i64::from(dy) - i64::from(src_rect.y1);
    // Destination of the clipped source, then clipped to the destination.
    let x1 = (i64::from(s.x1) + sx).max(i64::from(dst_bounds.x1));
    let y1 = (i64::from(s.y1) + sy).max(i64::from(dst_bounds.y1));
    let x2 = (i64::from(s.x2) + sx).min(i64::from(dst_bounds.x2));
    let y2 = (i64::from(s.y2) + sy).min(i64::from(dst_bounds.y2));
    if x1 >= x2 || y1 >= y2 {
        return None;
    }
    // All four lie inside dst_bounds, which is inside i32.
    let d = Rect {
        x1: x1 as i32,
        y1: y1 as i32,
        x2: x2 as i32,
        y2: y2 as i32,
    };
    let s = Rect {
        x1: (x1 - sx) as i32,
        y1: (y1 - sy) as i32,
        x2: (x2 - sx) as i32,
        y2: (y2 - sy) as i32,
    };
    Some((s, d))
}

impl Surface<'_> {
    /// `cfb_fillrect()`: fill `rect` (clipped) with the raw pixel value
    /// `pixel` (already in the surface's format: see
    /// [`Format::from_xrgb8888`] and [`Rgb::pack`](crate::Rgb::pack)), or
    /// XOR it in. Returns the rectangle filled.
    pub fn fill(&mut self, rect: Rect, pixel: u32, rop: Rop) -> Option<Rect> {
        let r = rect.intersect(&self.geom.bounds())?;
        let (x, y0) = origin(&r);
        let n = r.width() as usize * self.geom.cpp();
        let pat = pattern(pixel, self.geom.cpp());
        for y in y0..y0 + r.height() {
            let o = self.geom.offset(x, y);
            let line = &mut self.buf[o..o + n];
            match rop {
                Rop::Copy => fill_line(line, &pat),
                Rop::Xor => xor_line(line, &pat),
            }
        }
        Some(r)
    }

    /// Fill the whole surface with `pixel`.
    pub fn clear(&mut self, pixel: u32) {
        let b = self.geom.bounds();
        self.fill(b, pixel, Rop::Copy);
    }

    /// `cfb_copyarea()`: copy `src` to the rectangle of the same size at
    /// `(dx, dy)` within this surface, both clipped; overlapping areas
    /// copy as if through a temporary (lines run bottom-up when moving
    /// down, and each line is a `memmove`). Returns the destination.
    pub fn copy_area(&mut self, src: Rect, dx: i32, dy: i32) -> Option<Rect> {
        let bounds = self.geom.bounds();
        let (from, to) = clip_copy(src, bounds, dx, dy, bounds)?;
        let (sx, sy) = origin(&from);
        let (tx, ty) = origin(&to);
        let len = to.width() as usize * self.geom.cpp();
        let mut line = |i: u32| {
            let so = self.geom.offset(sx, sy + i);
            let doff = self.geom.offset(tx, ty + i);
            self.buf.copy_within(so..so + len, doff);
        };
        if ty > sy {
            (0..to.height()).rev().for_each(&mut line);
        } else {
            (0..to.height()).for_each(&mut line);
        }
        Some(to)
    }

    /// `cfb_imageblit()` for a 1-bit image: draw `img` at `(dx, dy)`
    /// (clipped), set bits in `fg` and clear bits in `bg` (raw pixel
    /// values). Returns the rectangle drawn.
    pub fn blit_mono(
        &mut self,
        dx: i32,
        dy: i32,
        img: &MonoImage<'_>,
        fg: u32,
        bg: u32,
    ) -> Result<Option<Rect>, Invalid> {
        let pitch = img.pitch();
        let need = pitch as u64 * u64::from(img.height);
        if need > img.data.len() as u64 {
            return Err(Invalid::ImageTooShort {
                need,
                have: img.data.len(),
            });
        }
        let Some((from, to)) = clip_copy(
            Rect::new(0, 0, img.width, img.height),
            Rect::from_size(img.width, img.height),
            dx,
            dy,
            self.geom.bounds(),
        ) else {
            return Ok(None);
        };
        let (sx, sy) = origin(&from);
        let (tx, ty) = origin(&to);
        let len = to.width() as usize * self.geom.cpp();
        let colors = [bg.to_le_bytes(), fg.to_le_bytes()];
        for i in 0..to.height() {
            let off = self.geom.offset(tx, ty + i);
            let line = &mut self.buf[off..off + len];
            let bits = &img.data[(sy + i) as usize * pitch..][..pitch];
            match self.geom.cpp() {
                1 => mono_line::<1>(line, bits, sx as usize, &colors),
                2 => mono_line::<2>(line, bits, sx as usize, &colors),
                3 => mono_line::<3>(line, bits, sx as usize, &colors),
                _ => mono_line::<4>(line, bits, sx as usize, &colors),
            }
        }
        Ok(Some(to))
    }

    /// Copy `src_rect` of `src` to `(dx, dy)` here, both clipped,
    /// converting the pixel format the way Linux's damage path does:
    ///
    /// * same format: `drm_fb_memcpy()` line by line;
    /// * `XRGB8888` (or `ARGB8888`, alpha ignored) into any format Linux
    ///   has a `drm_fb_xrgb8888_to_*` helper for
    ///   ([`Format::from_xrgb8888`]);
    /// * `ARGB8888` into `ARGB4444` (`drm_fb_argb8888_to_argb4444`).
    ///
    /// Anything else is [`Unsupported::Conversion`]. Returns the
    /// destination rectangle written.
    pub fn blit(
        &mut self,
        dx: i32,
        dy: i32,
        src: &SurfaceRef<'_>,
        src_rect: Rect,
    ) -> Result<Option<Rect>, Error> {
        let from = src.geom.format();
        let to = self.geom.format();
        let Some((s, d)) = clip_copy(src_rect, src.geom.bounds(), dx, dy, self.geom.bounds())
        else {
            // Still reject an impossible conversion, so the answer does not
            // depend on the clip.
            conversion(from, to)?;
            return Ok(None);
        };
        let op = conversion(from, to)?;
        let mut rows = Rows::new(self, src, s, d);
        match op {
            Conv::Copy => rows.each(|o, i| o.copy_from_slice(i)),
            Conv::Xrgb => xrgb_rows(&mut rows, to),
            Conv::Argb4444 => rows.each(|o, i| conv_line::<2>(o, i, argb8888_to_argb4444)),
        }
        Ok(Some(d))
    }

    /// The damage copy of a shadow-buffered plane
    /// (`bochs_primary_plane_helper_atomic_update`: `drm_fb_clip_offset`
    /// then `drm_fb_memcpy`/`drm_fb_blit`): copy `damage` of `src` to the
    /// same place here. See [`blit`](Self::blit).
    pub fn blit_damage(
        &mut self,
        src: &SurfaceRef<'_>,
        damage: Rect,
    ) -> Result<Option<Rect>, Error> {
        self.blit(damage.x1, damage.y1, src, damage)
    }

    /// `drm_fb_swab()`: [`blit`](Self::blit) with every 2- or 4-byte pixel
    /// byte-swapped (a little-endian shadow buffer onto a big-endian
    /// scanout, `DRM_FORMAT_BIG_ENDIAN`). Source and destination must have
    /// the same pixel size; the formats are otherwise not checked.
    pub fn blit_swab(
        &mut self,
        dx: i32,
        dy: i32,
        src: &SurfaceRef<'_>,
        src_rect: Rect,
    ) -> Result<Option<Rect>, Error> {
        let cpp = self.geom.cpp();
        if src.geom.cpp() != cpp || !(cpp == 2 || cpp == 4) {
            return Err(Unsupported::Swab(src.geom.format()).into());
        }
        let Some((s, d)) = clip_copy(src_rect, src.geom.bounds(), dx, dy, self.geom.bounds())
        else {
            return Ok(None);
        };
        let mut rows = Rows::new(self, src, s, d);
        if cpp == 2 {
            rows.each(|out, inp| {
                for (o, i) in out
                    .as_chunks_mut::<2>()
                    .0
                    .iter_mut()
                    .zip(inp.as_chunks::<2>().0)
                {
                    *o = [i[1], i[0]];
                }
            });
        } else {
            rows.each(|o, i| conv_line::<4>(o, i, u32::swap_bytes));
        }
        Ok(Some(d))
    }
}

/// How [`Surface::blit`] moves a line.
#[derive(Clone, Copy)]
enum Conv {
    Copy,
    Xrgb,
    Argb4444,
}

fn conversion(from: Format, to: Format) -> Result<Conv, Unsupported> {
    if from == to {
        return Ok(Conv::Copy);
    }
    match (from, to) {
        (Format::Argb8888, Format::Argb4444) => return Ok(Conv::Argb4444),
        (Format::Xrgb8888 | Format::Argb8888, _) if to.from_xrgb8888(0).is_some() => {
            return Ok(Conv::Xrgb);
        }
        _ => {}
    }
    Err(Unsupported::Conversion { from, to })
}

/// The line loop of `drm_fb_xrgb8888_to_<to>()`, one monomorphic loop per
/// destination so each pixel function inlines.
fn xrgb_rows(rows: &mut Rows<'_, '_, '_>, to: Format) {
    use crate::pixel as p;
    macro_rules! arms {
        ($($v:ident, $n:literal, $f:path;)*) => {
            match to {
                $(Format::$v => rows.each(|o, i| conv_line::<$n>(o, i, $f)),)*
                // `conversion()` admits only the formats above.
                _ => {}
            }
        };
    }
    arms! {
        R8, 1, p::xrgb8888_to_r8_bt601;
        Rgb332, 1, p::xrgb8888_to_rgb332;
        Rgb565, 2, p::xrgb8888_to_rgb565;
        Xrgb1555, 2, p::xrgb8888_to_xrgb1555;
        Argb1555, 2, p::xrgb8888_to_argb1555;
        Rgbx5551, 2, p::xrgb8888_to_rgbx5551;
        Rgba5551, 2, p::xrgb8888_to_rgba5551;
        Rgb888, 3, p::xrgb8888_to_rgb888;
        Bgr888, 3, p::xrgb8888_to_bgr888;
        Xrgb8888, 4, core::convert::identity;
        Argb8888, 4, p::xrgb8888_to_argb8888;
        Xbgr8888, 4, p::xrgb8888_to_xbgr8888;
        Abgr8888, 4, p::xrgb8888_to_abgr8888;
        Bgrx8888, 4, p::xrgb8888_to_bgrx8888;
        Xrgb2101010, 4, p::xrgb8888_to_xrgb2101010;
        Argb2101010, 4, p::xrgb8888_to_argb2101010;
        Xbgr2101010, 4, p::xrgb8888_to_xbgr2101010;
        Abgr2101010, 4, p::xrgb8888_to_abgr2101010;
    }
}

/// Matching source and destination lines of a clipped copy.
struct Rows<'s, 'd, 'b> {
    dst: &'d mut Surface<'b>,
    src: &'s SurfaceRef<'s>,
    s: (u32, u32),
    d: (u32, u32),
    w: usize,
    h: u32,
}

impl<'s, 'd, 'b> Rows<'s, 'd, 'b> {
    fn new(dst: &'d mut Surface<'b>, src: &'s SurfaceRef<'s>, s: Rect, d: Rect) -> Self {
        Self {
            s: origin(&s),
            d: origin(&d),
            w: d.width() as usize,
            h: d.height(),
            dst,
            src,
        }
    }

    #[inline(always)]
    fn each(&mut self, mut f: impl FnMut(&mut [u8], &[u8])) {
        let (scpp, dcpp) = (self.src.geom.cpp(), self.dst.geom.cpp());
        let (sn, dn) = (self.w * scpp, self.w * dcpp);
        for i in 0..self.h {
            let so = self.src.geom.offset(self.s.0, self.s.1 + i);
            let doff = self.dst.geom.offset(self.d.0, self.d.1 + i);
            f(
                &mut self.dst.buf[doff..doff + dn],
                &self.src.buf[so..so + sn],
            );
        }
    }
}

/// One line of 4-byte source pixels through `f` into `OUT`-byte pixels.
#[inline(always)]
fn conv_line<const OUT: usize>(out: &mut [u8], src: &[u8], f: impl Fn(u32) -> u32) {
    for (o, i) in out
        .as_chunks_mut::<OUT>()
        .0
        .iter_mut()
        .zip(src.as_chunks::<4>().0)
    {
        store(o, f(u32::from_le_bytes(*i)));
    }
}

/// One line of a 1-bit image starting at bit `first` into `CPP`-byte pixels.
#[inline(always)]
fn mono_line<const CPP: usize>(line: &mut [u8], bits: &[u8], first: usize, colors: &[[u8; 4]; 2]) {
    for (i, px) in line.as_chunks_mut::<CPP>().0.iter_mut().enumerate() {
        let b = first + i;
        let on = (bits[b >> 3] >> (7 - (b & 7))) & 1;
        px.copy_from_slice(&colors[on as usize][..CPP]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface::Geometry;
    use std::vec;

    fn surf(buf: &mut [u8], w: u32, h: u32, f: Format) -> Surface<'_> {
        Surface::new(buf, Geometry::packed(w, h, f).unwrap()).unwrap()
    }

    #[test]
    fn fill_clips_and_xors() {
        let mut buf = vec![0u8; 8 * 4 * 4];
        let mut s = surf(&mut buf, 8, 4, Format::Xrgb8888);
        assert_eq!(
            s.fill(Rect::new(6, -1, 5, 3), 0x00ff_0000, Rop::Copy),
            Some(Rect::new(6, 0, 2, 2))
        );
        assert_eq!(s.pixel(7, 1), Some(0x00ff_0000));
        assert_eq!(s.pixel(5, 1), Some(0));
        assert_eq!(s.pixel(7, 2), Some(0));
        s.fill(Rect::new(0, 0, 8, 4), 0x00ff_00ff, Rop::Xor);
        assert_eq!(s.pixel(7, 1), Some(0x0000_00ff));
        assert_eq!(s.pixel(0, 3), Some(0x00ff_00ff));
        assert_eq!(s.fill(Rect::new(8, 0, 1, 1), 1, Rop::Copy), None);
    }

    #[test]
    fn fill_24bpp_keeps_phase() {
        let mut buf = vec![0u8; 50 * 3];
        let mut s = surf(&mut buf, 50, 1, Format::Rgb888);
        s.fill(Rect::new(1, 0, 49, 1), 0x0011_2233, Rop::Copy);
        assert_eq!(s.pixel(0, 0), Some(0));
        for x in 1..50 {
            assert_eq!(s.pixel(x, 0), Some(0x0011_2233), "x={x}");
        }
    }

    #[test]
    fn copy_area_overlapping_down_and_right() {
        let mut buf = vec![0u8; 6 * 6];
        let mut s = surf(&mut buf, 6, 6, Format::R8);
        for y in 0..6 {
            for x in 0..6 {
                s.put_pixel(x, y, y * 6 + x);
            }
        }
        assert_eq!(
            s.copy_area(Rect::new(0, 0, 4, 4), 1, 1),
            Some(Rect::new(1, 1, 4, 4))
        );
        for y in 0..4 {
            for x in 0..4 {
                assert_eq!(s.pixel(x + 1, y + 1), Some(y * 6 + x));
            }
        }
        // Clipped: moving off the bottom-right edge keeps what fits.
        assert_eq!(
            s.copy_area(Rect::new(0, 0, 6, 6), 4, 5),
            Some(Rect::new(4, 5, 2, 1))
        );
    }

    #[test]
    fn mono_blit_msb_first() {
        let mut buf = vec![0u8; 10 * 2 * 2];
        let mut s = surf(&mut buf, 10, 2, Format::Rgb565);
        let img = MonoImage {
            width: 10,
            height: 2,
            data: &[0b1000_0001, 0b0100_0000, 0xff, 0xff],
        };
        assert_eq!(
            s.blit_mono(0, 0, &img, 0xffff, 0x1111).unwrap(),
            Some(Rect::new(0, 0, 10, 2))
        );
        let row0: std::vec::Vec<_> = (0..10).map(|x| s.pixel(x, 0).unwrap()).collect();
        assert_eq!(
            row0,
            [
                0xffff, 0x1111, 0x1111, 0x1111, 0x1111, 0x1111, 0x1111, 0xffff, 0x1111, 0xffff
            ]
        );
        // Clipped on the left: the image's column 7 lands on x = 0.
        assert_eq!(
            s.blit_mono(-7, 0, &img, 0xaaaa, 0).unwrap(),
            Some(Rect::new(0, 0, 3, 2))
        );
        assert_eq!(s.pixel(0, 0), Some(0xaaaa));
        assert_eq!(s.pixel(1, 0), Some(0));
        assert_eq!(s.pixel(2, 0), Some(0xaaaa));
        let short = MonoImage {
            width: 10,
            height: 2,
            data: &[0; 3],
        };
        assert_eq!(
            s.blit_mono(0, 0, &short, 1, 0),
            Err(Invalid::ImageTooShort { need: 4, have: 3 })
        );
    }

    #[test]
    fn blit_converts_and_rejects() {
        let mut sbuf = vec![0u8; 4 * 4 * 4];
        let mut src = surf(&mut sbuf, 4, 4, Format::Xrgb8888);
        src.fill(Rect::new(1, 1, 2, 2), 0x00ff_0000, Rop::Copy);
        let src = src.as_ref();
        let mut dbuf = vec![0u8; 4 * 4 * 2];
        let mut dst = surf(&mut dbuf, 4, 4, Format::Rgb565);
        assert_eq!(
            dst.blit_damage(&src, Rect::new(0, 0, 3, 3)).unwrap(),
            Some(Rect::new(0, 0, 3, 3))
        );
        assert_eq!(dst.pixel(1, 1), Some(0xf800));
        assert_eq!(dst.pixel(0, 0), Some(0));
        let mut cbuf = vec![0u8; 16];
        let mut c8 = surf(&mut cbuf, 4, 4, Format::C8);
        assert_eq!(
            c8.blit_damage(&src, Rect::new(0, 0, 1, 1)),
            Err(Error::Unsupported(Unsupported::Conversion {
                from: Format::Xrgb8888,
                to: Format::C8
            }))
        );
        assert_eq!(
            c8.blit_damage(&src, Rect::new(9, 9, 1, 1)),
            Err(Error::Unsupported(Unsupported::Conversion {
                from: Format::Xrgb8888,
                to: Format::C8
            }))
        );
    }

    #[test]
    fn swab_swaps() {
        let mut sbuf = vec![0u8; 8];
        let mut src = surf(&mut sbuf, 2, 1, Format::Xrgb8888);
        src.put_pixel(0, 0, 0x1122_3344);
        let src = src.as_ref();
        let mut dbuf = vec![0u8; 8];
        let mut dst = surf(&mut dbuf, 2, 1, Format::Bgrx8888);
        dst.blit_swab(0, 0, &src, Rect::from_size(2, 1)).unwrap();
        assert_eq!(dst.pixel(0, 0), Some(0x4433_2211));
        let mut b16 = vec![0u8; 4];
        let mut d16 = surf(&mut b16, 2, 1, Format::Rgb565);
        assert_eq!(
            d16.blit_swab(0, 0, &src, Rect::from_size(2, 1)),
            Err(Error::Unsupported(Unsupported::Swab(Format::Xrgb8888)))
        );
    }
}
