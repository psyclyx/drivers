//! Pixel conversions: Linux's per-format bit shuffles from
//! `drivers/gpu/drm/drm_format_internal.h`, and the generic channel
//! packing they are checked against.
//!
//! Every `xrgb8888_to_*` function here is the `drm_pixel_xrgb8888_to_*`
//! helper of the same name, bit for bit (including which formats copy the
//! source's filler byte and which set alpha). [`Rgb::pack`] and
//! [`Format::unpack`] are the format-generic model: pack 8-bit channels by
//! truncation (or bit replication when the channel is wider than 8), set
//! alpha opaque. The property tests and Kani harnesses prove the two agree
//! on every channel bit.

use crate::format::{Channel, Format};

/// An opaque 8-bit-per-channel colour.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Rgb {
    /// Red.
    pub r: u8,
    /// Green.
    pub g: u8,
    /// Blue.
    pub b: u8,
}

impl Rgb {
    /// A colour.
    #[must_use]
    pub const fn new(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b }
    }
    /// The `XRGB8888` word (filler zero).
    #[must_use]
    pub const fn to_xrgb8888(self) -> u32 {
        ((self.r as u32) << 16) | ((self.g as u32) << 8) | self.b as u32
    }
    /// The colour of an `XRGB8888` word.
    #[must_use]
    pub const fn from_xrgb8888(pix: u32) -> Self {
        Self {
            r: (pix >> 16) as u8,
            g: (pix >> 8) as u8,
            b: pix as u8,
        }
    }

    /// The raw pixel value of this colour in `format` (the generic model):
    /// each channel truncated to its width (or widened by replicating its
    /// top bits), alpha all ones, filler zero. `R8` takes the BT.601 luma;
    /// `C8` has no colours and gives `None`.
    #[must_use]
    pub const fn pack(self, format: Format) -> Option<u32> {
        let info = format.info();
        if info.indexed {
            return None;
        }
        if matches!(format, Format::R8) {
            return Some(xrgb8888_to_r8_bt601(self.to_xrgb8888()));
        }
        Some(
            put(self.r, info.red)
                | put(self.g, info.green)
                | put(self.b, info.blue)
                | info.alpha.mask(),
        )
    }
}

/// An 8-bit value scaled to `ch.len` bits, placed at `ch.offset`.
const fn put(v: u8, ch: Channel) -> u32 {
    if ch.len == 0 {
        return 0;
    }
    let v = v as u32;
    let scaled = if ch.len <= 8 {
        v >> (8 - ch.len)
    } else {
        // Widen by replicating the top bits (the 2101010 formats).
        let extra = ch.len - 8;
        (v << extra) | (v >> (8 - extra))
    };
    scaled << ch.offset
}

/// A channel's bits widened (or narrowed) to 8 bits by bit replication.
const fn get(pix: u32, ch: Channel) -> u8 {
    if ch.len == 0 {
        return 0;
    }
    let v = (pix & ch.mask()) >> ch.offset;
    if ch.len >= 8 {
        (v >> (ch.len - 8)) as u8
    } else {
        // Replicate: 5 bits abcde -> abcdeabc.
        let mut out = 0u32;
        let mut have = 0;
        while have < 8 {
            out = (out << ch.len) | v;
            have += ch.len;
        }
        (out >> (have - 8)) as u8
    }
}

impl Format {
    /// The colour a raw pixel of this format shows, channels widened to 8
    /// bits by bit replication (`0x1f` in a 5-bit channel reads `0xff`).
    /// `None` for `C8`; `R8` reads as grey.
    #[must_use]
    pub const fn unpack(self, pix: u32) -> Option<Rgb> {
        let info = self.info();
        if info.indexed {
            return None;
        }
        if matches!(self, Format::R8) {
            let y = pix as u8;
            return Some(Rgb::new(y, y, y));
        }
        Some(Rgb {
            r: get(pix, info.red),
            g: get(pix, info.green),
            b: get(pix, info.blue),
        })
    }

    /// The pixel a `DRM_FORMAT_XRGB8888` value becomes in this format by
    /// Linux's helper (`drm_pixel_xrgb8888_to_*`), or `None` when Linux has
    /// no conversion into it (`C8`, `BGR565`, the `*8888` orders with red
    /// on top, `ARGB4444`).
    #[inline]
    #[must_use]
    pub const fn from_xrgb8888(self, pix: u32) -> Option<u32> {
        Some(match self {
            Format::Xrgb8888 => pix,
            Format::R8 => xrgb8888_to_r8_bt601(pix),
            Format::Rgb332 => xrgb8888_to_rgb332(pix),
            Format::Rgb565 => xrgb8888_to_rgb565(pix),
            Format::Xrgb1555 => xrgb8888_to_xrgb1555(pix),
            Format::Argb1555 => xrgb8888_to_argb1555(pix),
            Format::Rgbx5551 => xrgb8888_to_rgbx5551(pix),
            Format::Rgba5551 => xrgb8888_to_rgba5551(pix),
            Format::Rgb888 => xrgb8888_to_rgb888(pix),
            Format::Bgr888 => xrgb8888_to_bgr888(pix),
            Format::Argb8888 => xrgb8888_to_argb8888(pix),
            Format::Xbgr8888 => xrgb8888_to_xbgr8888(pix),
            Format::Abgr8888 => xrgb8888_to_abgr8888(pix),
            Format::Bgrx8888 => xrgb8888_to_bgrx8888(pix),
            Format::Xrgb2101010 => xrgb8888_to_xrgb2101010(pix),
            Format::Argb2101010 => xrgb8888_to_argb2101010(pix),
            Format::Xbgr2101010 => xrgb8888_to_xbgr2101010(pix),
            Format::Abgr2101010 => xrgb8888_to_abgr2101010(pix),
            Format::C8
            | Format::Bgr565
            | Format::Argb4444
            | Format::Rgbx8888
            | Format::Rgba8888
            | Format::Bgra8888 => return None,
        })
    }
}

/// `drm_pixel_xrgb8888_to_r8_bt601`: ITU-R BT.601 luma,
/// `(77 R + 150 G + 29 B) / 256`.
#[inline]
#[must_use]
pub const fn xrgb8888_to_r8_bt601(pix: u32) -> u32 {
    let r = (pix & 0x00ff_0000) >> 16;
    let g = (pix & 0x0000_ff00) >> 8;
    let b = pix & 0x0000_00ff;
    (77 * r + 150 * g + 29 * b) / 256
}

/// `drm_pixel_xrgb8888_to_rgb332`.
#[inline]
#[must_use]
pub const fn xrgb8888_to_rgb332(pix: u32) -> u32 {
    ((pix & 0x00e0_0000) >> 16) | ((pix & 0x0000_e000) >> 11) | ((pix & 0x0000_00c0) >> 6)
}

/// `drm_pixel_xrgb8888_to_rgb565`.
#[inline]
#[must_use]
pub const fn xrgb8888_to_rgb565(pix: u32) -> u32 {
    ((pix & 0x00f8_0000) >> 8) | ((pix & 0x0000_fc00) >> 5) | ((pix & 0x0000_00f8) >> 3)
}

/// `drm_pixel_xrgb8888_to_rgb565be`: [`xrgb8888_to_rgb565`] byte-swapped.
#[inline]
#[must_use]
pub const fn xrgb8888_to_rgb565be(pix: u32) -> u32 {
    (xrgb8888_to_rgb565(pix) as u16).swap_bytes() as u32
}

/// `drm_pixel_xrgb8888_to_rgbx5551`.
#[inline]
#[must_use]
pub const fn xrgb8888_to_rgbx5551(pix: u32) -> u32 {
    ((pix & 0x00f8_0000) >> 8) | ((pix & 0x0000_f800) >> 5) | ((pix & 0x0000_00f8) >> 2)
}

/// `drm_pixel_xrgb8888_to_rgba5551`: alpha bit set.
#[inline]
#[must_use]
pub const fn xrgb8888_to_rgba5551(pix: u32) -> u32 {
    xrgb8888_to_rgbx5551(pix) | 1
}

/// `drm_pixel_xrgb8888_to_xrgb1555`.
#[inline]
#[must_use]
pub const fn xrgb8888_to_xrgb1555(pix: u32) -> u32 {
    ((pix & 0x00f8_0000) >> 9) | ((pix & 0x0000_f800) >> 6) | ((pix & 0x0000_00f8) >> 3)
}

/// `drm_pixel_xrgb8888_to_argb1555`: alpha bit set.
#[inline]
#[must_use]
pub const fn xrgb8888_to_argb1555(pix: u32) -> u32 {
    (1 << 15) | xrgb8888_to_xrgb1555(pix)
}

/// `drm_pixel_xrgb8888_to_rgb888`.
#[inline]
#[must_use]
pub const fn xrgb8888_to_rgb888(pix: u32) -> u32 {
    pix & 0x00ff_ffff
}

/// `drm_pixel_xrgb8888_to_bgr888`.
#[inline]
#[must_use]
pub const fn xrgb8888_to_bgr888(pix: u32) -> u32 {
    ((pix & 0x00ff_0000) >> 16) | (pix & 0x0000_ff00) | ((pix & 0x0000_00ff) << 16)
}

/// `drm_pixel_xrgb8888_to_argb8888`: alpha bits filled.
#[inline]
#[must_use]
pub const fn xrgb8888_to_argb8888(pix: u32) -> u32 {
    0xff00_0000 | pix
}

/// `drm_pixel_xrgb8888_to_xbgr8888` (also copies the filler bits).
#[inline]
#[must_use]
pub const fn xrgb8888_to_xbgr8888(pix: u32) -> u32 {
    (pix & 0xff00_0000)
        | ((pix & 0x00ff_0000) >> 16)
        | (pix & 0x0000_ff00)
        | ((pix & 0x0000_00ff) << 16)
}

/// `drm_pixel_xrgb8888_to_bgrx8888` (also copies the filler bits): a
/// byte swap.
#[inline]
#[must_use]
pub const fn xrgb8888_to_bgrx8888(pix: u32) -> u32 {
    ((pix & 0xff00_0000) >> 24)
        | ((pix & 0x00ff_0000) >> 8)
        | ((pix & 0x0000_ff00) << 8)
        | ((pix & 0x0000_00ff) << 24)
}

/// `drm_pixel_xrgb8888_to_abgr8888`: alpha bits filled.
#[inline]
#[must_use]
pub const fn xrgb8888_to_abgr8888(pix: u32) -> u32 {
    0xff00_0000 | xrgb8888_to_xbgr8888(pix)
}

/// `drm_pixel_xrgb8888_to_xrgb2101010`: each channel widened by
/// replicating its top two bits.
#[inline]
#[must_use]
pub const fn xrgb8888_to_xrgb2101010(pix: u32) -> u32 {
    let pix = ((pix & 0x0000_00ff) << 2) | ((pix & 0x0000_ff00) << 4) | ((pix & 0x00ff_0000) << 6);
    pix | ((pix >> 8) & 0x0030_0c03)
}

/// `drm_pixel_xrgb8888_to_argb2101010`: alpha bits set.
#[inline]
#[must_use]
pub const fn xrgb8888_to_argb2101010(pix: u32) -> u32 {
    0xc000_0000 | xrgb8888_to_xrgb2101010(pix)
}

/// `drm_pixel_xrgb8888_to_xbgr2101010`.
#[inline]
#[must_use]
pub const fn xrgb8888_to_xbgr2101010(pix: u32) -> u32 {
    let pix =
        ((pix & 0x00ff_0000) >> 14) | ((pix & 0x0000_ff00) << 4) | ((pix & 0x0000_00ff) << 22);
    pix | ((pix >> 8) & 0x0030_0c03)
}

/// `drm_pixel_xrgb8888_to_abgr2101010`: alpha bits set.
#[inline]
#[must_use]
pub const fn xrgb8888_to_abgr2101010(pix: u32) -> u32 {
    0xc000_0000 | xrgb8888_to_xbgr2101010(pix)
}

/// `drm_pixel_argb8888_to_argb4444`: each channel's top nibble.
#[inline]
#[must_use]
pub const fn argb8888_to_argb4444(pix: u32) -> u32 {
    ((pix & 0xf000_0000) >> 16)
        | ((pix & 0x00f0_0000) >> 12)
        | ((pix & 0x0000_f000) >> 8)
        | ((pix & 0x0000_00f0) >> 4)
}

/// Write the low `out.len()` bytes of `v` little-endian.
#[inline(always)]
pub(crate) fn store(out: &mut [u8], v: u32) {
    let b = v.to_le_bytes();
    out.copy_from_slice(&b[..out.len()]);
}

/// Read `src.len()` (at most 4) little-endian bytes.
#[inline(always)]
pub(crate) fn load(src: &[u8]) -> u32 {
    let mut b = [0u8; 4];
    b[..src.len()].copy_from_slice(src);
    u32::from_le_bytes(b)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_values() {
        // White, black and pure primaries in each family.
        assert_eq!(xrgb8888_to_rgb565(0x00ff_ffff), 0xffff);
        assert_eq!(xrgb8888_to_rgb565(0x00ff_0000), 0xf800);
        assert_eq!(xrgb8888_to_rgb565(0x0000_ff00), 0x07e0);
        assert_eq!(xrgb8888_to_rgb565be(0x00ff_0000), 0x00f8);
        assert_eq!(xrgb8888_to_rgb332(0x00ff_ffff), 0xff);
        assert_eq!(xrgb8888_to_xrgb1555(0x00ff_ffff), 0x7fff);
        assert_eq!(xrgb8888_to_argb1555(0), 0x8000);
        assert_eq!(xrgb8888_to_rgba5551(0), 1);
        assert_eq!(xrgb8888_to_xrgb2101010(0x00ff_ffff), 0x3fff_ffff);
        assert_eq!(xrgb8888_to_xrgb2101010(0x0080_0000), 0x2020_0000);
        assert_eq!(xrgb8888_to_bgrx8888(0x1122_3344), 0x4433_2211);
        assert_eq!(xrgb8888_to_xbgr8888(0x1122_3344), 0x1144_3322);
        assert_eq!(xrgb8888_to_r8_bt601(0x00ff_ffff), 255);
        assert_eq!(argb8888_to_argb4444(0xf0e0_d0c0), 0xfedc);
    }

    #[test]
    fn unpack_replicates() {
        assert_eq!(Format::Rgb565.unpack(0xffff), Some(Rgb::new(255, 255, 255)));
        assert_eq!(Format::Rgb565.unpack(0xf800), Some(Rgb::new(255, 0, 0)));
        assert_eq!(Format::Rgb332.unpack(0x03), Some(Rgb::new(0, 0, 255)));
        assert_eq!(
            Format::Xrgb2101010.unpack(0x3ff0_0000),
            Some(Rgb::new(255, 0, 0))
        );
        assert_eq!(Format::C8.unpack(3), None);
        assert_eq!(Rgb::new(1, 2, 3).pack(Format::C8), None);
    }
}
