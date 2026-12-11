//! The packed single-plane formats a framebuffer driver meets, with the
//! numbers of `__drm_format_info()` (`drivers/gpu/drm/drm_fourcc.c`) and the
//! channel layout of `struct pixel_format` (`include/video/pixel_format.h`).
//!
//! [`Format`] is a closed enum so a `match` over it is exhaustive; its
//! [`FormatInfo`] row says how many bytes a pixel takes (`cpp[0]`), the
//! legacy `depth`, and where each channel sits in the little-endian pixel
//! word: what `sysfb_parse_mode()`, `efidrm_get_format_si()` and the
//! simplefb table match a firmware description against
//! ([`Format::from_channels`]).

use crate::fourcc::{
    DRM_FORMAT_ABGR8888, DRM_FORMAT_ABGR2101010, DRM_FORMAT_ARGB1555, DRM_FORMAT_ARGB4444,
    DRM_FORMAT_ARGB8888, DRM_FORMAT_ARGB2101010, DRM_FORMAT_BGR565, DRM_FORMAT_BGR888,
    DRM_FORMAT_BGRA8888, DRM_FORMAT_BGRX8888, DRM_FORMAT_C8, DRM_FORMAT_R8, DRM_FORMAT_RGB332,
    DRM_FORMAT_RGB565, DRM_FORMAT_RGB888, DRM_FORMAT_RGBA5551, DRM_FORMAT_RGBA8888,
    DRM_FORMAT_RGBX5551, DRM_FORMAT_RGBX8888, DRM_FORMAT_XBGR8888, DRM_FORMAT_XBGR2101010,
    DRM_FORMAT_XRGB1555, DRM_FORMAT_XRGB8888, DRM_FORMAT_XRGB2101010, Fourcc,
};

/// One channel's place in the pixel word: `struct fb_bitfield` /
/// `pixel_format`'s `{offset, length}`. `len == 0` means absent.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Channel {
    /// Bit offset of the channel's least significant bit.
    pub offset: u8,
    /// Width in bits.
    pub len: u8,
}

impl Channel {
    /// An absent channel.
    pub const NONE: Self = Self { offset: 0, len: 0 };

    /// A channel of `len` bits at `offset`.
    #[must_use]
    pub const fn new(offset: u8, len: u8) -> Self {
        Self { offset, len }
    }

    /// The channel's bits in the pixel word.
    #[must_use]
    pub const fn mask(self) -> u32 {
        if self.len == 0 {
            0
        } else if self.len >= 32 {
            u32::MAX
        } else {
            ((1u32 << self.len) - 1) << self.offset
        }
    }
}

/// A row of `__drm_format_info()` for a single-plane format, plus the
/// channel layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FormatInfo {
    /// The DRM code.
    pub fourcc: Fourcc,
    /// Bytes per pixel (`cpp[0]`).
    pub cpp: u8,
    /// The legacy `depth` (`0` for formats with no legacy depth).
    pub depth: u8,
    /// `has_alpha`.
    pub has_alpha: bool,
    /// `is_color_indexed`.
    pub indexed: bool,
    /// Red (or the single channel of `R8`).
    pub red: Channel,
    /// Green.
    pub green: Channel,
    /// Blue.
    pub blue: Channel,
    /// Alpha.
    pub alpha: Channel,
}

impl FormatInfo {
    /// Bits per pixel.
    #[must_use]
    pub const fn bpp(&self) -> u32 {
        self.cpp as u32 * 8
    }
    /// The bits no channel uses (the `x` filler).
    #[must_use]
    pub const fn filler_mask(&self) -> u32 {
        let used = self.red.mask() | self.green.mask() | self.blue.mask() | self.alpha.mask();
        let all = if self.cpp >= 4 {
            u32::MAX
        } else {
            (1u32 << (self.cpp as u32 * 8)) - 1
        };
        all & !used
    }
}

/// The pixel formats this crate draws into. Every one is a single plane of
/// whole bytes per pixel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(u8)]
pub enum Format {
    /// `DRM_FORMAT_C8`.
    C8,
    /// `DRM_FORMAT_R8`.
    R8,
    /// `DRM_FORMAT_RGB332`.
    Rgb332,
    /// `DRM_FORMAT_RGB565`.
    Rgb565,
    /// `DRM_FORMAT_BGR565`.
    Bgr565,
    /// `DRM_FORMAT_XRGB1555`.
    Xrgb1555,
    /// `DRM_FORMAT_ARGB1555`.
    Argb1555,
    /// `DRM_FORMAT_RGBX5551`.
    Rgbx5551,
    /// `DRM_FORMAT_RGBA5551`.
    Rgba5551,
    /// `DRM_FORMAT_ARGB4444`.
    Argb4444,
    /// `DRM_FORMAT_RGB888`.
    Rgb888,
    /// `DRM_FORMAT_BGR888`.
    Bgr888,
    /// `DRM_FORMAT_XRGB8888`.
    Xrgb8888,
    /// `DRM_FORMAT_ARGB8888`.
    Argb8888,
    /// `DRM_FORMAT_XBGR8888`.
    Xbgr8888,
    /// `DRM_FORMAT_ABGR8888`.
    Abgr8888,
    /// `DRM_FORMAT_RGBX8888`.
    Rgbx8888,
    /// `DRM_FORMAT_RGBA8888`.
    Rgba8888,
    /// `DRM_FORMAT_BGRX8888`.
    Bgrx8888,
    /// `DRM_FORMAT_BGRA8888`.
    Bgra8888,
    /// `DRM_FORMAT_XRGB2101010`.
    Xrgb2101010,
    /// `DRM_FORMAT_ARGB2101010`.
    Argb2101010,
    /// `DRM_FORMAT_XBGR2101010`.
    Xbgr2101010,
    /// `DRM_FORMAT_ABGR2101010`.
    Abgr2101010,
}

const fn rgb(
    fourcc: Fourcc,
    cpp: u8,
    depth: u8,
    r: (u8, u8),
    g: (u8, u8),
    b: (u8, u8),
    a: (u8, u8),
) -> FormatInfo {
    FormatInfo {
        fourcc,
        cpp,
        depth,
        has_alpha: a.1 != 0,
        indexed: false,
        red: Channel::new(r.0, r.1),
        green: Channel::new(g.0, g.1),
        blue: Channel::new(b.0, b.1),
        alpha: Channel::new(a.0, a.1),
    }
}

const NO: (u8, u8) = (0, 0);

/// Indexed by `Format as usize`; `cpp` and `depth` are `__drm_format_info()`'s.
const TABLE: [FormatInfo; Format::ALL.len()] = [
    FormatInfo {
        fourcc: DRM_FORMAT_C8,
        cpp: 1,
        depth: 8,
        has_alpha: false,
        indexed: true,
        red: Channel::NONE,
        green: Channel::NONE,
        blue: Channel::NONE,
        alpha: Channel::NONE,
    },
    rgb(DRM_FORMAT_R8, 1, 8, (0, 8), NO, NO, NO),
    rgb(DRM_FORMAT_RGB332, 1, 8, (5, 3), (2, 3), (0, 2), NO),
    rgb(DRM_FORMAT_RGB565, 2, 16, (11, 5), (5, 6), (0, 5), NO),
    rgb(DRM_FORMAT_BGR565, 2, 16, (0, 5), (5, 6), (11, 5), NO),
    rgb(DRM_FORMAT_XRGB1555, 2, 15, (10, 5), (5, 5), (0, 5), NO),
    rgb(DRM_FORMAT_ARGB1555, 2, 15, (10, 5), (5, 5), (0, 5), (15, 1)),
    rgb(DRM_FORMAT_RGBX5551, 2, 15, (11, 5), (6, 5), (1, 5), NO),
    rgb(DRM_FORMAT_RGBA5551, 2, 15, (11, 5), (6, 5), (1, 5), (0, 1)),
    rgb(DRM_FORMAT_ARGB4444, 2, 0, (8, 4), (4, 4), (0, 4), (12, 4)),
    rgb(DRM_FORMAT_RGB888, 3, 24, (16, 8), (8, 8), (0, 8), NO),
    rgb(DRM_FORMAT_BGR888, 3, 24, (0, 8), (8, 8), (16, 8), NO),
    rgb(DRM_FORMAT_XRGB8888, 4, 24, (16, 8), (8, 8), (0, 8), NO),
    rgb(DRM_FORMAT_ARGB8888, 4, 32, (16, 8), (8, 8), (0, 8), (24, 8)),
    rgb(DRM_FORMAT_XBGR8888, 4, 24, (0, 8), (8, 8), (16, 8), NO),
    rgb(DRM_FORMAT_ABGR8888, 4, 32, (0, 8), (8, 8), (16, 8), (24, 8)),
    rgb(DRM_FORMAT_RGBX8888, 4, 24, (24, 8), (16, 8), (8, 8), NO),
    rgb(DRM_FORMAT_RGBA8888, 4, 32, (24, 8), (16, 8), (8, 8), (0, 8)),
    rgb(DRM_FORMAT_BGRX8888, 4, 24, (8, 8), (16, 8), (24, 8), NO),
    rgb(DRM_FORMAT_BGRA8888, 4, 32, (8, 8), (16, 8), (24, 8), (0, 8)),
    rgb(
        DRM_FORMAT_XRGB2101010,
        4,
        30,
        (20, 10),
        (10, 10),
        (0, 10),
        NO,
    ),
    rgb(
        DRM_FORMAT_ARGB2101010,
        4,
        30,
        (20, 10),
        (10, 10),
        (0, 10),
        (30, 2),
    ),
    rgb(
        DRM_FORMAT_XBGR2101010,
        4,
        30,
        (0, 10),
        (10, 10),
        (20, 10),
        NO,
    ),
    rgb(
        DRM_FORMAT_ABGR2101010,
        4,
        30,
        (0, 10),
        (10, 10),
        (20, 10),
        (30, 2),
    ),
];

/// The format's fourcc as `%p4cc` prints it (`XR24 little-endian (0x34325258)`).
impl core::fmt::Display for Format {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Display::fmt(&self.fourcc(), f)
    }
}

impl Format {
    /// Every format, in declaration order.
    pub const ALL: [Format; 24] = [
        Format::C8,
        Format::R8,
        Format::Rgb332,
        Format::Rgb565,
        Format::Bgr565,
        Format::Xrgb1555,
        Format::Argb1555,
        Format::Rgbx5551,
        Format::Rgba5551,
        Format::Argb4444,
        Format::Rgb888,
        Format::Bgr888,
        Format::Xrgb8888,
        Format::Argb8888,
        Format::Xbgr8888,
        Format::Abgr8888,
        Format::Rgbx8888,
        Format::Rgba8888,
        Format::Bgrx8888,
        Format::Bgra8888,
        Format::Xrgb2101010,
        Format::Argb2101010,
        Format::Xbgr2101010,
        Format::Abgr2101010,
    ];

    /// The format's `__drm_format_info()` row and channel layout.
    #[inline]
    #[must_use]
    pub const fn info(self) -> &'static FormatInfo {
        &TABLE[self as usize]
    }
    /// The DRM code.
    #[inline]
    #[must_use]
    pub const fn fourcc(self) -> Fourcc {
        self.info().fourcc
    }
    /// Bytes per pixel.
    #[inline]
    #[must_use]
    pub const fn cpp(self) -> usize {
        self.info().cpp as usize
    }
    /// The legacy depth.
    #[inline]
    #[must_use]
    pub const fn depth(self) -> u8 {
        self.info().depth
    }

    /// `drm_format_info()`: the format for a code, `None` for one this
    /// crate does not draw (multi-planar, sub-byte, big-endian).
    #[must_use]
    pub const fn from_fourcc(code: Fourcc) -> Option<Self> {
        let mut i = 0;
        while i < Self::ALL.len() {
            if TABLE[i].fourcc.0 == code.0 {
                return Some(Self::ALL[i]);
            }
            i += 1;
        }
        None
    }

    /// `drm_format_info_min_pitch(info, 0, width)`: the smallest stride a
    /// `width`-pixel line can have. Never overflows (`u32 * 4 < 2^34`).
    #[inline]
    #[must_use]
    pub const fn min_pitch(self, width: u32) -> u64 {
        width as u64 * self.cpp() as u64
    }

    /// `drm_sysfb_get_format()` / `pixel_format_equal()`: the direct-colour
    /// format whose bits per pixel and red/green/blue/alpha placement are
    /// exactly these, searched in declaration order. `None` when no format
    /// matches (an indexed mode, a layout DRM has no code for).
    #[must_use]
    pub const fn from_channels(
        bits_per_pixel: u32,
        red: Channel,
        green: Channel,
        blue: Channel,
        alpha: Channel,
    ) -> Option<Self> {
        let mut i = 0;
        while i < Self::ALL.len() {
            let f = &TABLE[i];
            if !f.indexed
                && f.bpp() == bits_per_pixel
                && ch_eq(f.red, red)
                && ch_eq(f.green, green)
                && ch_eq(f.blue, blue)
                && ch_eq(f.alpha, alpha)
            {
                return Some(Self::ALL[i]);
            }
            i += 1;
        }
        None
    }
}

const fn ch_eq(a: Channel, b: Channel) -> bool {
    a.offset == b.offset && a.len == b.len
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_is_in_enum_order_and_consistent() {
        for (i, f) in Format::ALL.iter().enumerate() {
            assert_eq!(*f as usize, i);
            let info = f.info();
            assert_eq!(Format::from_fourcc(info.fourcc), Some(*f));
            // Channels fit in the pixel and do not overlap.
            let chans = [info.red, info.green, info.blue, info.alpha];
            let mut used = 0u32;
            for c in chans {
                assert!(
                    u32::from(c.offset) + u32::from(c.len) <= info.bpp(),
                    "{f:?}"
                );
                assert_eq!(used & c.mask(), 0, "{f:?} overlaps");
                used |= c.mask();
            }
            assert_eq!(info.has_alpha, info.alpha.len != 0);
            assert_eq!(used & info.filler_mask(), 0);
        }
    }

    #[test]
    fn drm_numbers() {
        assert_eq!(Format::Xrgb8888.cpp(), 4);
        assert_eq!(Format::Xrgb8888.depth(), 24);
        assert_eq!(Format::Argb8888.depth(), 32);
        assert_eq!(Format::Rgb565.depth(), 16);
        assert_eq!(Format::Xrgb1555.depth(), 15);
        assert_eq!(Format::Rgb888.cpp(), 3);
        assert_eq!(Format::Argb4444.depth(), 0);
        assert_eq!(Format::Rgb888.min_pitch(1024), 3072);
        assert_eq!(
            Format::Xrgb8888.min_pitch(u32::MAX),
            u64::from(u32::MAX) * 4
        );
        assert_eq!(Format::from_fourcc(DRM_FORMAT_RGB565.big_endian()), None);
        assert_eq!(Format::Xrgb8888.info().filler_mask(), 0xff00_0000);
        assert_eq!(Format::Rgb565.info().filler_mask(), 0);
    }

    #[test]
    fn efidrm_pixel_formats_resolve() {
        // PIXEL_FORMAT_XRGB8888 / XBGR8888 / RGB565 / XRGB1555 / RGB888 / XRGB2101010.
        let c = Channel::new;
        assert_eq!(
            Format::from_channels(32, c(16, 8), c(8, 8), c(0, 8), Channel::NONE),
            Some(Format::Xrgb8888)
        );
        assert_eq!(
            Format::from_channels(32, c(0, 8), c(8, 8), c(16, 8), Channel::NONE),
            Some(Format::Xbgr8888)
        );
        assert_eq!(
            Format::from_channels(16, c(11, 5), c(5, 6), c(0, 5), Channel::NONE),
            Some(Format::Rgb565)
        );
        assert_eq!(
            Format::from_channels(16, c(10, 5), c(5, 5), c(0, 5), Channel::NONE),
            Some(Format::Xrgb1555)
        );
        assert_eq!(
            Format::from_channels(24, c(16, 8), c(8, 8), c(0, 8), Channel::NONE),
            Some(Format::Rgb888)
        );
        assert_eq!(
            Format::from_channels(32, c(20, 10), c(10, 10), c(0, 10), Channel::NONE),
            Some(Format::Xrgb2101010)
        );
        assert_eq!(
            Format::from_channels(32, c(8, 8), c(8, 8), c(0, 8), Channel::NONE),
            None
        );
    }
}
