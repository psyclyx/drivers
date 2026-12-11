//! DRM four-character format codes (`include/uapi/drm/drm_fourcc.h`).
//!
//! A [`Fourcc`] is the `u32` every DRM interface names a pixel layout by:
//! four ASCII characters packed little-endian (`fourcc_code()`), with
//! [`Fourcc::BIG_ENDIAN`] (bit 31) marking the byte-swapped variant. The
//! constants below carry Linux's `DRM_FORMAT_*` names so a reader can
//! cross-reference them; [`Format`](crate::Format) is the subset this crate
//! can draw into.

use core::fmt;

/// A DRM fourcc (`__u32 format` in every DRM structure).
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Fourcc(pub u32);

impl Fourcc {
    /// `DRM_FORMAT_BIG_ENDIAN`: the format is big endian instead of little.
    pub const BIG_ENDIAN: u32 = 1 << 31;

    /// `fourcc_code(a, b, c, d)`.
    #[must_use]
    pub const fn new(a: u8, b: u8, c: u8, d: u8) -> Self {
        Self((a as u32) | ((b as u32) << 8) | ((c as u32) << 16) | ((d as u32) << 24))
    }

    /// The four characters, `DRM_FORMAT_BIG_ENDIAN` stripped.
    #[must_use]
    pub const fn chars(self) -> [u8; 4] {
        let v = self.0 & !Self::BIG_ENDIAN;
        [v as u8, (v >> 8) as u8, (v >> 16) as u8, (v >> 24) as u8]
    }

    /// Is `DRM_FORMAT_BIG_ENDIAN` set?
    #[must_use]
    pub const fn is_big_endian(self) -> bool {
        self.0 & Self::BIG_ENDIAN != 0
    }

    /// This code with `DRM_FORMAT_BIG_ENDIAN` set.
    #[must_use]
    pub const fn big_endian(self) -> Self {
        Self(self.0 | Self::BIG_ENDIAN)
    }

    /// This code without `DRM_FORMAT_BIG_ENDIAN`.
    #[must_use]
    pub const fn little_endian(self) -> Self {
        Self(self.0 & !Self::BIG_ENDIAN)
    }
}

/// `%p4cc`: the characters, then the byte order and the hex value
/// (`XR24 little-endian (0x34325258)`).
impl fmt::Display for Fourcc {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for c in self.chars() {
            let c = if c.is_ascii_graphic() || c == b' ' {
                c as char
            } else {
                '?'
            };
            write!(f, "{c}")?;
        }
        let order = if self.is_big_endian() {
            "big"
        } else {
            "little"
        };
        write!(f, " {order}-endian ({:#010x})", self.0)
    }
}

impl fmt::Debug for Fourcc {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Fourcc({self})")
    }
}

macro_rules! fourccs {
    ($($(#[$m:meta])* $name:ident = $a:literal $b:literal $c:literal $d:literal;)*) => {$(
        $(#[$m])*
        pub const $name: Fourcc = Fourcc::new($a, $b, $c, $d);
    )*};
}

fourccs! {
    /// `[7:0] C`: 8-bit colour index.
    DRM_FORMAT_C8 = b'C' b'8' b' ' b' ';
    /// `[7:0] R`: 8-bit red (the target of `drm_fb_xrgb8888_to_gray8`).
    DRM_FORMAT_R8 = b'R' b'8' b' ' b' ';
    /// `[7:0] R:G:B 3:3:2`.
    DRM_FORMAT_RGB332 = b'R' b'G' b'B' b'8';
    /// `[15:0] A:R:G:B 4:4:4:4` little endian.
    DRM_FORMAT_ARGB4444 = b'A' b'R' b'1' b'2';
    /// `[15:0] x:R:G:B 1:5:5:5` little endian.
    DRM_FORMAT_XRGB1555 = b'X' b'R' b'1' b'5';
    /// `[15:0] R:G:B:x 5:5:5:1` little endian.
    DRM_FORMAT_RGBX5551 = b'R' b'X' b'1' b'5';
    /// `[15:0] A:R:G:B 1:5:5:5` little endian.
    DRM_FORMAT_ARGB1555 = b'A' b'R' b'1' b'5';
    /// `[15:0] R:G:B:A 5:5:5:1` little endian.
    DRM_FORMAT_RGBA5551 = b'R' b'A' b'1' b'5';
    /// `[15:0] R:G:B 5:6:5` little endian.
    DRM_FORMAT_RGB565 = b'R' b'G' b'1' b'6';
    /// `[15:0] B:G:R 5:6:5` little endian.
    DRM_FORMAT_BGR565 = b'B' b'G' b'1' b'6';
    /// `[23:0] R:G:B` little endian.
    DRM_FORMAT_RGB888 = b'R' b'G' b'2' b'4';
    /// `[23:0] B:G:R` little endian.
    DRM_FORMAT_BGR888 = b'B' b'G' b'2' b'4';
    /// `[31:0] x:R:G:B 8:8:8:8` little endian: what every DRM driver and
    /// fbcon render in.
    DRM_FORMAT_XRGB8888 = b'X' b'R' b'2' b'4';
    /// `[31:0] x:B:G:R 8:8:8:8` little endian.
    DRM_FORMAT_XBGR8888 = b'X' b'B' b'2' b'4';
    /// `[31:0] R:G:B:x 8:8:8:8` little endian.
    DRM_FORMAT_RGBX8888 = b'R' b'X' b'2' b'4';
    /// `[31:0] B:G:R:x 8:8:8:8` little endian.
    DRM_FORMAT_BGRX8888 = b'B' b'X' b'2' b'4';
    /// `[31:0] A:R:G:B 8:8:8:8` little endian.
    DRM_FORMAT_ARGB8888 = b'A' b'R' b'2' b'4';
    /// `[31:0] A:B:G:R 8:8:8:8` little endian.
    DRM_FORMAT_ABGR8888 = b'A' b'B' b'2' b'4';
    /// `[31:0] R:G:B:A 8:8:8:8` little endian.
    DRM_FORMAT_RGBA8888 = b'R' b'A' b'2' b'4';
    /// `[31:0] B:G:R:A 8:8:8:8` little endian.
    DRM_FORMAT_BGRA8888 = b'B' b'A' b'2' b'4';
    /// `[31:0] x:R:G:B 2:10:10:10` little endian.
    DRM_FORMAT_XRGB2101010 = b'X' b'R' b'3' b'0';
    /// `[31:0] x:B:G:R 2:10:10:10` little endian.
    DRM_FORMAT_XBGR2101010 = b'X' b'B' b'3' b'0';
    /// `[31:0] A:R:G:B 2:10:10:10` little endian.
    DRM_FORMAT_ARGB2101010 = b'A' b'R' b'3' b'0';
    /// `[31:0] A:B:G:R 2:10:10:10` little endian.
    DRM_FORMAT_ABGR2101010 = b'A' b'B' b'3' b'0';
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::format;

    #[test]
    fn codes_match_drm_fourcc_h() {
        // Values printed by `printf("%#x", DRM_FORMAT_*)` on Linux.
        assert_eq!(DRM_FORMAT_XRGB8888.0, 0x3432_5258);
        assert_eq!(DRM_FORMAT_ARGB8888.0, 0x3432_5241);
        assert_eq!(DRM_FORMAT_BGRX8888.0, 0x3432_5842);
        assert_eq!(DRM_FORMAT_RGB565.0, 0x3631_4752);
        assert_eq!(DRM_FORMAT_C8.0, 0x2020_3843);
    }

    #[test]
    fn big_endian_bit_and_display() {
        let be = DRM_FORMAT_RGB565.big_endian();
        assert!(be.is_big_endian());
        assert_eq!(be.little_endian(), DRM_FORMAT_RGB565);
        assert_eq!(be.chars(), *b"RG16");
        assert_eq!(
            format!("{DRM_FORMAT_XRGB8888}"),
            "XR24 little-endian (0x34325258)"
        );
        assert_eq!(
            format!("{}", Fourcc(0x0000_0001)),
            "???? little-endian (0x00000001)"
        );
    }
}
