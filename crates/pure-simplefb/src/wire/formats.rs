//! `SIMPLEFB_FORMATS` (`include/linux/platform_data/simplefb.h`): the
//! `format` strings of the device-tree `simple-framebuffer` binding and of
//! `struct simplefb_platform_data`, with their bit layouts and fourccs.

use pure_fb::{Channel, Format};

/// One row of `SIMPLEFB_FORMATS` (`struct simplefb_format`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimplefbFormat {
    /// The binding's name (`"x8r8g8b8"`).
    pub name: &'static str,
    /// `bits_per_pixel`.
    pub bits_per_pixel: u32,
    /// `red`.
    pub red: Channel,
    /// `green`.
    pub green: Channel,
    /// `blue`.
    pub blue: Channel,
    /// `transp` (length 0: no alpha).
    pub transp: Channel,
    /// The DRM format (`fourcc`).
    pub format: Format,
}

const fn row(
    name: &'static str,
    bpp: u32,
    r: (u8, u8),
    g: (u8, u8),
    b: (u8, u8),
    a: (u8, u8),
    format: Format,
) -> SimplefbFormat {
    SimplefbFormat {
        name,
        bits_per_pixel: bpp,
        red: Channel::new(r.0, r.1),
        green: Channel::new(g.0, g.1),
        blue: Channel::new(b.0, b.1),
        transp: Channel::new(a.0, a.1),
        format,
    }
}

/// `SIMPLEFB_FORMATS`, in Linux's order.
#[rustfmt::skip]
pub const SIMPLEFB_FORMATS: [SimplefbFormat; 11] = [
    row("r5g6b5",      16, (11, 5),  (5, 6),   (0, 5),   (0, 0),  Format::Rgb565),
    row("r5g5b5a1",    16, (11, 5),  (6, 5),   (1, 5),   (0, 1),  Format::Rgba5551),
    row("x1r5g5b5",    16, (10, 5),  (5, 5),   (0, 5),   (0, 0),  Format::Xrgb1555),
    row("a1r5g5b5",    16, (10, 5),  (5, 5),   (0, 5),   (15, 1), Format::Argb1555),
    row("r8g8b8",      24, (16, 8),  (8, 8),   (0, 8),   (0, 0),  Format::Rgb888),
    row("x8r8g8b8",    32, (16, 8),  (8, 8),   (0, 8),   (0, 0),  Format::Xrgb8888),
    row("a8r8g8b8",    32, (16, 8),  (8, 8),   (0, 8),   (24, 8), Format::Argb8888),
    row("x8b8g8r8",    32, (0, 8),   (8, 8),   (16, 8),  (0, 0),  Format::Xbgr8888),
    row("a8b8g8r8",    32, (0, 8),   (8, 8),   (16, 8),  (24, 8), Format::Abgr8888),
    row("x2r10g10b10", 32, (20, 10), (10, 10), (0, 10),  (0, 0),  Format::Xrgb2101010),
    row("a2r10g10b10", 32, (20, 10), (10, 10), (0, 10),  (30, 2), Format::Argb2101010),
];

/// `simplefb_get_validated_format()` / the `strcmp` loop of
/// `simplefb_parse_dt`: the row named `name`.
#[must_use]
pub fn by_name(name: &str) -> Option<&'static SimplefbFormat> {
    SIMPLEFB_FORMATS.iter().find(|f| f.name == name)
}

/// The row for a DRM format, if the binding can name it.
#[must_use]
pub fn by_format(format: Format) -> Option<&'static SimplefbFormat> {
    SIMPLEFB_FORMATS.iter().find(|f| f.format == format)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_agrees_with_drm_layouts() {
        for f in &SIMPLEFB_FORMATS {
            let i = f.format.info();
            assert_eq!(i.bpp(), f.bits_per_pixel, "{}", f.name);
            assert_eq!(
                (i.red, i.green, i.blue, i.alpha),
                (f.red, f.green, f.blue, f.transp),
                "{}",
                f.name
            );
            assert_eq!(by_name(f.name), Some(f));
            assert_eq!(by_format(f.format), Some(f));
        }
        assert_eq!(by_name("x8r8g8b8\0"), None);
        assert_eq!(by_name("r8g8b8a8"), None);
    }
}
