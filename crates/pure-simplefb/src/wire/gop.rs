//! The UEFI Graphics Output Protocol's mode description
//! (`EFI_GRAPHICS_OUTPUT_MODE_INFORMATION`, UEFI 2.10 §12.9) and the EFI
//! stub's translation of it into `screen_info`
//! (`drivers/firmware/efi/libstub/gop.c`: `setup_screen_info`,
//! `find_bits`).

use pure_hw::ByteSource;

use crate::wire::screen_info::{
    ScreenInfo, VIDEO_CAPABILITY_64BIT_BASE, VIDEO_CAPABILITY_SKIP_QUIRKS, VIDEO_TYPE_EFI,
};

/// `EFI_GRAPHICS_PIXEL_FORMAT`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GopPixelFormat {
    /// `PixelRedGreenBlueReserved8BitPerColor`: bytes R, G, B, x.
    RgbReserved8,
    /// `PixelBlueGreenRedReserved8BitPerColor`: bytes B, G, R, x.
    BgrReserved8,
    /// `PixelBitMask`: the masks say.
    BitMask,
    /// `PixelBltOnly`: no linear framebuffer.
    BltOnly,
    /// Anything else.
    Unknown(u32),
}

impl GopPixelFormat {
    /// From the UEFI value.
    #[must_use]
    pub const fn from_raw(v: u32) -> Self {
        match v {
            0 => Self::RgbReserved8,
            1 => Self::BgrReserved8,
            2 => Self::BitMask,
            3 => Self::BltOnly,
            v => Self::Unknown(v),
        }
    }
}

/// `EFI_GRAPHICS_OUTPUT_MODE_INFORMATION` plus the mode's
/// `FrameBufferBase`/`FrameBufferSize`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GopMode {
    /// `HorizontalResolution`.
    pub width: u32,
    /// `VerticalResolution`.
    pub height: u32,
    /// `PixelFormat`.
    pub pixel_format: GopPixelFormat,
    /// `PixelInformation`: red, green, blue, reserved masks (BitMask only).
    pub masks: [u32; 4],
    /// `PixelsPerScanLine`.
    pub pixels_per_scan_line: u32,
    /// `FrameBufferBase`.
    pub fb_base: u64,
    /// `FrameBufferSize`.
    pub fb_size: u64,
}

/// Bytes in `EFI_GRAPHICS_OUTPUT_MODE_INFORMATION`.
pub const MODE_INFO_LEN: usize = 36;

impl GopMode {
    /// Decode a mode-information structure (`Version` at 0, then the fields
    /// in order) and attach the framebuffer range.
    pub fn read(info: &(impl ByteSource + ?Sized), fb_base: u64, fb_size: u64) -> Self {
        Self {
            width: info.u32_at(4),
            height: info.u32_at(8),
            pixel_format: GopPixelFormat::from_raw(info.u32_at(12)),
            masks: [
                info.u32_at(16),
                info.u32_at(20),
                info.u32_at(24),
                info.u32_at(28),
            ],
            pixels_per_scan_line: info.u32_at(32),
            fb_base,
            fb_size,
        }
    }

    /// `setup_screen_info()`: the `screen_info` the EFI stub writes for
    /// this mode, `None` for `PixelBltOnly` or an unknown format (the stub
    /// never picks such a mode). Linux's `u16`/`u8` truncations are kept.
    #[must_use]
    pub const fn screen_info(&self) -> Option<ScreenInfo> {
        let mut si = ScreenInfo {
            orig_x: 0,
            orig_y: 0,
            ext_mem_k: 0,
            orig_video_page: 0,
            orig_video_mode: 0,
            orig_video_cols: 0,
            flags: 0,
            orig_video_ega_bx: 0,
            orig_video_lines: 0,
            orig_video_is_vga: VIDEO_TYPE_EFI,
            orig_video_points: 0,
            lfb_width: self.width as u16,
            lfb_height: self.height as u16,
            lfb_depth: 0,
            lfb_base: self.fb_base as u32,
            lfb_size: 0,
            cl_magic: 0,
            cl_offset: 0,
            lfb_linelength: 0,
            red_size: 0,
            red_pos: 0,
            green_size: 0,
            green_pos: 0,
            blue_size: 0,
            blue_pos: 0,
            rsvd_size: 0,
            rsvd_pos: 0,
            vesapm_seg: 0,
            vesapm_off: 0,
            pages: 1,
            vesa_attributes: 0,
            capabilities: 0,
            ext_lfb_base: (self.fb_base >> 32) as u32,
        };
        if si.ext_lfb_base != 0 {
            si.capabilities |= VIDEO_CAPABILITY_64BIT_BASE;
        }
        match self.pixel_format {
            GopPixelFormat::BitMask => {
                (si.red_pos, si.red_size) = find_bits(self.masks[0]);
                (si.green_pos, si.green_size) = find_bits(self.masks[1]);
                (si.blue_pos, si.blue_size) = find_bits(self.masks[2]);
                (si.rsvd_pos, si.rsvd_size) = find_bits(self.masks[3]);
                si.lfb_depth = si.red_size as u16
                    + si.green_size as u16
                    + si.blue_size as u16
                    + si.rsvd_size as u16;
                si.lfb_linelength =
                    ((self.pixels_per_scan_line as u64 * si.lfb_depth as u64) / 8) as u16;
            }
            GopPixelFormat::RgbReserved8 | GopPixelFormat::BgrReserved8 => {
                if matches!(self.pixel_format, GopPixelFormat::RgbReserved8) {
                    si.red_pos = 0;
                    si.blue_pos = 16;
                } else {
                    si.blue_pos = 0;
                    si.red_pos = 16;
                }
                si.green_pos = 8;
                si.rsvd_pos = 24;
                si.red_size = 8;
                si.green_size = 8;
                si.blue_size = 8;
                si.rsvd_size = 8;
                si.lfb_depth = 32;
                si.lfb_linelength = (self.pixels_per_scan_line as u64 * 4) as u16;
            }
            GopPixelFormat::BltOnly | GopPixelFormat::Unknown(_) => return None,
        }
        si.lfb_size = (si.lfb_linelength as u32).wrapping_mul(si.lfb_height as u32);
        si.capabilities |= VIDEO_CAPABILITY_SKIP_QUIRKS;
        Some(si)
    }
}

/// `find_bits()`: `(position, size)` of a mask's set bits (UEFI
/// guarantees they are contiguous): `__ffs` and `__fls - __ffs + 1`,
/// `(0, 0)` for an empty mask.
#[must_use]
pub const fn find_bits(mask: u32) -> (u8, u8) {
    if mask == 0 {
        return (0, 0);
    }
    let pos = mask.trailing_zeros();
    let top = mask.ilog2();
    (pos as u8, (top - pos + 1) as u8)
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_fb::Format;

    fn mode(pf: GopPixelFormat) -> GopMode {
        GopMode {
            width: 1280,
            height: 800,
            pixel_format: pf,
            masks: [0x00ff_0000, 0x0000_ff00, 0x0000_00ff, 0xff00_0000],
            pixels_per_scan_line: 1280,
            fb_base: 0x8000_0000,
            fb_size: 1280 * 800 * 4,
        }
    }

    #[test]
    fn bgr_is_xrgb8888() {
        let si = mode(GopPixelFormat::BgrReserved8).screen_info().unwrap();
        assert_eq!((si.red_pos, si.green_pos, si.blue_pos), (16, 8, 0));
        assert_eq!((si.lfb_depth, si.lfb_linelength), (32, 5120));
        assert_eq!(si.lfb_size, 5120 * 800);
        assert_eq!(si.pages, 1);
        assert_eq!(
            si.pixel_format().unwrap().efidrm_format(),
            Some(Format::Xrgb8888)
        );
        let rgb = mode(GopPixelFormat::RgbReserved8).screen_info().unwrap();
        assert_eq!(
            rgb.pixel_format().unwrap().efidrm_format(),
            Some(Format::Xbgr8888)
        );
    }

    #[test]
    fn bitmask_565() {
        let mut m = mode(GopPixelFormat::BitMask);
        m.masks = [0xf800, 0x07e0, 0x001f, 0];
        m.pixels_per_scan_line = 1288;
        let si = m.screen_info().unwrap();
        assert_eq!((si.red_pos, si.red_size), (11, 5));
        assert_eq!((si.lfb_depth, si.lfb_linelength), (16, 2576));
        assert_eq!(
            si.pixel_format().unwrap().efidrm_format(),
            Some(Format::Rgb565)
        );
        assert_eq!(mode(GopPixelFormat::BltOnly).screen_info(), None);
    }

    #[test]
    fn high_base_sets_the_capability() {
        let mut m = mode(GopPixelFormat::BgrReserved8);
        m.fb_base = 0x40_0000_0000;
        let si = m.screen_info().unwrap();
        assert_eq!(si.lfb_base(), 0x40_0000_0000);
        assert_ne!(si.capabilities & VIDEO_CAPABILITY_64BIT_BASE, 0);
    }

    #[test]
    fn find_bits_values() {
        assert_eq!(find_bits(0), (0, 0));
        assert_eq!(find_bits(0x00ff_0000), (16, 8));
        assert_eq!(find_bits(0x3ff0_0000), (20, 10));
        assert_eq!(find_bits(0x8000_0000), (31, 1));
        assert_eq!(find_bits(u32::MAX), (0, 32));
    }
}
