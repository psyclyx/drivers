//! `struct screen_info` (`include/uapi/linux/screen_info.h`): the 64-byte
//! boot-protocol record a bootloader or the EFI stub fills with the
//! firmware's display mode, and the helpers of `include/linux/screen_info.h`
//! and `drivers/video/screen_info_generic.c` that read it.

use pure_fb::{Channel, Format};
use pure_hw::ByteSource;

/// Bytes in `struct screen_info`.
pub const SCREEN_INFO_LEN: usize = 0x40;

/// `VIDEO_TYPE_MDA`.
pub const VIDEO_TYPE_MDA: u8 = 0x10;
/// `VIDEO_TYPE_CGA`.
pub const VIDEO_TYPE_CGA: u8 = 0x11;
/// `VIDEO_TYPE_EGAM`.
pub const VIDEO_TYPE_EGAM: u8 = 0x20;
/// `VIDEO_TYPE_EGAC`.
pub const VIDEO_TYPE_EGAC: u8 = 0x21;
/// `VIDEO_TYPE_VGAC`.
pub const VIDEO_TYPE_VGAC: u8 = 0x22;
/// `VIDEO_TYPE_VLFB`: VESA VGA in graphic mode (linear framebuffer).
pub const VIDEO_TYPE_VLFB: u8 = 0x23;
/// `VIDEO_TYPE_PICA_S3`.
pub const VIDEO_TYPE_PICA_S3: u8 = 0x30;
/// `VIDEO_TYPE_MIPS_G364`.
pub const VIDEO_TYPE_MIPS_G364: u8 = 0x31;
/// `VIDEO_TYPE_SGI`.
pub const VIDEO_TYPE_SGI: u8 = 0x33;
/// `VIDEO_TYPE_TGAC`.
pub const VIDEO_TYPE_TGAC: u8 = 0x40;
/// `VIDEO_TYPE_SUN`.
pub const VIDEO_TYPE_SUN: u8 = 0x50;
/// `VIDEO_TYPE_SUNPCI`.
pub const VIDEO_TYPE_SUNPCI: u8 = 0x51;
/// `VIDEO_TYPE_PMAC`.
pub const VIDEO_TYPE_PMAC: u8 = 0x60;
/// `VIDEO_TYPE_EFI`: EFI graphic mode (GOP).
pub const VIDEO_TYPE_EFI: u8 = 0x70;

/// `VIDEO_CAPABILITY_SKIP_QUIRKS`.
pub const VIDEO_CAPABILITY_SKIP_QUIRKS: u32 = 1 << 0;
/// `VIDEO_CAPABILITY_64BIT_BASE`: `ext_lfb_base` holds the high half.
pub const VIDEO_CAPABILITY_64BIT_BASE: u32 = 1 << 1;

/// `struct screen_info`, every field.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(missing_docs)]
pub struct ScreenInfo {
    pub orig_x: u8,
    pub orig_y: u8,
    pub ext_mem_k: u16,
    pub orig_video_page: u16,
    pub orig_video_mode: u8,
    pub orig_video_cols: u8,
    pub flags: u8,
    pub orig_video_ega_bx: u16,
    pub orig_video_lines: u8,
    /// The `VIDEO_TYPE_*` (despite the name).
    pub orig_video_is_vga: u8,
    pub orig_video_points: u16,
    pub lfb_width: u16,
    pub lfb_height: u16,
    pub lfb_depth: u16,
    pub lfb_base: u32,
    /// Bytes for EFI; 64 KiB units for VESA (`VIDEO_TYPE_VLFB`).
    pub lfb_size: u32,
    pub cl_magic: u16,
    pub cl_offset: u16,
    pub lfb_linelength: u16,
    pub red_size: u8,
    pub red_pos: u8,
    pub green_size: u8,
    pub green_pos: u8,
    pub blue_size: u8,
    pub blue_pos: u8,
    pub rsvd_size: u8,
    pub rsvd_pos: u8,
    pub vesapm_seg: u16,
    pub vesapm_off: u16,
    pub pages: u16,
    pub vesa_attributes: u16,
    pub capabilities: u32,
    pub ext_lfb_base: u32,
}

/// `struct pixel_format` (`include/video/pixel_format.h`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PixelFormat {
    /// `indexed`: a palette index of `bits` bits.
    Indexed {
        /// `bits_per_pixel`.
        bits_per_pixel: u8,
        /// `index.length`.
        bits: u8,
    },
    /// Direct colour.
    Direct {
        /// `bits_per_pixel`.
        bits_per_pixel: u8,
        /// `red`.
        red: Channel,
        /// `green`.
        green: Channel,
        /// `blue`.
        blue: Channel,
    },
}

impl ScreenInfo {
    /// Decode the 64-byte record (missing bytes read as zero).
    pub fn read(src: &(impl ByteSource + ?Sized)) -> Self {
        let mut b = [0u8; SCREEN_INFO_LEN];
        let n = src.len().min(SCREEN_INFO_LEN);
        src.read_into(0, &mut b[..n]);
        let b = &b[..];
        let u16_at = |o: usize| b.u16_at(o);
        Self {
            orig_x: b[0x00],
            orig_y: b[0x01],
            ext_mem_k: u16_at(0x02),
            orig_video_page: u16_at(0x04),
            orig_video_mode: b[0x06],
            orig_video_cols: b[0x07],
            flags: b[0x08],
            orig_video_ega_bx: u16_at(0x0a),
            orig_video_lines: b[0x0e],
            orig_video_is_vga: b[0x0f],
            orig_video_points: u16_at(0x10),
            lfb_width: u16_at(0x12),
            lfb_height: u16_at(0x14),
            lfb_depth: u16_at(0x16),
            lfb_base: b.u32_at(0x18),
            lfb_size: b.u32_at(0x1c),
            cl_magic: u16_at(0x20),
            cl_offset: u16_at(0x22),
            lfb_linelength: u16_at(0x24),
            red_size: b[0x26],
            red_pos: b[0x27],
            green_size: b[0x28],
            green_pos: b[0x29],
            blue_size: b[0x2a],
            blue_pos: b[0x2b],
            rsvd_size: b[0x2c],
            rsvd_pos: b[0x2d],
            vesapm_seg: u16_at(0x2e),
            vesapm_off: u16_at(0x30),
            pages: u16_at(0x32),
            vesa_attributes: u16_at(0x34),
            capabilities: b.u32_at(0x36),
            ext_lfb_base: b.u32_at(0x3a),
        }
    }

    /// Encode the 64-byte record (what the EFI stub hands the kernel).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; SCREEN_INFO_LEN] {
        let mut b = [0u8; SCREEN_INFO_LEN];
        let mut p16 = |o: usize, v: u16| b[o..o + 2].copy_from_slice(&v.to_le_bytes());
        p16(0x02, self.ext_mem_k);
        p16(0x04, self.orig_video_page);
        p16(0x0a, self.orig_video_ega_bx);
        p16(0x10, self.orig_video_points);
        p16(0x12, self.lfb_width);
        p16(0x14, self.lfb_height);
        p16(0x16, self.lfb_depth);
        p16(0x20, self.cl_magic);
        p16(0x22, self.cl_offset);
        p16(0x24, self.lfb_linelength);
        p16(0x2e, self.vesapm_seg);
        p16(0x30, self.vesapm_off);
        p16(0x32, self.pages);
        p16(0x34, self.vesa_attributes);
        b[0x18..0x1c].copy_from_slice(&self.lfb_base.to_le_bytes());
        b[0x1c..0x20].copy_from_slice(&self.lfb_size.to_le_bytes());
        b[0x36..0x3a].copy_from_slice(&self.capabilities.to_le_bytes());
        b[0x3a..0x3e].copy_from_slice(&self.ext_lfb_base.to_le_bytes());
        b[0x00] = self.orig_x;
        b[0x01] = self.orig_y;
        b[0x06] = self.orig_video_mode;
        b[0x07] = self.orig_video_cols;
        b[0x08] = self.flags;
        b[0x0e] = self.orig_video_lines;
        b[0x0f] = self.orig_video_is_vga;
        b[0x26] = self.red_size;
        b[0x27] = self.red_pos;
        b[0x28] = self.green_size;
        b[0x29] = self.green_pos;
        b[0x2a] = self.blue_size;
        b[0x2b] = self.blue_pos;
        b[0x2c] = self.rsvd_size;
        b[0x2d] = self.rsvd_pos;
        b
    }

    /// `screen_info_video_type()`: the `VIDEO_TYPE_*` in effect, 0 when the
    /// display is off or unknown. Text modes are classified as Linux does.
    #[must_use]
    pub const fn video_type(&self) -> u8 {
        let t = self.orig_video_is_vga;
        if t == 0 {
            return 0;
        }
        if matches!(
            t,
            VIDEO_TYPE_MDA
                | VIDEO_TYPE_CGA
                | VIDEO_TYPE_EGAM
                | VIDEO_TYPE_EGAC
                | VIDEO_TYPE_VGAC
                | VIDEO_TYPE_VLFB
                | VIDEO_TYPE_PICA_S3
                | VIDEO_TYPE_MIPS_G364
                | VIDEO_TYPE_SGI
                | VIDEO_TYPE_TGAC
                | VIDEO_TYPE_SUN
                | VIDEO_TYPE_SUNPCI
                | VIDEO_TYPE_PMAC
                | VIDEO_TYPE_EFI
        ) {
            return t;
        }
        if self.orig_video_lines == 0 || self.orig_video_cols == 0 {
            return 0;
        }
        let mono_ega = self.orig_video_ega_bx & 0xff != 0x10;
        if self.orig_video_mode == 0x07 {
            return if mono_ega {
                VIDEO_TYPE_EGAM
            } else {
                VIDEO_TYPE_MDA
            };
        }
        if mono_ega {
            // orig_video_isVGA is nonzero here.
            return VIDEO_TYPE_VGAC;
        }
        VIDEO_TYPE_CGA
    }

    /// `__screen_info_has_lfb()`: VESA or EFI.
    #[must_use]
    pub const fn has_lfb(&self) -> bool {
        matches!(self.video_type(), VIDEO_TYPE_VLFB | VIDEO_TYPE_EFI)
    }

    /// `__screen_info_lfb_base()`: with `ext_lfb_base` when
    /// `VIDEO_CAPABILITY_64BIT_BASE`.
    #[must_use]
    pub const fn lfb_base(&self) -> u64 {
        let mut base = self.lfb_base as u64;
        if self.capabilities & VIDEO_CAPABILITY_64BIT_BASE != 0 {
            base |= (self.ext_lfb_base as u64) << 32;
        }
        base
    }

    /// `__screen_info_set_lfb_base()`.
    pub const fn set_lfb_base(&mut self, base: u64) {
        self.lfb_base = base as u32;
        self.ext_lfb_base = (base >> 32) as u32;
        if self.ext_lfb_base != 0 {
            self.capabilities |= VIDEO_CAPABILITY_64BIT_BASE;
        } else {
            self.capabilities &= !VIDEO_CAPABILITY_64BIT_BASE;
        }
    }

    /// `__screen_info_lfb_size()`: bytes (VESA's 64 KiB units scaled).
    #[must_use]
    pub const fn lfb_size(&self) -> u64 {
        let size = self.lfb_size as u64;
        if self.video_type() == VIDEO_TYPE_VLFB {
            size << 16
        } else {
            size
        }
    }

    /// `__screen_info_lfb_bits_per_pixel()`: `lfb_depth`, or above 8 bits
    /// the highest channel end (some firmware reports depth 24 for a
    /// 32-bit pixel).
    #[must_use]
    pub const fn bits_per_pixel(&self) -> u32 {
        let mut bpp = self.lfb_depth as u32;
        if bpp > 8 {
            let ends = [
                self.red_size as u32 + self.red_pos as u32,
                self.green_size as u32 + self.green_pos as u32,
                self.blue_size as u32 + self.blue_pos as u32,
                self.rsvd_size as u32 + self.rsvd_pos as u32,
            ];
            let mut i = 0;
            while i < ends.len() {
                if ends[i] > bpp {
                    bpp = ends[i];
                }
                i += 1;
            }
        }
        bpp
    }

    /// `screen_info_pixel_format()`: `None` for anything but VESA/EFI or a
    /// depth above 255 bits.
    #[must_use]
    pub const fn pixel_format(&self) -> Option<PixelFormat> {
        if !self.has_lfb() {
            return None;
        }
        let bpp = self.bits_per_pixel();
        if bpp > u8::MAX as u32 {
            return None;
        }
        if self.lfb_depth > 8 {
            Some(PixelFormat::Direct {
                bits_per_pixel: bpp as u8,
                red: Channel::new(self.red_pos, self.red_size),
                green: Channel::new(self.green_pos, self.green_size),
                blue: Channel::new(self.blue_pos, self.blue_size),
            })
        } else {
            Some(PixelFormat::Indexed {
                bits_per_pixel: bpp as u8,
                bits: self.lfb_depth as u8,
            })
        }
    }
}

/// `efidrm_get_format_si()`'s table: the direct-colour layouts EFI and VESA
/// framebuffers are bound with (`PIXEL_FORMAT_*` → `DRM_FORMAT_*`).
pub const EFIDRM_FORMATS: [Format; 6] = [
    Format::Xrgb1555,
    Format::Rgb565,
    Format::Rgb888,
    Format::Xrgb8888,
    Format::Xbgr8888,
    Format::Xrgb2101010,
];

impl PixelFormat {
    /// `drm_sysfb_get_format()` over [`EFIDRM_FORMATS`]: the format whose
    /// layout equals this one exactly (alpha absent), `None` otherwise.
    #[must_use]
    pub fn efidrm_format(&self) -> Option<Format> {
        let PixelFormat::Direct {
            bits_per_pixel,
            red,
            green,
            blue,
        } = *self
        else {
            return None;
        };
        let f = Format::from_channels(u32::from(bits_per_pixel), red, green, blue, Channel::NONE)?;
        EFIDRM_FORMATS.contains(&f).then_some(f)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn efi_xrgb() -> ScreenInfo {
        ScreenInfo {
            orig_video_is_vga: VIDEO_TYPE_EFI,
            lfb_width: 1024,
            lfb_height: 768,
            lfb_depth: 32,
            lfb_base: 0x8000_0000,
            lfb_size: 1024 * 768 * 4,
            lfb_linelength: 4096,
            red_size: 8,
            red_pos: 16,
            green_size: 8,
            green_pos: 8,
            blue_size: 8,
            blue_pos: 0,
            rsvd_size: 8,
            rsvd_pos: 24,
            ..ScreenInfo::default()
        }
    }

    #[test]
    fn bytes_roundtrip_at_uapi_offsets() {
        let mut si = efi_xrgb();
        si.set_lfb_base(0x1_2345_6000);
        let b = si.to_bytes();
        assert_eq!(b[0x0f], VIDEO_TYPE_EFI);
        assert_eq!(u16::from_le_bytes([b[0x12], b[0x13]]), 1024);
        assert_eq!(
            u32::from_le_bytes([b[0x18], b[0x19], b[0x1a], b[0x1b]]),
            0x2345_6000
        );
        assert_eq!(u32::from_le_bytes([b[0x3a], b[0x3b], b[0x3c], b[0x3d]]), 1);
        assert_eq!(ScreenInfo::read(&b), si);
        assert_eq!(si.lfb_base(), 0x1_2345_6000);
        si.set_lfb_base(0x4000);
        assert_eq!(si.capabilities & VIDEO_CAPABILITY_64BIT_BASE, 0);
    }

    #[test]
    fn video_types() {
        let mut si = ScreenInfo::default();
        assert_eq!(si.video_type(), 0);
        si.orig_video_is_vga = 1;
        assert_eq!(si.video_type(), 0, "text mode not initialised");
        si.orig_video_lines = 25;
        si.orig_video_cols = 80;
        assert_eq!(si.video_type(), VIDEO_TYPE_VGAC);
        si.orig_video_mode = 7;
        assert_eq!(si.video_type(), VIDEO_TYPE_EGAM);
        si.orig_video_ega_bx = 0x10;
        assert_eq!(si.video_type(), VIDEO_TYPE_MDA);
        si.orig_video_mode = 3;
        assert_eq!(si.video_type(), VIDEO_TYPE_CGA);
        assert_eq!(efi_xrgb().video_type(), VIDEO_TYPE_EFI);
    }

    #[test]
    fn formats_and_sizes() {
        let si = efi_xrgb();
        assert_eq!(si.bits_per_pixel(), 32);
        assert_eq!(
            si.pixel_format().unwrap().efidrm_format(),
            Some(Format::Xrgb8888)
        );
        // Depth 24 with a 32-bit pixel (rsvd at 24) still counts 32 bits.
        let d24 = ScreenInfo {
            lfb_depth: 24,
            ..si
        };
        assert_eq!(d24.bits_per_pixel(), 32);
        let vesa = ScreenInfo {
            orig_video_is_vga: VIDEO_TYPE_VLFB,
            lfb_size: 48,
            ..si
        };
        assert_eq!(vesa.lfb_size(), 48 << 16);
        let c8 = ScreenInfo { lfb_depth: 8, ..si };
        assert!(matches!(
            c8.pixel_format(),
            Some(PixelFormat::Indexed { bits: 8, .. })
        ));
        assert_eq!(c8.pixel_format().unwrap().efidrm_format(), None);
    }
}
