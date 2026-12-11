//! The generic system framebuffer glue: turning `screen_info` into a
//! `simple-framebuffer` device (`drivers/firmware/sysfb_simplefb.c`) and
//! following the framebuffer when PCI resource assignment moves the BAR
//! it lives in (`drivers/video/screen_info_pci.c`).

use crate::ctrl::{MemRange, PlatformData, page_align};
use crate::error::{Invalid, Result};
use crate::wire::formats::SIMPLEFB_FORMATS;
use crate::wire::screen_info::{ScreenInfo, VIDEO_TYPE_EFI, VIDEO_TYPE_VLFB};

/// `sysfb_parse_mode()`: the `simple-framebuffer` description of a VESA or
/// EFI mode whose bits per pixel and red/green/blue placement match a
/// `SIMPLEFB_FORMATS` row without alpha; `None` otherwise (Linux then
/// registers `efifb`/`vesafb` instead).
#[must_use]
pub fn parse_mode(si: &ScreenInfo) -> Option<PlatformData<'static>> {
    let t = si.orig_video_is_vga;
    if t != VIDEO_TYPE_VLFB && t != VIDEO_TYPE_EFI {
        return None;
    }
    let bpp = si.bits_per_pixel();
    SIMPLEFB_FORMATS
        .iter()
        .filter(|f| f.transp.len == 0)
        .find(|f| {
            bpp == f.bits_per_pixel
                && si.red_size == f.red.len
                && si.red_pos == f.red.offset
                && si.green_size == f.green.len
                && si.green_pos == f.green.offset
                && si.blue_size == f.blue.len
                && si.blue_pos == f.blue.offset
        })
        .map(|f| PlatformData {
            width: si.lfb_width.into(),
            height: si.lfb_height.into(),
            stride: si.lfb_linelength.into(),
            format: f.name,
        })
}

/// `sysfb_create_simplefb()`'s memory resource for `mode`: from the
/// (64-bit) base, `PAGE_ALIGN(height * stride)` bytes, refused when the
/// base is 0, the visible framebuffer exceeds `lfb_size` (VESA's in 64 KiB
/// units), or the range wraps.
pub fn create_simplefb(si: &ScreenInfo, mode: &PlatformData<'_>) -> Result<MemRange> {
    let base = si.lfb_base();
    if base == 0 {
        return Err(Invalid::NoBase.into());
    }
    let mut size = u64::from(si.lfb_size);
    if si.orig_video_is_vga == VIDEO_TYPE_VLFB {
        size <<= 16;
    }
    // Linux computes this in a u32; a description that overflows it is
    // nonsense either way.
    let length = u64::from(mode.height) * u64::from(mode.stride);
    if length > size {
        return Err(Invalid::VramTooSmall {
            need: length,
            have: size,
        }
        .into());
    }
    let length = page_align(length).ok_or(Invalid::TooLarge)?;
    // res.end = start + length - 1 must be above start.
    match base.checked_add(length) {
        Some(_) if length > 0 => Ok(MemRange::new(base, length)),
        _ => Err(Invalid::TooLarge.into()),
    }
}

/// Where in a PCI function's BARs the firmware framebuffer lives
/// (`screen_info_fixup_lfb`): BAR index, offset into it, and the BAR's
/// start when firmware described it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LfbBar {
    /// `screen_info_lfb_bar`.
    pub bar: usize,
    /// `screen_info_lfb_offset`.
    pub offset: u64,
    /// `screen_info_lfb_res_start`: the framebuffer base at boot.
    pub res_start: u64,
}

/// `screen_info_fixup_lfb()` for one display function: the memory BAR
/// (`bars[i]`, as `(start, len)`; `len == 0` for an absent or I/O BAR) that
/// wholly contains the framebuffer `[lfb_base, lfb_base + lfb_size)`.
#[must_use]
pub fn find_lfb_bar(si: &ScreenInfo, bars: &[MemRange]) -> Option<LfbBar> {
    if !si.has_lfb() {
        return None;
    }
    let fb = MemRange::new(si.lfb_base(), si.lfb_size());
    if fb.start == 0 || fb.len == 0 {
        return None;
    }
    bars.iter()
        .position(|b| b.len > 0 && b.contains(&fb))
        .map(|i| LfbBar {
            bar: i,
            offset: fb.start - bars[i].start,
            res_start: fb.start,
        })
}

/// What [`relocate`] decided.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Relocation {
    /// The BAR did not move (or moved back): nothing to do.
    Unchanged,
    /// The framebuffer is now at this base; `screen_info` was updated.
    Moved(u64),
    /// The BAR moved somewhere the framebuffer no longer fits: Linux
    /// disables the firmware framebuffer ("Invalid relocating").
    Invalid,
}

/// `screen_info_apply_fixups()`: after the PCI core (re)assigned `bar`, move
/// the framebuffer base by the same amount if it still fits
/// (`__screen_info_relocation_is_valid`).
pub fn relocate(si: &mut ScreenInfo, lfb: &LfbBar, bar: MemRange) -> Relocation {
    // Linux compares the BAR's start with the framebuffer's original base
    // (`pr->start != screen_info_lfb_res_start`), which only equals the
    // BAR start when the framebuffer is at offset 0. Kept as is.
    if bar.start == lfb.res_start {
        return Relocation::Unchanged;
    }
    let size = si.lfb_size();
    if lfb.offset > bar.len || size > bar.len || bar.len - size < lfb.offset {
        return Relocation::Invalid;
    }
    let Some(base) = bar.start.checked_add(lfb.offset) else {
        return Relocation::Invalid;
    };
    si.set_lfb_base(base);
    Relocation::Moved(base)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::screen_info::VIDEO_TYPE_EFI;

    fn efi() -> ScreenInfo {
        ScreenInfo {
            orig_video_is_vga: VIDEO_TYPE_EFI,
            lfb_width: 800,
            lfb_height: 600,
            lfb_depth: 32,
            lfb_base: 0xc000_0000,
            lfb_size: 800 * 600 * 4,
            lfb_linelength: 3200,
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
    fn parse_and_create() {
        let si = efi();
        let pd = parse_mode(&si).unwrap();
        assert_eq!(pd.format, "x8r8g8b8");
        assert_eq!((pd.width, pd.height, pd.stride), (800, 600, 3200));
        let r = create_simplefb(&si, &pd).unwrap();
        assert_eq!(r, MemRange::new(0xc000_0000, 1_921_024));
        // VESA counts lfb_size in 64 KiB units.
        let vesa = ScreenInfo {
            orig_video_is_vga: VIDEO_TYPE_VLFB,
            lfb_size: 30,
            ..si
        };
        assert_eq!(create_simplefb(&vesa, &pd).unwrap().len, 1_921_024);
        let small = ScreenInfo {
            lfb_size: 1000,
            ..si
        };
        assert!(create_simplefb(&small, &pd).is_err());
        assert!(parse_mode(&ScreenInfo { blue_pos: 1, ..si }).is_none());
        assert!(
            parse_mode(&ScreenInfo {
                orig_video_is_vga: 0x22,
                ..si
            })
            .is_none()
        );
    }

    #[test]
    fn relocation_follows_the_bar() {
        let mut si = efi();
        let bars = [
            MemRange::new(0xc000_0000, 16 << 20),
            MemRange::default(),
            MemRange::new(0xc100_0000, 0x1000),
        ];
        let lfb = find_lfb_bar(&si, &bars).unwrap();
        assert_eq!(
            lfb,
            LfbBar {
                bar: 0,
                offset: 0,
                res_start: 0xc000_0000
            }
        );
        assert_eq!(relocate(&mut si, &lfb, bars[0]), Relocation::Unchanged);
        assert_eq!(
            relocate(&mut si, &lfb, MemRange::new(0x8000_0000, 16 << 20)),
            Relocation::Moved(0x8000_0000)
        );
        assert_eq!(si.lfb_base(), 0x8000_0000);
        assert_eq!(
            relocate(&mut si, &lfb, MemRange::new(0x9000_0000, 0x1000)),
            Relocation::Invalid
        );
        assert!(find_lfb_bar(&si, &bars[1..]).is_none());
    }
}
