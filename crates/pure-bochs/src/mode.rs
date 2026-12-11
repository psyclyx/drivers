//! The pure arithmetic of mode setting and panning: which modes fit
//! (`bochs_mode_config_mode_valid`), the layout `bochs_hw_setmode`
//! programs, and the virtual-width/offset triple `bochs_hw_setbase`
//! derives from a scanout address. No registers here; the
//! [`Controller`](crate::Controller) writes what these compute.

use pure_fb::{Format, Geometry};

/// `bochs_hw_setmode` always programs 32 bits per pixel.
pub const BPP: u16 = 32;
/// Bytes per pixel at [`BPP`].
pub const CPP: u32 = 4;
/// `dev->mode_config.max_width` / `max_height` (`bochs_kms_init`).
pub const MAX_DIM: u32 = 8192;
/// The device ignores the low three bits of `XRES` and `VIRT_WIDTH`
/// (QEMU `vbe_fixup_regs()`: `r[XRES] &= ~7u`), so a width that is not a
/// multiple of 8 would scan out a different mode than the one set.
pub const WIDTH_ALIGN: u32 = 8;

/// `enum drm_mode_status`, the values the checks below produce.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModeStatus {
    /// `MODE_OK`.
    Ok,
    /// `MODE_BAD_WIDTH`: zero pitch (`drm_format_info_min_pitch` == 0), or
    /// a width the DISPI registers cannot hold exactly.
    BadWidth,
    /// `MODE_MEM`: `vdisplay > fb_size / pitch`.
    Mem,
    /// `MODE_BAD_HVALUE`/`MODE_BAD_VVALUE`: above `mode_config.max_*` or
    /// a zero height.
    BadSize,
}

/// `bochs_mode_config_mode_valid()` plus the mode-config limits drm core
/// applies first, plus the device's 8-pixel width granularity.
#[must_use]
pub const fn mode_valid(width: u32, height: u32, fb_size: u64) -> ModeStatus {
    if width > MAX_DIM || height > MAX_DIM || height == 0 {
        return ModeStatus::BadSize;
    }
    let pitch = width as u64 * CPP as u64;
    if pitch == 0 || !width.is_multiple_of(WIDTH_ALIGN) {
        return ModeStatus::BadWidth;
    }
    if height as u64 > fb_size / pitch {
        return ModeStatus::Mem;
    }
    ModeStatus::Ok
}

/// What `bochs_hw_setmode` programs for a mode (`bochs->xres`, `yres`,
/// `bpp`, `stride`, `yres_virtual`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// `XRES`.
    pub xres: u16,
    /// `YRES`.
    pub yres: u16,
    /// `BPP` (always [`BPP`]).
    pub bpp: u16,
    /// Bytes per line: `xres * bpp / 8`.
    pub stride: u32,
    /// `VIRT_HEIGHT`: whole lines of VRAM at that stride,
    /// `fb_size / stride`, saturated to the 16-bit register (Linux stores
    /// it in a `u16` and truncates; saturating keeps it a lower bound).
    pub yres_virtual: u16,
}

impl Layout {
    /// The layout for a mode that passed [`mode_valid`].
    #[must_use]
    pub const fn new(xres: u16, yres: u16, fb_size: u64) -> Self {
        let stride = xres as u32 * CPP;
        let lines = if stride == 0 {
            0
        } else {
            fb_size / stride as u64
        };
        Self {
            xres,
            yres,
            bpp: BPP,
            stride,
            yres_virtual: if lines > u16::MAX as u64 {
                u16::MAX
            } else {
                lines as u16
            },
        }
    }

    /// Whole screens that fit in VRAM at this stride (2 or more allows
    /// page flipping).
    #[must_use]
    pub const fn pages(&self) -> u32 {
        if self.yres == 0 {
            0
        } else {
            self.yres_virtual as u32 / self.yres as u32
        }
    }

    /// VRAM byte offset of page `n` (`n * yres * stride`).
    #[must_use]
    pub const fn page_offset(&self, n: u32) -> u64 {
        n as u64 * self.yres as u64 * self.stride as u64
    }

    /// The scanout as a `pure_fb` geometry: `XRGB8888` (`bochs` scans out
    /// little-endian `XRGB8888` unless the byte order was switched for
    /// `BGRX8888`), `xres` by `yres` at `stride`.
    #[must_use]
    pub const fn geometry(&self) -> Option<Geometry> {
        match Geometry::new(
            self.xres as u32,
            self.yres as u32,
            self.stride,
            Format::Xrgb8888,
        ) {
            Ok(g) => Some(g),
            Err(_) => None,
        }
    }
}

/// The DISPI registers `bochs_hw_setbase` writes for a scanout.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pan {
    /// `VIRT_WIDTH`: the stride in pixels.
    pub virt_width: u16,
    /// `X_OFFSET`.
    pub x_offset: u16,
    /// `Y_OFFSET`.
    pub y_offset: u16,
}

/// `bochs_hw_setbase(x, y, stride, addr)`: scan out from VRAM byte
/// `addr + y * stride + x * bpp / 8` with lines `stride` bytes apart.
/// `offset / stride` becomes `Y_OFFSET` and the remainder `X_OFFSET`.
///
/// `None` where Linux would program a value the registers cannot hold:
/// a zero stride, a stride that is not a whole number of pixels or not a
/// multiple of 8 pixels (the device rounds `VIRT_WIDTH` down), an `addr`
/// that is not on a pixel boundary (the remainder would be a fraction of
/// a pixel and `X_OFFSET` would silently drop it; Linux always passes 0),
/// or a width/offset above 16 bits. `bpp` must be a nonzero multiple of 8.
#[must_use]
pub const fn pan(x: u32, y: u32, stride: u32, addr: u64, bpp: u16) -> Option<Pan> {
    if bpp == 0 || !bpp.is_multiple_of(8) || stride == 0 {
        return None;
    }
    let cpp = (bpp / 8) as u64;
    let stride = stride as u64;
    if !stride.is_multiple_of(cpp) || !addr.is_multiple_of(cpp) {
        return None;
    }
    let vwidth = stride / cpp;
    if !vwidth.is_multiple_of(WIDTH_ALIGN as u64) || vwidth > u16::MAX as u64 {
        return None;
    }
    // addr < 2^64, y * stride < 2^64, x * cpp < 2^35: checked adds.
    let Some(off) = addr.checked_add(y as u64 * stride) else {
        return None;
    };
    let Some(off) = off.checked_add(x as u64 * cpp) else {
        return None;
    };
    let vy = off / stride;
    let vx = (off % stride) / cpp;
    if vy > u16::MAX as u64 {
        return None;
    }
    Some(Pan {
        virt_width: vwidth as u16,
        x_offset: vx as u16,
        y_offset: vy as u16,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mode_valid_matches_linux() {
        let sixteen_mb = 16 << 20;
        assert_eq!(mode_valid(1024, 768, sixteen_mb), ModeStatus::Ok);
        assert_eq!(mode_valid(1920, 1080, sixteen_mb), ModeStatus::Ok);
        // 4096 * 4 = 16 KiB a line: 1024 lines in 16 MiB.
        assert_eq!(mode_valid(4096, 1024, sixteen_mb), ModeStatus::Ok);
        assert_eq!(mode_valid(4096, 1025, sixteen_mb), ModeStatus::Mem);
        assert_eq!(mode_valid(0, 768, sixteen_mb), ModeStatus::BadWidth);
        assert_eq!(mode_valid(1366, 768, sixteen_mb), ModeStatus::BadWidth);
        assert_eq!(mode_valid(8200, 8, sixteen_mb), ModeStatus::BadSize);
        assert_eq!(mode_valid(8, 0, sixteen_mb), ModeStatus::BadSize);
    }

    /// Every width the device can show, for every QEMU `vgamem` size, at
    /// the largest height that fits and one line more: the boundary is
    /// exact and the layout fits (the Kani harnesses cover any height and
    /// VRAM size for fixed widths).
    #[test]
    fn every_width_at_its_memory_boundary() {
        for mb in [1u64, 4, 8, 16, 32, 64, 128, 256] {
            let fb = mb << 20;
            for w in (8..=MAX_DIM).step_by(8) {
                let pitch = u64::from(w) * u64::from(CPP);
                let fit = (fb / pitch).min(u64::from(MAX_DIM)) as u32;
                if fit == 0 {
                    assert_eq!(mode_valid(w, 1, fb), ModeStatus::Mem);
                    continue;
                }
                assert_eq!(
                    mode_valid(w, fit, fb),
                    ModeStatus::Ok,
                    "{w}x{fit} in {mb} MiB"
                );
                assert_ne!(mode_valid(w, fit + 1, fb), ModeStatus::Ok);
                for h in [1, fit] {
                    let l = Layout::new(w as u16, h as u16, fb);
                    assert!(l.yres <= l.yres_virtual);
                    assert!(u64::from(l.yres_virtual) * u64::from(l.stride) <= fb);
                    assert!(l.geometry().is_some());
                }
            }
        }
    }

    #[test]
    fn layout_and_pages() {
        let l = Layout::new(1024, 768, 16 << 20);
        assert_eq!(l.stride, 4096);
        assert_eq!(l.yres_virtual, 4096);
        assert_eq!(l.pages(), 5);
        assert_eq!(l.page_offset(1), 768 * 4096);
        let g = l.geometry().unwrap();
        assert_eq!((g.width(), g.height(), g.stride()), (1024, 768, 4096));
        // 256 MiB at 8 pixels a line saturates the 16-bit register.
        assert_eq!(Layout::new(8, 8, 256 << 20).yres_virtual, u16::MAX);
    }

    #[test]
    fn pan_is_setbase() {
        // Page 1 of 1024x768: Y_OFFSET 768.
        assert_eq!(
            pan(0, 0, 4096, 768 * 4096, 32),
            Some(Pan {
                virt_width: 1024,
                x_offset: 0,
                y_offset: 768
            })
        );
        // A plane at (16, 2) on a 2048-pixel-wide virtual screen.
        assert_eq!(
            pan(16, 2, 8192, 0, 32),
            Some(Pan {
                virt_width: 2048,
                x_offset: 16,
                y_offset: 2
            })
        );
        assert_eq!(pan(0, 0, 0, 0, 32), None);
        assert_eq!(pan(0, 0, 4098, 0, 32), None);
        assert_eq!(pan(0, 0, 4096, 2, 32), None);
        assert_eq!(pan(0, 0, 4 * 1028, 0, 32), None);
        assert_eq!(pan(0, 0, 4096, 4096 * 0x1_0000, 32), None);
        assert_eq!(pan(0, 0, 4096, u64::MAX, 32), None);
    }
}
