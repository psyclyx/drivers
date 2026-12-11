//! The two binding paths and the bound framebuffer.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Config::for_platform_data`] | `simpledrm_device_create` with `simplefb_get_*_pd`/`_of` (`simplefb_parse_pd`/`simplefb_parse_dt` in fbdev) |
//! | [`Config::for_screen_info`] | `efidrm_device_create` / `vesadrm_device_create`: `drm_sysfb_get_{width,height,stride,visible_size}_si`, `efidrm_get_format_si` |
//! | [`Controller::new`] | the size-against-memory check before `devm_memremap(.., MEMREMAP_WC)` |
//! | [`Controller::surface`] | `screen_base` / `iosys_map` the shadow plane copies into |

use pure_fb::{Format, Geometry, Surface};

use crate::error::{Error, Invalid, Result, Unsupported};
use crate::wire::formats::by_name;
use crate::wire::screen_info::{PixelFormat, ScreenInfo, VIDEO_TYPE_EFI, VIDEO_TYPE_VLFB};

/// The page size `PAGE_ALIGN` rounds to.
pub const PAGE_SIZE: u64 = 4096;

/// `PAGE_ALIGN(x)`, `None` on overflow (`simpledrm`'s
/// "page-aligned framebuffer exceeds maximum").
#[must_use]
pub const fn page_align(x: u64) -> Option<u64> {
    match x.checked_add(PAGE_SIZE - 1) {
        Some(v) => Some(v & !(PAGE_SIZE - 1)),
        None => None,
    }
}

/// `INT_MAX`: the bound `drm_sysfb_get_validated_int` puts on a stride.
const INT_MAX: u64 = i32::MAX as u64;

/// A physical memory range (`struct resource` of type `IORESOURCE_MEM`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MemRange {
    /// First byte.
    pub start: u64,
    /// Length in bytes.
    pub len: u64,
}

impl MemRange {
    /// `start..start + len`.
    #[must_use]
    pub const fn new(start: u64, len: u64) -> Self {
        Self { start, len }
    }
    /// Does it hold `other` entirely?
    #[must_use]
    pub const fn contains(&self, other: &MemRange) -> bool {
        other.start >= self.start
            && other.len <= self.len
            && other.start - self.start <= self.len - other.len
    }
}

/// `struct simplefb_platform_data`, or the `width`/`height`/`stride`/
/// `format` properties of a `simple-framebuffer` device-tree node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PlatformData<'a> {
    /// `width`.
    pub width: u32,
    /// `height`.
    pub height: u32,
    /// `stride` (0: the tightest).
    pub stride: u32,
    /// `format`: a `SIMPLEFB_FORMATS` name.
    pub format: &'a str,
}

/// Where a configuration came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// `simple-framebuffer` (device tree or platform data): `simpledrm`.
    SimpleFramebuffer,
    /// `screen_info` from EFI GOP: `efidrm`.
    Efi,
    /// `screen_info` from VESA BIOS: `vesadrm`.
    Vesa,
}

/// A validated firmware framebuffer description.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Width in pixels.
    pub width: u32,
    /// Height in lines.
    pub height: u32,
    /// Bytes per line.
    pub stride: u32,
    /// Pixel format.
    pub format: Format,
    /// The framebuffer memory.
    pub mem: MemRange,
    /// The binding path.
    pub source: Source,
}

/// `drm_sysfb_get_validated_int0(.., U16_MAX)`.
const fn dim(v: u64) -> Option<u32> {
    if v == 0 || v > u16::MAX as u64 {
        None
    } else {
        Some(v as u32)
    }
}

impl Config {
    /// `simpledrm_device_create()` for platform data or a device-tree
    /// node: width and height in `1..=65535`, stride at most `INT_MAX`
    /// (0 means `drm_format_info_min_pitch`), a known format name, and
    /// `height * stride` within `mem`.
    pub fn for_platform_data(pd: &PlatformData<'_>, mem: MemRange) -> Result<Self> {
        let width = dim(pd.width.into()).ok_or(Invalid::Width(pd.width.into()))?;
        let height = dim(pd.height.into()).ok_or(Invalid::Height(pd.height.into()))?;
        if u64::from(pd.stride) > INT_MAX {
            return Err(Invalid::Stride {
                stride: pd.stride.into(),
                max: INT_MAX,
            }
            .into());
        }
        let format = by_name(pd.format).ok_or(Unsupported::FormatName)?.format;
        let stride = if pd.stride == 0 {
            let pitch = format.min_pitch(width);
            if pitch > INT_MAX {
                return Err(Invalid::Stride {
                    stride: pitch,
                    max: INT_MAX,
                }
                .into());
            }
            pitch as u32
        } else {
            pd.stride
        };
        let size = u64::from(height) * u64::from(stride);
        page_align(size).ok_or(Invalid::TooLarge)?;
        if size > mem.len {
            return Err(Invalid::VramTooSmall {
                need: size,
                have: mem.len,
            }
            .into());
        }
        Ok(Self {
            width,
            height,
            stride,
            format,
            mem,
            source: Source::SimpleFramebuffer,
        })
    }

    /// `efidrm_device_create()` / `vesadrm_device_create()` for a
    /// `screen_info`: an EFI or VESA linear framebuffer in one of
    /// `efidrm`'s six layouts, width and height in `1..=65535`, base and
    /// size nonzero, stride (`lfb_linelength`, or the tightest when 0) in
    /// `1..=size / height`.
    pub fn for_screen_info(si: &ScreenInfo) -> Result<Self> {
        let source = match si.video_type() {
            VIDEO_TYPE_EFI => Source::Efi,
            VIDEO_TYPE_VLFB => Source::Vesa,
            t => return Err(Unsupported::VideoType(t).into()),
        };
        let format = match si.pixel_format() {
            Some(p @ PixelFormat::Direct { .. }) => p.efidrm_format().ok_or(Unsupported::Layout)?,
            Some(PixelFormat::Indexed { .. }) => return Err(Unsupported::Indexed.into()),
            None => return Err(Unsupported::Layout.into()),
        };
        let width = dim(si.lfb_width.into()).ok_or(Invalid::Width(si.lfb_width.into()))?;
        let height = dim(si.lfb_height.into()).ok_or(Invalid::Height(si.lfb_height.into()))?;
        let base = si.lfb_base();
        if base == 0 {
            return Err(Invalid::NoBase.into());
        }
        let size = si.lfb_size();
        if size == 0 {
            return Err(Invalid::NoMemory.into());
        }
        let stride = if si.lfb_linelength == 0 {
            format.min_pitch(width)
        } else {
            u64::from(si.lfb_linelength)
        };
        let max = size / u64::from(height);
        if stride == 0 || stride > max || stride > INT_MAX || stride < format.min_pitch(width) {
            return Err(Invalid::Stride { stride, max }.into());
        }
        Ok(Self {
            width,
            height,
            stride: stride as u32,
            format,
            mem: MemRange::new(base, size),
            source,
        })
    }

    /// The geometry this description implies.
    pub fn geometry(&self) -> Result<Geometry> {
        Geometry::new(self.width, self.height, self.stride, self.format).map_err(|e| match e {
            pure_fb::Invalid::Pitch { need, have } => Error::Invalid(Invalid::Stride {
                stride: have.into(),
                max: need,
            }),
            pure_fb::Invalid::ZeroSize => Error::Invalid(Invalid::Width(0)),
            _ => Error::Invalid(Invalid::TooLarge),
        })
    }
}

/// A bound firmware framebuffer: the description, its geometry, and how
/// much memory to map.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Controller {
    cfg: Config,
    geom: Geometry,
}

impl Controller {
    /// Bind: the stride holds a line of pixels and the framebuffer fits the
    /// memory. Touches nothing (there is nothing to touch).
    pub fn new(cfg: Config) -> Result<Self> {
        let geom = cfg.geometry()?;
        if cfg.mem.start == 0 {
            return Err(Invalid::NoBase.into());
        }
        let need = geom.size() as u64;
        if need > cfg.mem.len {
            return Err(Invalid::VramTooSmall {
                need,
                have: cfg.mem.len,
            }
            .into());
        }
        if cfg
            .mem
            .start
            .checked_add(page_align(need).ok_or(Invalid::TooLarge)?)
            .is_none()
        {
            return Err(Invalid::TooLarge.into());
        }
        Ok(Self { cfg, geom })
    }
    /// The description.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The geometry to draw with.
    #[must_use]
    pub const fn geometry(&self) -> &Geometry {
        &self.geom
    }
    /// The range to map write-combined: from the base, `PAGE_ALIGN(height *
    /// stride)` bytes (`sysfb_create_simplefb` maps no more than the
    /// visible framebuffer even when firmware reports all of VRAM).
    #[must_use]
    pub const fn map_range(&self) -> MemRange {
        let len = match page_align(self.geom.size() as u64) {
            Some(l) => l,
            None => self.geom.size() as u64,
        };
        MemRange::new(self.cfg.mem.start, len)
    }
    /// The caller's mapping of [`map_range`](Self::map_range) as a
    /// `pure_fb` surface.
    pub fn surface<'a>(&self, mapped: &'a mut [u8]) -> Result<Surface<'a>> {
        Surface::new(mapped, self.geom).map_err(|e| match e {
            pure_fb::Invalid::BufferTooSmall { need, have } => {
                Error::Invalid(Invalid::VramTooSmall {
                    need,
                    have: have as u64,
                })
            }
            _ => Error::Invalid(Invalid::TooLarge),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn page_align_and_contains() {
        assert_eq!(page_align(0), Some(0));
        assert_eq!(page_align(1), Some(4096));
        assert_eq!(page_align(4096), Some(4096));
        assert_eq!(page_align(u64::MAX), None);
        let r = MemRange::new(0x1000, 0x3000);
        assert!(r.contains(&MemRange::new(0x1000, 0x3000)));
        assert!(r.contains(&MemRange::new(0x2000, 0x1000)));
        assert!(!r.contains(&MemRange::new(0x3000, 0x2000)));
        assert!(!r.contains(&MemRange::new(0, 0x100)));
    }

    #[test]
    fn platform_data_rules() {
        let mem = MemRange::new(0x4000_0000, 8 << 20);
        let pd = PlatformData {
            width: 1024,
            height: 768,
            stride: 0,
            format: "r5g6b5",
        };
        let c = Config::for_platform_data(&pd, mem).unwrap();
        assert_eq!((c.stride, c.format), (2048, Format::Rgb565));
        let fb = Controller::new(c).unwrap();
        assert_eq!(fb.map_range(), MemRange::new(0x4000_0000, 2048 * 768));
        assert_eq!(
            Config::for_platform_data(&PlatformData { width: 0, ..pd }, mem),
            Err(Error::Invalid(Invalid::Width(0)))
        );
        assert_eq!(
            Config::for_platform_data(
                &PlatformData {
                    height: 70_000,
                    ..pd
                },
                mem
            ),
            Err(Error::Invalid(Invalid::Height(70_000)))
        );
        assert_eq!(
            Config::for_platform_data(&PlatformData { format: "y8", ..pd }, mem),
            Err(Error::Unsupported(Unsupported::FormatName))
        );
        assert_eq!(
            Config::for_platform_data(&pd, MemRange::new(0x4000_0000, 1 << 20)),
            Err(Error::Invalid(Invalid::VramTooSmall {
                need: 2048 * 768,
                have: 1 << 20
            }))
        );
        // simpledrm takes a short stride from firmware; the geometry
        // refuses it.
        let short = Config::for_platform_data(&PlatformData { stride: 100, ..pd }, mem).unwrap();
        assert!(matches!(
            Controller::new(short),
            Err(Error::Invalid(Invalid::Stride { .. }))
        ));
    }
}
