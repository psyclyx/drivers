//! # halos-fb
//!
//! The framebuffer primitives every simple display driver shares, pure and
//! `no_std`: what `drivers/gpu/drm/drm_fourcc.c`, `drm_format_helper.c`,
//! `drm_rect.c`, `drm_edid.c` and the fbdev `cfb*` helpers know, without a
//! `drm_device`, an `fb_info` or an allocator.
//!
//! It is not a driver: it has no registers and no lifecycle. A display
//! driver (`halos-bochs`, `halos-simplefb`, and a candidate for
//! `halos-virtio`'s GPU) describes its scanout memory as a [`Geometry`],
//! the caller maps that memory and wraps it in a [`Surface`], and drawing
//! is plain slice work on the caller's thread.
//!
//! ## Layers
//!
//! | Module | Contents | Linux |
//! |--------|----------|-------|
//! | [`fourcc`] | `DRM_FORMAT_*` codes, `fourcc_code()`, `DRM_FORMAT_BIG_ENDIAN`, `%p4cc` | `include/uapi/drm/drm_fourcc.h` |
//! | [`format`] | [`Format`]: the 24 byte-sized single-plane formats with `cpp`, `depth`, `has_alpha` and channel layout; `min_pitch`; lookup by fourcc and by channel layout | `__drm_format_info()`, `drm_format_info_min_pitch()`, `include/video/pixel_format.h`, `drm_sysfb_get_format()` |
//! | [`pixel`] | `drm_pixel_xrgb8888_to_*` bit for bit, the generic channel pack/unpack model they are proved against | `drm_format_internal.h` |
//! | [`rect`] | [`Rect`] (`struct drm_rect`): intersect, translate, union, damage merge | `drm_rect.c`, `drm_atomic_helper_damage_merged()` |
//! | [`surface`] | [`Geometry`] (validated once), [`Surface`]/[`SurfaceRef`] over the caller's bytes | `drm_framebuffer`, `drm_fb_clip_offset()` |
//! | [`draw`] | fill (copy/XOR), overlapping copy, 1-bit image expand, damage blit with format conversion, byte-swap blit | `cfb_fillrect`, `cfb_copyarea`, `cfb_imageblit`, `drm_fb_memcpy`, `drm_fb_xrgb8888_to_*`, `drm_fb_swab` |
//! | [`edid`] | EDID base block: header score, checksum, ids, detailed timing → [`Mode`], monitor name, standard timings | `drm_edid.c` |
//! | [`error`] | the error type | |
//!
//! ## Who owns what
//!
//! Nothing here holds state between calls. A [`Surface`] borrows the
//! caller's bytes for the duration of a draw; whoever owns the mapping
//! decides who may draw when. Framebuffer memory needs no fences: the
//! display engine scans it out asynchronously and Linux issues none
//! around `drm_fb_memcpy` either.
//!
//! ## Performance
//!
//! The data path is memory bandwidth. Each operation clips once, then
//! works a line at a time on byte slices: a fill copies a 96-byte pattern
//! block (a whole number of pixels for 1–4 bytes per pixel), a copy is a
//! `memmove` per line, a conversion is a monomorphic loop per destination
//! format that the compiler vectorises. `benches/draw.rs` measures each
//! against the naive per-pixel loop.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's name as `hw` labels carry it (`errors!` tags its vocabulary
/// with it). `fb` never logs and never waits.
pub const DEVICE: &str = "fb";

#[cfg(test)]
extern crate std;

pub mod draw;
pub mod edid;
pub mod error;
pub mod format;
pub mod fourcc;
pub mod pixel;
pub mod rect;
pub mod surface;

#[cfg(kani)]
mod proofs;

pub use draw::{MonoImage, Rop};
pub use edid::{Edid, Mode};
pub use error::{Error, Invalid, Result, Unsupported};
pub use format::{Channel, Format, FormatInfo};
pub use fourcc::Fourcc;
pub use pixel::Rgb;
pub use rect::Rect;
pub use surface::{Geometry, Surface, SurfaceRef};
