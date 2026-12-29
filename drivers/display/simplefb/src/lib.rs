//! # halos-simplefb
//!
//! A pure, verified, `no_std` driver for the framebuffer firmware leaves
//! behind: the `simple-framebuffer` device-tree node or platform data, the
//! `screen_info` an EFI stub or VESA BIOS fills (EFI GOP, VBE linear
//! framebuffer). It is the hardware knowledge of Linux
//! `drivers/video/fbdev/simplefb.c`, `drivers/gpu/drm/sysfb/simpledrm.c`,
//! `efidrm.c`, `drm_sysfb_screen_info.c`, `drivers/firmware/sysfb*.c`,
//! `drivers/video/screen_info_*.c` and the EFI stub's `gop.c`: which
//! descriptions are bound, with what format, stride and memory range;
//! nothing else. Drawing is `fb`'s.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | `struct screen_info` (decode, encode, video type, base, size, bits per pixel, pixel format), the UEFI GOP mode and `setup_screen_info`, `SIMPLEFB_FORMATS` |
//! | [`ctrl`] | [`Config`] (`for_platform_data`, `for_screen_info`), [`Controller`] (the bound framebuffer, its map range and surface) |
//! | [`sysfb`] | `sysfb_parse_mode`, `sysfb_create_simplefb`, the PCI BAR relocation of `screen_info_pci.c` |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! There is no device to own. The caller hands in what firmware said
//! (a `screen_info`, a GOP mode, DT properties) and gets back a validated
//! [`Controller`]: a geometry and the physical range to map. The caller maps
//! it write-combined and draws through [`Controller::surface`]. Whoever
//! owns the mapping owns the display; there is nothing to lock.
//!
//! ## Waiting
//!
//! None: no registers, no `async`, no `Timeouts`.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Config::for_screen_info`] / [`Config::for_platform_data`], [`Controller::new`] | `efidrm_device_create`, `simpledrm_device_create`, `simplefb_probe` |
//! | handoff | the whole crate: firmware's mode is taken as is; [`sysfb::relocate`] follows a moved BAR | `sysfb_init`, `screen_info_apply_fixups` |
//! | reset | none (the firmware mode cannot be changed) | |
//! | configure | none | |
//! | start | the caller maps [`Controller::map_range`] | `devm_memremap(.., MEMREMAP_WC)` |
//! | stop | the caller unmaps; a native driver takes over | `aperture_remove_conflicting_devices` |
//! | recover | none | |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! si   = ScreenInfo::read(&boot_params.screen_info)       // or GopMode::read(..).screen_info()
//! cfg  = Config::for_screen_info(&si)?                    // efidrm: format, stride, memory
//!     // or Config::for_platform_data(&PlatformData { width, height, stride, format: "x8r8g8b8" }, reg)?
//! fb   = Controller::new(cfg)?
//! map  = map_wc(fb.map_range())                           // the caller's
//! surf = fb.surface(map)?                                 // fb::Surface: fill, blit, glyphs
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "simplefb";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod sysfb;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, MemRange, PlatformData, Source};
pub use error::{Error, Invalid, Result, Unsupported};
pub use wire::{GopMode, GopPixelFormat, ScreenInfo};
