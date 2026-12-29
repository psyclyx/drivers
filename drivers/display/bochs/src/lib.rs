//! # halos-bochs
//!
//! A pure, verified, `no_std` driver for the Bochs/QEMU DISPI display
//! interface: QEMU's `-vga std` (`VGA`), `secondary-vga` and
//! `bochs-display`, real Bochs, Simics. It is the hardware knowledge of
//! Linux `drivers/gpu/drm/tiny/bochs.c` (`bochs_hw_init`, `bochs_hw_setmode`,
//! `bochs_hw_setformat`, `bochs_hw_setbase`, `bochs_hw_blank`, the EDID
//! read, `bochs_pci_tbl`) without DRM: no planes, CRTCs, GEM objects or
//! atomic state, no fbdev emulation, no vblank timer.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | `VBE_DISPI_*` indices and ids, the [`Enable`](regs::Enable) bits, the MMIO BAR layout (EDID, VGA ports, DISPI, QEMU extensions), the VGA ports blanking uses; the [`BOCHS_MMIO`](regs::BOCHS_MMIO) and [`BOCHS_PORTS`](regs::BOCHS_PORTS) maps naming both interfaces for tracing |
//! | [`transport`] | [`Transport`]: the MMIO BAR ([`MmioTransport`]) or the I/O ports ([`PortTransport`]) |
//! | [`mode`] | pure arithmetic: `mode_valid`, the `setmode` [`Layout`], the `setbase` [`Pan`] |
//! | [`quirks`] | `bochs_pci_tbl[]` and `enum bochs_types` |
//! | [`ctrl`] | [`Config`], [`Controller`]: identify, mode, format, base, blank, EDID |
//! | [`error`] | the error type |
//!
//! Pixels are not this crate's business: the framebuffer is BAR0, which
//! the caller maps; [`Controller::scanout_geometry`] describes it as a
//! `fb::Geometry`, and `fb` draws (fill, copy, glyphs, damage
//! copy from a shadow buffer with format conversion). EDID decoding is
//! `fb::edid`.
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR2 (or over the
//! I/O port space, `hw::PortWindow::new(ports, 0)`, for the legacy
//! interface) and maps BAR0. There is one mutable value, the
//! [`Controller<X>`]: it owns the register interface and the cached
//! identification results and mode. Every register-writing method takes `&mut self`
//! except [`blank`](Controller::blank), which only touches the VGA
//! attribute controller. No DMA, no interrupts, no fences: the device
//! scans VRAM out on its own.
//!
//! ## Waiting
//!
//! None. Every DISPI register write takes effect immediately and nothing
//! reports completion, so there is no `async fn`, no `Timeouts` and no
//! `Timeout` error.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (nothing touched) | `bochs_pci_probe` up to `bochs_load` |
//! | handoff | none: firmware's VBE mode stays until `set_mode` replaces it; evicting a firmware framebuffer driver is the caller's | `aperture_remove_conflicting_pci_devices` |
//! | reset | [`Controller::disable`] (`ENABLE = 0`: back to VGA) | first write of `bochs_hw_setmode` |
//! | configure | [`Controller::identify`], [`set_mode`](Controller::set_mode), [`set_format`](Controller::set_format), [`set_base`](Controller::set_base) | `bochs_hw_init`, `bochs_hw_setmode`, `bochs_hw_setformat`, `bochs_hw_setbase` |
//! | start | [`Controller::blank`]`(false)` | `bochs_crtc_helper_atomic_enable` |
//! | stop | [`Controller::blank`]`(true)` | `bochs_crtc_helper_atomic_disable` |
//! | recover | none (the device reports no faults) | |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! cfg  = Config::for_pci(PciKey::read_from(&pci), bar0_len, bar2_len)?  // bochs_pci_tbl
//! dev  = Controller::new(MmioTransport::new(bar2), cfg)?    // or PortTransport::new(PortWindow::new(ports, 0))
//! info = dev.identify(hal)?                                  // ID 0xB0C5, fb_size, qext
//! (w, h) = dev.preferred_mode()                              // EDID's preferred timing, else 1024x768
//! dev.set_mode(w, h)?; dev.set_format(DRM_FORMAT_XRGB8888)?; dev.blank(false)
//! fb   = Surface::new(vram, dev.scanout_geometry()?)?        // fb: draw
//! flip: draw page n at layout.page_offset(n), then dev.flip(n)?
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "bochs";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod mode;
pub mod quirks;
pub mod regs;
pub mod transport;

#[cfg(kani)]
mod proofs;

pub use ctrl::{ByteOrder, Config, Controller, DispiState, HwInfo};
pub use error::{Error, Invalid, Result, Unsupported};
pub use hw::PciId;
pub use mode::{Layout, ModeStatus, Pan};
pub use quirks::BochsType;
pub use transport::{MmioTransport, PortTransport, Transport};
