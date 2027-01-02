//! # halos-rmi4
//!
//! A pure, verified, `no_std` driver for touchpads that speak Synaptics'
//! Register Mapped Interface, version 4, over an SMBus: what Linux has in
//! `drivers/input/rmi4` (`rmi_smbus.c`, `rmi_driver.c`, `rmi_f01.c`,
//! `rmi_f03.c`, `rmi_f11.c`, `rmi_f12.c`, `rmi_f30.c`, `rmi_f3a.c`,
//! `rmi_2d_sensor.c`) without the kernel: no input devices, no serio port,
//! no IRQ domain, no firmware update.
//!
//! It is a *client* driver: generic over [`i2c::Smbus`], handed the
//! adapter by `&mut` on each call.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire::map`] | the eight-entry mapping table between SMBus command codes and register addresses |
//! | [`wire::pdt`] | the page description table: which functions there are and where their registers start |
//! | [`wire::f01`], [`f03`](wire::f03), [`f11`](wire::f11), [`f12`](wire::f12), [`gpio`](wire::gpio) | each function's registers as values; `gpio` is F30 and F3A |
//! | [`link`] | [`Link`]: register reads and writes over the SMBus |
//! | [`ctrl`] | [`Config`], [`Timeouts`], [`Rmi4`]: bring-up, attention, suspend |
//! | [`error`] | [`Error`]`<E>` |
//!
//! ## Who owns what
//!
//! * The caller owns the adapter (any `B: i2c::Smbus`) and passes it by
//!   `&mut` to every operation.
//! * The caller owns the attention: on an SMBus the pad sends a Host Notify
//!   with its own address; the caller calls [`Rmi4::attention`] for each.
//! * The caller owns the PS/2 side of the pad. Such a pad begins as a PS/2
//!   mouse; it must have been reset and silenced there before
//!   [`Rmi4::start`], and reset there after the last use here (see
//!   `i8042::synaptics` for how it is recognised).
//! * The caller runs the PS/2 device behind the pad (a pointing stick):
//!   [`Rmi4::pass_open`], [`Rmi4::pass_write`] and [`Report::passed`] are
//!   its port.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Every operation takes
//! `&mut self` and `&mut B`; Linux's `page_mutex`, `mappingtable_mutex` and
//! `irq_mutex` are that `&mut`.
//!
//! ## Waiting
//!
//! The one wait of its own is the fixed delay after a reset
//! ([`Timeouts::reset_delay`]). Everything else is the adapter's.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Rmi4::new`] (no bus access) | `rmi_smb_probe` up to the first transfer |
//! | handoff | the caller resets and silences the pad over PS/2 | `psmouse_smbus_init` |
//! | reset | [`Rmi4::start`]: forget the mapping table, wait, read the version | `rmi_smb_reset` |
//! | configure | [`Rmi4::start`]: scan, read and configure every function | `rmi_driver_probe`, `rmi_init_functions`, `rmi_enable_sensor` |
//! | start | [`Rmi4::attention`] on each Host Notify | `rmi_irq_fn` |
//! | stop | [`Rmi4::suspend`] | `rmi_driver_suspend` |
//! | recover | [`Rmi4::resume`]; a pad that restarted by itself is configured again inside [`Rmi4::attention`] | `rmi_smb_resume`, `rmi_driver_reset_handler` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! the PS/2 side found INTERTOUCH and has silenced the pad:
//!   pad = Rmi4::new(Client::new(ADDR), Config::SYNAPTICS.with_buttonpad(..).with_stick_buttons(..))?
//!   pad.start(&mut bus, hal).await?
//!   if pad.has_pass() { pad.pass_open(&mut bus, hal).await?; /* PS/2 mouse bring-up over the port */ }
//! Host Notify from ADDR:
//!   r = pad.attention(&mut bus, hal).await?
//!   r.touches, r.buttons, r.passed
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "rmi4";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod link;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{ADDR, Config, Info, Passed, Report, Rmi4, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use link::Link;
pub use wire::{Buttons, Contact, MAX_CONTACTS, Sensor, Tool, Touches};
