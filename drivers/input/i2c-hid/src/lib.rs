//! # halos-i2c-hid
//!
//! A pure, verified, `no_std` driver for HID over I2C (Microsoft's "HID
//! over I2C Protocol Specification" 1.0, ACPI `PNP0C50`): touchpads,
//! touchscreens, keyboards and sensor hubs on an I2C bus. It is the
//! hardware knowledge of Linux `drivers/hid/i2c-hid/i2c-hid-core.c`
//! (descriptor fetch and validation, the reset handshake, power commands
//! with their retries and delays, the report descriptor fetch with its
//! reset-and-retry, input-report framing with its length quirks,
//! `GET_REPORT`/`SET_REPORT`/output reports, suspend/resume, the quirk
//! table) without the kernel: no `hid_device`, no `hid-core` report
//! parsing or input mapping, no IRQ registration, no ACPI/devicetree
//! discovery.
//!
//! It is a *client* driver: generic over [`i2c::I2c`], handed the
//! adapter by `&mut` on each call, so the same value runs over any
//! adapter (`halos-i2c-designware`, or `i2c_model::SimI2c` in tests).
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | [`HidDesc`], commands and request builders, input-report framing and report lengths with the length field; pure, usable alone (what is HID rather than I2C, report descriptors and their sizes, report types, is `halos-hid`) |
//! | [`quirks`] | [`Quirks`] (`I2C_HID_QUIRK_*`, Linux bit numbers), `i2c_hid_quirks[]`, [`quirks::lookup`] |
//! | [`ctrl`] | [`Config`]/[`Timeouts`], the devicetree [`Board`] table, [`I2cHid`]: the async sequences and the sync input entry |
//! | [`error`] | [`Error`]`<E>`: `hw::Error` whose device faults carry the adapter's error |
//!
//! ## Who owns what
//!
//! * The caller owns the adapter (any `B: i2c::I2c`) and passes it by
//!   `&mut` to every operation; the driver holds no reference to it, so
//!   one adapter serves every device on the bus.
//! * The caller owns the interrupt line (`ATTN`, level-low). Operations
//!   that wait for it take an [`Attn`] probe: a closure over
//!   the caller's GPIO or IRQ flag, or [`Polled`] to read the
//!   input register on every poll.
//! * The caller owns the power rails, the reset GPIO and their delays
//!   (Linux's `i2chid_ops` `power_up`/`power_down`; [`ctrl::BOARDS`] has
//!   the delays Linux hard-codes), and the HID descriptor's register
//!   address (ACPI `_DSM`, devicetree `hid-descr-addr`) in
//!   [`Config::hid_desc_register`].
//! * The caller owns every buffer: the report descriptor, the input
//!   buffer (its length plays Linux's `bufsize`; size it from
//!   [`wire::input::buffer_size`] over `hid::ReportSizes`), the scratch a `SET_REPORT` is
//!   built in.
//! * [`I2cHid`] owns the device's plain state: address, configuration,
//!   descriptor, quirks, reset-pending flag, last power state.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Every operation takes
//! `&mut self` and `&mut B`, so Linux's `cmd_lock` (one command at a time)
//! and `reset_lock` (no report traffic during a reset) are the caller's
//! `&mut`: a caller whose interrupt path reads input while a control
//! operation runs must serialise the two on its side, exactly as one bus
//! needs anyway.
//!
//! ## Waiting
//!
//! Every operation that touches the bus is `async`, because the adapter's
//! transfer is ([`i2c::I2c::transfer`] sleeps through `Sleep::sleep`
//! while the controller works). The driver's own waits (the reset
//! acknowledgement, the 60 ms after `SET_POWER ON`, the 400 µs wake retry,
//! the 1 s between reset attempts, the quirk delays) are bounds and delays
//! in [`Timeouts`] with `LINUX` holding Linux's numbers, measured on
//! `Clock::now`. Where Linux sleeps on a wait queue its interrupt thread
//! wakes, the driver polls the caller's [`Attn`] every
//! `Timeouts::reset_ack.poll`.
//!
//! The one synchronous entry is [`I2cHid::on_input`]: given the bytes an
//! interrupt handler read from the input register, it classifies them and
//! settles a pending reset without waiting.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`I2cHid::new`] (validates the address; no bus access) | `i2c_hid_core_probe` up to `i2c_hid_core_power_up` |
//! | handoff | none: firmware leaves nothing to take over; the caller's `power_up` (rails, reset GPIO, [`ctrl::Board`] delays) | `i2chid_ops.power_up` |
//! | reset | [`I2cHid::reset`] = [`start_reset`](I2cHid::start_reset) + [`finish_reset`](I2cHid::finish_reset) | `i2c_hid_start_hwreset`, `i2c_hid_finish_hwreset` |
//! | configure | [`I2cHid::identify`] (address detect, descriptor, quirks resolved once), [`parse`](I2cHid::parse) (reset with retries, report descriptor) | `__i2c_hid_core_probe`, `i2c_hid_parse` |
//! | start | [`I2cHid::start`] (`RE_POWER_ON`), then [`read_input`](I2cHid::read_input) / [`poll_input`](I2cHid::poll_input) / [`on_input`](I2cHid::on_input) on each interrupt | `i2c_hid_core_register_hid`, `i2c_hid_irq` |
//! | stop | [`I2cHid::suspend`] / [`shutdown`](I2cHid::shutdown) (`SET_POWER SLEEP`) | `i2c_hid_core_suspend`, `i2c_hid_core_shutdown` |
//! | recover | [`I2cHid::resume`] (power on, or reset with `RESET_ON_RESUME`), or a fresh [`reset`](I2cHid::reset) | `i2c_hid_core_resume` |
//!
//! The same table as data: [`State`] (`Attached`, `Identified`, `Resetting`,
//! `On`, `Asleep`) implements `hw::lifecycle::Staged`, and every control-path
//! transition reports `Event::Entered`.
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (ACPI PNP0C50 at 0x2c, _DSM says descriptor at 0x0020):
//!   power_up()                                                 // rails, reset GPIO: the caller's
//!   dev   = I2cHid::new(Client::new(Addr::new(0x2c)), Config::new(0x0020))?
//!   desc  = dev.identify(&mut bus, hal).await?                 // Error::Gone: nothing there
//!   n     = dev.parse(&mut bus, hal, |_| gpio_low(attn), &mut rdesc).await?
//!   sizes = hid::ReportSizes::scan(&rdesc[..n])?               // buffer = wire::input::buffer_size(&sizes)
//!   dev.start(&mut bus, hal).await?
//! interrupt (ATTN low):
//!   match dev.read_input(&mut bus, hal, &mut buf).await? {
//!       Input::Report { .. } => hid_input(input.report(&buf)),
//!       _ => {}                                                // reset acks, empty, bogus, dropped
//!   }
//!   // or, with an interrupt-driven adapter: read dev.input_read_len(buf.len()) bytes yourself,
//!   // then dev.on_input(&buf[..n]) (sync)
//! feature report:  dev.get_report(&mut bus, hal, ReportType::Feature, id, &mut buf).await?
//!                  dev.set_report(&mut bus, hal, ReportType::Feature, id, &data, &mut scratch).await?
//! suspend/resume:  dev.suspend(&mut bus, hal).await; power_down(); ... power_up(); dev.resume(&mut bus, hal, attn).await?
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "i2c-hid";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod quirks;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    Attn, Board, Config, I2cHid, Input, Polled, ResetAck, Retries, State, Timeouts, polled,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use quirks::{HidId, Quirks};
pub use wire::{Command, HidDesc, Opcode, PowerState};
