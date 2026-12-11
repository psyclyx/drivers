//! # pure-i2c-i801
//!
//! A pure, verified, `no_std` driver for the Intel ICH/PCH SMBus host
//! controller: the hardware knowledge of Linux
//! `drivers/i2c/busses/i2c-i801.c` (the PCI id and feature table, the
//! probe-time `SMBHSTCFG` setup, every transaction type in block-buffer and
//! byte-by-byte modes, hardware PEC, the kill sequence, Host Notify)
//! without the kernel: no adapter registration, no ACPI operation-region
//! lock, no TCO watchdog or GPIO mux platform devices, no DMI-driven
//! client instantiation.
//!
//! The controller is an [`i2c::Smbus`] adapter: client drivers written
//! against `pure-i2c` (an SPD EEPROM reader, a sensor) run on it unchanged.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the SMBus register block and `SMBHSTCFG` with Linux's names and bits |
//! | [`quirks`] | `FEATURE_*` as [`Features`], `i801_ids[]` as [`quirks::I801_IDS`], the probe-time feature rules |
//! | [`ctrl`] | [`Config`]/[`Timeouts`], [`SmbusBar`], [`Controller`]: attach, `init_pci`, Host Notify, `restore` |
//! | [`xfer`] | the pure [`xfer::plan`]/[`xfer::classify`] and the polled transaction engine (`i801_access`); `impl Smbus for Controller` |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements `hw::Mmio` over the register block (on x86
//! the I/O block at `SMBBAR`: a `hw::PortWindow` at the port
//! [`SmbusBar::read_from`] returns; on newer PCHs optionally the memory
//! block at BAR 0), `hw::PciConfig` over the function's
//! configuration space, and `hw::Hal`. One [`Controller<M, C>`]
//! owns both handles: unlike most drivers here, the i801 touches
//! configuration space during transfers (`SMBHSTCFG_I2C_EN` around every
//! I2C block write), not only at probe. There is no DMA.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. An SMBus runs one transaction
//! at a time and every method that touches the hardware takes `&mut
//! self`; Linux's `acpi_lock` (ACPI AML may own the controller) is the
//! caller's to arbitrate. The `INUSE_STS` semaphore is taken and released
//! as Linux does (read at `check_pre`, released at the end of every
//! transaction).
//!
//! ## Waiting
//!
//! Every transaction is polled as Linux does without `FEATURE_IRQ`
//! (`i801_wait_intr`/`i801_wait_byte_done`): `SMBHSTSTS` read every
//! [`Timeouts::transaction_poll`] (250 µs), for at most
//! [`Timeouts::transaction`] (`adapter.timeout`, 200 ms) per wait, sleeping
//! through `Hal::sleep` in between. A timeout runs the kill sequence.
//! Interrupts are used only for Host Notify: [`Controller::poll_host_notify`]
//! is synchronous and never waits, for an interrupt handler or a poll loop.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Config::for_pci_config`], [`SmbusBar::read_from`], [`Controller::new`] (reads `SMBHSTCNT` for the all-ones test; writes nothing) | `i801_ids[]`, `pci_resource_start(SMBBAR)` |
//! | handoff | [`Controller::init_pci`] (take the host from firmware: `HST_EN`, SMBus timing, SMI# check, `SPD_WD`) | `i801_setup_hstcfg`, the probe checks |
//! | reset | `init_pci` clears `SMBAUXCTL` (CRC, E32B); each transaction's `check_pre` clears stale status | probe's "clear special mode bits", `i801_check_pre` |
//! | configure | [`Controller::enable_host_notify`] | `i801_enable_host_notify` |
//! | start | [`i2c::Smbus::smbus_xfer`] / [`Controller::access`] | `i801_access` |
//! | stop | [`Controller::restore`] | `i801_remove`, `i801_shutdown` (`i801_disable_host_notify`, `i801_restore_regs`) |
//! | recover | the kill sequence inside every timed-out transaction; retries on `BUS_ERR` | `i801_check_post`, `__i2c_smbus_xfer` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (PCI 8086:2930 etc.):
//!   cfg  = Config::for_pci_config(&pci)?                         // None: not an i801
//!   regs = match SmbusBar::read_from(&pci)? {                     // "upgrade BIOS" if unassigned
//!            SmbusBar::Io(port) => PortWindow::new(ports, port),  // enable PCI_COMMAND_IO first
//!            SmbusBar::Mem(addr) => map(addr, 32) }
//!   smbus = Controller::new(regs, pci, cfg.with_irq(has_irq))?    // all ones → ControllerGone
//!   smbus.init_pci(hal)?; smbus.enable_host_notify();
//! clients:
//!   let spd = i2c::Client::new(Addr::new(0x50));
//!   let b = spd.read_byte_data(&mut smbus, hal, 0).await?;       // native SMBus
//! irq (shared line, Host Notify only):
//!   while let Some(n) = smbus.poll_host_notify() { notify(n.addr) }
//! remove:
//!   smbus.restore();
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "i2c-i801";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod quirks;
pub mod regs;
pub mod xfer;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, HostNotify, Saved, SmbusBar, Timeouts};
pub use error::{Error, Invalid, Result, Unsupported, Wait};
pub use quirks::Features;
