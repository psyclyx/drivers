//! # pure-ipmi
//!
//! A pure, verified, `no_std` driver for the IPMI system interfaces a
//! host CPU talks to its BMC through: the KCS (Keyboard Controller Style)
//! and BT (Block Transfer) interfaces of IPMI 2.0 §9 and §11. It is the
//! hardware knowledge of Linux `drivers/char/ipmi/ipmi_kcs_sm.c`,
//! `ipmi_bt_sm.c` and the polling loop of `ipmi_si_intf.c`, plus the
//! message framing of `include/uapi/linux/ipmi_msgdefs.h`, without the
//! kernel: no `ipmi_msghandler` user layer, no message queues, no
//! interrupt plumbing, no SMBIOS/ACPI/DMI discovery.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the KCS status/command and BT control/data/intmask registers with Linux's names and bits; `RegLayout` (`regspacing`/`regsize`/`regshift`) |
//! | [`wire`] | `Request`/`Response` framing, completion codes, netfn and command numbers, the Get Device ID and Get BT Capabilities responses; pure, usable alone |
//! | [`sm`] | the state-machine contract (`SystemInterface`, `SmResult`, `Warning`) |
//! | [`kcs`] | `KcsSm`: `ipmi_kcs_sm.c` as a value with a sync `step` |
//! | [`bt`] | `BtSm`: `ipmi_bt_sm.c` as a value with a sync `step` |
//! | [`ctrl`] | `Config`/`Timeouts`, `Interface`: the async transaction loop, Get Device ID, detection |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements two traits from `pure-hw`: [`Mmio`](hw::Mmio)
//! over the two (KCS) or three (BT) byte registers, and
//! [`Hal`](hw::Hal) for the clock, sleeping and logging. On x86 the
//! registers are I/O ports, so the `Mmio` is a `hw::PortWindow` at
//! `0xca2` or `0xe4`; on a PCI or SoC interface it is a memory window. The
//! driver never knows which. There is no DMA.
//!
//! * one [`Interface<M, S>`](ctrl::Interface) per system interface: the
//!   register handle, the state machine ([`KcsSm`] or
//!   [`BtSm`], which own the request and response buffers
//!   inline) and the configuration. One transaction at a time; every
//!   method takes `&mut self`.
//! * the state machines are usable on their own by a caller with its own
//!   polling loop or interrupt handler: `start_transaction`, `step`,
//!   `get_result`.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. A BMC
//! serves one transaction per interface at a time and so does
//! `Interface`; two CPUs sharing one interface need the caller's
//! exclusion, which `&mut self` makes a compile-time requirement.
//!
//! ## Waiting
//!
//! [`SystemInterface::step`] never waits: it is
//! one call of Linux's `event()`, a status read and the register accesses
//! of the current state, returning what to do next. The `async fn`s in
//! [`ctrl`] sleep between steps through [`Sleep::sleep`](hw::Sleep::sleep)
//! for the interval each result asks for (`SI_SHORT_TIMEOUT_USEC`,
//! `SI_TIMEOUT_TIME_USEC`), measure the elapsed time on `Hal::now` and
//! feed it to the next step, as `kcs_event(smi, time)` is fed. Every
//! bound (`IBF_RETRY_TIMEOUT`, `BT_NORMAL_TIMEOUT`, ...) is a field of
//! [`ctrl::Timeouts`] with `LINUX` holding Linux's numbers, carried in
//! [`ctrl::Config`].
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Interface::kcs`](ctrl::Interface::kcs) / [`bt`](ctrl::Interface::bt) (reads the status register; writes nothing) | `init_data`, `detect`'s all-ones test |
//! | handoff | none (the BMC is always the BMC's) | — |
//! | reset | [`Interface::reset`](ctrl::Interface::reset) (the state machine), BT [`reset_flags`](ctrl::Interface::reset_flags) and the `BMC_HWRST` pulse | `init_data`, `reset_flags` |
//! | configure | [`Config`], [`read_bt_capabilities`](ctrl::Interface::read_bt_capabilities) | `regspacing`/`regsize`/`regshift`, `bt_detect`'s Get BT Capabilities |
//! | start | [`detect`](ctrl::Interface::detect) / [`get_device_id`](ctrl::Interface::get_device_id) | `si_detect`, `try_get_dev_id` |
//! | stop | drop it; nothing to quiesce | `cleanup` |
//! | recover | inside `step`: KCS `ERROR0..3` abort sequence and retries, BT `RESTART`/`RESET1..3`/`LONG_BUSY`; [`Error::Hosed`] after that | `start_error_recovery`, `error_recovery` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (x86, ISA KCS):
//!   regs = PortWindow::new(ports, regs::ISA_KCS_PORT)          // or a VolatileMmio over a BAR
//!   kcs  = Interface::kcs(regs, Config::isa_kcs())?             // all ones → ControllerGone
//!   id   = kcs.detect(hal).await?                               // Get Device ID with Linux's retries
//!   log id.manufacturer_id, id.product_id, id.ipmi_major()/minor()
//!
//! probe (ISA BT):
//!   bt   = Interface::bt(PortWindow::new(ports, regs::ISA_BT_PORT), Config::isa_bt())?
//!   bt.reset_flags(); caps = bt.read_bt_capabilities(hal).await  // bt_detect; failure keeps defaults
//!   id   = bt.detect(hal).await?
//!
//! any command:
//!   data = kcs.command(hal, &Request::new(netfn::APP_REQUEST, cmd::GET_SELF_TEST_RESULTS), &mut buf).await?
//!
//! own loop / interrupt handler:
//!   kcs.sm_mut().start_transaction(&bytes)?; loop { match kcs.step(elapsed_us) { .. } }
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "ipmi";

#[cfg(test)]
extern crate std;

pub mod bt;
pub mod ctrl;
pub mod error;
pub mod kcs;
pub mod regs;
pub mod sm;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use bt::{BtSm, BtState, BtTiming};
pub use ctrl::{Config, Interface, Timeouts};
pub use error::{Error, Invalid, Result, Unsupported, Wait};
pub use kcs::{KcsSm, KcsState, KcsTiming};
pub use regs::{ISA_BT_PORT, ISA_KCS_PORT, RegLayout};
pub use sm::{SmResult, StartError, SystemInterface, Warning};
pub use wire::{BtCapabilities, CompletionCode, DeviceId, Request, Response};
