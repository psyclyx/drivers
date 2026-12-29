//! # halos-ipmi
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
//! The caller implements the `halos-hw` effects it uses: [`Mmio`](hw::Mmio)
//! over the two (KCS) or three (BT) byte registers, and, for the `async`
//! API only, [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for the clock,
//! sleeping and logging. On x86 the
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
//!   polling loop, timer or interrupt handler: `start`, `step(now)`,
//!   `take_result` (see "Driving it without an executor").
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
//! [`SystemInterface::step`] never waits: it is one call of Linux's
//! `event()`, a status read and the register accesses of the current
//! state, returning what to do next. It takes the time *now*
//! ([`hw::Instant`]) and measures the interval since its previous step
//! itself, which is what `kcs_event(smi, time)` is fed. The `async fn`s in
//! [`ctrl`] are a thin loop over it: step, then sleep through
//! [`Sleep::sleep`](hw::Sleep::sleep) for the interval the result asks for
//! ([`Timeouts::delay`](ctrl::Timeouts::delay): `SI_SHORT_TIMEOUT_USEC`,
//! `SI_TIMEOUT_TIME_USEC`). Every
//! bound (`IBF_RETRY_TIMEOUT`, `BT_NORMAL_TIMEOUT`, ...) is a field of
//! [`ctrl::Timeouts`] with `LINUX` holding Linux's numbers, carried in
//! [`ctrl::Config`].
//!
//! ## Driving it without an executor
//!
//! A transaction lasts milliseconds to seconds; nothing forces a caller to
//! hold a future for it. The sync primitive is [`Interface::step`](ctrl::Interface::step):
//!
//! ```text
//! kcs.sm_mut().start(&request)?;                      // start_transaction
//! loop {                                              // from a timer, a poll loop, or the BT B2H interrupt
//!     match kcs.step(clock.now()) {                   // one event(): never waits, never logs
//!         SmResult::TransactionComplete => break,
//!         SmResult::Hosed => return Err(..),
//!         r => arm_timer(cfg.timeouts.delay(r)),      // None: call again at once
//!     }
//! }
//! let n = kcs.sm_mut().take_result(&mut out);         // get_result
//! while let Some(w) = kcs.sm_mut().take_warning() { log(w) }
//! ```
//!
//! Stepping early is harmless (the machine counts real time), so an
//! interrupt-driven embedder may step on every interrupt and on a coarse
//! timer. [`Interface::exec`](ctrl::Interface::exec) is this loop as an
//! `async fn`, with the transaction bound on top.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Interface::kcs`](ctrl::Interface::kcs) / [`bt`](ctrl::Interface::bt) (reads the status register; writes nothing; all ones is `Error::Gone`) | `init_data`, `detect`'s all-ones test |
//! | handoff | [`SystemInterface::handoff`] (BT: clear stale flags left by firmware) | `bt_detect`'s `reset_flags` |
//! | reset | [`Interface::reset`](ctrl::Interface::reset) (the state machine), BT [`reset_flags`](ctrl::Interface::reset_flags) and the `BMC_HWRST` pulse | `init_data`, `reset_flags` |
//! | configure | [`Config`], [`read_bt_capabilities`](ctrl::Interface::read_bt_capabilities) | `regspacing`/`regsize`/`regshift`, `bt_detect`'s Get BT Capabilities |
//! | start | [`identify`](ctrl::Interface::identify) / [`get_device_id`](ctrl::Interface::get_device_id) | `si_detect`, `try_get_dev_id` |
//! | stop | drop it; nothing to quiesce | `cleanup` |
//! | recover | inside `step`: KCS `ERROR0..3` abort sequence and retries, BT `RESTART`/`RESET1..3`/`LONG_BUSY`; `Error::Device(Fault::Hosed)` after that | `start_error_recovery`, `error_recovery` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (x86, ISA KCS):
//!   regs = PortWindow::new(ports, regs::ISA_KCS_PORT)          // or a VolatileMmio over a BAR
//!   kcs  = Interface::kcs(regs, Config::isa_kcs())?             // all ones → Error::Gone
//!   id   = kcs.identify(hal).await?                             // Get Device ID with Linux's retries
//!   log id.manufacturer_id, id.product_id, id.ipmi_major()/minor()
//!
//! probe (ISA BT):
//!   bt   = Interface::bt(PortWindow::new(ports, regs::ISA_BT_PORT), Config::isa_bt())?
//!   bt.reset_flags(); caps = bt.read_bt_capabilities(hal).await  // bt_detect; failure keeps defaults
//!   id   = bt.identify(hal).await?
//!
//! any command:
//!   data = kcs.command(hal, &Request::new(netfn::APP_REQUEST, cmd::GET_SELF_TEST_RESULTS), &mut buf).await?
//!
//! own loop / interrupt handler:
//!   kcs.sm_mut().start(&bytes)?; loop { match kcs.step(now) { .. } }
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
pub use ctrl::{Config, Interface, Retries, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use kcs::{KcsSm, KcsState, KcsTiming};
pub use regs::{ISA_BT_PORT, ISA_KCS_PORT, RegLayout};
pub use sm::{SmResult, StartError, SystemInterface, Warning};
pub use wire::{BtCapabilities, CompletionCode, DeviceId, Request, Response};
