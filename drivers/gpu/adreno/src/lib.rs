//! Qualcomm Adreno 619 "holi", the a6xx GPU without a GMU.
//!
//! The host powers the shader core, sets a table of registers, starts the
//! command processor's microcode and then writes packets into one ring. A
//! packet in the ring changes the address space, so any number of them can
//! be in use.
//!
//! # Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | register maps |
//! | [`pm4`] | the packets the kernel emits |
//! | [`chip`] | what differs per chip, as a table |
//! | [`Controller`] | power, bring-up, halt |
//! | [`Queue`] | the ring: submit, complete, replay |
//! | [`Space`] | an address space: a page table with the globals in it |
//! | [`irq`], [`fault`], [`watchdog`] | noticing that something is wrong |
//! | [`dvfs`] | choosing a clock |
//!
//! # Who owns what
//!
//! | Value | Context | Holds |
//! |-------|---------|-------|
//! | [`Controller`] | control | both register windows and the [`State`] |
//! | [`Queue`] | data | ring, shadow, fence, microcode, submissions in flight |
//! | [`Doorbell`] | data | the write pointer register |
//! | [`Space`] | control | table pages, ASID |
//! | [`IrqHandle`] | interrupt | status and clear registers |
//! | [`Watchdog`] | control | deadline of the submission at the head |
//!
//! Rails, clocks, power switches, bus votes, the SMMU and calls to the
//! secure world are the caller's. The README lists them in order.
//!
//! # Concurrency contract
//!
//! Plain values: no lock, no atomic. [`Queue`] is borrowed by the
//! controller only to start and stop. [`IrqHandle::take_irq`] may run at any
//! time between [`Controller::first_fence`] and the return of
//! [`Controller::stop`] or [`Controller::abort`]; the caller waits for a
//! handler still running before it goes on.
//!
//! # Lifecycle
//!
//! | Stage | Call | Ends in |
//! |-------|------|---------|
//! | attach | [`Controller::new`], [`Queue::new`], [`Space::new`] for the kernel | [`State::Asleep`] |
//! | handoff | [`identify`](Controller::identify) | [`State::Identified`] |
//! | reset | [`power_on`](Controller::power_on) | [`State::Powered`] |
//! | configure | [`configure`](Controller::configure), [`boot`](Controller::boot), [`leave_secure`](Controller::leave_secure) | [`State::Open`] |
//! | start | [`first_fence`](Controller::first_fence), or all of the above with [`start`](Controller::start) | [`State::Running`] |
//! | stop | [`stop`](Controller::stop), [`halt`](Controller::halt), [`power_off`](Controller::power_off), [`power_lost`](Controller::power_lost) | [`State::Asleep`] |
//! | recover | [`abort`](Controller::abort), then as for stop, [`Queue::settle`], start, [`Queue::replay`] | [`State::Running`] |
//!
//! # Wiring it into a kernel
//!
//! The README lists what the embedder does and in what order: powering up,
//! serving the SMMU's interrupt before this one, retiring spaces, recovery,
//! and the first run on silicon.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Device name for diagnostics.
pub const DEVICE: &str = "adreno";

pub mod chip;
mod config;
mod ctrl;
pub mod dvfs;
mod error;
pub mod fault;
pub mod irq;
pub mod pm4;
#[cfg(kani)]
mod proofs;
mod queue;
pub mod regs;
mod space;
mod sqe;
pub mod watchdog;

pub use chip::{Chip, ChipId, Feature, Level, Variant};
pub use config::{Config, Timeouts};
pub use ctrl::{
    APERTURE, Controller, Refused, RetainGx, SecureExit, SecureWorld, StallsTerminated, State,
    ZAP_PAS,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use fault::{Capture, SmmuFault};
pub use irq::{Action, Irq, IrqHandle};
pub use queue::{Completion, Doorbell, Outcome, Pages, Queue, RING_WORDS, Stream, words};
pub use space::{Globals, PAGE, Retired, Space, Table};
pub use sqe::Microcode;
pub use watchdog::{Patience, Verdict, Watchdog};
