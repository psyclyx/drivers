//! Qualcomm Adreno 840 (gen8.2.1), an a8xx GPU behind a GMU.
//!
//! The host loads a firmware into the GMU, a small processor beside the
//! core. That firmware owns the core's power: it turns the core on, changes
//! clocks and votes when asked, and collapses the core whenever the ring
//! runs dry. The host sets static registers, starts the command processor's
//! microcode and then writes packets into one ring, which two threads read:
//! BV sorts out what is visible, BR renders. Or it leaves the ring to the
//! firmware and hands it work by context: see [`sched`].
//!
//! # Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | register maps |
//! | [`chip`] | what differs per chip, as a table |
//! | [`fw`] | the GMU's firmware image |
//! | [`hfi`] | messages between the host and that firmware |
//! | [`rpmh`] | operating points and what they need of rails and buses |
//! | [`pm4`] | the packets the kernel emits |
//! | [`Gmu`] | the memory and tables the GMU works with |
//! | [`Controller`] | bring-up, levels, the way down |
//! | [`Queue`] | the ring: submit, complete, replay |
//! | [`rings`] | several rings that interrupt each other |
//! | [`sched`] | the other way to submit: contexts that the firmware schedules |
//! | [`irq`], [`fault`], [`watchdog`] | noticing that something is wrong |
//!
//! # Who owns what
//!
//! | Value | Context | Holds |
//! |-------|---------|-------|
//! | [`Controller`] | control | four register windows and the [`State`] |
//! | [`Gmu`] | control | firmware memory, message queues, log |
//! | [`Queue`] | data | ring, fences, microcode, submissions in flight |
//! | [`Rings`] | data | instead of the queue: one for each level of urgency |
//! | [`Doorbell`], [`Switch`] | data | the registers for them |
//! | [`Scheduler`] | data | instead of the queue: contexts and their queues, memory the firmware asked for |
//! | [`sched::Bell`] | data | the register that wakes the firmware |
//! | [`IrqHandle`] | interrupt | status and clear registers |
//! | [`Watchdog`] | control | deadline of the submission at the head |
//!
//! Address spaces are the caller's: the ring takes a [`Table`]. So are CX,
//! the GX switch after a failure, clocks, the SMMU and calls to the secure
//! world. [`Platform`] has those that the bring-up needs in its middle, and
//! the README lists all of them in order.
//!
//! # Concurrency contract
//!
//! Plain values: no lock, no atomic. [`Queue`] is borrowed by the
//! controller only to start and stop, and [`Scheduler`] also to register
//! contexts.
//!
//! [`IrqHandle::take_irq`], [`Controller::progress`] and
//! [`Controller::blame`] keep the core awake with one bit and share the
//! register aperture: run one of them at a time. The interrupt handlers may
//! run from [`Controller::load`] until the return of [`Controller::stop`] or
//! [`Controller::abort`] (core) and of [`Controller::slumber`] or
//! [`Controller::sleep`] (GMU). The caller waits for a handler still running
//! before it goes on.
//!
//! # Lifecycle
//!
//! | Stage | Call | Ends in |
//! |-------|------|---------|
//! | attach | [`Controller::new`], [`Gmu::new`], [`Queue::new`] | [`State::Asleep`] |
//! | handoff | [`prepare`](Controller::prepare) | [`State::Prepared`] |
//! | reset | [`load`](Controller::load), [`start_gmu`](Controller::start_gmu), [`announce`](Controller::announce), [`wake`](Controller::wake) | [`State::Awake`] |
//! | configure | [`configure`](Controller::configure), [`boot`](Controller::boot), [`leave_secure`](Controller::leave_secure) | [`State::Open`] |
//! | start | [`first_fence`](Controller::first_fence), or all of the above with [`start`](Controller::start) | [`State::Running`] |
//! | stop | [`stop`](Controller::stop), [`slumber`](Controller::slumber), [`power_lost`](Controller::power_lost) | [`State::Asleep`] |
//! | recover | [`abort`](Controller::abort), [`suspend`](Controller::suspend), [`sleep`](Controller::sleep), [`power_lost`](Controller::power_lost), [`Queue::settle`], start, [`Queue::replay`] | [`State::Running`] |
//!
//! With the scheduler: [`start_scheduled`](Controller::start_scheduled) or its
//! steps, [`register`](Controller::register) for each context, and
//! [`resume`](Controller::resume) for `replay`.
//!
//! # Wiring it into a kernel
//!
//! The README lists what the embedder does and in what order: powering up,
//! serving the SMMU's interrupt before this one, recovery, and the first run
//! on silicon.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Device name for diagnostics.
pub const DEVICE: &str = "adreno-gen8";

pub mod chip;
mod config;
mod ctrl;
mod error;
pub mod fault;
pub mod fw;
mod gmu;
pub mod hfi;
pub mod irq;
pub mod pm4;
#[cfg(kani)]
mod proofs;
mod queue;
pub mod regs;
pub mod rings;
pub mod rpmh;
pub mod sched;
mod sqe;
pub mod watchdog;

pub use chip::{Chip, Memory, Ubwc};
pub use config::{Config, Features, Preemption, Scheduling, Timeouts};
pub use ctrl::{
    Controller, CorePower, LIMITS_ALWAYS, LIMITS_BATTERY, LIMITS_CURRENT, LIMITS_TEMPERATURE,
    Level, Platform, Refused, SecureExit, StallsTerminated, State, Windows, Work, ZAP_PAS,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use fault::{Capture, SmmuFault};
pub use gmu::{Gmu, GmuPages, LOG_BYTES, Mapping};
pub use irq::{Action, GmuIrq, Irq, IrqHandle, Taken};
pub use queue::{
    Completion, Doorbell, Global, Outcome, PAGE, Pages, Queue, RING_WORDS, SPAN, Stream, Submitted,
    Table, words,
};
pub use rings::{RingPages, Rings, Switch};
pub use sched::{Scheduler, SchedulerPages};
pub use sqe::{Microcode, Record};
pub use watchdog::{Patience, Verdict, Watchdog};
