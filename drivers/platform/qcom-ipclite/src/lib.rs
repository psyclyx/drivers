//! Qualcomm IPCLite: the shared memory through which the processors that
//! signal fences for each other talk without going through Linux's stacks.
//!
//! The application processors lay the memory out. Every pair of processors
//! has two queues of 64-bit messages in it, all together have a region for
//! their clients (synx keeps its fence table there) and 256 locks.
//!
//! # Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`Hosts`] | which processors take part, and so what lies where |
//! | [`Controller`] | setup, messages, locks, a processor's crash |
//! | [`Shared`], [`Bell`] | what the caller provides: atomic memory and the way to interrupt the others |
//!
//! # Who owns what
//!
//! The caller owns the mapping (not cached, or write-combining as in Linux),
//! the interrupt controller, and the one hardware lock older firmware uses.
//! A message's meaning is its client's.
//!
//! # Lifecycle
//!
//! | Stage | Call | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] | `ipclite_probe()` |
//! | configure, start | [`Controller::start`] | `ipcmem_init()`, `ipclite_channel_init()` |
//! | run | [`Controller::send`], [`Controller::on_signal`], [`Controller::receive`] | `ipclite_tx()`, `ipclite_intr()` |
//! | recover | [`Controller::recover`] | `ipclite_recover()` |
//! | suspend | [`Controller::pause`], [`Controller::resume`] | `ipclite_driver_suspend()`, `ipclite_driver_resume()` |
//!
//! There is no stop: the others may be using the memory, and it stays theirs
//! until they are all down (`ipclite_init_v0()`, "mem_release").
//!
//! # Concurrency contract
//!
//! One owner. Linux sends under a lock per processor and receives in the
//! interrupt handler; here one lock around the controller does both. No call
//! waits except [`Controller::lock`].
//!
//! # Wiring it into a kernel
//!
//! See the README: the routes of the interrupt controller, and what to do
//! when a processor crashes.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod ctrl;
mod error;
mod fifo;
mod layout;
#[cfg(kani)]
mod proofs;

#[cfg(kani)]
pub(crate) use ctrl::lock_word;
pub use ctrl::{Config, Controller, Event, LOCKS, Recovered, Region, Status};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use layout::Hosts;

use hw::DmaBuffer;

/// Diagnostic source.
pub const DEVICE: &str = "qcom-ipclite";

/// A processor (`enum ipcmem_host_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum Host {
    /// The application processors: this side.
    Apps = 0,
    /// Second camera processor.
    Cam1 = 1,
    /// Audio.
    Lpass = 2,
    /// The GPU's GMU.
    Gpu = 3,
    /// The system processor that runs the hardware fences.
    Soccp = 4,
    /// Compute.
    Cdsp = 5,
    /// Computer vision.
    Cvp = 6,
    /// First camera processor.
    Cam = 7,
    /// Video.
    Vpu = 8,
}

impl Host {
    /// All of them.
    pub const ALL: [Self; 9] = [
        Self::Apps,
        Self::Cam1,
        Self::Lpass,
        Self::Gpu,
        Self::Soccp,
        Self::Cdsp,
        Self::Cvp,
        Self::Cam,
        Self::Vpu,
    ];
}

/// Why a processor is interrupted. The number is that of the signal in the
/// interrupt controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Signal {
    /// Something is in the queue (`IPCLITE_MSG_SIGNAL`).
    Message = 0,
    /// The memory is set up. Asks for the same in return
    /// (`IPCLITE_MEM_INIT_SIGNAL`).
    Ready = 1,
    /// Unused (`IPCLITE_VERSION_SIGNAL`).
    Version = 2,
    /// The test suite's (`IPCLITE_TEST_SIGNAL`).
    Test = 3,
    /// Another processor has crashed (`IPCLITE_SSR_SIGNAL`).
    Crash = 4,
    /// The log settings have changed (`IPCLITE_DEBUG_SIGNAL`).
    Debug = 5,
}

/// Whom to interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum To {
    /// One processor.
    One(Host),
    /// All that take part. The interrupt controller has a client id for it.
    All,
}

/// The way to interrupt other processors.
pub trait Bell {
    /// Raise `signal` there. What was written to the memory before is
    /// visible by then: the driver has issued the fence.
    fn ring(&mut self, to: To, signal: Signal);
}

impl<T: Bell + ?Sized> Bell for &mut T {
    fn ring(&mut self, to: To, signal: Signal) {
        (**self).ring(to, signal);
    }
}

/// Shared memory with the atomic operations the others use too. Both are
/// fully ordered, like Linux's `atomic_cmpxchg()`: a compiler builtin on
/// this mapping, not a lock of this side.
pub trait Shared: DmaBuffer {
    /// If the word at `offset` is `current`, make it `new`. Returns what was
    /// there.
    fn compare_exchange(&self, offset: usize, current: u32, new: u32) -> u32;
    /// Add to the word at `offset`, wrapping. Returns what was there.
    fn fetch_add(&self, offset: usize, value: u32) -> u32;
}
