//! Qualcomm synx: fences that the application processors and the firmware
//! of the camera, the vision and video units, the compute processor and the
//! fence processor signal for each other.
//!
//! The fences are a table in memory that all of them map. Each processor has
//! a copy of this code: whoever signals a fence marks its entry, sends a
//! message to every processor that waits, and passes the news on to the joins
//! the fence is part of. The locks and the messages are IPCLite's.
//!
//! # Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`Table`] | the fences |
//! | [`Link`] | what the caller provides: the region, locks and messages |
//! | [`status`] | how a fence ends |
//!
//! # Who owns what
//!
//! The caller owns IPCLite and lends the region of its clients. Fences that
//! only the application processors use (local handles), callbacks, timers
//! and the kernel's own fences are the caller's as well.
//!
//! # Lifecycle
//!
//! | Stage | Call | Linux |
//! |-------|------|-------|
//! | attach | [`Table::new`] | `synx_global_mem_init()` |
//! | start | [`Table::start`] | `synx_gmem_init()` |
//! | run | [`Table::create`], [`Table::wait`], [`Table::signal`], [`Table::merge`], [`Table::release`] | `synx_internal_create()` and so on |
//! | recover | [`Table::recover`] | `synx_global_recover_interop()` |
//!
//! There is no stop: the others use the table for as long as they run.
//!
//! # Concurrency contract
//!
//! One owner. Put the lock that IPCLite's controller has around both, with
//! interrupts off: the other processors spin on the locks this takes. It
//! holds one at a time and never while it sends.
//!
//! # Wiring it into a kernel
//!
//! See the README.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod error;
mod layout;
#[cfg(kani)]
mod proofs;
mod table;

pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use layout::{ENTRIES, PARENTS};
pub use table::Table;

/// Name for logs.
pub const DEVICE: &str = "qcom-synx";

/// How a fence ends (`SYNX_STATE_*`).
pub mod status {
    /// It has not ended.
    pub const ACTIVE: u32 = 1;
    /// Done.
    pub const SUCCESS: u32 = 2;
    /// Failed.
    pub const ERROR: u32 = 3;
    /// Given up.
    pub const CANCEL: u32 = 4;
    /// Failed for a reason outside synx.
    pub const EXTERNAL: u32 = 5;
    /// The processor that was to signal it has crashed.
    pub const CRASHED: u32 = 6;
    /// Up to here the numbers are synx's own. Those above are for clients to
    /// give a meaning to.
    pub const RESERVED: u32 = 64;

    /// The status for a hardware fence's error, which 0 is not
    /// (`hw_fence_interop_to_synx_signal_status()`).
    #[must_use]
    pub const fn from_hardware(error: u32) -> u32 {
        match error {
            0 => SUCCESS,
            // MSM_HW_FENCE_ERROR_RESET
            1 => CRASHED,
            other => other,
        }
    }
    /// The error for a hardware fence
    /// (`hw_fence_interop_to_hw_fence_error()`).
    #[must_use]
    pub const fn to_hardware(status: u32) -> u32 {
        match status {
            ACTIVE | SUCCESS => 0,
            CRASHED => 1,
            other => other,
        }
    }
}

/// The processors that have the table (`enum synx_core_id`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum Core {
    /// The application processors: this side. IPCLite's host 0.
    Apps = 0,
    /// Compute (`CDSP`). Host 5.
    Nsp = 1,
    /// Vision (`CVP`). Host 6.
    Eva = 2,
    /// Video (`VPU`). Host 8.
    Iris = 3,
    /// Camera (`CAM`). Host 7.
    Icp = 4,
    /// The processor of the hardware fences. Host 4.
    Soccp = 5,
    /// The camera's second one (`CAM1`). Host 1.
    Icp1 = 6,
    /// The GPU's. Host 3.
    Gmu = 7,
}

impl Core {
    /// All of them.
    pub const ALL: [Self; 8] = [
        Self::Apps,
        Self::Nsp,
        Self::Eva,
        Self::Iris,
        Self::Icp,
        Self::Soccp,
        Self::Icp1,
        Self::Gmu,
    ];
    pub(crate) const fn bit(self) -> u32 {
        1 << self as u32
    }
}

/// What the caller has to lend.
pub trait Link {
    /// Bytes of the region (`ipclite`'s `region().len`).
    fn len(&self) -> usize;
    /// Is there none?
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// Read the word at `at` in the region.
    fn read(&mut self, at: usize) -> u32;
    /// Write it.
    fn write(&mut self, at: usize, value: u32);
    /// If the word is `current`, make it `new`. Returns what was there.
    /// Fully ordered, by an instruction that the others use too.
    fn compare_exchange(&mut self, at: usize, current: u32, new: u32) -> u32;
    /// Take one of the 256 global locks. `false` if it was not to be had
    /// within a bound: Linux tries for 500 ms (`SYNX_HWSPIN_TIMEOUT`), but
    /// its holders need far less than one. What the last owner wrote is
    /// visible.
    fn try_lock(&mut self, lock: usize) -> bool;
    /// Give it back. What was written under it is visible to the next owner.
    fn unlock(&mut self, lock: usize);
    /// A fence that `core` waits for has ended. For [`Core::Apps`] this is
    /// a note to the caller itself. For the others send
    /// [`message`]`(handle, status)` with IPCLite. If that fails, the
    /// processor is not up, or it has not read its messages for long; it
    /// will not hear of the fence again.
    fn tell(&mut self, core: Core, handle: Handle, status: u32);
}

/// A fence of the table that this side has a reference to. There is one
/// reference, however many copies.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Handle(pub(crate) u32);

impl Handle {
    /// The number that all processors know it by.
    #[must_use]
    pub const fn number(self) -> u32 {
        self.0
    }
}

/// The message that a fence has ended.
#[must_use]
pub const fn message(handle: Handle, status: u32) -> u64 {
    (handle.0 as u64) << 32 | status as u64
}

/// Take such a message apart: the fence and its status
/// (`synx_ipc_callback()`). The fence may have been released since. Look it
/// up among those you wait for.
#[must_use]
pub const fn parse(message: u64) -> (Handle, u32) {
    (Handle((message >> 32) as u32), message as u32)
}
