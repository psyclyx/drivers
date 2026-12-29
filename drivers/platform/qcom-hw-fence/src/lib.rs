//! Qualcomm hardware fences: how the GPU, the display, video and the camera
//! wait for each other without the application processors.
//!
//! A fence is an entry in a table in shared memory. When a client's hardware
//! is done with a job it writes the fence into its transmit queue and
//! interrupts the `SoCCP`, a small processor. That marks the entry, writes to
//! the receive queues of all who wait for it, and interrupts them. This
//! driver lays the memory out, makes the fences and says who waits for
//! which. It signals only what the `SoCCP` cannot: fences of a client that
//! was reset, fences the kernel signals itself, and all of them when the
//! `SoCCP` has crashed.
//!
//! # Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`Config`] | which clients there are, and so what lies where |
//! | [`Controller`] | the table, the clients, the `SoCCP`'s power and crashes |
//! | [`Shared`], [`Platform`] | what the caller provides: atomic memory, a clock, one instruction |
//! | [`regs`] | the interrupt controller's frames |
//!
//! # Who owns what
//!
//! The caller owns the memory, its mapping for the `SoCCP`, and loading and
//! resetting that processor. The kernel's own fences are the caller's too:
//! it keeps a [`Fence`] in each. What a client's hardware is told about its
//! queues is that client's driver's business.
//!
//! # Lifecycle
//!
//! | Stage | Call | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] | `hw_fence_utils_parse_dt_props()` |
//! | configure | [`Controller::start`] | `hw_fence_init()` |
//! | start | [`Controller::started`], [`Controller::poll`] | `_send_bootup_ctrl_txq_msg()` |
//! | run | [`Controller::create`], [`Controller::wait`], [`Controller::release`] | `msm_hw_fence_create()`, `msm_hw_fence_wait_update_v2()` |
//! | recover | [`Controller::reset`], [`Controller::stopping`], [`Controller::stopped`] | `msm_hw_fence_reset_client()`, `hw_fence_notify_ssr()` |
//!
//! There is no stop but the `SoCCP`'s.
//!
//! # Concurrency contract
//!
//! One owner: put a lock that also keeps interrupts off around the
//! controller. Linux has a lock per entry only, but holds each with
//! preemption disabled, and the `SoCCP` spins on it. No call waits. Answers
//! come through [`Controller::poll`], and [`Controller::deadline`] says when
//! they are overdue. [`Controller::take_irq`] needs no lock.
//!
//! # Wiring it into a kernel
//!
//! See the README.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod ctrl;
mod error;
mod layout;
#[cfg(kani)]
mod proofs;
mod queue;
pub mod regs;
mod table;

pub use ctrl::Controller;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use layout::{Client, Config, Share, Timeouts};

use hw::{BusAddr, DmaBuffer};

/// Diagnostic source.
pub const DEVICE: &str = "qcom-hw-fence";

/// The error of a fence whose signaller was reset
/// (`MSM_HW_FENCE_ERROR_RESET`). Others are the clients' own.
pub const RESET: u32 = 1;

/// Shared memory with the atomic operation the `SoCCP` uses too. Fully
/// ordered, like Linux's `atomic_cmpxchg()`: an instruction on this memory,
/// not a lock of this side.
pub trait Shared: DmaBuffer {
    /// If the word at `offset` is `current`, make it `new`. Returns what was
    /// there.
    fn compare_exchange(&self, offset: usize, current: u32, new: u32) -> u32;
}

impl<D: Shared + ?Sized> Shared for &mut D {
    fn compare_exchange(&self, offset: usize, current: u32, new: u32) -> u32 {
        (**self).compare_exchange(offset, current, new)
    }
}

/// The rest of what the driver needs from the processor it runs on.
pub trait Platform {
    /// The system counter (`arch_timer_read_counter()`), for time stamps.
    fn time(&self) -> u64;
    /// A lock was given back. The `SoCCP` may sleep until an event says so:
    /// `SEV` (`_unlock_soccp()`).
    fn unlocked(&self);
}

/// How far the `SoCCP` is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// The memory is not set up.
    Cold,
    /// It is not running.
    Down,
    /// It was told of the memory and has not answered.
    Starting,
    /// It signals fences.
    Ready,
    /// It has stopped or was given up. Next is
    /// [`Controller::stopped`], once it is in reset.
    Stopping,
}

/// A fence in the table. It stays valid while a reference is held.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[must_use = "it holds a reference"]
pub struct Fence {
    index: u32,
    context: u64,
    seqno: u64,
}

impl Fence {
    /// The number the hardware knows it by (`hw_fence_index_to_handle()`).
    #[must_use]
    pub const fn handle(&self) -> u32 {
        ctrl::handle(self.index)
    }
    /// The context it was created with.
    #[must_use]
    pub const fn context(&self) -> u64 {
        self.context
    }
    /// The number it was created with.
    #[must_use]
    pub const fn seqno(&self) -> u64 {
        self.seqno
    }
}

/// Who signals a fence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Owner {
    /// A client's hardware, through the `SoCCP`.
    Client(Client),
    /// synx, through the `SoCCP`.
    Synx,
    /// Only the kernel. Follow with [`Controller::attach_native`].
    Native,
}

/// What a join waits for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Child {
    /// A fence in the table.
    Fence(Fence),
    /// One that was signalled with this error, or 0, and may have left the
    /// table.
    Signalled(u32),
}

/// A join.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Joined {
    /// It is in the table like any other.
    pub fence: Fence,
    /// All was signalled already, with these errors ored together, and the
    /// client was told as in [`Controller::wait`].
    pub signalled: Option<u32>,
}

/// How to reset a client.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reset {
    /// What its fences are signalled with: [`RESET`], or 0 for
    /// `MSM_HW_FENCE_RESET_WITHOUT_ERROR`.
    pub error: u32,
    /// Give back a reference for each fence that it made or waited for,
    /// because nobody else will. Without this,
    /// `MSM_HW_FENCE_RESET_WITHOUT_DESTROY`.
    pub release: bool,
}

/// Where a client's queues are.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    /// In the shared memory.
    pub offset: usize,
    /// On the bus.
    pub bus: BusAddr,
    /// Bytes, whole pages.
    pub len: usize,
}

/// What the caller has to pass on when fences are signalled from this side.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Notice {
    /// A fence failed, and the client wants to hear of that from the kernel.
    Failed {
        /// Who waits.
        client: Client,
        /// For what.
        fence: Fence,
        /// The error it was signalled with.
        error: u32,
    },
    /// The client's receive queue is full. It will not hear of the fence:
    /// reset it.
    Lost {
        /// Who waits.
        client: Client,
        /// For what.
        fence: Fence,
        /// The error it was signalled with, or 0.
        error: u32,
    },
    /// Signal this fence of synx.
    Synx {
        /// Its handle.
        synx: u32,
        /// The error, or 0.
        error: u32,
    },
}

/// What the `SoCCP` has to say.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// Fences can be made.
    Ready,
    /// It is awake now, or free to sleep.
    Awake(bool),
    /// It cannot do what the votes ask for. The next vote asks again.
    Refused {
        /// What was asked.
        on: bool,
        /// Its reason.
        code: u32,
    },
    /// A fence failed that this client waits for (`HW_FENCE_PAYLOAD_TYPE_2`).
    Failed {
        /// Who waits.
        client: Client,
        /// The fence's.
        handle: u32,
        /// The fence's.
        context: u64,
        /// The fence's.
        seqno: u64,
        /// The error it was signalled with.
        error: u32,
    },
    /// It has not answered in time. It may still.
    Unanswered(Wait),
    /// It never gave a lock back, and the lock was taken from it. Reset it
    /// as after a crash.
    Stuck,
}
