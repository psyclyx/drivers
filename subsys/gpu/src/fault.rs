//! What went wrong, in terms an embedder can act on without knowing the GPU.

/// How a faulting access used its address.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Access {
    /// A load.
    Read,
    /// A store.
    Write,
    /// An instruction fetch.
    Execute,
    /// The hardware did not say.
    Unknown,
}

/// Why work did not finish as asked.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Cause {
    /// An address with no suitable translation.
    Translation {
        /// The faulting virtual address.
        va: u64,
        /// The attempted access.
        access: Access,
    },
    /// The command stream is malformed, or asked for something it may not
    /// touch.
    Command,
    /// A shader or fixed-function unit reported an error.
    Execution,
    /// No progress within the driver's bound.
    Hang,
    /// The memory system refused or lost a transaction.
    Bus,
    /// The GPU's own firmware failed.
    Firmware,
    /// Healthy work lost because something it shared was reset.
    Collateral,
}

/// How much is lost with the faulting work, from least to most.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Scope {
    /// One submission. Its queue goes on.
    Work,
    /// One queue.
    Queue,
    /// A set of queues scheduled together.
    Group,
    /// Everything that uses one address space.
    Space,
    /// Everything on the device, until the driver has recovered it.
    Device,
}

/// A fault as plain data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Fault {
    /// What happened.
    pub cause: Cause,
    /// How far it reaches.
    pub scope: Scope,
    /// The driver's raw status word, for its own decoder and for logs.
    pub code: u64,
}

impl Fault {
    /// Would the work have succeeded but for someone else's fault?
    #[must_use]
    pub const fn is_innocent(&self) -> bool {
        matches!(self.cause, Cause::Collateral)
    }
}
