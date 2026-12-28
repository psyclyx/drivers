//! Context lifetime, protected by a monotonically increasing sequence.
use crate::{Domain, Error, Fault, Mapping, Result};
use fastrpc::{Context, Invocation, Layout, Process};
/// Stable job identity for the lifetime of one controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ticket {
    pub(crate) index: usize,
    pub(crate) context: Context,
}
impl Ticket {
    /// Local workspace index.
    pub const fn index(self) -> usize {
        self.index
    }
    /// Wire correlation identifier.
    pub const fn context(self) -> Context {
        self.context
    }
}
/// Job lifetime.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Prepared, still cancellable.
    Queued,
    /// Remote may be using the arguments.
    Sent,
    /// DSP replied, awaiting the shared marker or final response.
    Early,
    /// All writes acquired, retained for output retrieval.
    Complete,
}

/// Successful method-specific result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Value {
    /// No further result beyond ordinary output arguments.
    Done,
    /// Process is active.
    Attached(Domain),
    /// Process is detached.
    Released,
    /// Remote mapping alias.
    Mapped(u64),
    /// Mapping removed.
    Unmapped,
    /// Protected heap response byte.
    Heap(u8),
    /// Attribute count in output zero.
    Capabilities(u16),
}

/// Final status retained until retirement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Completion {
    /// Completed invocation.
    pub ticket: Ticket,
    /// Remote return value.
    pub status: i32,
    /// Method-specific result when status is zero.
    pub value: Option<Value>,
}

impl Completion {
    /// Translate a nonzero DSP result into a device fault. The caller
    /// should retire both successful and failed jobs.
    pub fn result(self) -> Result<Value> {
        self.value.ok_or(Error::Device(Fault::Remote(self.status)))
    }
}
/// One dispatcher step. Responses for other callers remain available
/// by ticket even when a blocking waiter consumes the event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// No packet and no shared completion.
    Idle,
    /// Wake estimate for a pending call, in microseconds.
    Wake(Ticket, u32),
    /// Published result awaiting the poll marker.
    Early(Ticket),
    /// A job completed and its input and output memory was acquired.
    Complete(Completion),
    /// Duplicate, late or unrelated reply.
    Stale(Context),
    /// Reserved domain notification.
    Notification(i32),
    /// The DSP reports a new state of a user process, by client identifier.
    Process(u32, Process),
    /// The DSP side of a user process raised a signal, by client identifier
    /// and number. Neither has to exist.
    Signal(u32, u32),
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Work {
    Invoke,
    Open(Domain, Option<(usize, bool)>),
    Release,
    Map(usize, Mapping),
    Unmap(usize, Mapping),
    ReleaseHeap(usize),
    Capabilities(u16),
    CpuInfo,
}
impl Work {
    pub(crate) const fn region(self) -> Option<usize> {
        match self {
            Self::Open(_, Some((i, _)))
            | Self::Map(i, _)
            | Self::Unmap(i, _)
            | Self::ReleaseHeap(i) => Some(i),
            _ => None,
        }
    }
    pub(crate) const fn control(self) -> bool {
        !matches!(self, Self::Invoke)
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Job {
    pub(crate) ticket: Ticket,
    pub(crate) message: Invocation,
    pub(crate) layout: Layout,
    pub(crate) work: Work,
    pub(crate) extent: usize,
    pub(crate) phase: Phase,
    pub(crate) early: i32,
    pub(crate) wake: Option<u32>,
    pub(crate) complete: Option<Completion>,
    pub(crate) poll: bool,
}
impl Job {
    pub(crate) const fn waiting(self) -> bool {
        matches!(self.phase, Phase::Sent | Phase::Early)
    }
}
