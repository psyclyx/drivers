//! Trigger logic from `lwis_transaction.c`, `lwis_fence.c` and
//! `lwis_periodic_io.c`. Separate masks for successful and failed nodes
//! prevent duplicate signals from satisfying an unrelated condition.
use crate::{Event, EventId, ScheduleError};
use core::time::Duration;
use hw::Instant;

/// Maximum fan-in of an LWIS trigger condition.
pub const MAX_INPUTS: usize = 16;
/// Maximum completion fences or nested transaction IDs.
pub const MAX_COMPLETIONS: usize = 8;

/// Caller-provided fence token. Its generation and lifetime belong
/// to the integration layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Fence(pub u64);

/// Observed producer state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FenceStatus {
    /// No terminal state yet.
    Pending,
    /// The producer completed normally.
    Success,
    /// The producer failed.
    Failed,
}

/// Completion outcome for a dispatched or cancelled transaction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// The program completed.
    Success,
    /// The programmed I/O failed. Device-specific details stay with the caller.
    ProgramFailed,
    /// A prerequisite fence failed.
    FenceFailed(Fence),
    /// The selected counter passed before the transaction could run.
    Missed(EventId),
    /// Cancelled before dispatch.
    Cancelled,
}

/// Event occurrence selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Counter {
    /// First qualifying event after submission.
    Next,
    /// Match exactly this sequence number.
    Exact(u64),
}

/// Trigger input, with a precondition fence for an optional event gate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Input {
    /// Wait for a producer to complete.
    Fence(Fence),
    /// Wait for an event, optionally ignoring occurrences before the
    /// supplied fence succeeds.
    Event {
        /// Event base ID.
        id: EventId,
        /// Occurrence selection.
        counter: Counter,
        /// Optional precondition.
        after: Option<Fence>,
    },
}
impl Input {
    /// A simple one-shot event trigger.
    #[must_use]
    pub const fn next(id: EventId) -> Self {
        Self::Event {
            id,
            counter: Counter::Next,
            after: None,
        }
    }
    fn gate(self) -> Option<Fence> {
        match self {
            Self::Event { after, .. } => after,
            Self::Fence(f) => Some(f),
        }
    }
}

/// Multi-input readiness rule.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Combine {
    /// First failure rejects the transaction. All nodes must succeed.
    All,
    /// First success triggers the transaction. Fail after all alternatives fail.
    Any,
}

/// Borrowed trigger graph, up to [`MAX_INPUTS`] distinct nodes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Condition<'a> {
    /// Join operator.
    pub mode: Combine,
    /// Trigger nodes.
    pub inputs: &'a [Input],
}

/// Submission rule. Repeating triggers retain the program until
/// cancelled. A failed periodic operation ends its series.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Trigger<'a> {
    /// Queue on submission.
    Immediate,
    /// Wait for a single event or fence.
    On(Input),
    /// Combine events and fences.
    When(Condition<'a>),
    /// Queue an independent occurrence on every matching notification.
    Every(EventId),
    /// Queue on the caller's timer. Emit a completion event after a batch.
    Periodic {
        /// Nonzero interval.
        period: Duration,
        /// Successful readings per batch.
        batch: u16,
    },
}
impl Trigger<'_> {
    pub(crate) const fn repeats(self) -> bool {
        matches!(self, Self::Every(_) | Self::Periodic { .. })
    }
    fn inputs(&self) -> (Combine, &[Input]) {
        match self {
            Self::On(node) => (Combine::All, core::slice::from_ref(node)),
            Self::When(c) => (c.mode, c.inputs),
            _ => (Combine::All, &[]),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) enum Signal {
    Event(Event),
    Fence(Fence, FenceStatus),
    Timer(Instant),
}
/// A ready occurrence carries either a program or a completion-only failure.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Ready {
    pub(crate) at: Instant,
    pub(crate) failed: Option<Outcome>,
}

#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Progress {
    yes: u16,
    no: u16,
    open: u16,
    failure: Option<Outcome>,
    done: bool,
    pub(crate) next: Option<Instant>,
}

/// Advance a periodic source to the first deadline strictly after
/// `now`, skipping missed intervals as `hrtimer_forward_now` does.
pub(crate) fn forward(at: Instant, now: Instant, period: u64) -> Option<Instant> {
    let delta = now.as_nanos().checked_sub(at.as_nanos())?;
    let step = period.checked_sub(delta.checked_rem(period)?)?;
    now.as_nanos().checked_add(step).map(Instant::from_nanos)
}

impl Progress {
    fn fail(&mut self, index: usize, outcome: Outcome) {
        self.no |= 1 << index;
        self.failure = Some(outcome);
    }
    fn fence(&mut self, index: usize, input: Input, fence: Fence, status: FenceStatus) {
        match status {
            FenceStatus::Pending => {}
            FenceStatus::Failed => self.fail(index, Outcome::FenceFailed(fence)),
            FenceStatus::Success => match input {
                Input::Fence(_) => self.yes |= 1 << index,
                Input::Event { .. } => self.open |= 1 << index,
            },
        }
    }
    fn decide(&mut self, mode: Combine, len: usize, now: Instant) -> Option<Ready> {
        let all = u16::MAX >> (MAX_INPUTS - len);
        let (ok, fail) = match mode {
            Combine::All => (self.yes == all, self.no != 0),
            Combine::Any => (self.yes != 0, self.no == all),
        };
        if !ok && !fail {
            return None;
        }
        self.done = true;
        Some(Ready {
            at: now,
            failed: if ok { None } else { self.failure },
        })
    }

    pub(crate) fn start(
        trigger: Trigger<'_>,
        now: Instant,
        level: bool,
        counter: impl Fn(EventId) -> u64,
        status: impl Fn(Fence) -> FenceStatus,
    ) -> Result<(Self, Option<Ready>), ScheduleError> {
        let mut p = Self::default();
        match trigger {
            Trigger::Immediate => {
                p.done = true;
                return Ok((
                    p,
                    Some(Ready {
                        at: now,
                        failed: None,
                    }),
                ));
            }
            Trigger::Periodic { period, batch } => {
                if period.is_zero() || batch == 0 {
                    return Err(ScheduleError::Period);
                }
                let ns = u64::try_from(period.as_nanos()).map_err(|_| ScheduleError::Period)?;
                let next = now
                    .as_nanos()
                    .checked_add(ns)
                    .ok_or(ScheduleError::Period)?;
                p.next = Some(Instant::from_nanos(next));
                return Ok((p, None));
            }
            Trigger::Every(_) => return Ok((p, None)),
            _ => {}
        }
        let (mode, inputs) = trigger.inputs();
        if inputs.is_empty() || inputs.len() > MAX_INPUTS {
            return Err(ScheduleError::Inputs);
        }
        for (i, &input) in inputs.iter().enumerate() {
            if inputs[..i].contains(&input) {
                return Err(ScheduleError::Inputs);
            }
            if let Some(f) = input.gate() {
                p.fence(i, input, f, status(f));
            } else {
                p.open |= 1 << i;
            }
            if let Input::Event {
                id,
                counter: Counter::Exact(target),
                ..
            } = input
            {
                let current = counter(id.base());
                if target < current || target == current && !level {
                    return Err(ScheduleError::Past(id));
                }
                if target == current {
                    if p.open & (1 << i) != 0 {
                        p.yes |= 1 << i;
                    } else if p.no & (1 << i) == 0 {
                        p.fail(i, Outcome::Missed(id));
                    }
                }
            }
        }
        let ready = p.decide(mode, inputs.len(), now);
        Ok((p, ready))
    }

    fn update(&mut self, index: usize, node: Input, signal: Signal) {
        let bit = 1 << index;
        if (self.yes | self.no) & bit != 0 {
            return;
        }
        match signal {
            Signal::Fence(f, s) if node.gate() == Some(f) && self.open & bit == 0 => {
                self.fence(index, node, f, s);
            }
            Signal::Event(e) => {
                let Input::Event { id, counter, .. } = node else {
                    return;
                };
                if e.id.base() != id.base() {
                    return;
                }
                let open = self.open & bit != 0;
                match counter {
                    Counter::Next if open => self.yes |= bit,
                    Counter::Exact(n) if e.counter == n && open => self.yes |= bit,
                    Counter::Exact(n) if e.counter >= n => self.fail(index, Outcome::Missed(id)),
                    _ => {}
                }
            }
            _ => {}
        }
    }
    pub(crate) fn apply(
        &mut self,
        trigger: Trigger<'_>,
        signal: Signal,
        now: Instant,
    ) -> Option<Ready> {
        if self.done {
            return None;
        }
        match trigger {
            Trigger::Immediate => None,
            Trigger::Every(id) => {
                if let Signal::Event(event) = signal
                    && event.id.base() == id.base()
                {
                    Some(Ready {
                        at: event.at,
                        failed: None,
                    })
                } else {
                    None
                }
            }
            Trigger::Periodic { period, .. } => {
                let Signal::Timer(t) = signal else {
                    return None;
                };
                let at = self.next?;
                if at > t {
                    return None;
                }
                self.next = forward(at, t, period.as_nanos() as u64);
                Some(Ready { at, failed: None })
            }
            Trigger::On(_) | Trigger::When(_) => {
                let (mode, inputs) = trigger.inputs();
                for (i, &input) in inputs.iter().enumerate() {
                    self.update(i, input, signal);
                }
                self.decide(mode, inputs.len(), now)
            }
        }
    }
}
