//! Fixed-capacity event and periodic scheduler. Linux
//! `lwis_transaction_submit_locked`, `lwis_transaction_event_trigger`,
//! `lwis_transaction_fence_trigger` and `periodic_io_timer_func`.
//! The owner services one device worker at a time.
use crate::{
    Event, EventId, Fence, FenceStatus, Outcome, Trigger,
    trigger::{MAX_COMPLETIONS, Progress, Ready, Signal},
};
use core::time::Duration;
use hw::Instant;

/// Stable submission ID, shared by all occurrences of a repeating program.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Id(u64);
impl Id {
    /// Monotonic ID from this scheduler.
    #[must_use]
    pub const fn raw(self) -> u64 {
        self.0
    }
}
/// Unique completion token for one occurrence.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Ticket(u64);
impl Ticket {
    /// Monotonic dispatch sequence.
    #[must_use]
    pub const fn raw(self) -> u64 {
        self.0
    }
}
/// Program execution class.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Context {
    /// Worker may execute all eligible programs.
    Worker,
    /// Only bounded, immediate programs can be executed here.
    /// The device driver must independently verify this restriction.
    Event,
}
/// Invalid registration, backpressure or lifecycle failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScheduleError {
    /// No free registration slot.
    Full,
    /// Too few free occurrence slots. Drain work then retry the same
    /// signal. The failed signal made no changes.
    Backpressure,
    /// A single signal exceeds the entire occurrence queue.
    Fanout(usize),
    /// Trigger list empty, excessive or duplicated.
    Inputs,
    /// Requested occurrence is no longer available.
    Past(EventId),
    /// Invalid periodic interval or zero batch.
    Period,
    /// Invalid completion fence list or fences on a repeating program.
    Fences,
    /// Duplicate or excessive nested IDs.
    Nested,
    /// Unknown active job.
    Unknown(Id),
    /// Cancellation would affect in-flight work.
    Busy,
    /// Wrong completion ticket.
    Stale,
    /// A sequence or absolute deadline would overflow.
    Exhausted,
}

/// One retained transaction description. `T` is normally a program
/// reference or a small integration-defined handle.
#[derive(Debug, Clone, Copy)]
pub struct Request<'a, T> {
    /// Handle to forward at dispatch.
    pub program: T,
    /// Activation condition.
    pub trigger: Trigger<'a>,
    /// Accept exact counters that already equal the observed value.
    pub level: bool,
    /// Prefer this request over normal-priority work at the same time.
    pub priority: bool,
    /// Earliest dispatch is submission time plus this duration.
    pub minimum_delay: Duration,
    /// Allowed execution class.
    pub context: Context,
    /// Optional event emitted on success.
    pub success: Option<EventId>,
    /// Optional event emitted on failure.
    pub failure: Option<EventId>,
    /// Single-use completion tokens for one-shot programs.
    pub fences: &'a [Fence],
    /// Active, older submissions to cancel together with this one.
    pub nested: &'a [Id],
}
impl<'a, T> Request<'a, T> {
    /// Normal-priority work with direct completion to the caller.
    pub const fn new(program: T, trigger: Trigger<'a>) -> Self {
        Self {
            program,
            trigger,
            level: false,
            priority: false,
            minimum_delay: Duration::ZERO,
            context: Context::Worker,
            success: None,
            failure: None,
            fences: &[],
            nested: &[],
        }
    }
}

/// One occurrence selected for execution. A rejected prerequisite
/// yields a completion-only occurrence with `program == None`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Dispatch<T> {
    /// Submission ID.
    pub id: Id,
    /// Pass this token back to [`Scheduler::finish`].
    pub ticket: Ticket,
    /// Program to execute, if prerequisites succeeded.
    pub program: Option<T>,
    /// Event timestamp, fence time, timer deadline or submission time.
    pub triggered: Instant,
    /// Index of this result in its periodic batch, otherwise zero.
    pub index: u16,
}

/// Result metadata. Publish the result before forwarding `event` or
/// signaling the listed fences.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion<'a> {
    /// Submission ID.
    pub id: Id,
    /// Effective completion outcome.
    pub outcome: Outcome,
    /// Event to emit once a response or complete batch is available.
    pub event: Option<EventId>,
    /// Completion fences to signal with the same result.
    pub fences: &'a [Fence],
    /// Successful or attempted readings in the current batch.
    pub count: u16,
    /// This result closes a batch or reaches a terminal outcome.
    pub publish: bool,
    /// Whether future occurrences are still possible.
    pub retained: bool,
}

#[derive(Clone, Copy)]
struct Job<'a, T> {
    request: Request<'a, T>,
    id: Id,
    progress: Progress,
    earliest: Instant,
    batch: u16,
}
impl<'a, T> Job<'a, T> {
    fn complete(
        &self,
        outcome: Outcome,
        count: u16,
        publish: bool,
        retained: bool,
    ) -> Completion<'a> {
        let event = if !publish {
            None
        } else if outcome == Outcome::Success {
            self.request.success
        } else {
            self.request.failure
        };
        Completion {
            id: self.id,
            outcome,
            event,
            fences: self.request.fences,
            count,
            publish,
            retained,
        }
    }
}

#[derive(Clone, Copy)]
struct Pending {
    ticket: Ticket,
    slot: usize,
    ready: Ready,
}

/// Bounded job table and occurrence queue. A repeated event can have
/// multiple outstanding deliveries without copying its program.
pub struct Scheduler<'a, T, const N: usize, const Q: usize> {
    jobs: [Option<Job<'a, T>>; N],
    pending: [Option<Pending>; Q],
    running: Option<Pending>,
    last_id: u64,
    last_ticket: u64,
}
impl<'a, T: Copy, const N: usize, const Q: usize> Scheduler<'a, T, N, Q> {
    /// Empty scheduler.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            jobs: [None; N],
            pending: [None; Q],
            running: None,
            last_id: 0,
            last_ticket: 0,
        }
    }
    /// Number of active submissions, including waiting and in-flight ones.
    #[must_use]
    pub fn active(&self) -> usize {
        self.jobs.iter().flatten().count()
    }
    /// Number of queued occurrences excluding the in-flight program.
    #[must_use]
    pub fn queued(&self) -> usize {
        self.pending.iter().flatten().count()
    }
    /// Next worker deadline, considering both timers and minimum delays.
    /// A past timestamp indicates immediately available work.
    #[must_use]
    pub fn deadline(&self) -> Option<Instant> {
        let ready = self.pending.iter().flatten().filter_map(|p| {
            let job = self.jobs[p.slot]?;
            Some(job.earliest.max(p.ready.at))
        });
        let timers = self.jobs.iter().flatten().filter_map(|j| j.progress.next);
        ready.chain(timers).min()
    }
    /// Check membership of a submission, including a running one.
    #[must_use]
    pub fn contains(&self, id: Id) -> bool {
        self.index(id).is_some()
    }
    fn index(&self, id: Id) -> Option<usize> {
        self.jobs
            .iter()
            .position(|j| j.as_ref().is_some_and(|j| j.id == id))
    }
    fn space(&self, needed: usize) -> Result<(), ScheduleError> {
        if needed > Q {
            return Err(ScheduleError::Fanout(needed));
        }
        if needed > Q - self.queued() {
            return Err(ScheduleError::Backpressure);
        }
        if self.last_ticket.checked_add(needed as u64).is_none() {
            return Err(ScheduleError::Exhausted);
        }
        Ok(())
    }
    // Space and sequence numbers were checked for the complete signal
    // before modifying any trigger state.
    fn enqueue(&mut self, slot: usize, ready: Ready) -> Result<(), ScheduleError> {
        let Some(q) = self.pending.iter_mut().find(|p| p.is_none()) else {
            return Err(ScheduleError::Backpressure);
        };
        self.last_ticket += 1;
        *q = Some(Pending {
            ticket: Ticket(self.last_ticket),
            slot,
            ready,
        });
        Ok(())
    }

    /// Register a transaction. The observation functions must provide
    /// a consistent snapshot of all counters and fence states. Feed
    /// subsequent changes through [`Self::event`] and [`Self::signal`].
    pub fn submit(
        &mut self,
        now: Instant,
        request: Request<'a, T>,
        counter: impl Fn(EventId) -> u64,
        status: impl Fn(Fence) -> FenceStatus,
    ) -> Result<Id, ScheduleError> {
        let slot = self
            .jobs
            .iter()
            .position(Option::is_none)
            .ok_or(ScheduleError::Full)?;
        let id = Id(self
            .last_id
            .checked_add(1)
            .ok_or(ScheduleError::Exhausted)?);
        if request.fences.len() > MAX_COMPLETIONS
            || request.trigger.repeats() && !request.fences.is_empty()
            || request
                .fences
                .iter()
                .enumerate()
                .any(|(i, f)| request.fences[..i].contains(f))
        {
            return Err(ScheduleError::Fences);
        }
        if request.nested.len() > MAX_COMPLETIONS {
            return Err(ScheduleError::Nested);
        }
        for (i, &child) in request.nested.iter().enumerate() {
            if !self.contains(child) {
                return Err(ScheduleError::Unknown(child));
            }
            if request.nested[..i].contains(&child) {
                return Err(ScheduleError::Nested);
            }
        }
        let ns = u64::try_from(request.minimum_delay.as_nanos())
            .map_err(|_| ScheduleError::Exhausted)?;
        let earliest = Instant::from_nanos(
            now.as_nanos()
                .checked_add(ns)
                .ok_or(ScheduleError::Exhausted)?,
        );
        let (progress, ready) =
            Progress::start(request.trigger, now, request.level, counter, status)?;
        if let Some(r) = ready {
            self.space(1)?;
            self.enqueue(slot, r)?;
        }
        self.jobs[slot] = Some(Job {
            request,
            id,
            progress,
            earliest,
            batch: 0,
        });
        self.last_id = id.0;
        Ok(id)
    }

    // First simulate the update on copies. Backpressure must never
    // leave only part of a multi-client event consumed.
    fn apply(&mut self, signal: Signal, at: Instant) -> Result<usize, ScheduleError> {
        let needed = self
            .jobs
            .iter()
            .flatten()
            .filter(|j| {
                let mut p = j.progress;
                p.apply(j.request.trigger, signal, at).is_some()
            })
            .count();
        self.space(needed)?;
        for i in 0..N {
            if let Some(job) = &mut self.jobs[i]
                && let Some(r) = job.progress.apply(job.request.trigger, signal, at)
            {
                self.enqueue(i, r)?;
            }
        }
        Ok(needed)
    }
    /// Offer one event in producer order, returning newly queued occurrences.
    pub fn event(&mut self, event: Event) -> Result<usize, ScheduleError> {
        self.apply(Signal::Event(event), event.at)
    }
    /// Resolve one trigger or precondition fence. Duplicate terminal
    /// notifications are ignored by already resolved inputs.
    pub fn signal(
        &mut self,
        at: Instant,
        fence: Fence,
        status: FenceStatus,
    ) -> Result<usize, ScheduleError> {
        self.apply(Signal::Fence(fence, status), at)
    }
    /// Schedule one occurrence for each due periodic program, skipping
    /// missed periods and retaining the original cadence.
    pub fn advance(&mut self, now: Instant) -> Result<usize, ScheduleError> {
        self.apply(Signal::Timer(now), now)
    }

    /// Select high-priority work first, then FIFO within each priority.
    /// The event context excludes delayed and worker-only transactions.
    /// A caller must finish an outstanding dispatch before requesting another.
    #[must_use]
    pub fn dispatch(&mut self, now: Instant, context: Context) -> Option<Dispatch<T>> {
        if self.running.is_some() {
            return None;
        }
        let mut best = None;
        for (i, p) in self.pending.iter().enumerate() {
            let Some(p) = p else {
                continue;
            };
            let job = self.jobs[p.slot].as_ref()?;
            if job.earliest > now || p.ready.at > now {
                continue;
            }
            if context == Context::Event
                && (job.request.context != Context::Event || !job.request.minimum_delay.is_zero())
            {
                continue;
            }
            let key = (!job.request.priority, p.ticket, i);
            if best.is_none_or(|old| key < old) {
                best = Some(key);
            }
        }
        let pending = self.pending[best?.2].take()?;
        let j = self.jobs[pending.slot].as_ref()?;
        self.running = Some(pending);
        Some(Dispatch {
            id: j.id,
            ticket: pending.ticket,
            program: pending.ready.failed.is_none().then_some(j.request.program),
            triggered: pending.ready.at,
            index: j.batch,
        })
    }

    fn discard(&mut self, slot: usize) {
        for p in &mut self.pending {
            if p.as_ref().is_some_and(|p| p.slot == slot) {
                *p = None;
            }
        }
        self.jobs[slot] = None;
    }
    /// Retire exactly the currently dispatched occurrence. Report
    /// prerequisite failures even if the caller marked a no-op successful.
    pub fn finish(
        &mut self,
        ticket: Ticket,
        success: bool,
    ) -> Result<Completion<'a>, ScheduleError> {
        let p = self
            .running
            .filter(|p| p.ticket == ticket)
            .ok_or(ScheduleError::Stale)?;
        let mut j = self.jobs[p.slot].ok_or(ScheduleError::Stale)?;
        let outcome = p.ready.failed.unwrap_or(if success {
            Outcome::Success
        } else {
            Outcome::ProgramFailed
        });
        let count = j.batch + 1;
        let (publish, retain) = match j.request.trigger {
            Trigger::Periodic { batch, .. } => {
                let more = j.progress.next.is_some()
                    || self
                        .pending
                        .iter()
                        .flatten()
                        .any(|other| other.slot == p.slot);
                (!success || !more || count == batch, success && more)
            }
            Trigger::Every(_) => (true, true),
            _ => (true, false),
        };
        self.running = None;
        if retain {
            j.batch = if publish { 0 } else { count };
            self.jobs[p.slot] = Some(j);
        } else {
            self.discard(p.slot);
        }
        Ok(j.complete(outcome, count, publish, retain))
    }

    /// Cancel a waiting submission and all still-active nested jobs.
    /// No changes are made if any member is in flight. Children must
    /// have existed at registration, so this graph is acyclic.
    pub fn cancel(
        &mut self,
        id: Id,
        emit: impl FnMut(Completion<'a>),
    ) -> Result<usize, ScheduleError> {
        let mut group = [false; N];
        group[self.index(id).ok_or(ScheduleError::Unknown(id))?] = true;
        for _ in 0..N {
            let mut changed = false;
            for i in 0..N {
                if group[i]
                    && let Some(job) = &self.jobs[i]
                {
                    for &child in job.request.nested {
                        if let Some(idx) = self.index(child)
                            && !group[idx]
                        {
                            group[idx] = true;
                            changed = true;
                        }
                    }
                }
            }
            if !changed {
                break;
            }
        }
        self.remove(&group, emit)
    }
    /// Cancel all pending work after finishing the current dispatch.
    pub fn flush(&mut self, emit: impl FnMut(Completion<'a>)) -> Result<usize, ScheduleError> {
        self.remove(&[true; N], emit)
    }
    fn remove(
        &mut self,
        group: &[bool; N],
        mut emit: impl FnMut(Completion<'a>),
    ) -> Result<usize, ScheduleError> {
        if self.running.is_some_and(|p| group[p.slot]) {
            return Err(ScheduleError::Busy);
        }
        let mut count = 0;
        for (i, &yes) in group.iter().enumerate() {
            if yes && let Some(j) = self.jobs[i] {
                self.discard(i);
                emit(j.complete(Outcome::Cancelled, j.batch, true, false));
                count += 1;
            }
        }
        Ok(count)
    }
}
impl<T: Copy, const N: usize, const Q: usize> Default for Scheduler<'_, T, N, Q> {
    fn default() -> Self {
        Self::new()
    }
}
