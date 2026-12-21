//! Direct fence allocation, bounded polling and retryable wake delivery.
use crate::{
    Definition, Failure, IDS, Invalid, Ip, Kind, Mask, POINTS, Point, Progress, Result, Sample,
    Tables, Wait,
};
use hw::{Barrier, Bound, DmaBuffer, Hal, wait};

#[derive(Clone, Copy, Debug)]
struct Bank {
    first: u16,
    count: u16,
}
/// Ranges explicitly owned by this manager within each producer bank.
#[derive(Clone, Copy, Debug)]
pub struct Grants([Bank; 7]);
impl Grants {
    /// No IDs assigned.
    pub const NONE: Self = Self([Bank { first: 0, count: 0 }; 7]);
    /// All supported producer banks, when the caller owns both tables.
    pub const EXCLUSIVE: Self = Self(
        [Bank {
            first: 0,
            count: IDS,
        }; 7],
    );
    /// Set the owned range relative to a bank's base ID. Count zero
    /// disables allocation for this processor.
    pub fn with(mut self, ip: Ip, first: u16, count: u16) -> Result<Self> {
        if first > IDS || count > IDS - first {
            return Err(Invalid::Capacity.into());
        }
        self.0[ip as usize] = Bank { first, count };
        Ok(self)
    }
}

/// Generational handle. Only [Self::id] is visible to firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fence {
    index: u16,
    id: u16,
    generation: u32,
}
impl Fence {
    pub(crate) const EMPTY: Self = Self {
        index: 0,
        id: 0,
        generation: 0,
    };
    /// Device-visible table index.
    #[inline]
    pub const fn id(self) -> u16 {
        self.id
    }
}

/// Snapshot of references and observed hardware progress.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct State {
    /// Immutable producer definition and current registered waiter bits.
    pub definition: Definition,
    /// Producer commands actually submitted.
    pub submitted: u16,
    /// Producer commands completed or aborted.
    pub completed: u16,
    /// Waiters which still hold a command reference.
    pub active: Mask,
    /// Observed progress. Call [Manager::refresh] to sample hardware.
    pub sample: Sample,
    /// Receivers which still need a host wake notification.
    pub pending: Mask,
}
impl State {
    /// Producer commands still to be submitted.
    pub const fn unsubmitted(self) -> u16 {
        self.definition.signalers.saturating_sub(self.submitted)
    }
    /// Producer commands with pending completions.
    pub const fn outstanding(self) -> u16 {
        self.submitted.saturating_sub(self.completed)
    }
}

/// A firmware wakeup that remains pending until accepted by a mailbox.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Delivery {
    fence: Fence,
    ip: Ip,
    revision: u32,
}
impl Delivery {
    /// Referenced fence.
    pub const fn fence(self) -> Fence {
        self.fence
    }
    /// Destination processor.
    pub const fn receiver(self) -> Ip {
        self.ip
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Entry {
    handle: Fence,
    pub(crate) state: State,
    pub(crate) waiters: [u16; 7],
    points: [Option<Point>; POINTS],
    update: bool,
    revision: u32,
}
impl Entry {
    fn notify(&mut self, propagate: bool) {
        self.update = true;
        if propagate {
            self.revision += 1;
            self.state.pending |= self.state.definition.waiters.without(Mask::HOST);
        }
    }
    pub(crate) fn observe(&mut self, new: Sample, propagate: bool) {
        let old = self.state.sample;
        self.state.sample = new;
        let ready = match (old.progress, new.progress) {
            (Progress::Remaining(a), Progress::Remaining(b)) => a != 0 && b == 0,
            (Progress::Timeline(a), Progress::Timeline(b)) => {
                old.error != new.error || self.points.iter().flatten().any(|p| p.crossed(a, b))
            }
            _ => false,
        };
        if ready {
            self.notify(propagate);
        }
    }
}

/// A fixed-capacity owner of two direct IIF tables. The embedding
/// serializes this object and retains handles across asynchronous work.
pub struct Manager<W, S, const N: usize = 16> {
    pub(crate) tables: Tables<W, S>,
    grants: Grants,
    entries: [Option<Entry>; N],
    generation: u32,
}
impl<W: DmaBuffer, S: DmaBuffer, const N: usize> Manager<W, S, N> {
    /// Attach without clearing regions owned by other managers.
    pub fn new(tables: Tables<W, S>, grants: Grants) -> Result<Self> {
        if !(1..=6 * usize::from(IDS)).contains(&N) {
            return Err(Invalid::Capacity.into());
        }
        Ok(Self {
            tables,
            grants,
            entries: [None; N],
            generation: 0,
        })
    }
    /// Shared wait and signal mappings.
    pub const fn tables(&self) -> &Tables<W, S> {
        &self.tables
    }
    /// Return the shared mapping owner after all processors are quiescent.
    pub fn into_tables(self) -> Tables<W, S> {
        self.tables
    }
    /// Number of live entries.
    pub fn allocated(&self) -> usize {
        self.entries.iter().flatten().count()
    }
    #[inline]
    pub(crate) fn entry(&self, f: Fence) -> Result<&Entry> {
        self.entries
            .get(usize::from(f.index))
            .and_then(Option::as_ref)
            .filter(|e| e.handle == f)
            .ok_or_else(|| Invalid::Fence.into())
    }
    #[inline]
    pub(crate) fn entry_mut(&mut self, f: Fence) -> Result<&mut Entry> {
        self.entries
            .get_mut(usize::from(f.index))
            .and_then(Option::as_mut)
            .filter(|e| e.handle == f)
            .ok_or_else(|| Invalid::Fence.into())
    }
    /// Allocate a software slot and an unused direct hardware ID.
    pub fn create<B: Barrier + ?Sized>(&mut self, b: &B, definition: Definition) -> Result<Fence> {
        let sample = definition.initial()?;
        let index = self
            .entries
            .iter()
            .position(Option::is_none)
            .ok_or(Invalid::Capacity)?;
        let bank = self.grants.0[definition.producer as usize];
        let first = definition.producer.base() + bank.first;
        let id = (first..first + bank.count)
            .find(|id| self.entries.iter().flatten().all(|e| e.handle.id != *id))
            .ok_or(Invalid::Capacity)?;
        self.generation = self.generation.checked_add(1).ok_or(Invalid::Capacity)?;
        let handle = Fence {
            index: index as u16,
            id,
            generation: self.generation,
        };
        self.tables.initialize(b, id, definition);
        let state = State {
            definition,
            submitted: 0,
            completed: 0,
            active: Mask::NONE,
            sample,
            pending: Mask::NONE,
        };
        self.entries[index] = Some(Entry {
            handle,
            state,
            waiters: [0; 7],
            points: [None; POINTS],
            update: false,
            revision: 0,
        });
        Ok(handle)
    }
    /// Last observed fence state.
    #[inline]
    pub fn state(&self, f: Fence) -> Result<State> {
        Ok(self.entry(f)?.state)
    }
    /// Retire an unreferenced ID. No producer, consumer or wake delivery
    /// can still be outstanding. Existing handles become stale.
    pub fn retire(&mut self, f: Fence) -> Result<()> {
        let s = self.state(f)?;
        if s.outstanding() != 0 || !s.active.is_empty() || !s.pending.is_empty() {
            return Err(Invalid::Busy.into());
        }
        self.entries[usize::from(f.index)] = None;
        Ok(())
    }
    /// Install a reusable-fence interrupt interval in one of the three
    /// packed slots. A newly registered interval can cover past progress.
    pub fn subscribe<B: Barrier + ?Sized>(&mut self, b: &B, f: Fence, point: Point) -> Result<()> {
        let e = self.entry_mut(f)?;
        if point.start == 0 || point.count == 0 {
            return Err(Invalid::Timeline.into());
        }
        let Progress::Timeline(value) = e.state.sample.progress else {
            return Err(Invalid::Timeline.into());
        };
        let index = e
            .points
            .iter()
            .position(Option::is_none)
            .ok_or(Invalid::Capacity)?;
        e.points[index] = Some(point);
        if point.crossed(0, value) {
            e.notify(e.state.definition.producer == Ip::Host);
        }
        self.tables.point(b, f.id, index, point);
        Ok(())
    }
    /// Synchronize hardware progress. A processor-produced signal never
    /// causes a second host write or duplicate unblock notification.
    #[inline]
    pub fn refresh<B: Barrier + ?Sized>(&mut self, b: &B, f: Fence) -> Result<Sample> {
        let state = self.state(f)?;
        let sample = state
            .sample
            .observe(self.tables.sample(b, f.id), state.definition.kind)?;
        self.entry_mut(f)?.observe(sample, false);
        Ok(sample)
    }
    /// Consume the newest coalesced host notification for a signalled
    /// single-shot fence, a timeline interval or terminal error.
    pub fn take_update(&mut self, f: Fence) -> Result<Option<Sample>> {
        let e = self.entry_mut(f)?;
        Ok(core::mem::take(&mut e.update).then_some(e.state.sample))
    }
    /// Processor blocks needed by active waiters and pending deliveries.
    pub fn required(&self) -> Mask {
        self.entries
            .iter()
            .flatten()
            .fold(Mask::NONE, |m, e| m | e.state.active | e.state.pending)
    }
    /// Peek a wakeup. On queue pressure retain it and retry later.
    pub fn delivery(&self, ip: Ip) -> Option<Delivery> {
        self.entries
            .iter()
            .flatten()
            .find(|e| e.state.pending.contains(ip.mask()))
            .map(|e| Delivery {
                fence: e.handle,
                ip,
                revision: e.revision,
            })
    }
    /// Acknowledge delivery of the indicated revision only. An intervening
    /// newer timeline update remains pending.
    pub fn delivered(&mut self, d: Delivery) -> Result<()> {
        let e = self.entry_mut(d.fence)?;
        if e.revision != d.revision || !e.state.pending.contains(d.ip.mask()) {
            return Err(Invalid::Token.into());
        }
        e.state.pending = e.state.pending.without(d.ip.mask());
        Ok(())
    }
    /// Wait for a hardware producer signal. Timeout never releases a command
    /// reference or writes a firmware-owned signal word.
    pub async fn wait<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        f: Fence,
        timeline: u8,
        bound: Bound,
    ) -> Result<Sample> {
        if bound.poll.is_zero() && !bound.limit.is_zero() {
            return Err(Invalid::Config.into());
        }
        let kind = self.state(f)?.definition.kind;
        if matches!(kind, Kind::Single) && timeline != 0 {
            return Err(Invalid::Timeline.into());
        }
        wait::until(h, Wait::Signal, bound, || match self.refresh(h, f) {
            Ok(v) if !v.ready(timeline) => None,
            r => Some(r),
        })
        .await?
    }
    /// Advance an application-processor reusable timeline from a live
    /// producer command. Single-shot fences advance through completion.
    pub fn advance<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        f: Fence,
        error: Option<Failure>,
    ) -> Result<Sample> {
        let state = self.state(f)?;
        if state.definition.producer != Ip::Host || state.outstanding() == 0 {
            return Err(Invalid::Producer.into());
        }
        if !matches!(state.definition.kind, Kind::Reusable { .. }) || state.sample.error.is_some() {
            return Err(Invalid::Timeline.into());
        }
        let next = state.sample.step(state.definition.kind, error)?;
        self.tables.publish(b, f.id, next);
        self.entry_mut(f)?.observe(next, true);
        Ok(next)
    }
}
