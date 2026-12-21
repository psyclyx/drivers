//! Pinned performance counters for device drivers.
//!
//! ## Layers
//!
//! A [Counters] provider owns counter allocation, hardware programming,
//! rollover and interrupt service. A [Group] binds a fixed list of
//! measurements on a single CPU or a shared counter bank.
//!
//! ## Who owns what
//!
//! Keep one provider for the lifetime of the group. The caller pins
//! execution, serializes counter operations with IRQ service and picks
//! the sampling interval. Use a fresh baseline after CPU power loss.
//!
//! ## Lifecycle
//!
//! Configure the event list, [start](Group::start), collect successive
//! snapshots, then [stop](Group::stop). Partial opens and closes retain
//! all outstanding handles. Retry the operation or close the remainder
//! before releasing the hardware. No interrupt work in this layer.
#![no_std]
#![forbid(unsafe_code)]
use hw::error::BusError;
#[cfg(kani)]
mod proofs;
/// Diagnostic name.
pub const DEVICE: &str = "perf";
/// Architectural activity counter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Activity {
    /// Core clock cycles.
    Cycles,
    /// Constant frequency clock cycles.
    Constant,
    /// Retired instructions.
    Instructions,
    /// Backend memory stall cycles.
    MemoryStall,
}

/// One hardware counter request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// Platform-specific programmable event selector.
    Raw(u16),
    /// Firmware-managed read-only measurement.
    Activity(Activity),
}
/// Local or cluster performance counters. Each open gives the caller
/// one owned reference. Close it exactly once. Totals wrap modulo 2^64.
pub trait Counters {
    /// Index or cookie, valid until the matching close.
    type Id: Copy + Eq;
    /// Hardware or allocation failure.
    type Error: BusError;
    /// Reserve and start measuring.
    fn open(&mut self, event: Event) -> Result<Self::Id, Self::Error>;
    /// Cumulative total including any partial period.
    fn read(&mut self, id: Self::Id) -> Result<u64, Self::Error>;
    /// Release the event. A failed close can be retried.
    fn close(&mut self, id: Self::Id) -> Result<(), Self::Error>;
}
/// A physical counter sample, before software accumulation and including
/// any programmed overflow preload. Only valid while the event is pinned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Physical {
    /// Hardware counter number.
    pub index: u8,
    /// Current value, truncated to the event width.
    pub raw: u64,
}
/// Access a pinned hardware counter for a second observer, such as a
/// firmware progress monitor. The slot is stable until close. Reject
/// unsupported event kinds and inactive counters.
pub trait Pinned: Counters {
    /// Read a live counter without consuming its accumulated total.
    fn physical(&self, id: Self::Id) -> Result<Physical, Self::Error>;
}
/// Assign each duplicate to its earliest source, without opening or
/// sampling the underlying event twice. Missing fields stay unused.
#[must_use]
pub fn sources<const N: usize>(events: [Option<Event>; N]) -> [Option<usize>; N] {
    core::array::from_fn(|i| {
        events[i].map(|_| {
            events[..i]
                .iter()
                .position(|e| *e == events[i])
                .unwrap_or(i)
        })
    })
}
/// Bound event fields. A group owns at most one handle per distinct event.
pub struct Group<I, const N: usize> {
    events: [Option<Event>; N],
    indices: [Option<usize>; N],
    handles: [Option<I>; N],
}
impl<I: Copy + Eq, const N: usize> Group<I, N> {
    /// Bind the requested measurement fields without touching hardware.
    #[must_use]
    pub fn new(events: [Option<Event>; N]) -> Self {
        Self {
            events,
            indices: sources(events),
            handles: [None; N],
        }
    }
    /// Event list in sample order.
    #[must_use]
    pub const fn events(&self) -> &[Option<Event>; N] {
        &self.events
    }
    /// All requested counters are bound.
    #[must_use]
    pub fn ready(&self) -> bool {
        self.indices
            .iter()
            .flatten()
            .all(|&i| self.handles[i].is_some())
    }
    /// No live references, including during recovery.
    #[must_use]
    pub fn released(&self) -> bool {
        self.handles.iter().all(Option::is_none)
    }
    /// Open missing counters in field order. A failure leaves previously
    /// opened events bound so they can be closed with the same provider.
    pub fn start<C: Counters<Id = I> + ?Sized>(&mut self, source: &mut C) -> Result<(), C::Error> {
        for (i, event) in self.events.iter().copied().enumerate() {
            if let Some(event) = event
                && self.indices[i] == Some(i)
                && self.handles[i].is_none()
            {
                self.handles[i] = Some(source.open(event)?);
            }
        }
        Ok(())
    }
    /// Read a complete snapshot, or `None` if any handles are missing.
    /// Disabled fields are zero and duplicate fields have identical values.
    #[inline]
    pub fn sample<C: Counters<Id = I> + ?Sized>(
        &self,
        source: &mut C,
    ) -> Result<Option<[u64; N]>, C::Error> {
        if !self.ready() {
            return Ok(None);
        }
        let mut values = [0; N];
        for (i, index) in self.indices.iter().copied().enumerate() {
            if let Some(index) = index {
                values[i] = if index < i {
                    values[index]
                } else if let Some(id) = self.handles[i] {
                    source.read(id)?
                } else {
                    return Ok(None);
                };
            }
        }
        Ok(Some(values))
    }
    /// Close in reverse order. Stop at the first failure and retain its handle.
    pub fn stop<C: Counters<Id = I> + ?Sized>(&mut self, source: &mut C) -> Result<(), C::Error> {
        for slot in self.handles.iter_mut().rev() {
            if let Some(id) = *slot {
                source.close(id)?;
                *slot = None;
            }
        }
        Ok(())
    }
}
