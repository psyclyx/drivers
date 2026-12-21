//! Caller-sized event queues following `lwis_client_event_push_back`
//! and `lwis_client_error_event_push_back`. A reserved overflow slot
//! ensures the first dropped regular event remains observable.
use crate::{Event, EventId, Flags, event::QUEUE_OVERFLOW};

/// Metadata plus an optional caller-owned result or handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Envelope<T> {
    /// Notification.
    pub event: Event,
    /// Program result. Hardware-only notifications need no value.
    pub payload: Option<T>,
}

struct Fifo<T, const N: usize> {
    entries: [Option<T>; N],
    head: usize,
    len: usize,
}
impl<T, const N: usize> Fifo<T, N> {
    const fn new() -> Self {
        Self {
            entries: [const { None }; N],
            head: 0,
            len: 0,
        }
    }
    fn push(&mut self, item: T) -> Result<(), T> {
        if self.len == N {
            return Err(item);
        }
        // N > 0 here, including for a caller that disables one FIFO.
        let i = (self.head + self.len) % N;
        self.entries[i] = Some(item);
        self.len += 1;
        Ok(())
    }
    fn pop(&mut self) -> Option<T> {
        if self.len == 0 {
            return None;
        }
        let v = self.entries[self.head].take();
        self.len -= 1;
        self.head = (self.head + 1) % N;
        v
    }
    fn front(&self) -> Option<&T> {
        self.entries.get(self.head)?.as_ref()
    }
}

/// Independent queues with separate regular and error capacities.
/// Payload ownership is returned to the caller on a failed push.
pub struct ClientQueue<T, const N: usize, const E: usize> {
    owner: u16,
    events: Fifo<Envelope<T>, N>,
    errors: Fifo<Envelope<T>, E>,
    overflow: Option<Envelope<T>>,
    dropped: u64,
}
impl<T, const N: usize, const E: usize> ClientQueue<T, N, E> {
    /// Empty queues for one device client.
    #[must_use]
    pub const fn new(owner: u16) -> Self {
        Self {
            owner,
            events: Fifo::new(),
            errors: Fifo::new(),
            overflow: None,
            dropped: 0,
        }
    }
    /// Total occupancy, including the dedicated overflow report.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.events.len + self.errors.len + self.overflow.is_some() as usize
    }
    /// Neither FIFO holds an item and no overflow is pending.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// Number of regular submissions refused since creation.
    #[must_use]
    pub const fn dropped(&self) -> u64 {
        self.dropped
    }

    /// Post a normal event. On exhaustion preserve existing entries,
    /// coalesce overflow reports, and return the unqueued envelope.
    #[inline]
    pub fn push(&mut self, item: Envelope<T>) -> Result<(), Envelope<T>> {
        let Err(rejected) = self.events.push(item) else {
            return Ok(());
        };
        self.dropped = self.dropped.saturating_add(1);
        if let Some(id) = EventId::new(self.owner, QUEUE_OVERFLOW, Flags::NONE) {
            let event = Event {
                id,
                counter: self.dropped,
                at: rejected.event.at,
            };
            self.overflow = Some(Envelope {
                event,
                payload: None,
            });
        }
        Err(rejected)
    }
    /// Push a critical event without evicting a pending event.
    #[inline]
    pub fn push_error(&mut self, item: Envelope<T>) -> Result<(), Envelope<T>> {
        self.errors.push(item)
    }
    /// Observe the next entry without consuming its payload.
    #[must_use]
    pub fn front(&self) -> Option<&Envelope<T>> {
        self.errors
            .front()
            .or(self.overflow.as_ref())
            .or_else(|| self.events.front())
    }
    /// Deliver errors first, then the overflow report, then the oldest
    /// normal event.
    #[inline]
    pub fn pop(&mut self) -> Option<Envelope<T>> {
        self.errors
            .pop()
            .or_else(|| self.overflow.take())
            .or_else(|| self.events.pop())
    }
}
