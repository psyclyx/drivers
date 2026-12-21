//! Event encoding from `lwis_commands.h`, subscriptions and counters
//! from `lwis_event.c` and `lwis_device_top.c`.
use core::time::Duration;
use hw::{Instant, time::ms};

/// Default heartbeat period.
pub const HEARTBEAT_PERIOD: Duration = ms(10);
/// Software heartbeat event.
pub const HEARTBEAT: u32 = 1;
/// User cleanup event.
pub const CLEANUP: u32 = 2;
/// DMA mapping error notification.
pub const PAGE_FAULT: u32 = 2048;
/// System suspend notification.
pub const SUSPEND: u32 = 2049;
/// Client FIFO overflow notification.
pub const QUEUE_OVERFLOW: u32 = 2050;
/// First specialized event code.
pub const SPECIALIZED: u32 = 4096;
hw::flags! {
    /// Upper 16 bits of an LWIS event ID.
    pub struct Flags(u16) {
        /// Companion overflow for a hardware source.
        OVERFLOW=11,"OVERFLOW";
        /// Periodic I/O completion.
        PERIODIC=12,"PERIODIC";
        /// Hardware interrupt.
        IRQ=13,"IRQ";
        /// Transaction failure.
        FAILURE=14,"FAILURE";
        /// Transaction completion.
        TRANSACTION=15,"TRANSACTION";
    }
}

/// Nonzero device-scoped event identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct EventId(u64);
impl EventId {
    /// Construct from the raw 64-bit LWIS event identifier. Zero
    /// and an overflow flag without a base ID represent an absent event.
    #[must_use]
    pub const fn from_raw(value: u64) -> Option<Self> {
        if value & !((Flags::OVERFLOW.0 as u64) << 48) == 0 {
            None
        } else {
            Some(Self(value))
        }
    }
    /// Assemble a device, code and optional flags without sign extension.
    #[must_use]
    pub const fn new(owner: u16, code: u32, flags: Flags) -> Option<Self> {
        Self::from_raw(((flags.0 as u64) << 48) | ((owner as u64) << 32) | code as u64)
    }
    /// Hardware event, including a valid hardware event code zero.
    #[must_use]
    pub const fn irq(owner: u16, code: u32) -> Self {
        Self(((Flags::IRQ.0 as u64) << 48) | ((owner as u64) << 32) | code as u64)
    }
    /// Driver-specific software, transaction or periodic completion.
    #[must_use]
    pub const fn completion(owner: u16, code: u32, failed: bool, periodic: bool) -> Self {
        let flags = if periodic {
            Flags::PERIODIC
        } else if failed {
            Flags::FAILURE
        } else {
            Flags::TRANSACTION
        };
        Self(((flags.0 as u64) << 48) | ((owner as u64) << 32) | code as u64)
    }
    /// Complete encoded value.
    #[must_use]
    pub const fn raw(self) -> u64 {
        self.0
    }
    /// Hardware or software event code.
    #[must_use]
    pub const fn code(self) -> u32 {
        self.0 as u32
    }
    /// Owning device.
    #[must_use]
    pub const fn owner(self) -> u16 {
        (self.0 >> 32) as u16
    }
    /// Event class and modifiers.
    #[must_use]
    pub const fn flags(self) -> Flags {
        Flags((self.0 >> 48) as u16)
    }
    /// Device event counters and trigger matching use the base ID for
    /// both notifications when hardware reports an overflow.
    #[must_use]
    pub const fn base(self) -> Self {
        Self(self.0 & !((Flags::OVERFLOW.0 as u64) << 48))
    }
    /// Companion IRQ overflow identifier.
    #[must_use]
    pub const fn overflow(self) -> Self {
        Self(self.0 | ((Flags::OVERFLOW.0 as u64) << 48))
    }
}

/// A single notification with producer timestamp and counter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Event {
    /// Exact ID including the overflow bit.
    pub id: EventId,
    /// Per-base-ID sequence, starting at one.
    pub counter: u64,
    /// Time at the producing device.
    pub at: Instant,
}
hw::flags! {
    /// Per-client notification control.
    pub struct Control(u8) {
        /// Enable a source until explicit release.
        IRQ=0,"IRQ";
        /// Enqueue a copy for this client.
        QUEUE=1,"QUEUE";
        /// Disarm this client after the next delivery.
        ONCE=2,"ONCE";
    }
}

impl Control {
    fn validate(self, local_irq: bool) -> bool {
        self.0 & !7 == 0
            && !self.contains(Self::IRQ.with(Self::ONCE))
            && (!local_irq || !self.contains(Self::QUEUE) || self.armed())
    }
    /// Whether this client holds a source enable vote.
    #[must_use]
    pub const fn armed(self) -> bool {
        self.intersects(Self::IRQ.with(Self::ONCE))
    }
}

/// A controller accepting first and last votes on local IRQ sources.
/// On failure the previous hardware state must remain in effect, or
/// the controller must require recovery before servicing more requests.
pub trait Source {
    /// Driver's typed error.
    type Error;
    /// Enable or disable the base event.
    fn set_enabled(&mut self, id: EventId, enable: bool) -> Result<(), Self::Error>;
}

/// Subscription or delivery failure before touching provider state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EventError {
    /// Event absent from the caller's table.
    Unknown(EventId),
    /// Repeated ID in the same device table.
    Duplicate(EventId),
    /// Client ID exceeds the subscription bitmap.
    Client(u8),
    /// Unknown or conflicting control flags.
    Flags(Control),
    /// Wrong owner, overflow class or counter on a supplied notification.
    Invalid(EventId),
    /// Another delivery would wrap the event counter.
    Exhausted,
}
/// Validation failure or an unchanged provider error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Subscription<E> {
    /// Invalid request.
    Event(EventError),
    /// Provider rejected a vote.
    Source(E),
}
impl<E> From<EventError> for Subscription<E> {
    fn from(e: EventError) -> Self {
        Self::Event(e)
    }
}

/// One row in the event table. Supply a row for each local or external
/// event a client can use. Storage stays with the caller.
#[derive(Debug, Clone, Copy)]
pub struct Tracker {
    id: EventId,
    counter: u64,
    armed: u64,
    once: u64,
    queues: u64,
}
impl Tracker {
    /// Unsubscribed base event.
    #[must_use]
    pub const fn new(id: EventId) -> Self {
        Self {
            id: id.base(),
            counter: 0,
            armed: 0,
            once: 0,
            queues: 0,
        }
    }
    fn flags(&self, bit: u64) -> Control {
        let mut c = Control::NONE;
        if self.once & bit != 0 {
            c = c.with(Control::ONCE);
        } else if self.armed & bit != 0 {
            c = c.with(Control::IRQ);
        }
        if self.queues & bit != 0 {
            c = c.with(Control::QUEUE);
        }
        c
    }
    fn update(&mut self, bit: u64, c: Control) {
        self.armed = (self.armed & !bit) | if c.armed() { bit } else { 0 };
        self.once = (self.once & !bit) | if c.contains(Control::ONCE) { bit } else { 0 };
        self.queues = (self.queues & !bit) | if c.contains(Control::QUEUE) { bit } else { 0 };
    }
}

/// A delivery to be passed to the transaction engine and every set
/// client bit. The optional overflow is the immediately following event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Delivery {
    /// Main event, or a single forwarded external event.
    pub event: Event,
    /// Additional hardware-overflow notification.
    pub overflow: Option<Event>,
    /// Clients requesting queued copies.
    pub queues: u64,
}
impl Delivery {
    /// Whether this client requested queued copies.
    #[must_use]
    pub const fn queued(self, client: u8) -> bool {
        client < 64 && self.queues & (1 << client) != 0
    }
    /// All events in producer order.
    pub fn events(self) -> impl Iterator<Item = Event> {
        core::iter::once(self.event).chain(self.overflow)
    }
}

/// One device's event table and subscriptions, up to 64 local clients.
pub struct Broker<'a> {
    owner: u16,
    rows: &'a mut [Tracker],
}
fn bit(client: u8) -> Result<u64, EventError> {
    1u64.checked_shl(u32::from(client))
        .ok_or(EventError::Client(client))
}
impl<'a> Broker<'a> {
    /// Sort the borrowed rows by base ID for logarithmic event lookup.
    /// Reject duplicate or empty IDs. No hardware access.
    pub fn new(owner: u16, rows: &'a mut [Tracker]) -> Result<Self, EventError> {
        rows.sort_unstable_by_key(|r| r.id);
        let mut prev = None;
        for r in &*rows {
            if r.id.raw() == 0 {
                return Err(EventError::Invalid(r.id));
            }
            if Some(r.id) == prev {
                return Err(EventError::Duplicate(r.id));
            }
            prev = Some(r.id);
        }
        Ok(Self { owner, rows })
    }
    fn index(&self, id: EventId) -> Result<usize, EventError> {
        self.rows
            .binary_search_by_key(&id.base(), |r| r.id)
            .map_err(|_| EventError::Unknown(id))
    }
    /// Last delivered counter. Pass this to a submission adapter when
    /// checking explicit counters.
    pub fn counter(&self, id: EventId) -> Result<u64, EventError> {
        Ok(self.rows[self.index(id)?].counter)
    }
    /// Subscription flags of one client.
    pub fn control(&self, id: EventId, client: u8) -> Result<Control, EventError> {
        Ok(self.rows[self.index(id)?].flags(bit(client)?))
    }
    /// Any active enable vote, including one-shot subscribers.
    pub fn enabled(&self, id: EventId) -> Result<bool, EventError> {
        Ok(self.rows[self.index(id)?].armed != 0)
    }

    /// Replace one client's flags. Only first/last local IRQ transitions
    /// touch hardware. The change is committed after provider success.
    pub fn set<S: Source>(
        &mut self,
        source: &mut S,
        id: EventId,
        client: u8,
        c: Control,
    ) -> Result<(), Subscription<S::Error>> {
        let i = self.index(id)?;
        let mut next = self.rows[i];
        let local_irq = id.owner() == self.owner && id.flags().contains(Flags::IRQ);
        if !c.validate(local_irq) {
            return Err(EventError::Flags(c).into());
        }
        let old = next.armed != 0;
        next.update(bit(client)?, c);
        let enabled = next.armed != 0;
        if old != enabled {
            if local_irq {
                source
                    .set_enabled(next.id, enabled)
                    .map_err(Subscription::Source)?;
            }
            if !enabled {
                next.counter = 0;
            }
        }
        self.rows[i] = next;
        Ok(())
    }

    /// Release every subscription of one client. Earlier releases stay
    /// committed on failure. Retry to release the remaining votes.
    pub fn close<S: Source>(
        &mut self,
        source: &mut S,
        client: u8,
    ) -> Result<(), Subscription<S::Error>> {
        let b = bit(client)?;
        for i in 0..self.rows.len() {
            let r = self.rows[i];
            if (r.armed | r.queues) & b != 0 {
                self.set(source, r.id, client, Control::NONE)?;
            }
        }
        Ok(())
    }

    /// Count and distribute a local event. If `overflow` is set the
    /// companion receives the same timestamp and the next counter. One-shot
    /// consumers receive both before their vote is dropped.
    pub fn emit<S: Source>(
        &mut self,
        source: &mut S,
        id: EventId,
        at: Instant,
        overflow: bool,
    ) -> Result<Delivery, Subscription<S::Error>> {
        let i = self.index(id)?;
        let row = &mut self.rows[i];
        let irq = id.flags().contains(Flags::IRQ);
        if id.owner() != self.owner || id != row.id || overflow && !irq {
            return Err(EventError::Invalid(id).into());
        }
        let last = row
            .counter
            .checked_add(if overflow { 2 } else { 1 })
            .ok_or(EventError::Exhausted)?;
        if irq && row.once != 0 && row.armed == row.once {
            source
                .set_enabled(row.id, false)
                .map_err(Subscription::Source)?;
        }
        let event = Event {
            id,
            counter: row.counter + 1,
            at,
        };
        let delivery = Delivery {
            event,
            queues: row.queues,
            overflow: overflow.then_some(Event {
                id: id.overflow(),
                counter: last,
                at,
            }),
        };
        row.counter = last;
        row.armed &= !row.once;
        row.queues &= !row.once;
        row.once = 0;
        Ok(delivery)
    }

    /// Import a notification from the top-device subscription bridge,
    /// retaining its owner, occurrence number and timestamp.
    pub fn forward(&mut self, event: Event) -> Result<Delivery, EventError> {
        if event.id.owner() == self.owner || event.counter == 0 {
            return Err(EventError::Invalid(event.id));
        }
        let i = self.index(event.id)?;
        let row = &mut self.rows[i];
        let delivery = Delivery {
            event,
            queues: row.queues,
            overflow: None,
        };
        row.counter = event.counter;
        row.armed &= !row.once;
        row.queues &= !row.once;
        row.once = 0;
        Ok(delivery)
    }
}
