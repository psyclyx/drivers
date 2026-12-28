//! Producer/consumer ownership for one event ring. linux: gsi_queue_xfer,
//! gsi_start_xfer, gsi_channel_update and gsi_evt_ring_doorbell.
use crate::{
    Channel, Code, EventRing, Fault, Invalid, Part, Result, Version, Wait,
    regs::read,
    row::Row,
    wire::{self, Event},
};
use hw::{
    Barrier, Bound, ConstShift, DescRing, Diag, DmaBuffer, DmaBytes, Fence, Hal, Mmio, Reg,
    Segment, lifecycle::enter, wait::Paced,
};
mod group;
pub use group::Group;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum QueueState {
    /// Rings supplied.
    New,
    /// Resources reserved.
    Allocating,
    /// Prepared with no active descriptors.
    Ready,
    /// Starting hardware channels.
    Starting,
    /// Data path available.
    Running,
    /// Channel stop requested.
    Pausing,
    /// Channels stopped with descriptors retained.
    Paused,
    /// Resetting channel and event contexts.
    Resetting,
    /// Deallocating hardware contexts.
    Releasing,
    /// All DMA stopped.
    Released,
}
hw::staged! {
    QueueState {
        New => Attached,
        Allocating => Handoff,
        Ready => Configured,
        Starting => Handoff,
        Running => Running,
        Pausing => Handoff,
        Paused => Configured,
        Resetting => Reset,
        Releasing => Handoff,
        Released => Stopped,
    }
}
/// Ownership retained until a completion or confirmed reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pending {
    /// Opaque caller token.
    pub tag: u64,
    /// Physical channel index.
    pub channel: u8,
    /// Descriptors in this transaction.
    pub entries: u8,
    /// Buffer capacity or sum of packet bytes.
    pub bytes: u32,
}

/// One released transaction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Completion {
    /// Original transaction.
    pub transaction: Pending,
    /// Device byte count.
    pub reported: u16,
    /// Terminal class.
    pub code: Code,
    /// Coalescing virtual event identifier.
    pub vector: Option<u8>,
}

/// Transaction metadata. One slot per descriptor, including chain members.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Slot {
    pending: Option<Pending>,
    reference: u64,
}
impl Slot {
    /// Empty transaction record.
    pub const fn new() -> Self {
        Self {
            pending: None,
            reference: 0,
        }
    }
}
/// One transfer queue allocation and caller-owned metadata.
#[derive(Debug)]
pub struct RingBuffers<'a, D> {
    /// Physical channel and scheduling parameters.
    pub channel: Channel,
    /// Pinned descriptor region.
    pub ring: D,
    /// One or more entries per descriptor.
    pub slots: &'a mut [Slot],
}
/// All allocations for a group sharing a completion ring.
#[derive(Debug)]
pub struct Buffers<'a, D, const N: usize = 1> {
    /// Pinned completion ring.
    pub events: D,
    /// Optional coherent producer shadow, at least eight bytes.
    pub update: Option<D>,
    /// Independently published transfer rings.
    pub channels: [RingBuffers<'a, D>; N],
}
fn range(d: &impl DmaBuffer) -> Result<Segment> {
    let s = Segment::new(
        d.bus_addr(),
        u32::try_from(d.len()).map_err(|_| Invalid::Ring)?,
    );
    if !wire::ring(s) {
        return Err(Invalid::Ring.into());
    }
    Ok(s)
}
fn separate(a: Segment, b: Segment) -> Result<()> {
    if wire::overlap(a, b) {
        return Err(Invalid::Overlap.into());
    }
    Ok(())
}
impl<D: DmaBuffer, const N: usize> Buffers<'_, D, N> {
    /// Check the whole assignment before taking any DMA ownership.
    pub fn validate(&self, event: EventRing) -> Result<()> {
        if N == 0 || N > 32 || event.id >= 32 {
            return Err(Invalid::Index.into());
        }
        let e = range(&self.events)?;
        let shadow = if let Some(u) = self.update.as_ref() {
            let s = Segment::new(u.bus_addr(), 8);
            if u.len() < 8 || s.addr.0 == 0 || !s.addr.is_aligned(8) || !wire::payload(s) {
                return Err(Invalid::Ring.into());
            }
            separate(s, e)?;
            Some(s)
        } else {
            None
        };
        let mut ids = 0u32;
        for (i, c) in self.channels.iter().enumerate() {
            let r = range(&c.ring)?;
            if !c.channel.valid(r.len >> 4) || ids & (1 << c.channel.id) != 0 {
                return Err(Invalid::Channel.into());
            }
            ids |= 1 << c.channel.id;
            if c.slots.len() < (r.len as usize >> 4) {
                return Err(Invalid::Slots.into());
            }
            separate(r, e)?;
            if let Some(s) = shadow {
                separate(r, s)?;
            }
            for old in &self.channels[..i] {
                separate(r, range(&old.ring)?)?;
            }
        }
        Ok(())
    }
}
#[derive(Debug)]
pub(crate) struct Transfer<'a, D> {
    pub(crate) channel: Channel,
    // Scheduled ahead of bulk traffic, GSI 5.x.
    pub(crate) urgent: bool,
    pub(crate) ring: DescRing<D, ConstShift<4>>,
    slots: &'a mut [Slot],
    sequence: u32,
}
impl<D: DmaBuffer> Transfer<'_, D> {
    fn segment(&self) -> Segment {
        Segment::new(self.ring.bus_addr(), self.ring.len_bytes() as u32)
    }
    fn cookie(&self) -> u64 {
        (u64::from(self.sequence & 0xff_ffff) << 16) | u64::from(self.ring.tail().0)
    }
    #[inline]
    fn finish(&mut self, e: Event) -> Result<Completion> {
        let gci = e.vector.is_some();
        if self.channel.kind.coalesces() != gci {
            return Err(Fault::Mismatch.into());
        }
        let r = self.ring.ring();
        let slot = if gci {
            e.reference as u32 & 0xffff
        } else {
            wire::index(e.reference as u32, self.ring.bus_addr().0 as u32, r.size())
                .ok_or(Fault::Mismatch)?
        };
        if slot >= r.size() {
            return Err(Fault::Mismatch.into());
        }
        let distance = r.distance(r.head().0, slot);
        if distance >= r.distance(r.head().0, self.ring.rung_tail().0) {
            return Err(Fault::Mismatch.into());
        }
        let meta = &mut self.slots[slot as usize];
        let transaction = meta.pending.ok_or(Fault::Mismatch)?;
        if meta.reference != e.reference || !gci && distance + 1 != u32::from(transaction.entries) {
            return Err(Fault::Mismatch.into());
        }
        if !self.channel.kind.producer() && u32::from(e.length) > transaction.bytes {
            return Err(Fault::Count.into());
        }
        meta.pending = None;
        let mut next = r.next(slot);
        if gci {
            // Retain descriptor credits behind any earlier uncompleted cookie.
            next = r.head().0;
            while next != self.ring.rung_tail().0 && self.slots[next as usize].pending.is_none() {
                next = r.next(next);
            }
        }
        if !self.ring.set_head(next) {
            return Err(Fault::Mismatch.into());
        }
        Ok(Completion {
            transaction,
            reported: e.length,
            code: e.code,
            vector: e.vector,
        })
    }
}
/// One independently movable event consumer and its local transfer rings.
/// Indices passed to data methods are array indices in [`Buffers::channels`].
#[derive(Debug)]
pub struct Queues<'a, M, D, const N: usize = 1> {
    pub(crate) m: M,
    row: &'static Row,
    pub(crate) event: EventRing,
    pub(crate) events: D,
    pub(crate) update: Option<D>,
    pub(crate) channels: [Transfer<'a, D>; N],
    pub(crate) state: QueueState,
    pub(crate) cursor: u32,
    outstanding: u32,
    reclaim: (usize, usize),
}
impl<'a, M: Mmio, D: DmaBuffer, const N: usize> Queues<'a, M, D, N> {
    /// Supply the same GSI 2.11 aperture as the controller. This writes no MMIO.
    pub fn new(m: M, event: EventRing, buffers: Buffers<'a, D, N>) -> Result<Self> {
        Self::versioned(m, event, buffers, Version::V2_11)
    }
    /// Supply the same aperture and generation as the controller, which
    /// refuses a group made for another one. This writes no MMIO.
    pub fn versioned(
        m: M,
        event: EventRing,
        buffers: Buffers<'a, D, N>,
        version: Version,
    ) -> Result<Self> {
        buffers.validate(event)?;
        let channels = buffers.channels.map(|b| {
            let n = b.ring.len() as u32;
            let ring = DescRing::new(b.ring, n >> 4, ConstShift, u64::from(n))
                .expect("validated descriptor ring");
            b.slots.fill(Slot::new());
            Transfer {
                channel: b.channel,
                urgent: false,
                ring,
                slots: b.slots,
                sequence: 0,
            }
        });
        Ok(Self {
            m,
            row: version.row(),
            event,
            events: buffers.events,
            update: buffers.update,
            channels,
            state: QueueState::New,
            cursor: 0,
            outstanding: 0,
            reclaim: (0, 0),
        })
    }
    /// Schedule one transfer queue ahead of the bulk channels, for the
    /// low-latency data pipes. Applies from the next setup or reset. Only
    /// GSI 5.x has the control. linux: gsi_program_chan_ctx_qos.
    pub fn low_latency(&mut self, index: usize) -> Result<()> {
        if self.row.version == Version::V2_11 {
            return Err(Invalid::Protocol.into());
        }
        self.channels.get_mut(index).ok_or(Invalid::Index)?.urgent = true;
        Ok(())
    }
    /// Lifecycle of this group.
    pub const fn state(&self) -> QueueState {
        self.state
    }
    /// Register generation.
    pub const fn version(&self) -> Version {
        self.row.version
    }
    /// Caller-supplied event configuration.
    pub const fn event(&self) -> EventRing {
        self.event
    }
    /// Enumerate the transfer queues in submission order.
    pub fn channel(&self, index: usize) -> Option<Channel> {
        self.channels.get(index).map(|c| c.channel)
    }
    /// Bitmap in physical channel numbering.
    pub fn mask(&self) -> u32 {
        self.channels.iter().fold(0, |m, c| m | 1 << c.channel.id)
    }
    /// Transactions with reserved events, including deferred publications.
    #[inline]
    pub const fn pending(&self) -> u32 {
        self.outstanding
    }
    /// Remaining common event credits.
    #[inline]
    pub fn credits(&self) -> u32 {
        (self.events.len() as u32 >> 4) - 1 - self.outstanding
    }
    /// Available transfer descriptors in one queue.
    #[inline]
    pub fn free(&self, index: usize) -> Result<u32> {
        Ok(self.channels.get(index).ok_or(Invalid::Index)?.ring.free())
    }
    /// Return pinned allocations. Call after release and reclaiming pending tags.
    pub fn into_buffers(self) -> Buffers<'a, D, N> {
        Buffers {
            events: self.events,
            update: self.update,
            channels: self.channels.map(|c| RingBuffers {
                channel: c.channel,
                ring: c.ring.into_buffer(),
                slots: c.slots,
            }),
        }
    }
    /// At least one descriptor is in flight on this channel and no
    /// staged descriptors await publication.
    #[inline]
    pub fn published(&self, index: usize) -> bool {
        self.channels
            .get(index)
            .is_some_and(|c| !c.ring.is_empty() && !c.ring.needs_doorbell())
    }
    /// Validate a packet-sized DMA range against every owned ring and
    /// update word. Suitable for indirect command payloads as well.
    #[inline]
    pub fn check_range(&self, s: Segment) -> Result<()> {
        if !wire::payload(s) {
            return Err(Invalid::Part.into());
        }
        separate(
            s,
            Segment::new(self.events.bus_addr(), self.events.len() as u32),
        )?;
        if let Some(u) = &self.update {
            separate(s, Segment::new(u.bus_addr(), 8))?;
        }
        for c in &self.channels {
            separate(s, c.segment())?;
        }
        Ok(())
    }
    /// Validate an entire chain including shared event credit before mutation.
    #[inline]
    pub fn validate(&self, index: usize, parts: &[Part]) -> Result<()> {
        if self.state != QueueState::Running {
            return Err(Invalid::State.into());
        }
        let c = self.channels.get(index).ok_or(Invalid::Index)?;
        let kind = c.channel.kind;
        if parts.is_empty()
            || parts.len() > c.channel.tlvs as usize
            || !kind.producer() && parts.len() != 1
        {
            return Err(Invalid::Part.into());
        }
        if self.credits() == 0 || parts.len() > c.ring.free() as usize {
            return Err(Invalid::Credits.into());
        }
        for (i, &part) in parts.iter().enumerate() {
            if let Some(s) = part.segment() {
                self.check_range(s)?;
            }
            if kind.coalesces() {
                part.gci(c.cookie())?;
            } else {
                part.gpi(i + 1 == parts.len(), !kind.producer(), false)?;
            }
        }
        Ok(())
    }
    /// Stage one transaction. Keep all mappings live until its tag is
    /// returned. `interrupt` requests a GPI interrupt. GCI uses moderation.
    #[inline]
    pub fn stage(&mut self, index: usize, parts: &[Part], tag: u64, interrupt: bool) -> Result<()> {
        self.validate(index, parts)?;
        let c = &mut self.channels[index];
        let kind = c.channel.kind;
        let mut bytes = 0;
        for (i, &part) in parts.iter().enumerate() {
            let last = i + 1 == parts.len();
            let (reference, tre) = if kind.coalesces() {
                let cookie = c.cookie();
                c.sequence = c.sequence.wrapping_add(1);
                (cookie, part.gci(cookie)?)
            } else {
                (
                    c.ring.addr_of(c.ring.tail()).0,
                    part.gpi(last, !kind.producer(), interrupt)?,
                )
            };
            let slot = c.ring.push(&tre.bytes()).expect("validated ring credit");
            bytes += part.bytes();
            if last {
                let pending = Pending {
                    channel: c.channel.id,
                    tag,
                    entries: parts.len() as u8,
                    bytes,
                };
                c.slots[slot.0 as usize] = Slot {
                    pending: Some(pending),
                    reference,
                };
            }
        }
        self.outstanding += 1;
        Ok(())
    }
    /// Publish all staged submissions for one producer with a single doorbell.
    #[inline]
    pub fn publish(&mut self, b: &impl Barrier, index: usize) -> Result<bool> {
        if self.state != QueueState::Running {
            return Err(Invalid::State.into());
        }
        let c = self.channels.get_mut(index).ok_or(Invalid::Index)?;
        if !c.ring.needs_doorbell() {
            return Ok(false);
        }
        let wp = c.ring.addr_of(c.ring.tail()).0 as u32;
        let db = self.row.ch_db.at(c.channel.id as usize, 8);
        c.ring.ring_doorbell_with(b, || self.m.write(db, wp));
        Ok(true)
    }
    /// Stage and publish one complete transaction.
    #[inline]
    pub fn submit(
        &mut self,
        b: &impl Barrier,
        index: usize,
        parts: &[Part],
        tag: u64,
        interrupt: bool,
    ) -> Result<()> {
        self.stage(index, parts, tag, interrupt)?;
        self.publish(b, index)?;
        Ok(())
    }
    /// Last recycled element, one before the current event head.
    #[inline]
    pub(crate) fn recycled(&self) -> u32 {
        let count = self.events.len() as u32 >> 4;
        let index = (self.cursor + count - 1) & (count - 1);
        self.events.bus_addr_at(index as usize * 16).0 as u32
    }
    /// Number of device-produced events. A producer shadow needs coherent
    /// memory as the engine can update it at any time.
    #[inline]
    pub fn available(&self) -> Result<u32> {
        available(
            &self.m,
            self.row.ev.at(4, 4).at(self.event.id as usize, 128),
            &self.events,
            self.update.as_ref(),
            self.cursor,
            self.outstanding,
            self.state,
        )
    }
    #[inline]
    fn consume(&mut self) -> Result<Completion> {
        let offset = self.cursor as usize * 16;
        self.events.sync_for_cpu(offset, 16);
        let e = Event::decode(&DmaBytes(&self.events), offset)?;
        let c = self
            .channels
            .iter_mut()
            .find(|c| c.channel.id == e.channel)
            .ok_or(Fault::Mismatch)?;
        let completed = c.finish(e)?;
        self.events.sync_for_device(offset, 16);
        self.cursor = (self.cursor + 1) & ((self.events.len() as u32 >> 4) - 1);
        self.outstanding -= 1;
        Ok(completed)
    }
    /// Consume at most `budget` completions using a single producer read and
    /// credit update. A malformed entry stays at the head for reset. Prior
    /// completions are delivered once even if a later entry fails.
    #[inline]
    pub fn drain(
        &mut self,
        b: &impl Barrier,
        budget: u32,
        mut done: impl FnMut(Completion),
    ) -> Result<u32> {
        if budget == 0 {
            return Ok(0);
        }
        let n = self.available()?.min(budget);
        if n == 0 {
            return Ok(0);
        }
        b.fence(Fence::DmaRead);
        let start = self.cursor;
        let result = (0..n).try_for_each(|_| self.consume().map(&mut done));
        if self.cursor != start {
            b.fence(Fence::DmaWrite);
            self.m.write(
                self.row.ev_db.at(self.event.id as usize, 8),
                self.recycled(),
            );
        }
        result?;
        Ok(n)
    }
    /// Poll for one completed transaction.
    #[inline]
    pub fn poll(&mut self, b: &impl Barrier) -> Result<Option<Completion>> {
        let mut out = None;
        self.drain(b, 1, |x| out = Some(x))?;
        Ok(out)
    }
    /// Wait for the next event. An elapsed deadline retains the DMA lease.
    pub async fn wait(&mut self, h: &impl Hal, bound: Bound) -> Result<Completion> {
        let mut wait = Paced::start(h, Wait::Transfer, bound);
        loop {
            if let Some(c) = self.poll(h)? {
                return wait.ready(Ok(c));
            }
            if self.update.is_some() {
                read(&self.m, self.row.status)?;
            }
            wait.not_yet(self.outstanding).await?;
        }
    }
    /// Reap a transaction after hardware confirmed it no longer owns the DMA
    /// range. Available only after reset, release or external reset notification.
    pub fn cancelled(&mut self) -> Option<Pending> {
        if self.outstanding == 0 || !matches!(self.state, QueueState::Released | QueueState::Ready)
        {
            return None;
        }
        while let Some(c) = self.channels.get_mut(self.reclaim.0) {
            while let Some(slot) = c.slots.get_mut(self.reclaim.1) {
                self.reclaim.1 += 1;
                if let Some(pending) = slot.pending.take() {
                    self.outstanding -= 1;
                    if self.outstanding == 0 {
                        self.reclaim = (0, 0);
                    }
                    return Some(pending);
                }
            }
            self.reclaim = (self.reclaim.0 + 1, 0);
        }
        None
    }
    /// Notify a platform reset which has forcibly stopped every channel.
    /// Use alongside [`crate::Controller::lost`] while DMA is quiesced.
    pub fn lost(&mut self, h: &impl Diag) {
        enter(h, &mut self.state, QueueState::Released);
    }
}

fn available<M: Mmio, D: DmaBuffer>(
    m: &M,
    producer: Reg<u32>,
    events: &D,
    update: Option<&D>,
    cursor: u32,
    outstanding: u32,
    state: QueueState,
) -> Result<u32> {
    if !matches!(
        state,
        QueueState::Running | QueueState::Paused | QueueState::Pausing
    ) {
        return Err(Invalid::State.into());
    }
    let low = if let Some(d) = update {
        d.sync_for_cpu(0, 8);
        let low = d.read_u32_le(0);
        d.sync_for_device(0, 8);
        low
    } else {
        read(m, producer)?
    };
    let count = events.len() as u32 >> 4;
    let next = wire::index(low, events.bus_addr().0 as u32, count).ok_or(Fault::Cursor(low))?;
    let n = (next + count - cursor) & (count - 1);
    if n > outstanding {
        return Err(Fault::Mismatch.into());
    }
    Ok(n)
}
