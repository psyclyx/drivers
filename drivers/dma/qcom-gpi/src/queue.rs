//! Paired transfer rings and their single device-produced event ring.
//! linux: gpi_alloc_ring, gpi_queue_xfer, gpi_process_events.
use crate::{
    Error, Fault, Invalid, Result,
    regs::{CH_DOORBELL_0, EV_CH_DOORBELL_0, EV_RING_RP_LSB, read},
    wire::{self, Event, Expected, Plan, Reference, TransferEvent},
};
use dma::gpi::{Completion, Progress, Protocol, Request, Tx};
use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, DmaBytes, Fence, Mmio, Segment};
type Ring<D> = DescRing<D, ConstShift<4>>;
/// Independent allocations. Each length is its ring size and alignment.
#[derive(Debug)]
pub struct Buffers<D> {
    /// Outbound transfer descriptors.
    pub tx: D,
    /// Inbound transfer descriptors.
    pub rx: D,
    /// Completion and notification records.
    pub events: D,
}
fn check<D: DmaBuffer>(d: &D) -> Result<Segment> {
    let n = d.len();
    if !(64..=32768).contains(&n) || !n.is_power_of_two() || !d.bus_addr().is_aligned(n as u64) {
        return Err(Invalid::Ring.into());
    }
    let s = Segment::new(d.bus_addr(), n as u32);
    if !wire::valid(s) {
        return Err(Invalid::Ring.into());
    }
    Ok(s)
}
impl<D: DmaBuffer> Buffers<D> {
    /// Validate without transferring ownership.
    pub fn validate(&self) -> Result<()> {
        let tx = check(&self.tx)?;
        let rx = check(&self.rx)?;
        let ev = check(&self.events)?;
        if wire::overlap(tx, rx) || wire::overlap(tx, ev) || wire::overlap(rx, ev) {
            return Err(Invalid::Alias.into());
        }
        Ok(())
    }
}
fn ring<D: DmaBuffer>(d: D) -> Result<Ring<D>> {
    let n = d.len() as u32;
    DescRing::new(d, n / 16, ConstShift, u64::from(n)).map_err(|_| Invalid::Ring.into())
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Active {
    expected: Expected,
    result: Completion,
    pending: u8,
    lock: Option<bool>,
}
/// Cursor state at a transaction boundary.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct QueueState {
    /// Next free TX slot.
    pub tx: u32,
    /// Next free RX slot.
    pub rx: u32,
    /// Next event slot to consume.
    pub event: u32,
    /// The sequencer lock is held.
    pub locked: bool,
}
/// DMA memory and ring cursors. Keep the rings coherent and pinned until
/// channel deallocation has completed.
#[derive(Debug)]
pub struct Queues<D> {
    pub(crate) tx: Ring<D>,
    pub(crate) rx: Ring<D>,
    pub(crate) events: D,
    event: u32,
    locked: bool,
    active: Option<Active>,
}
impl<D: DmaBuffer> Queues<D> {
    /// Start with empty rings.
    pub fn new(buffers: Buffers<D>) -> Result<Self> {
        Self::from_parts(buffers, QueueState::default())
    }
    /// Restore empty transfer rings and the event cursor, preserving
    /// descriptor contents. Only use with the same live mapping.
    pub fn from_parts(buffers: Buffers<D>, s: QueueState) -> Result<Self> {
        buffers.validate()?;
        let mut tx = ring(buffers.tx)?;
        let mut rx = ring(buffers.rx)?;
        if !tx.restore(s.tx, s.tx, s.tx)
            || !rx.restore(s.rx, s.rx, s.rx)
            || s.event >= buffers.events.len() as u32 / 16
        {
            return Err(Invalid::Snapshot.into());
        }
        Ok(Self {
            tx,
            rx,
            events: buffers.events,
            event: s.event,
            locked: s.locked,
            active: None,
        })
    }
    /// Capture at an idle boundary.
    pub const fn state(&self) -> Option<QueueState> {
        if self.active.is_some() {
            return None;
        }
        Some(QueueState {
            tx: self.tx.tail().0,
            rx: self.rx.tail().0,
            event: self.event,
            locked: self.locked,
        })
    }
    /// Return all DMA allocations.
    pub fn into_buffers(self) -> Buffers<D> {
        Buffers {
            tx: self.tx.into_buffer(),
            rx: self.rx.into_buffer(),
            events: self.events,
        }
    }
    /// Has a paired transaction outstanding.
    pub const fn pending(&self) -> bool {
        self.active.is_some()
    }
    /// True between a successful LOCK and UNLOCK.
    pub const fn locked(&self) -> bool {
        self.locked
    }
    pub(crate) fn reset(&mut self) {
        self.tx.reset();
        self.rx.reset();
        self.event = 0;
        self.tx.zero();
        self.rx.zero();
        self.events.zero(0, self.events.len());
        self.events.sync_for_device(0, self.events.len());
        self.active = None;
        self.locked = false;
    }
    fn distinct(&self, s: Segment) -> Result<()> {
        for d in [self.tx.buffer(), self.rx.buffer(), &self.events] {
            if wire::overlap(s, Segment::new(d.bus_addr(), d.len() as u32)) {
                return Err(Invalid::Alias.into());
            }
        }
        Ok(())
    }
    /// Submit a validated, paired request. Program the linked receive
    /// descriptor before publishing its GO. A channel pair is serialized.
    #[inline]
    pub fn submit<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        m: &impl Mmio,
        protocol: Protocol,
        req: Request,
    ) -> Result<()> {
        if self.pending() {
            return Err(Invalid::Pending.into());
        }
        let plan = Plan::new(protocol, req)?;
        let lock = match req {
            Request::Lock if !self.locked => Some(true),
            Request::Unlock if self.locked => Some(false),
            Request::Transfer(x) => {
                if let Some(s) = x.tx.and_then(Tx::memory) {
                    self.distinct(s)?;
                }
                if let Some(s) = x.rx {
                    self.distinct(s)?;
                }
                None
            }
            _ => return Err(Invalid::Lock.into()),
        };
        if self.tx.free() < plan.tx().len() as u32 || (plan.rx().is_some() && self.rx.is_full()) {
            return Err(Invalid::Ring.into());
        }
        for tre in plan.tx() {
            self.tx.push(&tre.bytes()).expect("checked TX space");
        }
        if let Some(tre) = plan.rx() {
            self.rx.push(&tre.bytes()).expect("checked RX space");
        }
        self.active = Some(Active {
            expected: plan.expected,
            result: Completion::default(),
            pending: if plan.rx().is_some() { 3 } else { 1 },
            lock,
        });
        if plan.rx().is_some() {
            let wp = self.rx.addr_of(self.rx.tail());
            self.rx
                .ring_doorbell_with(b, || m.write(CH_DOORBELL_0.at(1, 8), wp.0 as u32));
        }
        let wp = self.tx.addr_of(self.tx.tail());
        self.tx
            .ring_doorbell_with(b, || m.write(CH_DOORBELL_0, wp.0 as u32));
        Ok(())
    }
    #[inline]
    fn finish(&mut self, e: TransferEvent) -> Result<Progress> {
        let active = self.active.as_mut().ok_or(Error::Device(Fault::Mismatch))?;
        let tx = e.channel == 0;
        let ring = if tx { &mut self.tx } else { &mut self.rx };
        let slot = (ring.tail().0 + ring.size() - 1) & (ring.size() - 1);
        let expected = ring.bus_addr().offset(u64::from(slot) * 16);
        if active.pending & (1 << e.channel) == 0 {
            return Err(Fault::Mismatch.into());
        }
        match e.reference {
            Reference::Address(addr) if addr == expected => {}
            Reference::Immediate(i) if tx && active.expected.immediate && u32::from(i) == slot => {}
            _ => return Err(Fault::Mismatch.into()),
        }
        let length = if tx {
            active.expected.tx
        } else {
            active.expected.rx
        };
        let mut count = e.length;
        if e.code != 16 && e.status == 0 {
            if (e.code == 4) != (length == 0) {
                return Err(Fault::Mismatch.into());
            }
            if tx && active.expected.chained {
                // The end of a chain was sent. Whether the event counts
                // its last part or all of it is not documented, and
                // linux never reads it: gi2c_gsi_tx_cb.
                count = length;
            }
            if count != length && length != 0 {
                return Err(Fault::Count.into());
            }
        }
        if !ring.set_head(ring.tail().0) {
            return Err(Fault::Mismatch.into());
        }
        if tx {
            active.result.tx = count;
        } else {
            active.result.rx = count;
        }
        active.result.status |= e.status;
        active.result.unexpected |= e.code == 16;
        active.pending &= !(1 << e.channel);
        if active.pending != 0 {
            return Ok(Progress::Pending);
        }
        let result = active.result;
        if let Some(held) = active.lock
            && result.status == 0
            && !result.unexpected
        {
            self.locked = held;
        }
        self.active = None;
        Ok(Progress::Done(result))
    }
    /// Device-visible address of the last recycled event slot.
    #[inline]
    pub(crate) fn recycled(&self) -> BusAddr {
        let size = self.events.len() as u32 / 16;
        let slot = (self.event + size - 1) & (size - 1);
        self.events.bus_addr().offset(u64::from(slot) * 16)
    }
    /// Read and recycle at most one device-produced event.
    #[inline]
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B, m: &impl Mmio) -> Result<Progress> {
        let rp = read(m, EV_RING_RP_LSB)?;
        let base = self.events.bus_addr().0 as u32;
        let n = self.events.len() as u32 / 16;
        let next = wire::index(rp, base, n).ok_or(Error::Device(Fault::Cursor(rp)))?;
        if next == self.event {
            return Ok(Progress::Pending);
        }
        b.fence(Fence::DmaRead);
        let off = self.event as usize * 16;
        self.events.sync_for_cpu(off, 16);
        let event = Event::decode(&DmaBytes(&self.events), off)?;
        let result = match event {
            Event::Transfer(e) => self.finish(e)?,
            Event::Stale => Progress::Pending,
            Event::Notification(e) => Progress::Notify(e),
        };
        self.events.sync_for_device(off, 16);
        self.event = (self.event + 1) & (n - 1);
        b.fence(Fence::DmaWrite);
        m.write(EV_CH_DOORBELL_0, self.recycled().0 as u32);
        Ok(result)
    }
}
