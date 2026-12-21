//! Dynamic socket-buffer backing for PCIe SysMMU.
//!
//! linux: `link_device_pcie_iommu.c` cpif_pcie_iommu_map_va and
//! cpif_pcie_iommu_try_ummap_va, `link_rx_pktproc.c`
//! pktproc_adjust_size and pktproc_fill_data_addr_without_bm.
//!
//! The host supplies one physically contiguous, CPU-synchronized
//! allocation per [`Paged::post`]. Each allocation fills one or more
//! whole slots and ends at or before the queue boundary. A page cannot
//! be recycled until the host has consumed every slot and the IOMMU
//! has acknowledged the unmap. Keep backing allocations and the domain
//! alive through link loss, reset and any cancelled invalidation.
//!
//! The descriptor [`DmaBuffer`] ends before the data aperture. Supply
//! [`Config`] with only the downlink and use [`Config::uplink_window`]
//! for an independent uplink. The host owns the mapping and cache
//! maintenance of the underlying packet segments.
mod geometry;
use crate::{
    Config, Controller, Downlink, Error, Fault, Geometry, Invalid, Layout, Result, Splitter, State,
    wire::{advance, distance},
};
use cpif::pktproc::{FORE, MAX_RX, Rx};
pub use geometry::{Entry, Storage};
use hw::{
    Barrier, BusAddr, ByteSource, Diag, DmaBuffer, Fence, Hal, Kind, Segment, error::BusError,
};
use iommu::{Domain, Invalidate, Prot};

/// A contiguous run of slots. Retain the entire backing
/// allocation while any of its slots remains posted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mapping {
    /// Downlink index.
    pub queue: u8,
    /// First slot. A mapping never crosses the end of the ring.
    pub first: u32,
    /// Device IOVA and mapped length.
    pub device: Segment,
    /// Caller-owned physical memory bus segment.
    pub backing: Segment,
}

/// Mapping operation retained while the translation cache catches up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Change {
    /// Publish the page's descriptors once device access is assured.
    Post(Mapping),
    /// Return a page once the device can no longer address it.
    Retire(Mapping),
}

/// One checked packet, including the address within a backing page.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    position: crate::port::Position,
    /// Page allocation containing this packet.
    pub mapping: Mapping,
    /// Slot index within its queue.
    pub slot: u32,
    /// Validated descriptor with the CP-visible address.
    pub descriptor: Rx,
    /// Packet within the uploaded physical memory segment.
    pub payload: Segment,
}
impl Frame {
    /// Controller generation in which the completion was observed.
    pub const fn generation(&self) -> u64 {
        self.position.generation
    }
    /// Copy from caller-synchronized bytes of exactly this packet.
    /// Use one [`Splitter`] per receive queue for hardware aggregates.
    #[inline]
    pub fn copy(
        &self,
        src: &(impl ByteSource + ?Sized),
        splitter: Option<&mut Splitter<'_>>,
        dst: &mut [u8],
    ) -> Result<usize> {
        if src.len() != usize::from(self.descriptor.length) {
            return Err(Invalid::Length(src.len()).into());
        }
        crate::port::copy(self.position, self.descriptor, src, splitter, dst)
    }
}

fn failure(err: impl BusError, fault: impl FnOnce(Kind) -> Fault) -> Error {
    match err.bus_kind() {
        Kind::Gone => Error::Gone,
        k => fault(k).into(),
    }
}

/// Downlink and its disjoint translation aperture. At most one
/// page-table change awaits a flush across all queues.
#[must_use]
pub struct Paged<'a, B, D: Domain + ?Sized> {
    ctrl: Controller<B>,
    rx: Downlink,
    domain: &'a mut D,
    permissions: Prot,
    storage: Storage,
    table: &'a mut [Entry],
    oldest: [u32; MAX_RX as usize],
    pending: Option<(Change, D::Flush)>,
}

impl<'a, B: DmaBuffer, D: Domain + ?Sized> Paged<'a, B, D>
where
    D::Error: BusError,
{
    /// Attach the control prefix and scratch table. The host maps
    /// the prefix itself and reserves the following IOVA range for
    /// these pages. Each page must permit device writes.
    pub fn new(
        mem: B,
        domain: &'a mut D,
        permissions: Prot,
        table: &'a mut [Entry],
        cfg: Config,
    ) -> Result<Self> {
        let layout = cfg.layout()?;
        let rx = cfg.rx.ok_or(Invalid::Layout)?;
        let storage = Storage::new(cfg, domain.page_sizes().granule().ok_or(Invalid::Page)?)?;
        let bits = domain.iova_bits();
        let end = mem
            .bus_addr()
            .0
            .checked_add(u64::from(layout.bytes()))
            .ok_or(Invalid::Window)?;
        if !permissions.contains(Prot::WRITE)
            || !(1..=64).contains(&bits)
            || bits < 64 && end > 1u64 << bits
            || !mem.bus_addr().is_aligned(storage.granule())
            || table.len() < storage.entries()
        {
            return Err(Invalid::Page.into());
        }
        let ctrl = Controller::with_window(mem, cfg, layout, storage.prefix())?;
        Ok(Self {
            ctrl,
            rx,
            domain,
            permissions,
            storage,
            table: &mut table[..storage.entries()],
            oldest: [0; MAX_RX as usize],
            pending: None,
        })
    }
    /// Local generation incremented by each successful prepare.
    pub const fn generation(&self) -> u64 {
        self.ctrl.generation()
    }
    /// Lifecycle of the shared descriptors.
    pub const fn state(&self) -> State {
        self.ctrl.state()
    }
    /// Validated queue geometry.
    pub const fn layout(&self) -> &Layout {
        self.ctrl.layout()
    }
    /// Host storage requirements.
    pub const fn storage(&self) -> Storage {
        self.storage
    }
    /// Software translation in the borrowed domain. Before a
    /// completed invalidation devices can retain older entries.
    pub fn translate(&self, iova: BusAddr) -> Option<BusAddr> {
        self.domain.iova_to_phys(iova.0).map(BusAddr)
    }
    /// All posts and invalidations for this controller are retired.
    pub fn released(&self) -> bool {
        self.pending.is_none()
            && self
                .oldest
                .iter()
                .zip(&self.ctrl.down)
                .all(|(old, q)| *old == q.posted)
    }
    /// Return the control prefix after peer quiescence, [`Self::stop`],
    /// and retirement of every mapping. Unflushed pages cannot be reused.
    pub fn into_buffer(self) -> B {
        self.ctrl.into_buffer()
    }
    /// Initialize a new generation before posting pages.
    pub fn prepare(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !self.released() {
            return Err(Invalid::Pending.into());
        }
        self.ctrl.prepare(h)?;
        self.table.fill(Entry::EMPTY);
        self.oldest.fill(0);
        Ok(())
    }
    /// Finish receive setup at INIT_START. Each queue must have at
    /// least one published mapping.
    pub fn arm(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.idle()?;
        if self.state() != State::Prepared
            || self.ctrl.down[..usize::from(self.rx.queues)]
                .iter()
                .any(|q| q.posted == 0)
        {
            return Err(Invalid::State.into());
        }
        self.ctrl.armed(h);
        Ok(())
    }
    /// Enable packet reception at PHONE_START.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state() != State::Armed {
            return Err(Invalid::State.into());
        }
        self.ctrl.start(h)
    }
    /// After isolating the endpoint, make every page eligible for
    /// retirement. Finish any interrupted flush first or after this
    /// call. A late post completion cannot restart the queue.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) {
        self.ctrl.stop(h);
    }

    #[inline]
    fn queue(&self, queue: u8) -> Result<Geometry> {
        self.layout()
            .rx(queue)
            .ok_or_else(|| Invalid::Queue(queue).into())
    }
    #[inline]
    fn idle(&self) -> Result<()> {
        if self.pending.is_some() {
            Err(Invalid::Pending.into())
        } else {
            Ok(())
        }
    }
    /// Next available consecutive slot range, rounded down to the
    /// posting unit and clipped at the end of this ring. A zero length
    /// means no complete page fits. Do not overlap backing allocations.
    #[inline]
    pub fn space(&self, queue: u8) -> Result<Segment> {
        self.idle()?;
        if !matches!(
            self.state(),
            State::Prepared | State::Armed | State::Running
        ) {
            return Err(Invalid::State.into());
        }
        let q = self.queue(queue)?;
        let i = usize::from(queue);
        let posted = self.ctrl.down[i].posted;
        let len = self
            .storage
            .space(self.oldest[i], posted, q.count, self.rx.reserve);
        Ok(Segment::new(
            self.ctrl.mem.bus_addr().offset(q.buffer(posted) as u64),
            len,
        ))
    }
    /// Install one exclusive, already synchronized backing segment
    /// from the caller's page pool. Success transfers it to the queue.
    /// Complete [`Self::pending`] if present before posting again.
    /// Failure transfers no ownership.
    #[inline]
    pub fn post(
        &mut self,
        h: &(impl Barrier + ?Sized),
        queue: u8,
        backing: Segment,
    ) -> Result<Mapping> {
        let space = self.space(queue)?;
        if !self.storage.accepts(backing, space.len) {
            return Err(Invalid::Page.into());
        }
        let first = self.ctrl.down[usize::from(queue)].posted;
        let m = Mapping {
            queue,
            first,
            device: Segment::new(space.addr, backing.len),
            backing,
        };
        let q = self.queue(queue)?;
        // Prepare only unowned descriptors. Their cursor is unchanged
        // until the domain reports a device-visible mapping.
        for slot in first..first + backing.len / q.slot {
            self.ctrl.describe_offer(self.rx, q, slot)?;
        }
        let flush = self
            .domain
            .map(
                h,
                m.device.addr.0,
                backing.addr.0,
                u64::from(backing.len),
                self.permissions,
            )
            .map_err(|e| failure(e, Fault::Mapping))?;
        if let Some(f) = flush {
            self.pending = Some((Change::Post(m), f));
        } else {
            self.publish(h, m, q);
        }
        Ok(m)
    }
    #[inline]
    fn publish(&mut self, h: &(impl Barrier + ?Sized), m: Mapping, q: Geometry) {
        let posted = advance(m.first, m.backing.len / q.slot, q.count);
        self.table[self.storage.entries_for(m)].fill(Entry::new(m));
        self.ctrl.down[usize::from(m.queue)].posted = posted;
        if self.state() != State::Stopped {
            self.ctrl.commit(h, q.info as usize + FORE, posted);
        }
    }
    #[inline]
    fn mapping(&self, queue: u8, q: Geometry, slot: u32) -> Result<Mapping> {
        let e = self.table[self.storage.index(queue, slot)];
        if e == Entry::EMPTY {
            return Err(Invalid::Page.into());
        }
        let first = e.first();
        let backing = e.backing();
        let addr = self.ctrl.mem.bus_addr().offset(q.buffer(first) as u64);
        Ok(Mapping {
            queue,
            first,
            device: Segment::new(addr, backing.len),
            backing,
        })
    }
    /// Capture routing for this ownership epoch. See [`Controller::irq_handle`].
    pub fn irq_handle(&self, messages: &[hw::MsiMsg]) -> Result<crate::IrqHandle> {
        self.ctrl.irq_handle(messages)
    }
    /// Report ready receive queues for a captured interrupt.
    pub fn on_irq(&mut self, h: &(impl Barrier + ?Sized), irq: crate::Irq) -> Result<u8> {
        self.ctrl.on_irq(h, irq)
    }
    /// Number of packets available for inspection.
    #[inline]
    pub fn available(&mut self, h: &(impl Barrier + ?Sized), queue: u8) -> Result<u32> {
        self.ctrl.available(h, queue)
    }
    /// Inspect the next slot without advancing. Synchronize the
    /// returned physical segment for the CPU before reading it.
    #[inline]
    pub fn peek(&mut self, h: &(impl Barrier + ?Sized), queue: u8) -> Result<Option<Frame>> {
        if self.available(h, queue)? == 0 {
            return Ok(None);
        }
        let q = self.queue(queue)?;
        let state = self.ctrl.down[usize::from(queue)];
        let slot = state.done;
        let position = state.position(self.generation(), queue)?;
        let (descriptor, offset) = self.ctrl.completion_descriptor(self.rx, q, slot)?;
        let mapping = self.mapping(queue, q, slot)?;
        let start = offset - q.buffer(mapping.first);
        let payload = Segment::new(
            mapping.backing.addr.offset(start as u64),
            u32::from(descriptor.length),
        );
        Ok(Some(Frame {
            position,
            mapping,
            slot,
            descriptor,
            payload,
        }))
    }
    #[inline]
    fn consume(&mut self, h: &(impl Barrier + ?Sized), queue: u8) -> Result<()> {
        let q = self.queue(queue)?;
        let cursor = &mut self.ctrl.down[usize::from(queue)];
        h.fence(Fence::Full);
        cursor.consume(q.count)
    }
    /// Consume one completion. Failure in the callback leaves the slot
    /// queued. Retain page references for any consumers that outlive
    /// the callback, even after mapping retirement.
    #[inline]
    pub fn receive<R>(
        &mut self,
        h: &(impl Barrier + ?Sized),
        queue: u8,
        f: impl FnOnce(Frame) -> Result<R>,
    ) -> Result<Option<R>> {
        let Some(frame) = self.peek(h, queue)? else {
            return Ok(None);
        };
        let data = f(frame)?;
        self.consume(h, queue)?;
        Ok(Some(data))
    }
    /// Drop an available completion without dereferencing its fields.
    #[inline]
    pub fn discard(&mut self, h: &(impl Barrier + ?Sized), queue: u8) -> Result<bool> {
        if self.available(h, queue)? == 0 {
            return Ok(false);
        }
        self.consume(h, queue)?;
        Ok(true)
    }
    /// Begin retiring the oldest page if complete. After stop,
    /// unread packets on the page are abandoned. A successful unmap
    /// requires [`Self::flush`] before reusing memory.
    #[inline]
    pub fn retire(&mut self, queue: u8) -> Result<Option<Mapping>> {
        self.idle()?;
        let q = self.queue(queue)?;
        let i = usize::from(queue);
        let oldest = self.oldest[i];
        let cursor = self.ctrl.down[i];
        if oldest == cursor.posted {
            return Ok(None);
        }
        let m = self.mapping(queue, q, oldest)?;
        if self.state() != State::Stopped
            && distance(oldest, cursor.done, q.count) < m.backing.len / q.slot
        {
            return Ok(None);
        }
        let flush = self
            .domain
            .unmap(m.device.addr.0, u64::from(m.device.len))
            .map_err(|e| failure(e, Fault::Mapping))?;
        self.pending = Some((Change::Retire(m), flush));
        Ok(Some(m))
    }
    /// Invalidation owed by the most recent page change. A synchronous
    /// host may submit the record to its own [`iommu::InvalidationQueue`].
    #[inline]
    pub fn pending(&self) -> Option<(Change, &D::Flush)> {
        self.pending.as_ref().map(|(change, f)| (*change, f))
    }
    /// Confirm an externally applied invalidation. Call only once the
    /// IOMMU has acknowledged the exact pending record.
    #[inline]
    pub fn applied(&mut self, h: &(impl Barrier + ?Sized)) -> Result<Change> {
        let (change, flush) = self.pending.take().ok_or(Invalid::State)?;
        self.domain.flushed(flush);
        match change {
            Change::Post(m) => self.publish(h, m, self.queue(m.queue)?),
            Change::Retire(m) => {
                let q = self.queue(m.queue)?;
                self.table[self.storage.entries_for(m)].fill(Entry::EMPTY);
                self.oldest[usize::from(m.queue)] =
                    advance(m.first, m.backing.len / q.slot, q.count);
            }
        }
        Ok(change)
    }
    /// Apply a pending invalidation. A failed or interrupted operation
    /// retains the record. Reconcile the channel before retrying.
    pub async fn flush<I: Invalidate<D::Flush> + ?Sized>(
        &mut self,
        h: &(impl Hal + ?Sized),
        inv: &mut I,
    ) -> Result<Option<Change>>
    where
        I::Error: BusError,
    {
        let Some((_, f)) = self.pending() else {
            return Ok(None);
        };
        inv.invalidate(h, f)
            .await
            .map_err(|e| failure(e, Fault::Invalidate))?;
        Ok(Some(self.applied(h)?))
    }
}
