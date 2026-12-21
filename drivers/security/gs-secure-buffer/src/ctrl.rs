//! Secure IOVA allocation, physical page retention and ownership transfer.
use crate::{Config, Error, Fault, Invalid, Placement, Result, Unsupported, error::transfer, wire};
use hw::{Barrier, Diag, DmaBuffer, Fence, Segment, lifecycle::enter};
use trusty::{Id, Transfer, Trusty};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Cleaned pages and reserved IOVA.
    Reserved,
    /// Trusty controls the protected window.
    Lent,
    /// DMA drained, pending firmware acknowledgement.
    Reclaiming,
    /// A transport failure left ownership uncertain.
    Quarantined,
    /// Firmware access revoked.
    Returned,
}
hw::staged! {
    State {
        Reserved => Configured,
        Lent => Running,
        Reclaiming => Handoff,
        Quarantined => Failed,
        Returned => Stopped,
    }
}

/// Opaque key for one reservation. Move it with the device's buffer.
/// A dropped key never implicitly revokes a firmware grant.
#[derive(Debug)]
#[must_use]
pub struct Lease {
    slot: usize,
    serial: u64,
    first: Segment,
    iova: Segment,
}

/// Returned only once it is safe to reuse the backing store.
pub struct Backing<'a, D> {
    /// Physical buffers in scatterlist order.
    pub pages: &'a mut [D],
    /// Original caller-provided scratch.
    pub segments: &'a mut [Segment],
}

struct Entry<'a, D> {
    serial: u64,
    physical: core::ops::Range<u64>,
    backing: Backing<'a, D>,
    config: Config,
    iova: Segment,
    handle: Option<Id>,
    state: State,
}
impl<D> Entry<'_, D> {
    fn intersects(&self, chunk: Segment) -> bool {
        chunk.addr.0 < self.physical.end
            && self.physical.start < chunk.end()
            && self.segments().iter().any(|&s| wire::overlaps(chunk, s))
    }
    fn segments(&self) -> &[Segment] {
        &self.backing.segments[..self.backing.pages.len()]
    }
}

/// Secure address allocator shared by all heaps in one domain. Each live
/// reservation retains its backing. `N` includes quarantined entries.
pub struct Controller<'a, D, const N: usize> {
    serial: u64,
    slots: [Option<Entry<'a, D>>; N],
}

impl<'a, D: DmaBuffer, const N: usize> Controller<'a, D, N> {
    /// Empty allocator. No hardware access.
    pub const fn new() -> Self {
        Self {
            serial: 0,
            slots: [const { None }; N],
        }
    }

    fn entry(&self, key: &Lease) -> Result<&Entry<'a, D>> {
        self.slots
            .get(key.slot)
            .and_then(Option::as_ref)
            .filter(|r| {
                r.serial == key.serial && r.iova == key.iova && r.segments()[0] == key.first
            })
            .ok_or(Error::Invalid(Invalid::Lease))
    }

    /// Number of occupied slots, including pending and failed transfers.
    pub fn occupied(&self) -> usize {
        self.slots.iter().flatten().count()
    }

    /// Current state of one lease.
    pub fn state(&self, key: &Lease) -> Result<State> {
        Ok(self.entry(key)?.state)
    }

    fn place(&self, placement: Placement, bytes: u32, alignment: u32) -> Result<Segment> {
        let align = alignment.min(wire::MAX_ALIGN);
        let fixed = matches!(placement, Placement::At(_));
        let mut start = match placement {
            Placement::First => wire::BASE,
            Placement::At(addr) => addr.0,
        };
        // Each collision skips at least one complete entry. Do not
        // round the upper limit into a 32-bit address at the last slot.
        for _ in 0..=N {
            if !fixed && start > wire::END - u64::from(bytes) {
                return Err(Invalid::Capacity.into());
            }
            let window = wire::window(start, bytes, align)?;
            let Some(other) = self
                .slots
                .iter()
                .flatten()
                .find(|s| wire::overlaps(s.iova, window))
            else {
                return Ok(window);
            };
            if fixed {
                return Err(Invalid::Overlap.into());
            }
            start = other.iova.end().next_multiple_of(u64::from(align));
        }
        Err(Invalid::Capacity.into())
    }

    /// Validate an entire request before clearing and synchronizing any
    /// data. Supply physically contiguous, pinned, exclusively held buffers,
    /// one per chunk, with physical addresses visible to the monitor.
    pub fn reserve(
        &mut self,
        h: &(impl Barrier + ?Sized),
        cfg: Config,
        request: u32,
        placement: Placement,
        pages: &'a mut [D],
        segments: &'a mut [Segment],
    ) -> Result<Lease> {
        let layout = cfg.layout(request)?;
        if pages.len() != layout.count as usize || segments.len() < pages.len() {
            return Err(Invalid::Size.into());
        }
        let slot = self
            .slots
            .iter()
            .position(Option::is_none)
            .ok_or(Invalid::Capacity)?;
        let serial = self.serial.checked_add(1).ok_or(Invalid::Capacity)?;
        let iova = self.place(placement, layout.bytes, cfg.alignment)?;
        // Sorted or disjoint runs do not need a quadratic scan of all
        // earlier pages. Preserve scatterlist order for firmware.
        let mut physical = core::ops::Range {
            start: u64::MAX,
            end: 0,
        };
        for (i, d) in pages.iter().enumerate() {
            if d.len() != layout.chunk_size as usize {
                return Err(Invalid::Size.into());
            }
            let a = d.bus_addr();
            if !a.is_aligned(u64::from(cfg.alignment))
                || a.0.checked_add(u64::from(layout.chunk_size)).is_none()
            {
                return Err(Invalid::Address.into());
            }
            let chunk = Segment::new(a, layout.chunk_size);
            if (chunk.addr.0 < physical.end
                && chunk.end() > physical.start
                && segments[..i].iter().any(|&s| wire::overlaps(chunk, s)))
                || self.slots.iter().flatten().any(|r| r.intersects(chunk))
            {
                return Err(Invalid::Overlap.into());
            }
            physical.start = physical.start.min(chunk.addr.0);
            physical.end = physical.end.max(chunk.end());
            segments[i] = chunk;
        }
        // linux: heap_sgtable_pages_clean / heap_page_clean and heap_cache_flush.
        for d in &mut *pages {
            d.zero(0, d.len());
            d.sync_for_device(0, d.len());
        }
        h.fence(Fence::DmaWrite);
        let first = segments[0];
        self.serial = serial;
        self.slots[slot] = Some(Entry {
            serial,
            physical,
            backing: Backing { pages, segments },
            config: cfg,
            iova,
            handle: None,
            state: State::Reserved,
        });
        Ok(Lease {
            slot,
            serial,
            first,
            iova,
        })
    }

    /// Make dynamic heap metadata available to its external mapping owner.
    /// No firmware transfer has been made. Drain and unmap it before release.
    pub fn dynamic(&self, key: &Lease) -> Result<(Segment, &[Segment])> {
        let r = self.entry(key)?;
        if !r.config.dynamic || r.state != State::Reserved {
            return Err(Invalid::State.into());
        }
        Ok((r.iova, r.segments()))
    }

    /// Lend all constituent pages exclusively. A rejected transaction
    /// leaves the reservation intact. A lost ownership reply quarantines it.
    pub fn lend(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        bus: &mut impl Trusty,
        key: &Lease,
    ) -> Result<Segment> {
        let r = self.entry(key)?;
        if r.config.dynamic {
            return Err(Unsupported::Dynamic.into());
        }
        if r.state != State::Reserved {
            return Err(Invalid::State.into());
        }
        if bus.api() < 5 {
            return Err(Unsupported::Protocol.into());
        }
        let request = Transfer {
            tag: wire::tag(r.iova.addr.0 as u32, r.config.protection_id),
            lend: true,
            ..Transfer::SHARED
        };
        let result = bus.share(h, r.segments(), request);
        if let Ok(id) = result
            && self.slots.iter().flatten().any(|s| s.handle == Some(id))
        {
            for (index, entry) in self.slots.iter_mut().enumerate() {
                if let Some(other) = entry
                    && (index == key.slot || other.handle == Some(id))
                {
                    enter(h, &mut other.state, State::Quarantined);
                }
            }
            return Err(Fault::Handle.into());
        }
        let r = self.slots[key.slot].as_mut().ok_or(Invalid::Lease)?;
        match result {
            Ok(id) => {
                r.handle = Some(id);
                enter(h, &mut r.state, State::Lent);
                Ok(r.iova)
            }
            Err(e) => {
                if bus.grant_uncertain() {
                    enter(h, &mut r.state, State::Quarantined);
                }
                Err(transfer(e))
            }
        }
    }

    /// Single device-visible segment for an IOMMU-backed consumer.
    #[inline]
    pub fn window(&self, key: &Lease) -> Result<Segment> {
        let r = self.entry(key)?;
        if r.state != State::Lent {
            return Err(Invalid::State.into());
        }
        Ok(r.iova)
    }

    /// Reclaim only after the consumer has drained all DMA. Keep the
    /// handle and address pinned on failure so the same call can retry.
    pub fn reclaim(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        bus: &mut impl Trusty,
        key: &Lease,
    ) -> Result<()> {
        let r = self.entry(key)?;
        if !matches!(r.state, State::Lent | State::Reclaiming) {
            return Err(Invalid::State.into());
        }
        let id = r.handle.ok_or(Invalid::State)?;
        let r = self.slots[key.slot].as_mut().ok_or(Invalid::Lease)?;
        if r.state == State::Lent {
            enter(h, &mut r.state, State::Reclaiming);
        }
        bus.reclaim(h, id).map_err(transfer)?;
        r.handle = None;
        enter(h, &mut r.state, State::Returned);
        Ok(())
    }

    /// Use only after the platform has revoked all grants and reset the
    /// secure endpoint and consumers. A timeout is insufficient.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        for r in self.slots.iter_mut().flatten() {
            if !matches!(r.state, State::Reserved | State::Returned) {
                r.handle = None;
                enter(h, &mut r.state, State::Returned);
            }
        }
    }

    /// Retire an unused or returned allocation. Synchronize, scrub and
    /// return the pages and scratch to the caller. No firmware access.
    pub fn release(&mut self, h: &(impl Barrier + ?Sized), key: &Lease) -> Result<Backing<'a, D>> {
        if !matches!(self.entry(key)?.state, State::Reserved | State::Returned) {
            return Err(Invalid::State.into());
        }
        let r = self.slots[key.slot].take().ok_or(Invalid::Lease)?;
        h.fence(Fence::DmaRead);
        for d in &mut *r.backing.pages {
            d.sync_for_cpu(0, d.len());
            d.zero(0, d.len());
            d.sync_for_device(0, d.len());
        }
        h.fence(Fence::DmaWrite);
        Ok(r.backing)
    }
}

impl<D: DmaBuffer, const N: usize> Default for Controller<'_, D, N> {
    fn default() -> Self {
        Self::new()
    }
}
