//! Page layout for the socket descriptor aperture.
use super::Mapping;
use crate::{Config, Invalid, Result, wire::distance};
use core::ops::Range;
use cpif::pktproc::RxFormat;
use hw::{BusAddr, Segment};

/// Caller-owned metadata for one posting unit. Every member of a
/// larger page refers to the same first slot and physical range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Entry {
    address: BusAddr,
    first: u32,
    bytes: u32,
}
impl Entry {
    /// Initial value for an unoccupied unit.
    pub const EMPTY: Self = Self {
        address: BusAddr(0),
        first: 0,
        bytes: 0,
    };
    pub(super) const fn new(m: Mapping) -> Self {
        Self {
            address: m.backing.addr,
            first: m.first,
            bytes: m.backing.len,
        }
    }
    pub(super) const fn first(self) -> u32 {
        self.first
    }
    pub(super) const fn backing(self) -> Segment {
        Segment::new(self.address, self.bytes)
    }
}

/// Geometry of a downlink prefix and the following IOVA aperture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Storage {
    prefix: u32,
    granule: u32,
    unit: u32,
    slot: u32,
    per_queue: u32,
    entries: u32,
}
impl Storage {
    /// Check the socket profile. Align queue capacities to the posting
    /// unit and round the slot stride up to a power of two, including
    /// front and tail padding. At least one complete page must fit with
    /// the reserved tail still free.
    pub fn new(config: Config, granule: u64) -> Result<Self> {
        let layout = config.layout()?;
        let rx = config.rx.ok_or(Invalid::Layout)?;
        let granule = u32::try_from(granule).map_err(|_| Invalid::Page)?;
        let unit = granule.max(rx.slot);
        let r = rx.regions;
        let prefix = r.buffers.offset;
        let queues = u32::from(rx.queues);
        let q = layout.rx(0).ok_or(Invalid::Layout)?;
        if config.tx.is_some()
            || rx.format != RxFormat::Socket
            || !granule.is_power_of_two()
            || !rx.slot.is_power_of_two()
            || !prefix.is_multiple_of(granule)
            || r.info.offset + r.info.len > prefix
            || r.descriptors.offset + r.descriptors.len > prefix
            || !r.buffers.len.is_multiple_of(queues)
            || !q.capacity.is_multiple_of(unit)
            || q.count - rx.reserve < unit / rx.slot
        {
            return Err(Invalid::Page.into());
        }
        Ok(Self {
            prefix,
            granule,
            unit,
            slot: rx.slot,
            per_queue: q.capacity / unit,
            entries: r.buffers.len / unit,
        })
    }
    /// Permanent bytes at the start of the shared downlink window.
    pub const fn prefix(self) -> u32 {
        self.prefix
    }
    /// Smallest supported page-table granule.
    pub const fn granule(self) -> u64 {
        self.granule as u64
    }
    /// Smallest mapped run. A larger contiguous page may contain
    /// any number of these units, up to the end of the ring.
    pub const fn unit(self) -> u32 {
        self.unit
    }
    /// Required [`Entry`] count across all queues.
    pub const fn entries(self) -> usize {
        self.entries as usize
    }
    #[inline]
    pub(super) const fn index(self, queue: u8, slot: u32) -> usize {
        (queue as u32 * self.per_queue + slot * self.slot / self.unit) as usize
    }
    #[inline]
    pub(super) const fn entries_for(self, m: Mapping) -> Range<usize> {
        let first = self.index(m.queue, m.first);
        first..first + (m.backing.len / self.unit) as usize
    }
    #[inline]
    pub(super) fn accepts(self, backing: Segment, max: u32) -> bool {
        !backing.is_empty()
            && backing.len <= max
            && backing.len.is_multiple_of(self.unit)
            && backing.addr.is_aligned(self.granule())
            && backing.addr.0.checked_add(u64::from(backing.len)).is_some()
    }
    #[inline]
    pub(super) fn space(self, oldest: u32, posted: u32, count: u32, reserve: u32) -> u32 {
        let free = count - reserve - distance(oldest, posted, count);
        let bytes = free.min(count - posted) * self.slot;
        bytes & !(self.unit - 1)
    }
}

#[cfg(kani)]
#[kani::proof]
fn page_run() {
    let log: u32 = kani::any();
    kani::assume((8..=13).contains(&log));
    let slot = 1u32 << log;
    let unit = slot.max(4096);
    let index = || u32::from(kani::any::<u16>());
    let (count, reserve, oldest, posted) = (index(), index(), index(), index());
    kani::assume(count > 1 && reserve > 0 && reserve < count && oldest < count && posted < count);
    kani::assume(distance(oldest, posted, count) <= count - reserve);
    let s = Storage {
        slot,
        unit,
        prefix: 4096,
        granule: 4096,
        per_queue: 0,
        entries: 0,
    };
    let bytes = s.space(oldest, posted, count, reserve);
    assert!(bytes.is_multiple_of(unit));
    assert!(bytes <= (count - posted) * slot);
    assert!(bytes <= (count - reserve - distance(oldest, posted, count)) * slot);
}
