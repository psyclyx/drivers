//! linux: qtee_shmbridge_allocate_shm, gen_pool_best_fit.
//! The live prefix is sorted by increasing offset. Each gap is examined
//! once and the first gap wins a tie.
use crate::{
    Error, Invalid, Result,
    error::{SPACE, STALE},
};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, dma::View};
use scm::memory::Region;

/// A live allocation ticket scoped to one controller. Free invalidates
/// every copy, including when the same range is allocated again.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use]
pub struct Lease {
    addr: BusAddr,
    offset: usize,
    size: usize,
    serial: u64,
}
impl Lease {
    /// Physical start of the allocation.
    pub const fn bus_addr(self) -> BusAddr {
        self.addr
    }
    /// Rounded allocation size in bytes.
    pub const fn size(self) -> usize {
        self.size
    }
    /// Bridge-relative byte offset.
    pub const fn offset(self) -> usize {
        self.offset
    }
    /// Extent visible to the monitor.
    pub const fn region(self) -> Region {
        Region {
            base: self.addr.0,
            size: self.size as u64,
        }
    }
}
/// Caller-provided storage for one in-use page range.
#[derive(Debug, Clone, Copy)]
pub struct Slot(Lease);
impl Slot {
    /// Empty allocation record.
    pub const EMPTY: Self = Self(Lease {
        addr: BusAddr(0),
        offset: 0,
        size: 0,
        serial: 0,
    });
}
pub(crate) fn rounded(size: usize, page: usize) -> Option<usize> {
    if size == 0 {
        return None;
    }
    size.checked_next_multiple_of(page)
}
pub(crate) fn best_fit(live: &[Slot], total: usize, size: usize) -> Option<(usize, usize)> {
    let mut best = None;
    let mut start = 0;
    let mut smallest = usize::MAX;
    for i in 0..=live.len() {
        let end = live.get(i).map_or(total, |s| s.0.offset);
        let gap = end - start;
        if gap >= size && (best.is_none() || gap < smallest) {
            best = Some((i, start));
            smallest = gap;
            if gap == size {
                break;
            }
        }
        if let Some(s) = live.get(i) {
            start = end + s.0.size;
        }
    }
    best
}
pub(crate) struct Pool<'a, D> {
    pub(crate) mem: D,
    slots: &'a mut [Slot],
    count: usize,
    last: u64,
    page: usize,
}
impl<'a, D: DmaBuffer> Pool<'a, D> {
    pub(crate) fn new(mem: D, slots: &'a mut [Slot], page: usize) -> Result<Self> {
        if page < 4096
            || !page.is_power_of_two()
            || mem.is_empty()
            || !mem.len().is_multiple_of(page)
            || !mem.bus_addr().is_aligned(page as u64)
            || mem.bus_addr().0.checked_add(mem.len() as u64).is_none()
        {
            return Err(Error::Invalid(Invalid::Pool));
        }
        if slots.iter().any(|s| s.0.size != 0) {
            return Err(Error::Invalid(Invalid::Active));
        }
        Ok(Self {
            mem,
            slots,
            count: 0,
            last: 0,
            page,
        })
    }
    pub(crate) fn region(&self) -> Region {
        Region {
            base: self.mem.bus_addr().0,
            size: self.mem.len() as u64,
        }
    }
    pub(crate) const fn count(&self) -> usize {
        self.count
    }
    fn wipe(&mut self, h: &(impl Barrier + ?Sized), offset: usize, len: usize) {
        self.mem.sync_for_cpu(offset, len);
        h.fence(Fence::DmaRead);
        self.mem.zero(offset, len);
        self.mem.sync_for_device(offset, len);
        h.fence(Fence::DmaWrite);
    }
    pub(crate) fn clear(&mut self, h: &(impl Barrier + ?Sized)) {
        self.wipe(h, 0, self.mem.len());
        self.slots[..self.count].fill(Slot::EMPTY);
        self.count = 0;
    }
    fn index(&self, ticket: Lease) -> Result<usize> {
        self.slots[..self.count]
            .binary_search_by_key(&ticket.offset, |s| s.0.offset)
            .ok()
            .filter(|&i| self.slots[i].0 == ticket)
            .ok_or(STALE)
    }
    pub(crate) fn allocate(&mut self, h: &(impl Barrier + ?Sized), bytes: usize) -> Result<Lease> {
        let size = rounded(bytes, self.page).ok_or(Error::Invalid(Invalid::Size))?;
        if self.count == self.slots.len() {
            return Err(SPACE);
        }
        let (i, offset) = best_fit(&self.slots[..self.count], self.mem.len(), size).ok_or(SPACE)?;
        let serial = self.last.checked_add(1).ok_or(SPACE)?;
        self.wipe(h, offset, size);
        let lease = Lease {
            addr: self.mem.bus_addr_at(offset),
            offset,
            size,
            serial,
        };
        self.slots.copy_within(i..self.count, i + 1);
        self.slots[i] = Slot(lease);
        self.count += 1;
        self.last = serial;
        Ok(lease)
    }
    pub(crate) fn free(&mut self, h: &(impl Barrier + ?Sized), ticket: Lease) -> Result<()> {
        let i = self.index(ticket)?;
        self.wipe(h, ticket.offset, ticket.size);
        self.slots.copy_within(i + 1..self.count, i);
        self.count -= 1;
        self.slots[self.count] = Slot::EMPTY;
        Ok(())
    }
    pub(crate) fn view(&mut self, ticket: Lease) -> Result<View<'_, D>> {
        self.index(ticket)?;
        View::new(&mut self.mem, ticket.offset, ticket.size).ok_or(STALE)
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    fn slot(offset: usize, size: usize) -> Slot {
        Slot(Lease {
            offset,
            size,
            addr: BusAddr(offset as u64),
            serial: 1,
        })
    }
    #[kani::proof]
    #[kani::unwind(4)]
    fn first_smallest_disjoint_gap() {
        let a = kani::any::<u8>() as usize;
        let b = kani::any::<u8>() as usize;
        let c = kani::any::<u8>() as usize;
        let d = kani::any::<u8>() as usize;
        let n = kani::any::<u8>() as usize;
        kani::assume(a < b && b <= c && c < d && n != 0);
        let slots = [slot(a, b - a), slot(c, d - c)];
        let gaps = [a, c - b, 256 - d];
        if let Some((i, p)) = best_fit(&slots, 256, n) {
            assert!(i <= 2 && gaps[i] >= n);
            assert_eq!(p, [0, b, d][i]);
            assert!(p + n <= 256 && (p + n <= a || p >= b) && (p + n <= c || p >= d));
            for j in 0..3 {
                assert!(gaps[j] < n || gaps[j] > gaps[i] || (gaps[j] == gaps[i] && i <= j))
            }
        } else {
            assert!(a < n && c - b < n && 256 - d < n)
        }
    }

    #[kani::proof]
    #[kani::unwind(4)]
    fn recycled_addresses_require_exact_generation() {
        use hw::dma::HostDma;
        let generation: u64 = kani::any();
        let requested: u64 = kani::any();
        let mut live = [slot(0, 4), slot(8, 8)];
        live[1].0.serial = generation;
        let ticket = Lease {
            serial: requested,
            ..live[1].0
        };
        let pool = Pool {
            mem: HostDma::new([0; 16], BusAddr(0)),
            slots: &mut live,
            count: 2,
            last: generation,
            page: 4,
        };
        if generation == requested {
            assert_eq!(pool.index(ticket), Ok(1));
        } else {
            assert_eq!(pool.index(ticket), Err(STALE));
        }
    }
}
