//! Two-level tables. The driver never allocates memory. Each 1 MiB
//! section can use one pool slot containing 256 small-page entries.
//! Large pages repeat a descriptor in 16 consecutive positions.
//!
//! Preflight validates the complete operation before the first store.
//! Empty tables move to a per-flush list. A single splice recycles the
//! list once the caller has synchronized every attached translation unit.
use crate::{
    Error, Invalid, Permissions, Result,
    wire::{self, LARGE, LIMIT, ROOT, SECTION, SIZES, SMALL, TABLE},
};
use hw::{Barrier, DmaBuffer, Fence};
use iommu::Prot;

const NONE: u32 = u32::MAX;
fn check(d: &impl DmaBuffer, bytes: usize, align: u64) -> Result<u64> {
    let addr = d.bus_addr().0;
    if !d.bus_addr().is_aligned(align)
        || d.len() < bytes
        || addr.checked_add(bytes as u64).is_none_or(|v| v > LIMIT)
    {
        return Err(Invalid::Page.into());
    }
    Ok(addr)
}
/// An immutable faulting root. Supply it separately so detaching can
/// leave translation enabled, even on units that bypass when disabled.
#[derive(Debug)]
pub struct Block<D>(D);
impl<D: DmaBuffer> Block<D> {
    /// Zero all first-level entries and synchronize for hardware.
    pub fn new(mut d: D) -> Result<Self> {
        check(&d, ROOT, SMALL)?;
        d.zero(0, ROOT);
        d.sync_for_device(0, ROOT);
        Ok(Self(d))
    }
    /// Root bus address.
    #[must_use]
    pub fn base(&self) -> u64 {
        self.0.bus_addr().0
    }
    /// Reclaim only after all using controllers are stopped.
    pub fn into_buffer(self) -> D {
        self.0
    }
}
/// One range invalidation plus a private list of unlinked table pages.
#[derive(Debug)]
#[must_use = "invalidate on every unit before returning this token to the domain"]
pub struct Flush {
    root: u64,
    first: u64,
    last: u64,
    head: u32,
    tail: u32,
    count: usize,
}
impl Flush {
    fn new(root: u64, first: u64, last: u64) -> Self {
        Self {
            root,
            first,
            last,
            head: NONE,
            tail: NONE,
            count: 0,
        }
    }
    /// Root table whose translations changed.
    #[must_use]
    pub const fn root(&self) -> u64 {
        self.root
    }
    /// Inclusive start and end.
    #[must_use]
    pub const fn range(&self) -> (u64, u64) {
        (self.first, self.last)
    }
    /// Unlinked tables awaiting synchronization.
    #[must_use]
    pub const fn stale_pages(&self) -> usize {
        self.count
    }
}
/// Address and attribute policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Geometry {
    /// Input width, 32 or 36.
    pub bits: u8,
    /// Platform AP policy.
    pub permissions: Permissions,
    /// Request range invalidation after mapping for PCIe.
    pub invalidate_map: bool,
}

impl Geometry {
    /// Full 36-bit space with per-entry permissions.
    pub const SYSTEM: Self = Self {
        bits: 36,
        permissions: Permissions::Strict,
        invalidate_map: false,
    };
    /// PCIe incremental mappings require synchronization.
    pub const PCIE: Self = Self {
        invalidate_map: true,
        ..Self::SYSTEM
    };
}
#[derive(Clone, Copy, Debug)]
enum Slot {
    Next(u32),
    Used(u16),
}
/// A first-level root and a contiguous pool of N second-level tables.
/// Metadata is four to eight bytes per table, depending on the target ABI.
#[derive(Debug)]
pub struct Domain<D, const N: usize> {
    root: D,
    pool: D,
    cfg: Geometry,
    slots: [Slot; N],
    head: u32,
    free: usize,
    stale: usize,
}
#[derive(Clone, Copy)]
struct Span {
    va: u64,
    pa: u64,
    bytes: u64,
}
impl Span {
    fn first(self) -> usize {
        ((self.va >> 12) & 255) as usize
    }
    fn count(self) -> usize {
        (self.bytes >> 12) as usize
    }
    fn section(self) -> bool {
        self.bytes == SECTION && self.pa & (SECTION - 1) == 0
    }
    fn offset(self) -> usize {
        (self.va >> 20) as usize * 4
    }
}
fn spans(first: u64, physical: u64, end: u64) -> impl Iterator<Item = Span> {
    let mut va = first;
    core::iter::from_fn(move || {
        if va >= end {
            return None;
        }
        let bytes = (SECTION - (va & (SECTION - 1))).min(end - va);
        let s = Span {
            va,
            pa: physical + (va - first),
            bytes,
        };
        va += bytes;
        Some(s)
    })
}
impl<D: DmaBuffer, const N: usize> Domain<D, N> {
    /// Supply a 256 KiB, page-aligned root and N adjacent, 1 KiB aligned
    /// table slots. Pool contents are initialized as slots are acquired.
    pub fn new(root: D, pool: D, cfg: Geometry) -> Result<Self> {
        if N > 65536 || !matches!(cfg.bits, 32 | 36) {
            return Err(Invalid::Size.into());
        }
        let a = check(&root, ROOT, SMALL)?;
        let b = check(&pool, N * TABLE, TABLE as u64)?;
        if N != 0 && b < a + ROOT as u64 && a < b + (N * TABLE) as u64 {
            return Err(Invalid::Page.into());
        }
        let root = Block::new(root)?.into_buffer();
        Ok(Self {
            root,
            pool,
            cfg,
            head: if N == 0 { NONE } else { 0 },
            free: N,
            stale: 0,
            slots: core::array::from_fn(|i| {
                Slot::Next(if i + 1 == N { NONE } else { (i + 1) as u32 })
            }),
        })
    }
    /// Reclaim the root and second-level pool after detach.
    pub fn into_buffers(self) -> (D, D) {
        (self.root, self.pool)
    }
    /// Input geometry.
    #[must_use]
    pub const fn geometry(&self) -> Geometry {
        self.cfg
    }
    /// First-level table address.
    #[must_use]
    pub fn base(&self) -> u64 {
        self.root.bus_addr().0
    }
    /// Free second-level slots.
    #[must_use]
    pub const fn free_pages(&self) -> usize {
        self.free
    }
    /// Second-level slots waiting for invalidation.
    #[must_use]
    pub const fn stale_pages(&self) -> usize {
        self.stale
    }
    fn first(&self, off: usize) -> u32 {
        self.root.sync_for_cpu(off, 4);
        self.root.read_u32_le(off)
    }
    fn publish(&mut self, off: usize, val: u32) {
        self.root.write_u32_le(off, val);
        self.root.sync_for_device(off, 4);
    }
    fn slot(&self, entry: u32) -> Result<(usize, u16)> {
        let addr = (u64::from(entry) & !63) << 4;
        let diff = addr
            .checked_sub(self.pool.bus_addr().0)
            .ok_or(Error::Invalid(Invalid::Table))?;
        let index = usize::try_from(diff / 1024).map_err(|_| Invalid::Table)?;
        match self.slots.get(index) {
            Some(&Slot::Used(used)) => Ok((index, used)),
            _ => Err(Invalid::Table.into()),
        }
    }

    fn preflight(&self, span: Span, unmap: bool) -> Result<usize> {
        let entry = self.first(span.offset());
        let va = span.va;
        match (entry & 7, unmap) {
            (0, true) => Err(Invalid::Unmapped(va).into()),
            (0, false) => Ok(usize::from(!span.section())),
            (2, false) => Err(Invalid::Mapped(va).into()),
            (2, true) if span.bytes == SECTION => Ok(0),
            (2, true) => Err(Invalid::Split(va).into()),
            (1, _) => {
                let (slot, used) = self.slot(entry)?;
                let off = slot * TABLE + span.first() * 4;
                self.pool.sync_for_cpu(off, span.count() * 4);
                let mut i = 0;
                while i < span.count() {
                    let addr = va + i as u64 * SMALL;
                    let val = self.pool.read_u32_le(off + i * 4);
                    match (val & 3, unmap) {
                        (0, false) | (2, true) => i += 1,
                        (0, true) => return Err(Invalid::Unmapped(addr).into()),
                        (1, true) => {
                            if addr & (LARGE - 1) != 0 || span.count() - i < 16 {
                                return Err(Invalid::Split(addr).into());
                            }
                            for j in 1..16 {
                                if self.pool.read_u32_le(off + (i + j) * 4) != val {
                                    return Err(Invalid::Table.into());
                                }
                            }
                            i += 16;
                        }
                        (_, false) => return Err(Invalid::Mapped(addr).into()),
                        _ => return Err(Invalid::Table.into()),
                    }
                }
                if (unmap && usize::from(used) < span.count())
                    || (!unmap && usize::from(used) + span.count() > 256)
                {
                    return Err(Invalid::Table.into());
                }
                Ok(0)
            }
            _ => Err(Invalid::Table.into()),
        }
    }
    fn allocate(&mut self) -> Result<usize> {
        let slot = self.head as usize;
        let Some(&Slot::Next(next)) = self.slots.get(slot) else {
            return Err(Invalid::Pool.into());
        };
        self.head = next;
        self.free -= 1;
        self.pool.zero(slot * TABLE, TABLE);
        Ok(slot)
    }
    fn fill(&mut self, slot: usize, span: Span, attrs: u32) {
        let off = slot * TABLE + span.first() * 4;
        let mut done = 0;
        while done < span.bytes {
            let size = if ((span.va + done) | (span.pa + done)) & (LARGE - 1) == 0
                && span.bytes - done >= LARGE
            {
                LARGE
            } else {
                SMALL
            };
            let val = wire::leaf(span.pa + done, size, attrs);
            let start = off + (done >> 12) as usize * 4;
            for i in 0..(size >> 12) as usize {
                self.pool.write_u32_le(start + i * 4, val);
            }
            done += size;
        }
    }
    /// Map the full range using sections, then repeated 64 KiB entries,
    /// then small pages. The PCIe policy also requests invalidation.
    #[inline]
    pub fn map<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        iova: u64,
        pa: u64,
        len: u64,
        prot: Prot,
    ) -> Result<Option<Flush>> {
        let end = wire::end(iova, len, self.cfg.bits)?;
        wire::end(pa, len, 36)?;
        let pages = self.cfg.permissions.attributes(prot, false)?;
        let sections = self.cfg.permissions.attributes(prot, true)?;
        let mut need = 0;
        for span in spans(iova, pa, end) {
            need += self.preflight(span, false)?;
            if need > self.free {
                return Err(Invalid::Pool.into());
            }
        }
        for span in spans(iova, pa, end) {
            if span.section() {
                self.publish(span.offset(), wire::leaf(span.pa, SECTION, sections));
                continue;
            }
            let entry = self.first(span.offset());
            let empty = entry == 0;
            let (slot, used) = if empty {
                (self.allocate()?, 0)
            } else {
                self.slot(entry)?
            };
            self.fill(slot, span, pages);
            self.slots[slot] = Slot::Used(used + span.count() as u16);
            if empty {
                let at = slot * TABLE;
                self.pool.sync_for_device(at, TABLE);
                h.fence(Fence::DmaWrite);
                let table = self.pool.bus_addr().0 + at as u64;
                self.publish(span.offset(), (table >> 4) as u32 | 1);
            } else {
                self.pool
                    .sync_for_device(slot * TABLE + span.first() * 4, span.count() * 4);
            }
        }
        h.fence(Fence::DmaWrite);
        Ok(self
            .cfg
            .invalidate_map
            .then(|| Flush::new(self.base(), iova, end - 1)))
    }
    /// Remove whole leaves, refusing holes or splits before the first store.
    pub fn unmap(&mut self, iova: u64, len: u64) -> Result<Flush> {
        let end = wire::end(iova, len, self.cfg.bits)?;
        for span in spans(iova, 0, end) {
            self.preflight(span, true)?;
        }
        let mut flush = Flush::new(self.base(), iova, end - 1);
        for span in spans(iova, 0, end) {
            let entry = self.first(span.offset());
            if entry & 7 == 2 {
                self.publish(span.offset(), 0);
                continue;
            }
            let (slot, used) = self.slot(entry)?;
            let left = used - span.count() as u16;
            let off = slot * TABLE + span.first() * 4;
            self.pool.zero(off, span.count() * 4);
            self.pool.sync_for_device(off, span.count() * 4);
            if left == 0 {
                self.publish(span.offset(), 0);
                self.slots[slot] = Slot::Next(flush.head);
                if flush.count == 0 {
                    flush.tail = slot as u32;
                }
                flush.head = slot as u32;
                flush.count += 1;
            } else {
                self.slots[slot] = Slot::Used(left);
            }
        }
        self.stale += flush.count;
        Ok(flush)
    }
    /// Release stale slots after the invalidation has completed everywhere.
    #[allow(clippy::needless_pass_by_value)] // Consume this unique ownership token once.
    pub fn flushed(&mut self, flush: Flush) {
        if flush.root == self.base()
            && flush.count > 0
            && flush.count <= self.stale
            && (flush.tail as usize) < N
        {
            self.slots[flush.tail as usize] = Slot::Next(self.head);
            self.head = flush.head;
            self.free += flush.count;
            self.stale -= flush.count;
        }
    }

    /// Walk the tables and return physical address, leaf size and entry.
    #[must_use]
    #[inline]
    pub fn translate(&self, va: u64) -> Option<(u64, u64, u32)> {
        if va >> self.cfg.bits != 0 {
            return None;
        }
        let first = self.first((va >> 20) as usize * 4);
        let (entry, size) = match first & 7 {
            2 => (first, SECTION),
            1 => {
                let (slot, _) = self.slot(first).ok()?;
                let off = slot * TABLE + ((va >> 12) & 255) as usize * 4;
                self.pool.sync_for_cpu(off, 4);
                let entry = self.pool.read_u32_le(off);
                let size = match entry & 3 {
                    1 => LARGE,
                    2 => SMALL,
                    _ => return None,
                };
                (entry, size)
            }
            _ => return None,
        };
        Some((wire::address(entry, size, va), size, entry))
    }
}
impl<D: DmaBuffer, const N: usize> iommu::Domain for Domain<D, N> {
    type Error = Error;
    type Flush = Flush;
    fn page_sizes(&self) -> iommu::PageSizes {
        SIZES
    }
    fn iova_bits(&self) -> u8 {
        self.cfg.bits
    }
    fn map<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        iova: u64,
        pa: u64,
        len: u64,
        prot: Prot,
    ) -> Result<Option<Flush>> {
        self.map(h, iova, pa, len, prot)
    }
    fn unmap(&mut self, iova: u64, len: u64) -> Result<Flush> {
        self.unmap(iova, len)
    }
    fn flushed(&mut self, flush: Flush) {
        self.flushed(flush);
    }
    fn iova_to_phys(&self, va: u64) -> Option<u64> {
        self.translate(va).map(|entry| entry.0)
    }
}
