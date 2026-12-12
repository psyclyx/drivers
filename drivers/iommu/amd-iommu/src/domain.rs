//! A protection domain: one AMD v1 host page table in a caller-provided
//! pool of 4 KiB pages, with map, unmap and a software walk.
//!
//! Linux's v1 paging domain (`amd_iommu_domain_alloc_paging_v1()` over
//! `generic_pt`'s AMDv1 format, `amd_iommu_iotlb_sync_map()`,
//! `amd_iommu_iotlb_sync()`) as a value. Page 0 of the pool is the top
//! table; later pages become lower tables as maps need them. Nothing is
//! allocated and nothing waits; each operation returns the [`Flush`] it
//! owes.
//!
//! * [`map`](Domain::map) is all or nothing: a first walk writes nothing,
//!   counts the tables the map needs and finds any existing mapping. It
//!   uses the largest page the alignment allows (every power of two but
//!   512 GiB; [`pte`] explains the encoding), dropping to
//!   smaller pages where a table already sits.
//! * [`unmap`](Domain::unmap) clears whole pages only (a large page is never
//!   split) and is equally all or nothing. Tables stay for later maps; the
//!   pool comes back whole with [`into_buffer`](Domain::into_buffer).
//!
//! The table depth (the DTE's mode) is fixed at construction: Linux starts
//! at three levels and grows the top as IOVAs need (`PT_FEAT_DYNAMIC_TOP`,
//! `amd_iommu_change_top()`); here the caller picks a mode wide enough
//! ([`pte::mode_for`]).

use hw::{Barrier, BusAddr, DmaBuffer, Fence};
use iommu::PageSizes;

use crate::ctrl::Unit;
use crate::error::{Invalid, Result, Unsupported};
use crate::wire::inv::Flush;
use crate::wire::pte::{
    self, PTE_SIZE, Perms, Pte, leaf_entries, leaf_level, level_index, mode_bits, table_key,
};

const PAGE: usize = 4096;
/// The largest physical address an entry holds (52 bits).
pub const MAX_PHYS: u64 = 1 << 52;

/// What a software walk found at an IOVA.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Translation {
    /// The physical address the IOVA maps to.
    pub pa: u64,
    /// The mapping's permissions.
    pub perms: Perms,
    /// Bytes the page maps.
    pub page_size: u64,
}

/// The tables a planned map would create, each counted once.
struct Plan {
    need: u32,
    last: [u64; 7],
}

impl Plan {
    fn note(&mut self, iova: u64, level: u8) {
        let key = table_key(iova, level);
        let slot = &mut self.last[usize::from(level)];
        if *slot != key {
            *slot = key;
            self.need += 1;
        }
    }
}

/// Where a map step ended.
enum Step {
    /// Mapped this many bytes.
    Mapped(u64),
    /// A table sits where a leaf of that size would go: try smaller.
    TableInTheWay,
}

/// One v1 translation domain.
#[derive(Debug)]
pub struct Domain<D> {
    buf: D,
    pages: u32,
    used: u32,
    domid: u16,
    mode: u8,
    width: u32,
    sizes: u64,
    np_cache: bool,
}

impl<D: DmaBuffer> Domain<D> {
    /// A domain with id `domid` over the pool `buf` (4 KiB aligned, at
    /// least one page) whose table is `mode` levels deep (1 to 6, no
    /// deeper than the IOMMU's `EFR.HATS` allows). Its IOVA width is the
    /// mode's, capped by the IOMMU's (`amd_iommu_hpt_vasize`).
    pub fn new(mut buf: D, domid: u16, mode: u8, unit: &Unit) -> Result<Self> {
        let Some(va_bits) = unit.va_bits else {
            return Err(Unsupported::HostTranslation.into());
        };
        if !(1..=pte::MAX_MODE).contains(&mode) {
            return Err(Invalid::Mode { mode }.into());
        }
        let max = unit.features.host_levels().unwrap_or(0);
        if mode > max {
            return Err(Unsupported::Mode { mode, max }.into());
        }
        if !buf.bus_addr().is_aligned(PAGE as u64) {
            return Err(Invalid::BufferMisaligned { align: PAGE as u64 }.into());
        }
        if buf.len() < PAGE {
            return Err(Invalid::BufferTooSmall {
                need: PAGE,
                have: buf.len(),
            }
            .into());
        }
        let width = mode_bits(mode).min(u32::from(va_bits));
        let mut sizes = pte::page_sizes(mode);
        if width < 64 {
            sizes &= (1u64 << width) - 1;
        }
        let pages = u32::try_from(buf.len() / PAGE).unwrap_or(u32::MAX);
        buf.zero(0, PAGE);
        buf.sync_for_device(0, PAGE);
        Ok(Self {
            buf,
            pages,
            used: 1,
            domid,
            mode,
            width,
            sizes,
            np_cache: unit.np_cache,
        })
    }

    /// The domain id.
    #[must_use]
    pub const fn domid(&self) -> u16 {
        self.domid
    }
    /// The table depth (the DTE's mode).
    #[must_use]
    pub const fn mode(&self) -> u8 {
        self.mode
    }
    /// IOVA bits the domain translates.
    #[must_use]
    pub const fn width(&self) -> u32 {
        self.width
    }
    /// The page sizes a mapping can use.
    #[must_use]
    pub const fn page_sizes(&self) -> PageSizes {
        PageSizes(self.sizes)
    }
    /// Bus address of the top table (the DTE's root).
    #[must_use]
    pub fn root(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// Table pages in use and in the pool.
    #[must_use]
    pub const fn table_pages(&self) -> (u32, u32) {
        (self.used, self.pages)
    }
    /// Give the pool back. No device may be attached any more.
    pub fn into_buffer(self) -> D {
        self.buf
    }

    fn page_addr(&self, page: u32) -> u64 {
        self.buf.bus_addr().0 + u64::from(page) * PAGE as u64
    }

    fn page_of(&self, addr: u64) -> Result<u32> {
        let base = self.buf.bus_addr().0;
        let page = addr.wrapping_sub(base) / PAGE as u64;
        if addr < base || page >= u64::from(self.used) {
            return Err(Invalid::TablePointer { addr }.into());
        }
        Ok(page as u32)
    }

    fn read_pte(&self, page: u32, index: usize) -> Pte {
        let off = page as usize * PAGE + index * PTE_SIZE;
        self.buf.sync_for_cpu(off, PTE_SIZE);
        Pte(self.buf.read_u64_le(off))
    }

    fn write_pte(&mut self, page: u32, index: usize, pte: Pte) {
        let off = page as usize * PAGE + index * PTE_SIZE;
        self.buf.write_u64_le(off, pte.0);
        self.buf.sync_for_device(off, PTE_SIZE);
    }

    /// A cleared table page, published before anything points at it.
    fn alloc_table<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<u32> {
        if self.used >= self.pages {
            return Err(Invalid::OutOfTablePages { need: 1, free: 0 }.into());
        }
        let page = self.used;
        self.used += 1;
        let off = page as usize * PAGE;
        self.buf.zero(off, PAGE);
        self.buf.sync_for_device(off, PAGE);
        b.fence(Fence::DmaWrite);
        Ok(page)
    }

    fn check_range(&self, iova: u64, len: u64) -> Result<u64> {
        if len == 0 {
            return Err(Invalid::EmptyRange.into());
        }
        for a in [iova, len] {
            if !a.is_multiple_of(PAGE as u64) {
                return Err(Invalid::Unaligned { addr: a }.into());
            }
        }
        let end = iova.saturating_add(len);
        if (self.width < 64 && end > 1 << self.width) || end == u64::MAX {
            return Err(Invalid::IovaRange {
                end,
                width: self.width,
            }
            .into());
        }
        Ok(end)
    }

    /// The next table down from a directory entry at `level`, checking
    /// it stays inside the pool and descends.
    fn descend(&self, e: Pte, level: u8) -> Result<(u32, u8)> {
        let next = e.next_level();
        if next == 0 || next >= level {
            return Err(Invalid::TablePointer { addr: e.addr() }.into());
        }
        Ok((self.page_of(e.addr())?, next))
    }

    /// Place one `2^lg2`-byte leaf for `iova -> pa`. With `plan`, nothing
    /// is written (tables it would create are counted, entries below them
    /// read as empty).
    fn place<B: Barrier + ?Sized>(
        &mut self,
        mut plan: Option<&mut Plan>,
        b: &B,
        iova: u64,
        pa: u64,
        lg2: u32,
        perms: Perms,
    ) -> Result<Step> {
        let want = leaf_level(lg2);
        let mut page = Some(0u32);
        let mut level = self.mode;
        while level > want {
            let index = level_index(iova, level);
            let e = page.map_or(Pte::NONE, |p| self.read_pte(p, index));
            if e.is_present() {
                if e.is_leaf(level) {
                    let size = 1u64 << e.page_lg2(level);
                    return Err(Invalid::AlreadyMapped {
                        iova: iova & !(size - 1),
                    }
                    .into());
                }
                let (p, next) = self.descend(e, level)?;
                if next != level - 1 {
                    // A level-skipping entry (legal, never written here):
                    // leave this range to a smaller page under it.
                    return Ok(Step::TableInTheWay);
                }
                page = Some(p);
            } else if let Some(plan) = plan.as_deref_mut() {
                plan.note(iova, level - 1);
                page = None;
            } else if let Some(p) = page {
                let t = self.alloc_table(b)?;
                self.write_pte(p, index, Pte::table(self.page_addr(t), level - 1));
                page = Some(t);
            }
            level -= 1;
        }
        let Some(p) = page else {
            return Ok(Step::Mapped(1 << lg2));
        };
        let first = level_index(iova, want);
        let count = leaf_entries(lg2);
        for i in first..first + count {
            let e = self.read_pte(p, i);
            if e.is_present() {
                if e.is_leaf(want) {
                    return Err(Invalid::AlreadyMapped { iova }.into());
                }
                return Ok(Step::TableInTheWay);
            }
        }
        if plan.is_none() {
            let leaf = Pte::leaf(pa, lg2, want, perms);
            for i in first..first + count {
                self.write_pte(p, i, leaf);
            }
        }
        Ok(Step::Mapped(1 << lg2))
    }

    /// One piece of a map at `iova`: the bytes it mapped.
    fn map_step<B: Barrier + ?Sized>(
        &mut self,
        mut plan: Option<&mut Plan>,
        b: &B,
        iova: u64,
        pa: u64,
        rem: u64,
        perms: Perms,
    ) -> Result<u64> {
        let mut sizes = self.sizes;
        loop {
            let Some(size) = PageSizes(sizes).pick(iova, pa, rem) else {
                return Err(Invalid::AlreadyMapped { iova }.into());
            };
            match self.place(
                plan.as_deref_mut(),
                b,
                iova,
                pa,
                size.trailing_zeros(),
                perms,
            )? {
                Step::Mapped(n) => return Ok(n),
                Step::TableInTheWay => sizes &= size - 1,
            }
        }
    }

    /// Map `iova..iova + len` to `pa..pa + len` with `perms` (Linux
    /// `iommu_map()` on a v1 domain): all three 4 KiB multiples, the range
    /// inside the domain, nothing in it mapped, and the pool holding the
    /// tables it needs; otherwise nothing is written. Returns what the new
    /// entries owe: nothing, unless the IOMMU caches not-present entries
    /// (`amd_iommu_iotlb_sync_map()`: the range with `PDE`, in aligned
    /// pieces).
    pub fn map<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        iova: u64,
        pa: u64,
        len: u64,
        perms: Perms,
    ) -> Result<Option<Flush>> {
        if !perms.grants_access() {
            return Err(Invalid::NoPermission.into());
        }
        let end = self.check_range(iova, len)?;
        if !pa.is_multiple_of(PAGE as u64) {
            return Err(Invalid::Unaligned { addr: pa }.into());
        }
        match pa.checked_add(len) {
            Some(e) if e <= MAX_PHYS => {}
            _ => {
                return Err(Invalid::PhysicalRange {
                    end: pa.saturating_add(len),
                }
                .into());
            }
        }
        let mut plan = Plan {
            need: 0,
            last: [u64::MAX; 7],
        };
        let mut off = 0;
        while off < len {
            off += self.map_step(Some(&mut plan), b, iova + off, pa + off, len - off, perms)?;
        }
        let free = self.pages - self.used;
        if plan.need > free {
            return Err(Invalid::OutOfTablePages {
                need: plan.need,
                free,
            }
            .into());
        }
        let mut off = 0;
        while off < len {
            off += self.map_step(None, b, iova + off, pa + off, len - off, perms)?;
        }
        b.fence(Fence::DmaWrite);
        Ok(self
            .np_cache
            .then(|| Flush::pages(self.domid, iova, end - 1, true, true)))
    }

    /// The leaf covering `iova`: its table page, level and entry.
    fn leaf(&self, iova: u64) -> Result<Option<(u32, u8, Pte)>> {
        let mut page = 0u32;
        let mut level = self.mode;
        loop {
            let e = self.read_pte(page, level_index(iova, level));
            if !e.is_present() {
                return Ok(None);
            }
            if e.is_leaf(level) {
                return Ok(Some((page, level, e)));
            }
            (page, level) = self.descend(e, level)?;
        }
    }

    /// Unmap `iova..iova + len` (Linux `iommu_unmap()`): every page in the
    /// range mapped and no large page straddling its ends, otherwise
    /// nothing is cleared. Returns what the cleared entries owe
    /// (`amd_iommu_iotlb_sync()`: the range, no `PDE` since no table was
    /// freed); until it is applied the device may still reach the old
    /// pages.
    pub fn unmap(&mut self, iova: u64, len: u64) -> Result<Flush> {
        let end = self.check_range(iova, len)?;
        for clear in [false, true] {
            let mut a = iova;
            while a < end {
                let Some((page, level, e)) = self.leaf(a)? else {
                    return Err(Invalid::NotMapped { iova: a }.into());
                };
                let lg2 = e.page_lg2(level);
                let size = 1u64 << lg2;
                if !a.is_multiple_of(size) || end - a < size {
                    return Err(Invalid::SplitLargePage {
                        iova: a & !(size - 1),
                        size,
                    }
                    .into());
                }
                if clear {
                    let count = if lg2 > pte::level_shift(level) {
                        leaf_entries(lg2)
                    } else {
                        1
                    };
                    let first = level_index(a, level) & !(count - 1);
                    for i in first..first + count {
                        self.write_pte(page, i, Pte::NONE);
                    }
                }
                a += size;
            }
        }
        Ok(Flush::pages(
            self.domid,
            iova,
            end - 1,
            false,
            self.np_cache,
        ))
    }

    /// Walk the table for `iova` as the IOMMU would (QEMU `fetch_pte()`).
    pub fn translate(&self, iova: u64) -> Result<Option<Translation>> {
        if self.width < 64 && iova >= 1 << self.width {
            return Ok(None);
        }
        Ok(self.leaf(iova)?.map(|(_, level, e)| {
            let size = 1u64 << e.page_lg2(level);
            Translation {
                pa: e.page_addr(level) + (iova & (size - 1)),
                perms: e.perms(),
                page_size: size,
            }
        }))
    }
}
