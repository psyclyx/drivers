//! A DMA remapping domain: one second-level page table in a caller-provided
//! pool of 4 KiB pages, with map, unmap and a software walk.
//!
//! Linux's paging domain (`intel_iommu_domain_alloc_second_stage()`, the
//! VT-d second-stage format of `generic_pt` and `intel_iommu_iotlb_sync_map()`,
//! `cache_tag_flush_range()`) as a value. The pool is one buffer: page 0 is
//! the top-level table, later pages become lower-level tables as maps need
//! them. Nothing is allocated and nothing waits; every operation returns
//! the [`Flush`] it owes the unit's caches, which the caller applies (or
//! merges with others and applies once).
//!
//! * [`map`](Domain::map) is all or nothing: it first walks the range
//!   without writing to count the tables it needs and to find any
//!   existing mapping, and fails touching nothing if either is a problem.
//!   It uses the largest pages the unit offers (`CAP.SLLPS`) where both
//!   addresses and the length allow.
//! * [`unmap`](Domain::unmap) clears whole mappings only (a large page is
//!   never split) and is equally all or nothing. Intermediate tables stay
//!   in place for later maps; the pool comes back whole with
//!   [`into_buffer`](Domain::into_buffer).

use hw::{Barrier, BusAddr, DmaBuffer, Fence};

use crate::ctrl::Unit;
use crate::error::{Invalid, Result, Unsupported};
use crate::wire::caps::{Agaw, VTD_PAGE_SIZE};
use crate::wire::entry::ContextEntry;
use crate::wire::inv::Flush;
use crate::wire::pte::{PTE_SIZE, Perms, Pte, chunk_level, level_index, level_size, table_key};

const PAGE: usize = VTD_PAGE_SIZE as usize;
/// The largest physical address a paging entry holds (52 bits).
pub const MAX_PHYS: u64 = 1 << 52;

/// What a software walk found at an IOVA.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Translation {
    /// The physical address the IOVA maps to.
    pub pa: u64,
    /// The mapping's permissions.
    pub perms: Perms,
    /// Bytes the leaf entry maps (4 KiB, 2 MiB or 1 GiB).
    pub page_size: u64,
}

/// The tables a planned map would create, counted once each.
struct Plan {
    need: u32,
    last: [u64; 6],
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

/// One second-level translation domain.
#[derive(Debug)]
pub struct Domain<D> {
    buf: D,
    pages: u32,
    /// Pages in use as tables (page 0, the top level, always).
    used: u32,
    did: u16,
    agaw: Agaw,
    width: u8,
    unit: Unit,
}

impl<D: DmaBuffer> Domain<D> {
    /// A domain with id `did` over the pool `buf` (4 KiB aligned, at least
    /// one page; each further page is one lower-level table), as deep as
    /// Linux makes it on this unit ([`Caps::agaw`](crate::wire::Caps::agaw)).
    pub fn new(buf: D, did: u16, unit: &Unit) -> Result<Self> {
        let agaw = unit.caps.agaw().ok_or(Unsupported::AddressWidth {
            sagaw: unit.caps.sagaw(),
        })?;
        Self::with_agaw(buf, did, unit, agaw)
    }

    /// [`new`](Self::new) with an explicit table depth, which `CAP.SAGAW`
    /// must offer.
    pub fn with_agaw(mut buf: D, did: u16, unit: &Unit, agaw: Agaw) -> Result<Self> {
        if !unit.caps.domain_id_usable(did) {
            return Err(Invalid::DomainId {
                did,
                max: unit.caps.num_domains(),
            }
            .into());
        }
        if unit.caps.sagaw() & (1 << agaw.aw()) == 0 {
            return Err(Unsupported::AddressWidth {
                sagaw: unit.caps.sagaw(),
            }
            .into());
        }
        if !buf.bus_addr().is_aligned(VTD_PAGE_SIZE) {
            return Err(Invalid::BufferMisaligned {
                align: VTD_PAGE_SIZE,
            }
            .into());
        }
        if buf.len() < PAGE {
            return Err(Invalid::BufferTooSmall {
                need: PAGE,
                have: buf.len(),
            }
            .into());
        }
        let pages = u32::try_from(buf.len() / PAGE).unwrap_or(u32::MAX);
        buf.zero(0, PAGE);
        buf.sync_for_device(0, PAGE);
        Ok(Self {
            buf,
            pages,
            used: 1,
            did,
            agaw,
            width: agaw.width().min(unit.caps.mgaw()),
            unit: *unit,
        })
    }

    /// The domain id.
    #[must_use]
    pub const fn did(&self) -> u16 {
        self.did
    }
    /// The table depth.
    #[must_use]
    pub const fn agaw(&self) -> Agaw {
        self.agaw
    }
    /// IOVA bits the domain translates: the table's width, capped at
    /// `CAP.MGAW` (Linux `compute_vasz_lg2_ss()`).
    #[must_use]
    pub const fn width(&self) -> u8 {
        self.width
    }
    /// Bus address of the top-level table.
    #[must_use]
    pub fn root(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// The context entry that attaches a device to this domain.
    #[must_use]
    pub fn context_entry(&self) -> ContextEntry {
        ContextEntry::translated(self.did, self.agaw, self.root())
    }
    /// The unit this domain was built for (what attach checks against).
    #[must_use]
    pub const fn unit(&self) -> &Unit {
        &self.unit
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
        self.buf.bus_addr().0 + u64::from(page) * VTD_PAGE_SIZE
    }

    fn page_of(&self, addr: u64) -> Result<u32> {
        let base = self.buf.bus_addr().0;
        let page = addr.wrapping_sub(base) / VTD_PAGE_SIZE;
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
            if !a.is_multiple_of(VTD_PAGE_SIZE) {
                return Err(Invalid::Unaligned { addr: a }.into());
            }
        }
        let end = iova.saturating_add(len);
        if self.width < 64 && end > 1 << self.width || end == u64::MAX {
            return Err(Invalid::IovaRange {
                end,
                width: self.width,
            }
            .into());
        }
        Ok(end)
    }

    /// One step of a map at `iova`: the size it mapped. With `plan`,
    /// nothing is written (tables it would create are counted, entries
    /// below them read as empty); without, `b` orders new tables.
    fn map_step<B: Barrier + ?Sized>(
        &mut self,
        mut plan: Option<&mut Plan>,
        b: &B,
        iova: u64,
        pa: u64,
        rem: u64,
        perms: Perms,
    ) -> Result<u64> {
        let top = self.agaw.levels();
        let mut want = chunk_level(iova, pa, rem, self.unit.caps.large_pages(), top);
        let mut page = Some(0u32);
        let mut level = top;
        loop {
            let index = level_index(iova, level);
            let e = match page {
                Some(p) => self.read_pte(p, index),
                None => Pte::NONE,
            };
            if level == want {
                if !e.is_present() {
                    if plan.is_none()
                        && let Some(p) = page
                    {
                        self.write_pte(p, index, Pte::leaf(pa, perms, level > 1));
                    }
                    return Ok(level_size(level));
                }
                if level == 1 || e.is_large() {
                    return Err(Invalid::AlreadyMapped { iova }.into());
                }
                // A table already sits where a large page would go: map
                // under it instead.
                want -= 1;
            }
            if e.is_present() {
                if e.is_large() {
                    return Err(Invalid::AlreadyMapped {
                        iova: iova & !(level_size(level) - 1),
                    }
                    .into());
                }
                page = Some(self.page_of(e.addr())?);
            } else if let Some(plan) = plan.as_deref_mut() {
                plan.note(iova, level - 1);
                page = None;
            } else if let Some(p) = page {
                let table = self.alloc_table(b)?;
                self.write_pte(p, index, Pte::table(self.page_addr(table)));
                page = Some(table);
            }
            level -= 1;
        }
    }

    /// Map `iova..iova + len` to `pa..pa + len` with `perms` (Linux
    /// `iommu_map()` on a second-stage domain). All three must be 4 KiB
    /// multiples, the range inside the domain's width, nothing in it
    /// mapped, and the pool must hold the tables it needs; otherwise
    /// nothing is written. Returns what the new entries owe
    /// ([`Flush::mapped`]: a page-selective IOTLB invalidation under
    /// caching mode, a write-buffer flush on units that need one, nothing
    /// else).
    pub fn map<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        iova: u64,
        pa: u64,
        len: u64,
        perms: Perms,
    ) -> Result<Flush> {
        if !perms.grants_access() {
            return Err(Invalid::NoPermission.into());
        }
        let end = self.check_range(iova, len)?;
        if !pa.is_multiple_of(VTD_PAGE_SIZE) {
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
            last: [u64::MAX; 6],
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
        Ok(Flush::mapped(
            &self.unit.caps,
            self.did,
            iova,
            end - 1,
            self.unit.rwbf,
        ))
    }

    /// The leaf covering `iova`: its table page, index, level and entry.
    fn leaf(&self, iova: u64) -> Result<Option<(u32, usize, u8, Pte)>> {
        let mut page = 0u32;
        let mut level = self.agaw.levels();
        loop {
            let index = level_index(iova, level);
            let e = self.read_pte(page, index);
            if !e.is_present() {
                return Ok(None);
            }
            if level == 1 || e.is_large() {
                return Ok(Some((page, index, level, e)));
            }
            page = self.page_of(e.addr())?;
            level -= 1;
        }
    }

    /// Unmap `iova..iova + len` (Linux `iommu_unmap()`). Every page in the
    /// range must be mapped and no large page may straddle its ends;
    /// otherwise nothing is cleared. Returns what the cleared entries owe
    /// ([`Flush::unmapped`]); until it is applied the device may still
    /// reach the old pages.
    pub fn unmap(&mut self, iova: u64, len: u64) -> Result<Flush> {
        let end = self.check_range(iova, len)?;
        for clear in [false, true] {
            let mut a = iova;
            while a < end {
                let Some((page, index, level, _)) = self.leaf(a)? else {
                    return Err(Invalid::NotMapped { iova: a }.into());
                };
                let size = level_size(level);
                if !a.is_multiple_of(size) || end - a < size {
                    return Err(Invalid::SplitLargePage {
                        iova: a & !(size - 1),
                        size,
                    }
                    .into());
                }
                if clear {
                    self.write_pte(page, index, Pte::NONE);
                }
                a += size;
            }
        }
        Ok(Flush::unmapped(&self.unit.caps, self.did, iova, end - 1))
    }

    /// Walk the table for `iova` as the unit would (Linux `pfn_to_dma_pte()`
    /// lookups, `dmar_fault_dump_ptes()`).
    pub fn translate(&self, iova: u64) -> Result<Option<Translation>> {
        if self.width < 64 && iova >= 1 << self.width {
            return Ok(None);
        }
        Ok(self.leaf(iova)?.map(|(_, _, level, e)| {
            let size = level_size(level);
            Translation {
                pa: e.addr() + (iova & (size - 1)),
                perms: e.perms(),
                page_size: size,
            }
        }))
    }
}
