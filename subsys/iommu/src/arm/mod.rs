//! A stage-1 translation domain: ARM LPAE page tables with a 4 KiB
//! granule in pages the caller supplies (Linux `io-pgtable-arm.c`:
//! `arm_lpae_map_pages()`, `__arm_lpae_map()`, `arm_lpae_install_table()`,
//! `arm_lpae_unmap_pages()`, `__arm_lpae_unmap()`,
//! `__arm_lpae_free_pgtable()`, `arm_lpae_iova_to_phys()`; and the
//! `iommu_map()`/`iommu_unmap()` page-size split of `iommu.c`).
//!
//! ## Pages
//!
//! There is no allocator. A `Domain<D, N>` holds up to `N` (at most 64)
//! 4 KiB table pages: the root, given to [`Domain::new`], and spares,
//! given with [`Domain::give`]. A map takes spares for the tables it
//! needs; an unmap that unlinks tables marks their pages stale, and they
//! become spares again only when the caller says the invalidation the
//! unmap asked for has completed ([`Domain::flushed`]), because until then
//! the SMMU's walk caches may still point at them. Linux frees them at
//! once because its unmap invalidates synchronously.
//!
//! ## All or nothing
//!
//! [`map`](Domain::map) and [`unmap`](Domain::unmap) walk the range once
//! without writing (checking every conflict and counting the tables a map
//! needs) and only then change memory, so a refused call changes nothing.
//! Linux's `iommu_map()` instead unmaps the part it mapped when a later
//! chunk fails.
//!
//! Where Linux would replace a table by a block (`arm_lpae_init_pte()`
//! unmapping and freeing the old table), this driver maps the chunk with
//! the next smaller page size inside the existing table instead.
//!
//! ## Ordering
//!
//! A new table is zeroed and published ([`Fence::DmaWrite`]) before the
//! entry that links it (`arm_lpae_install_table()`'s `dma_wmb()`), every
//! entry written is `sync_for_device`d (the `!coherent_walk` path), and a
//! map ends with a fence (`arm_lpae_map_pages()`'s `wmb()`). The SMMU never
//! caches an invalid entry, so a map needs no invalidation; an unmap
//! returns the [`Flush`] the caller must issue
//! through [`crate::Invalidate`].

use crate::Prot;
use hw::{Barrier, DmaBuffer, Fence};
pub mod attrs;
#[cfg(kani)]
mod proofs;
pub mod pte;
pub mod tree;
pub use attrs::{MAIR, Tcr};
use pte::{
    ARM_LPAE_MAX_LEVELS, GRANULE, Geometry, MAX_ADDR_BITS, Pte, block_size, pgsize, prot_to_pte,
};

/// Page table construction or mapping error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A buffer is shorter than its structure needs.
    BufferTooSmall {
        /// Required count.
        need: usize,
        /// Available count.
        have: usize,
    },
    /// A page table's bus address is not page-aligned.
    BufferMisaligned {
        /// Required alignment in bytes.
        align: u64,
    },
    /// An input address size the page tables cannot be built for.
    Ias {
        /// Input width in bits.
        ias: u8,
    },
    /// An output address size without a `TCR.IPS` encoding.
    Oas {
        /// Output width in bits.
        oas: u8,
    },
    /// An address or length that is not a multiple of 4 KiB.
    Unaligned {
        /// Offending address or size.
        addr: u64,
    },
    /// An IOVA beyond the domain's input range, or a physical address
    /// beyond its output range.
    OutOfRange {
        /// Offending address or size.
        addr: u64,
    },
    /// A mapping that allows neither reads nor writes.
    NoAccess,
    /// Part of the range is already mapped (`-EEXIST`: "We require an
    /// unmap first").
    Mapped {
        /// Offending I/O virtual address.
        iova: u64,
    },
    /// Part of the range is not mapped.
    NotMapped {
        /// Offending I/O virtual address.
        iova: u64,
    },
    /// The range splits a block mapping ("Unmap of a partial large
    /// IOPTE is not allowed").
    PartialBlock {
        /// Offending I/O virtual address.
        iova: u64,
    },
    /// The domain has no free page for a new translation table.
    NoTablePages {
        /// Required count.
        need: u32,
    },
}

impl hw::error::BusError for Invalid {
    fn bus_kind(&self) -> hw::Kind {
        hw::Kind::Invalid
    }
}

type Result<T> = core::result::Result<T, Invalid>;

/// One invalidation request: what [`Domain::unmap`](Domain::unmap)
/// reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request {
    /// The address space.
    pub asid: u16,
    /// Start of the range (granule aligned).
    pub iova: u64,
    /// Bytes.
    pub size: u64,
    /// The size of the leaf entries that changed (`iopte_size`): 4 KiB,
    /// 2 MiB or 1 GiB, a hint for `TTL`.
    pub leaf_size: u64,
    /// Only leaf entries changed (`leaf_only`); `false` when a table was
    /// unlinked and walk caches must go too.
    pub leaf: bool,
    /// Every leaf that changed was `leaf_size` bytes, so the `TTL` level
    /// hint is exact (an unmap that met several sizes sets no hint).
    pub uniform: bool,
}

/// The most table pages one domain holds (slots are a `u64` mask).
pub const MAX_PAGES: usize = 64;

/// What a stage-1 domain is built for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DomainConfig {
    /// The address space id (Linux allocates from 1; 0 is fine too).
    pub asid: u16,
    /// Input (IOVA) address bits.
    pub ias: u8,
    /// Output (physical) address bits.
    pub oas: u8,
    /// The SMMU walks coherently (`ARM_SMMU_FEAT_COHERENCY`): cacheable,
    /// inner-shareable walks.
    pub coherent_walk: bool,
}

/// What an [`unmap`](Domain::unmap) changed: the invalidation to issue,
/// and the table pages that become spares once it has completed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use = "issue the invalidation, then hand the Flush back with Domain::flushed"]
pub struct Flush {
    /// The TLB invalidation the unmap needs.
    pub request: Request,
    stale: u64,
}

impl Flush {
    /// How many table pages wait on this invalidation.
    #[must_use]
    pub const fn stale_pages(&self) -> u32 {
        self.stale.count_ones()
    }
}

/// A stage-1 domain.
#[derive(Debug)]
pub struct Domain<D, const N: usize> {
    pages: [Option<D>; N],
    free: u64,
    stale: u64,
    geo: Geometry,
    cfg: DomainConfig,
    tcr: Tcr,
}

/// Where the next table for a dry-run walk would start, per level.
type Virtual = [Option<u64>; ARM_LPAE_MAX_LEVELS as usize];

impl<D: DmaBuffer, const N: usize> Domain<D, N> {
    const PAGES_FIT: () = assert!(
        N >= 1 && N <= MAX_PAGES,
        "a domain holds 1..=64 table pages"
    );

    /// `arm_64_lpae_alloc_pgtable_s1()`: an empty domain whose root table
    /// is `root` (4 KiB, page aligned; zeroed here).
    pub fn new(mut root: D, cfg: DomainConfig) -> Result<Self> {
        let () = Self::PAGES_FIT;
        let geo = Geometry::new(cfg.ias).ok_or(Invalid::Ias { ias: cfg.ias })?;
        if cfg.oas > MAX_ADDR_BITS {
            return Err(Invalid::Oas { oas: cfg.oas });
        }
        let tcr =
            Tcr::s1_4k(cfg.ias, cfg.oas, cfg.coherent_walk).ok_or(Invalid::Oas { oas: cfg.oas })?;
        check_page(&root, cfg.oas)?;
        root.zero(0, GRANULE as usize);
        root.sync_for_device(0, GRANULE as usize);
        let mut pages: [Option<D>; N] = core::array::from_fn(|_| None);
        pages[0] = Some(root);
        Ok(Self {
            pages,
            free: 0,
            stale: 0,
            geo,
            cfg,
            tcr,
        })
    }

    /// Hand the domain a spare table page (4 KiB, page aligned). The page
    /// comes back as `Err` when it is unsuitable or every slot is taken.
    pub fn give(&mut self, page: D) -> core::result::Result<(), D> {
        if check_page(&page, self.cfg.oas).is_err()
            || self
                .pages
                .iter()
                .flatten()
                .any(|p| p.bus_addr() == page.bus_addr())
        {
            return Err(page);
        }
        let Some(slot) = self.pages.iter().position(Option::is_none) else {
            return Err(page);
        };
        self.pages[slot] = Some(page);
        self.free |= 1 << slot;
        Ok(())
    }

    /// Spare pages available to a map.
    #[must_use]
    pub const fn spare_pages(&self) -> u32 {
        self.free.count_ones()
    }

    /// Pages waiting on an invalidation.
    #[must_use]
    pub const fn stale_pages(&self) -> u32 {
        self.stale.count_ones()
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &DomainConfig {
        &self.cfg
    }

    /// The root table's bus address (`TTB0`).
    #[must_use]
    pub fn ttbr(&self) -> u64 {
        self.page(0).bus_addr().0
    }

    /// Stage-1 translation control fields for the register or descriptor.
    #[must_use]
    pub const fn tcr(&self) -> Tcr {
        self.tcr
    }

    fn page(&self, slot: usize) -> &D {
        self.pages[slot].as_ref().expect("slot in use holds a page")
    }

    fn page_mut(&mut self, slot: usize) -> &mut D {
        self.pages[slot].as_mut().expect("slot in use holds a page")
    }

    fn read(&self, slot: usize, idx: usize) -> Pte {
        let p = self.page(slot);
        p.sync_for_cpu(idx * 8, 8);
        Pte(p.read_u64_le(idx * 8))
    }

    fn write(&mut self, slot: usize, idx: usize, pte: Pte) {
        let p = self.page_mut(slot);
        p.write_u64_le(idx * 8, pte.0);
        p.sync_for_device(idx * 8, 8);
    }

    /// The slot of the table page at `addr`, among the pages in use.
    fn slot_of(&self, addr: u64) -> Option<usize> {
        let busy = !(self.free | self.stale);
        self.pages.iter().enumerate().position(|(i, p)| {
            busy & (1 << i) != 0 && p.as_ref().is_some_and(|p| p.bus_addr().0 == addr)
        })
    }

    fn check_range(&self, iova: u64, len: u64) -> Result<()> {
        for a in [iova, len] {
            if a & (GRANULE - 1) != 0 {
                return Err(Invalid::Unaligned { addr: a });
            }
        }
        match iova.checked_add(len) {
            Some(end) if len > 0 && (end - 1) >> self.geo.ias() == 0 => Ok(()),
            _ => Err(Invalid::OutOfRange { addr: iova }),
        }
    }

    /// `iommu_map()` + `arm_lpae_map_pages()`: map `len` bytes at `iova`
    /// to `pa` with `perms`, in the largest pages (1 GiB, 2 MiB, 4 KiB)
    /// the alignment allows. Refused with nothing changed when part of the
    /// range is mapped or the spares do not cover the tables needed. No
    /// invalidation is needed afterwards.
    pub fn map<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        iova: u64,
        pa: u64,
        len: u64,
        perms: Prot,
    ) -> Result<()> {
        self.check_range(iova, len)?;
        if pa & (GRANULE - 1) != 0 {
            return Err(Invalid::Unaligned { addr: pa });
        }
        if pa
            .checked_add(len)
            .is_none_or(|end| (end - 1) >> self.cfg.oas != 0)
        {
            return Err(Invalid::OutOfRange { addr: pa });
        }
        if !perms.intersects(Prot::READ | Prot::WRITE) {
            return Err(Invalid::NoAccess);
        }
        let prot = prot_to_pte(perms);
        let mut virt: Virtual = [None; ARM_LPAE_MAX_LEVELS as usize];
        let need = self.map_range(iova, pa, len, prot, None::<&B>, &mut virt)?;
        if need > self.spare_pages() {
            return Err(Invalid::NoTablePages {
                need: need - self.spare_pages(),
            });
        }
        self.map_range(iova, pa, len, prot, Some(b), &mut virt)?;
        // "Synchronise all PTE updates for the new mapping before there's
        // a chance for anything to kick off a table walk for the new iova."
        b.fence(Fence::DmaWrite);
        Ok(())
    }

    /// Map the range chunk by chunk; with `b` `None` only check it and
    /// count the tables it would need.
    fn map_range<B: Barrier + ?Sized>(
        &mut self,
        mut iova: u64,
        mut pa: u64,
        mut len: u64,
        prot: u64,
        b: Option<&B>,
        virt: &mut Virtual,
    ) -> Result<u32> {
        let min = self.geo.start_level().max(1);
        let mut need = 0;
        while len > 0 {
            let (sz, level) = pgsize(iova, pa, len, min);
            need += self.map_chunk(iova, pa, level, prot, b, virt)?;
            iova += sz;
            pa += sz;
            len -= sz;
        }
        Ok(need)
    }

    /// `__arm_lpae_map()` for one leaf at `level`.
    fn map_chunk<B: Barrier + ?Sized>(
        &mut self,
        iova: u64,
        pa: u64,
        level: u8,
        prot: u64,
        b: Option<&B>,
        virt: &mut Virtual,
    ) -> Result<u32> {
        let mut table = 0;
        let mut l = self.geo.start_level();
        while l < level {
            let idx = self.geo.lvl_idx(iova, l);
            let pte = self.read(table, idx);
            if pte.is_empty() {
                let Some(b) = b else {
                    // Dry run: this table and every one below it are new.
                    let mut need = 0;
                    for nl in l..level {
                        let region = iova & !(block_size(nl) - 1);
                        if virt[nl as usize] != Some(region) {
                            virt[nl as usize] = Some(region);
                            need += 1;
                        }
                    }
                    return Ok(need);
                };
                table = self.install_table(b, table, idx);
            } else if pte.is_table(l) {
                table = self.slot_of(pte.addr()).ok_or(Invalid::Mapped { iova })?;
            } else {
                // "We require an unmap first"
                return Err(Invalid::Mapped { iova });
            }
            l += 1;
        }
        let idx = self.geo.lvl_idx(iova, level);
        let pte = self.read(table, idx);
        if pte.is_empty() {
            if b.is_some() {
                self.write(table, idx, Pte::leaf(pa, prot, level));
            }
            Ok(0)
        } else if pte.is_table(level) {
            // A table where a block would go: map in smaller pages.
            let sub = block_size(level + 1);
            let mut need = 0;
            for i in 0..block_size(level) / sub {
                need += self.map_chunk(iova + i * sub, pa + i * sub, level + 1, prot, b, virt)?;
            }
            Ok(need)
        } else {
            Err(Invalid::Mapped { iova })
        }
    }

    /// `arm_lpae_install_table()`: take a spare, zero it, publish it, then
    /// link it from entry `idx` of `parent`.
    fn install_table<B: Barrier + ?Sized>(&mut self, b: &B, parent: usize, idx: usize) -> usize {
        let slot = self.free.trailing_zeros() as usize;
        self.free &= !(1 << slot);
        let page = self.page_mut(slot);
        page.zero(0, GRANULE as usize);
        page.sync_for_device(0, GRANULE as usize);
        let addr = page.bus_addr().0;
        // "Ensure the table itself is visible before its PTE can be."
        b.fence(Fence::DmaWrite);
        self.write(parent, idx, Pte::table(addr));
        slot
    }

    /// `iommu_unmap()` + `arm_lpae_unmap_pages()`: unmap `len` bytes at
    /// `iova`, in the largest pages the IOVA's alignment allows. Refused
    /// with nothing changed when part of the range is not mapped or would
    /// split a block. A chunk that meets a table unlinks it whole (Linux
    /// "Also flush any partial walks"), which makes the returned
    /// [`Flush`] a non-leaf one and its pages stale.
    pub fn unmap(&mut self, iova: u64, len: u64) -> Result<Flush> {
        self.check_range(iova, len)?;
        self.unmap_range(iova, len, true)?;
        Ok(self
            .unmap_range(iova, len, false)?
            .expect("a real unmap reports"))
    }

    fn unmap_range(&mut self, iova: u64, len: u64, dry: bool) -> Result<Option<Flush>> {
        let min = self.geo.start_level().max(1);
        let (mut a, mut left) = (iova, len);
        let mut flush = Flush {
            request: Request {
                asid: self.cfg.asid,
                iova,
                size: len,
                leaf_size: 0,
                leaf: true,
                uniform: true,
            },
            stale: 0,
        };
        while left > 0 {
            let (sz, level) = pgsize(a, a, left, min);
            let unlinked = self.unmap_chunk(a, level, dry, &mut flush.stale)?;
            let r = &mut flush.request;
            if unlinked {
                r.leaf = false;
            }
            if r.leaf_size == 0 {
                r.leaf_size = sz;
            } else if r.leaf_size != sz {
                r.uniform = false;
                r.leaf_size = r.leaf_size.min(sz);
            }
            a += sz;
            left -= sz;
        }
        if dry {
            return Ok(None);
        }
        self.stale |= flush.stale;
        Ok(Some(flush))
    }

    /// `__arm_lpae_unmap()` for one chunk of `block_size(level)` bytes.
    /// Returns whether a table was unlinked.
    fn unmap_chunk(&mut self, iova: u64, level: u8, dry: bool, stale: &mut u64) -> Result<bool> {
        let mut table = 0;
        let mut l = self.geo.start_level();
        while l < level {
            let pte = self.read(table, self.geo.lvl_idx(iova, l));
            if pte.is_empty() {
                return Err(Invalid::NotMapped { iova });
            }
            if !pte.is_table(l) {
                // "Unmap of a partial large IOPTE is not allowed"
                return Err(Invalid::PartialBlock { iova });
            }
            table = self
                .slot_of(pte.addr())
                .ok_or(Invalid::NotMapped { iova })?;
            l += 1;
        }
        let idx = self.geo.lvl_idx(iova, level);
        let pte = self.read(table, idx);
        if pte.is_empty() {
            return Err(Invalid::NotMapped { iova });
        }
        if dry {
            return Ok(false);
        }
        self.write(table, idx, Pte::EMPTY);
        if pte.is_table(level) {
            self.retire(pte.addr(), level + 1, stale);
            return Ok(true);
        }
        Ok(false)
    }

    /// `__arm_lpae_free_pgtable()`: mark the table at `addr` (and every
    /// table below it) stale.
    fn retire(&mut self, addr: u64, level: u8, stale: &mut u64) {
        let Some(slot) = self.slot_of(addr) else {
            return;
        };
        if level < ARM_LPAE_MAX_LEVELS - 1 {
            for idx in 0..pte::PTES_PER_TABLE {
                let pte = self.read(slot, idx);
                if pte.is_table(level) {
                    self.retire(pte.addr(), level + 1, stale);
                }
            }
        }
        *stale |= 1 << slot;
        self.stale |= 1 << slot;
    }

    /// The invalidation `flush` asked for has completed: its table pages
    /// are spares again.
    pub fn flushed(&mut self, flush: Flush) {
        let back = flush.stale & self.stale;
        self.stale &= !back;
        self.free |= back;
    }

    /// `arm_lpae_iova_to_phys()`: the address `iova` translates to and the
    /// leaf that maps it.
    #[must_use]
    pub fn iova_to_phys(&self, iova: u64) -> Option<(u64, Pte)> {
        if !self.geo.covers(iova) {
            return None;
        }
        let mut table = 0;
        let mut l = self.geo.start_level();
        loop {
            let pte = self.read(table, self.geo.lvl_idx(iova, l));
            if pte.is_empty() {
                return None;
            }
            if pte.is_leaf(l) {
                let off = iova & (block_size(l) - 1);
                return Some(((pte.addr() & !(block_size(l) - 1)) | off, pte));
            }
            if !pte.is_table(l) {
                return None;
            }
            table = self.slot_of(pte.addr())?;
            l += 1;
        }
    }

    /// Give every page back (slot 0 is the root). Detach the domain and
    /// invalidate its ASID before reclaiming the memory.
    pub fn into_buffers(self) -> [Option<D>; N] {
        self.pages
    }
}

fn check_page<D: DmaBuffer>(p: &D, oas: u8) -> Result<()> {
    if p.len() < GRANULE as usize {
        return Err(Invalid::BufferTooSmall {
            need: GRANULE as usize,
            have: p.len(),
        });
    }
    if p.bus_addr().0 >> oas != 0 {
        return Err(Invalid::OutOfRange {
            addr: p.bus_addr().0,
        });
    }
    if !p.bus_addr().is_aligned(GRANULE) {
        return Err(Invalid::BufferMisaligned { align: GRANULE });
    }
    Ok(())
}

/// The shared domain contract: `map` owes nothing (the SMMU never caches
/// an invalid entry), `unmap` owes its [`Flush`], whose table pages come
/// back with `flushed`.
impl<D: DmaBuffer, const N: usize> crate::Domain for Domain<D, N> {
    type Error = Invalid;
    type Flush = Flush;

    /// 4 KiB, 2 MiB, and 1 GiB where the walk has a level-1 table
    /// (`arm_lpae_restrict_pgsizes()` for a 4 KiB granule).
    fn page_sizes(&self) -> crate::PageSizes {
        let s = crate::PageSizes::SZ_4K.with(crate::PageSizes::SZ_2M);
        if self.geo.start_level() <= 1 {
            s.with(crate::PageSizes::SZ_1G)
        } else {
            s
        }
    }

    fn iova_bits(&self) -> u8 {
        self.cfg.ias
    }

    #[inline]
    fn map<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        iova: u64,
        pa: u64,
        len: u64,
        prot: Prot,
    ) -> Result<Option<Flush>> {
        Domain::map(self, b, iova, pa, len, prot).map(|()| None)
    }

    #[inline]
    fn unmap(&mut self, iova: u64, len: u64) -> Result<Flush> {
        Domain::unmap(self, iova, len)
    }

    #[inline]
    fn flushed(&mut self, flush: Flush) {
        Domain::flushed(self, flush);
    }

    fn iova_to_phys(&self, iova: u64) -> Option<u64> {
        Domain::iova_to_phys(self, iova).map(|(pa, _)| pa)
    }
}
