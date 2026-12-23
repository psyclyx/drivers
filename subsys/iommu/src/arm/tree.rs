//! A large stage-1 address space: the same 4 KiB Arm tables as
//! [`Domain`](super::Domain), sized for a GPU process instead of a DMA
//! lease (Linux `io-pgtable-arm.c` under `msm_iommu.c` and
//! `panthor_mmu.c`).
//!
//! What differs from [`Domain`](super::Domain), and why:
//!
//! * **Table pages come in chunks.** The caller donates up to `C` physically
//!   contiguous chunks of any length with [`Tree::give`]. Finding the table
//!   behind an entry is a range check per chunk, however many pages it has.
//! * **Backing is a list of extents**, checked whole before the first entry
//!   changes. [`Tree::tables_needed`] says in advance how many pages a range
//!   can consume, so running out is a decision and not a failure midway.
//! * **Leaf attributes are the caller's bits.** GPU MMUs reuse the format
//!   with their own memory types and hints; this module checks only that
//!   they stay clear of the address and type fields.
//! * **Unmapping tolerates holes** and releases tables that ended up empty,
//!   which is what tearing down a sparse range wants.
//!
//! ## Pages without a home
//!
//! A free page, and a page unlinked but still visible to walk caches, is
//! kept on a chain threaded through its own first entry. The link is an
//! invalid descriptor (type `0b10`), so a stale walk that reads it faults
//! exactly as it would on an empty entry. No other bookkeeping exists: a
//! [`Flush`] is the chain's two ends, and [`Tree::flushed`] splices it back.
//!
//! ## Ordering
//!
//! A new table is filled and published before the entry that links it, so
//! the walker sees a finished subtree or none. A map ends with a fence. An
//! invalid entry is never cached, so a map owes no invalidation. An unmap
//! always does: neither the backing, nor the addresses, nor the table pages
//! may be reused before the [`Flush`] has completed.
//!
//! The tables are written only here. Hardware access-flag and dirty-state
//! updates must stay off, which is why reads skip `sync_for_cpu`.

use super::Request;
use super::pte::{
    ARM_LPAE_MAX_LEVELS, ARM_LPAE_PTE_ADDR_MASK, ARM_LPAE_PTE_TYPE_MASK, GRANULE, Geometry,
    MAX_ADDR_BITS, PTES_PER_TABLE, Pte, block_size,
};
use crate::PageSizes;
use hw::{Barrier, DmaBuffer, Fence};

const LAST: u8 = ARM_LPAE_MAX_LEVELS - 1;
const PAGE: usize = GRANULE as usize;

/// Why a request was refused. Nothing has changed when one is returned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// The input or output width has no 4 KiB geometry, or the leaf sizes
    /// lack 4 KiB.
    Layout,
    /// A chunk is not page aligned, is empty, is beyond the output range or
    /// overlaps another.
    Chunk,
    /// An address or length that is not a multiple of 4 KiB, or an empty
    /// range.
    Unaligned {
        /// The offending value.
        value: u64,
    },
    /// A virtual or physical range beyond what the layout covers.
    OutOfRange {
        /// Start of the range.
        addr: u64,
    },
    /// Attribute bits that overlap the address or type of an entry.
    Attributes {
        /// The offending bits.
        bits: u64,
    },
    /// Part of the range is already mapped.
    Mapped {
        /// The first address in the way.
        va: u64,
    },
    /// The range cuts through a block. [`Tree::widen`] gives the range that
    /// does not.
    PartialBlock {
        /// Start of the block.
        va: u64,
    },
    /// Not enough free table pages.
    TablePages {
        /// How many more are needed.
        short: u32,
    },
}

impl hw::error::BusError for Invalid {
    fn bus_kind(&self) -> hw::Kind {
        hw::Kind::Invalid
    }
}

type Result<T> = core::result::Result<T, Invalid>;

/// A physically contiguous run of backing memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Extent {
    /// First physical address, 4 KiB aligned.
    pub pa: u64,
    /// Bytes, a multiple of 4 KiB.
    pub len: u64,
}

/// The shape of an address space.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// Virtual address bits.
    pub ias: u8,
    /// Physical address bits.
    pub oas: u8,
    /// Leaf sizes the walker may be given. Must include 4 KiB.
    pub leaves: PageSizes,
    /// Bits set in every table entry besides its address and type.
    pub table_attrs: u64,
    /// The name [`Request`]s carry.
    pub asid: u16,
}

/// A run of unlinked pages: its first and last address and its length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Chain {
    ends: Option<(u64, u64)>,
    count: u32,
}

impl Chain {
    const EMPTY: Self = Self {
        ends: None,
        count: 0,
    };
}

/// The entry that chains one unlinked page to the next. Bit 0 is clear, so
/// it is an invalid descriptor at every level.
pub(super) const fn link(next: Option<u64>) -> u64 {
    match next {
        Some(addr) => (addr & ARM_LPAE_PTE_ADDR_MASK) | 0b10,
        None => 0,
    }
}

/// The address a [`link`] holds.
pub(super) const fn linked(entry: u64) -> Option<u64> {
    if entry & ARM_LPAE_PTE_TYPE_MASK == 0b10 {
        Some(entry & ARM_LPAE_PTE_ADDR_MASK)
    } else {
        None
    }
}

/// What an [`unmap`](Tree::unmap) owes: an invalidation, and the table
/// pages held back until it completes.
///
/// Dropping one leaks its pages until the tree is torn down. It never
/// makes them reusable.
#[derive(Debug, PartialEq, Eq)]
#[must_use = "issue the invalidation, then hand the Flush back with Tree::flushed"]
pub struct Flush {
    /// The invalidation to issue.
    pub request: Request,
    stale: Chain,
}

impl Flush {
    /// How many table pages wait on this invalidation.
    #[must_use]
    pub const fn stale_pages(&self) -> u32 {
        self.stale.count
    }
}

/// One address space.
#[derive(Debug)]
pub struct Tree<D, const C: usize> {
    chunks: [Option<D>; C],
    root: u64,
    free: Chain,
    stale: u32,
    geo: Geometry,
    layout: Layout,
}

impl<D: DmaBuffer, const C: usize> Tree<D, C> {
    /// An empty address space whose root is the first page of `chunk`.
    /// The chunk's other pages become free table pages. A refused chunk
    /// comes back.
    pub fn new(chunk: D, layout: Layout) -> core::result::Result<Self, (Invalid, D)> {
        let geo = match Geometry::new(layout.ias) {
            Some(g)
                if layout.oas <= MAX_ADDR_BITS
                    && layout.leaves.contains(GRANULE)
                    && C > 0
                    && layout.table_attrs & (ARM_LPAE_PTE_ADDR_MASK | ARM_LPAE_PTE_TYPE_MASK)
                        == 0 =>
            {
                g
            }
            _ => return Err((Invalid::Layout, chunk)),
        };
        let mut tree = Self {
            chunks: core::array::from_fn(|_| None),
            root: 0,
            free: Chain::EMPTY,
            stale: 0,
            geo,
            layout,
        };
        tree.give(chunk).map_err(|d| (Invalid::Chunk, d))?;
        tree.root = tree.take_page().expect("a chunk holds at least one page");
        Ok(tree)
    }

    /// Donate a chunk of table pages: page aligned, at least one page, any
    /// number of whole pages used. It comes back when it is unsuitable or
    /// all `C` places are taken.
    pub fn give(&mut self, chunk: D) -> core::result::Result<(), D> {
        let base = chunk.bus_addr().0;
        let pages = chunk.len() / PAGE;
        let bytes = (pages * PAGE) as u64;
        let fits = pages > 0
            && base & (GRANULE - 1) == 0
            && base
                .checked_add(bytes)
                .is_some_and(|end| (end - 1) >> self.layout.oas == 0);
        let clash = self.chunks.iter().flatten().any(|c| {
            let (b, l) = (c.bus_addr().0, (c.len() / PAGE * PAGE) as u64);
            base < b + l && b < base.saturating_add(bytes)
        });
        let Some(slot) = self.chunks.iter().position(Option::is_none) else {
            return Err(chunk);
        };
        if !fits || clash {
            return Err(chunk);
        }
        self.chunks[slot] = Some(chunk);
        // Highest first, so pages are handed out in ascending order.
        for i in (0..pages).rev() {
            self.push_free(base + (i * PAGE) as u64);
        }
        Ok(())
    }

    /// The layout.
    #[must_use]
    pub const fn layout(&self) -> &Layout {
        &self.layout
    }

    /// Physical address of the root table.
    #[must_use]
    pub const fn root(&self) -> u64 {
        self.root
    }

    /// Table pages ready for use.
    #[must_use]
    pub const fn free_pages(&self) -> u32 {
        self.free.count
    }

    /// Table pages waiting on an invalidation.
    #[must_use]
    pub const fn stale_pages(&self) -> u32 {
        self.stale
    }

    /// Give the chunks back. The hardware must have stopped walking the
    /// tables: detach the space and complete an invalidation of its ASID
    /// first.
    #[must_use]
    pub fn into_chunks(self) -> [Option<D>; C] {
        self.chunks
    }

    // ---- memory ----------------------------------------------------------

    /// The chunk that holds the page at `addr`, and the page's offset in it.
    #[inline]
    fn locate(&self, addr: u64) -> Option<(usize, usize)> {
        self.chunks.iter().enumerate().find_map(|(i, c)| {
            let c = c.as_ref()?;
            let off = addr.checked_sub(c.bus_addr().0)?;
            (off < (c.len() / PAGE * PAGE) as u64).then_some((i, off as usize))
        })
    }

    #[inline]
    fn at(&self, table: u64) -> (&D, usize) {
        let (i, off) = self.locate(table).expect("a table page is in a chunk");
        (self.chunks[i].as_ref().expect("located"), off)
    }

    #[inline]
    fn at_mut(&mut self, table: u64) -> (&mut D, usize) {
        let (i, off) = self.locate(table).expect("a table page is in a chunk");
        (self.chunks[i].as_mut().expect("located"), off)
    }

    #[inline]
    fn read(&self, table: u64, idx: usize) -> Pte {
        let (c, off) = self.at(table);
        Pte(c.read_u64_le(off + idx * 8))
    }

    /// Write one entry and publish it.
    #[inline]
    fn write(&mut self, table: u64, idx: usize, entry: u64) {
        let (c, off) = self.at_mut(table);
        c.write_u64_le(off + idx * 8, entry);
        c.sync_for_device(off + idx * 8, 8);
    }

    /// Write `count` entries from `idx`, the `i`th being `first + i * step`
    /// (all zero for a zero `first`), and publish them once.
    #[inline]
    fn fill(&mut self, table: u64, idx: usize, count: usize, first: u64, step: u64) {
        let (c, off) = self.at_mut(table);
        let mut entry = first;
        for i in idx..idx + count {
            c.write_u64_le(off + i * 8, entry);
            entry = entry.wrapping_add(step);
        }
        c.sync_for_device(off + idx * 8, count * 8);
    }

    fn push_free(&mut self, addr: u64) {
        let next = self.free.ends.map(|(first, _)| first);
        self.write(addr, 0, link(next));
        let last = self.free.ends.map_or(addr, |(_, last)| last);
        self.free = Chain {
            ends: Some((addr, last)),
            count: self.free.count + 1,
        };
    }

    /// Take a free page and zero it. Not yet reachable by the walker.
    fn take_page(&mut self) -> Option<u64> {
        let (addr, last) = self.free.ends?;
        let next = linked(self.read(addr, 0).0);
        self.free = Chain {
            ends: next.map(|n| (n, last)),
            count: self.free.count - 1,
        };
        let (c, off) = self.at_mut(addr);
        c.zero(off, PAGE);
        c.sync_for_device(off, PAGE);
        Some(addr)
    }

    // ---- ranges ----------------------------------------------------------

    fn check_range(&self, va: u64, len: u64) -> Result<u64> {
        for value in [va, len] {
            if value & (GRANULE - 1) != 0 {
                return Err(Invalid::Unaligned { value });
            }
        }
        if len == 0 {
            return Err(Invalid::Unaligned { value: 0 });
        }
        match va.checked_add(len) {
            Some(end) if (end - 1) >> self.geo.ias() == 0 => Ok(end),
            _ => Err(Invalid::OutOfRange { addr: va }),
        }
    }

    /// How many free table pages mapping `backing` at `va` takes, exactly.
    /// Fails when [`map`](Self::map) would refuse the range or its backing,
    /// so with that many pages free the map succeeds.
    pub fn tables_needed(
        &self,
        va: u64,
        backing: impl Iterator<Item = Extent> + Clone,
    ) -> Result<u32> {
        let mut len = 0u64;
        for e in backing.clone() {
            for value in [e.pa, e.len] {
                if value & (GRANULE - 1) != 0 {
                    return Err(Invalid::Unaligned { value });
                }
            }
            let inside = e.len > 0
                && e.pa
                    .checked_add(e.len)
                    .is_some_and(|end| (end - 1) >> self.layout.oas == 0);
            len = match len.checked_add(e.len) {
                Some(l) if inside => l,
                _ => return Err(Invalid::OutOfRange { addr: e.pa }),
            };
        }
        self.check_range(va, len)?;
        let mut plan = Plan {
            last: [None; ARM_LPAE_MAX_LEVELS as usize],
            need: 0,
        };
        let mut at = va;
        for e in backing {
            let delta = e.pa.wrapping_sub(at);
            let start = self.geo.start_level();
            self.plan_level(Some(self.root), start, at, at + e.len, delta, &mut plan)?;
            at += e.len;
        }
        Ok(plan.need)
    }

    /// [`map_level`](Self::map_level) without the writes: check that
    /// `va..end` is unmapped under `table` (`None` when that table does not
    /// exist yet) and count the tables the map will add.
    fn plan_level(
        &self,
        table: Option<u64>,
        level: u8,
        va: u64,
        end: u64,
        delta: u64,
        plan: &mut Plan,
    ) -> Result<()> {
        if level == LAST {
            let Some(table) = table else { return Ok(()) };
            let first = self.geo.lvl_idx(va, LAST);
            let count = ((end - va) / GRANULE) as usize;
            return match (first..first + count).find(|&i| self.read(table, i).is_leaf(LAST)) {
                Some(i) => Err(Invalid::Mapped {
                    va: va + (i - first) as u64 * GRANULE,
                }),
                None => Ok(()),
            };
        }
        for (at, stop) in spans(va, end, level) {
            let entry = match table {
                Some(t) => self.read(t, self.geo.lvl_idx(at, level)),
                None => Pte::EMPTY,
            };
            if entry.is_table(level) {
                self.plan_level(Some(entry.addr()), level + 1, at, stop, delta, plan)?;
            } else if entry.is_leaf(level) {
                return Err(Invalid::Mapped { va: at });
            } else if !self.block_fits(level, at, stop, delta) {
                // Addresses ascend, so a table shared with an earlier
                // extent is always the last one planned at its level.
                let region = at & !(block_size(level) - 1);
                if plan.last[level as usize] != Some(region) {
                    plan.last[level as usize] = Some(region);
                    plan.need += 1;
                }
                self.plan_level(None, level + 1, at, stop, delta, plan)?;
            }
        }
        Ok(())
    }

    /// Can one block entry at `level` map `at..stop`?
    fn block_fits(&self, level: u8, at: u64, stop: u64, delta: u64) -> bool {
        let size = block_size(level);
        level > 0
            && self.layout.leaves.contains(size)
            && stop - at == size
            && at.wrapping_add(delta) & (size - 1) == 0
    }

    /// The smallest range around `va..va + len` that cuts no block, as
    /// `(va, len)`. A caller that must unmap part of a block unmaps this
    /// and maps the remainder again, with the hardware held off for the
    /// whole exchange.
    pub fn widen(&self, va: u64, len: u64) -> Result<(u64, u64)> {
        let end = self.check_range(va, len)?;
        let low = self
            .leaf(va)
            .map_or(va, |(_, level)| va & !(block_size(level) - 1));
        let high = self.leaf(end - 1).map_or(end, |(_, level)| {
            ((end - 1) & !(block_size(level) - 1)) + block_size(level)
        });
        Ok((low, high - low))
    }

    // ---- map -------------------------------------------------------------

    /// Map the extents of `backing`, in order, from `va` with `attrs` in
    /// every leaf. Refused with nothing changed when any part of the range
    /// is mapped, an extent is unsuitable, or
    /// [`tables_needed`](Self::tables_needed) exceeds the free pages.
    pub fn map<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        va: u64,
        backing: impl Iterator<Item = Extent> + Clone,
        attrs: u64,
    ) -> Result<()> {
        let bits = attrs & (ARM_LPAE_PTE_ADDR_MASK | ARM_LPAE_PTE_TYPE_MASK);
        if bits != 0 {
            return Err(Invalid::Attributes { bits });
        }
        let need = self.tables_needed(va, backing.clone())?;
        if need > self.free.count {
            return Err(Invalid::TablePages {
                short: need - self.free.count,
            });
        }
        // Nothing below can fail.
        let mut at = va;
        for e in backing {
            self.map_level(
                b,
                self.root,
                self.geo.start_level(),
                at,
                at + e.len,
                e.pa.wrapping_sub(at),
                attrs,
            );
            at += e.len;
        }
        b.fence(Fence::DmaWrite);
        Ok(())
    }

    /// Map `va..end` under `table`. `delta` is physical minus virtual.
    #[allow(clippy::too_many_arguments)]
    fn map_level<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        table: u64,
        level: u8,
        va: u64,
        end: u64,
        delta: u64,
        attrs: u64,
    ) {
        if level == LAST {
            let first = Pte::leaf(va.wrapping_add(delta), attrs, LAST).0;
            let count = ((end - va) / GRANULE) as usize;
            self.fill(table, self.geo.lvl_idx(va, LAST), count, first, GRANULE);
            return;
        }
        for (at, stop) in spans(va, end, level) {
            let idx = self.geo.lvl_idx(at, level);
            let entry = self.read(table, idx);
            let pa = at.wrapping_add(delta);
            if entry.is_table(level) {
                self.map_level(b, entry.addr(), level + 1, at, stop, delta, attrs);
            } else if self.block_fits(level, at, stop, delta) {
                self.write(table, idx, Pte::leaf(pa, attrs, level).0);
            } else {
                let page = self.take_page().expect("counted by tables_needed");
                self.map_level(b, page, level + 1, at, stop, delta, attrs);
                // The subtree is complete before it can be reached.
                b.fence(Fence::DmaWrite);
                self.write(table, idx, Pte::table(page).0 | self.layout.table_attrs);
            }
        }
    }

    // ---- unmap -----------------------------------------------------------

    /// Unmap whatever `va..va + len` maps. `None` when it mapped nothing
    /// and held no tables. Refused with nothing changed when an end of the
    /// range falls inside a block.
    pub fn unmap<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        va: u64,
        len: u64,
    ) -> Result<Option<Flush>> {
        let end = self.check_range(va, len)?;
        let (low, wide) = self.widen(va, len)?;
        if low != va {
            return Err(Invalid::PartialBlock { va: low });
        }
        if wide != len {
            let (_, level) = self.leaf(end - 1).expect("widened by a leaf");
            return Err(Invalid::PartialBlock {
                va: (end - 1) & !(block_size(level) - 1),
            });
        }
        let mut seen = Seen {
            stale: Chain::EMPTY,
            leaf: None,
            uniform: true,
        };
        self.unmap_level(self.root, self.geo.start_level(), va, end, &mut seen);
        if seen.stale.count == 0 && seen.leaf.is_none() {
            return Ok(None);
        }
        b.fence(Fence::DmaWrite);
        self.stale += seen.stale.count;
        Ok(Some(Flush {
            request: Request {
                asid: self.layout.asid,
                iova: va,
                size: len,
                leaf_size: seen.leaf.unwrap_or(GRANULE),
                leaf: seen.stale.count == 0,
                uniform: seen.uniform && seen.leaf.is_some(),
            },
            stale: seen.stale,
        }))
    }

    fn unmap_level(&mut self, table: u64, level: u8, va: u64, end: u64, seen: &mut Seen) {
        if level == LAST {
            let idx = self.geo.lvl_idx(va, LAST);
            let count = ((end - va) / GRANULE) as usize;
            if (idx..idx + count).any(|i| self.read(table, i).is_leaf(LAST)) {
                seen.leaf(GRANULE);
            }
            self.fill(table, idx, count, 0, 0);
            return;
        }
        let size = block_size(level);
        for (at, stop) in spans(va, end, level) {
            let idx = self.geo.lvl_idx(at, level);
            let entry = self.read(table, idx);
            if entry.is_leaf(level) {
                seen.leaf(size);
                self.write(table, idx, 0);
            } else if entry.is_table(level) {
                if stop - at == size {
                    self.write(table, idx, 0);
                    self.retire(entry.addr(), level + 1, seen);
                } else {
                    self.unmap_level(entry.addr(), level + 1, at, stop, seen);
                }
            }
        }
    }

    /// Chain an unlinked table, and every table below it, onto `seen`.
    fn retire(&mut self, table: u64, level: u8, seen: &mut Seen) {
        for i in 0..PTES_PER_TABLE {
            let entry = self.read(table, i);
            if entry.is_leaf(level) {
                seen.leaf(block_size(level));
            } else if entry.is_table(level) {
                self.retire(entry.addr(), level + 1, seen);
            }
        }
        // Entry 0 has been read. The other entries keep their old contents:
        // a walk already past the parent must still see what it would have.
        let next = seen.stale.ends.map(|(first, _)| first);
        self.write(table, 0, link(next));
        let last = seen.stale.ends.map_or(table, |(_, last)| last);
        seen.stale = Chain {
            ends: Some((table, last)),
            count: seen.stale.count + 1,
        };
    }

    /// `flush` has completed on every unit that walks this tree: its pages
    /// are free again.
    // By value: handing the same pages back twice would loop the chain.
    #[allow(clippy::needless_pass_by_value)]
    pub fn flushed(&mut self, flush: Flush) {
        let Some((first, last)) = flush.stale.ends else {
            return;
        };
        if self.locate(first).is_none() || self.locate(last).is_none() {
            debug_assert!(false, "a flush returned to the wrong tree");
            return;
        }
        let next = self.free.ends.map(|(f, _)| f);
        self.write(last, 0, link(next));
        self.free = Chain {
            ends: Some((first, self.free.ends.map_or(last, |(_, l)| l))),
            count: self.free.count + flush.stale.count,
        };
        self.stale = self.stale.saturating_sub(flush.stale.count);
    }

    // ---- lookup ----------------------------------------------------------

    /// The leaf that maps `va` and its level.
    fn leaf(&self, va: u64) -> Option<(Pte, u8)> {
        if !self.geo.covers(va) {
            return None;
        }
        let mut table = self.root;
        for level in self.geo.start_level()..=LAST {
            let entry = self.read(table, self.geo.lvl_idx(va, level));
            if entry.is_leaf(level) {
                return Some((entry, level));
            }
            if !entry.is_table(level) {
                return None;
            }
            table = entry.addr();
        }
        None
    }

    /// What `va` translates to: the physical address, the leaf entry and
    /// the leaf's size.
    #[must_use]
    pub fn translate(&self, va: u64) -> Option<(u64, Pte, u64)> {
        let (entry, level) = self.leaf(va)?;
        let size = block_size(level);
        let base = entry.addr() & !(size - 1);
        Some((base | (va & (size - 1)), entry, size))
    }
}

/// Tables a map will add, and the region of the last one at each level.
struct Plan {
    last: [Option<u64>; ARM_LPAE_MAX_LEVELS as usize],
    need: u32,
}

/// What an unmap met on the way.
struct Seen {
    stale: Chain,
    leaf: Option<u64>,
    uniform: bool,
}

impl Seen {
    fn leaf(&mut self, size: u64) {
        match self.leaf {
            None => self.leaf = Some(size),
            Some(s) if s != size => {
                self.uniform = false;
                self.leaf = Some(s.min(size));
            }
            Some(_) => {}
        }
    }
}

/// `va..end` cut at the boundaries of `level`'s entries.
pub(super) fn spans(va: u64, end: u64, level: u8) -> impl Iterator<Item = (u64, u64)> {
    let size = block_size(level);
    let mut at = va;
    core::iter::from_fn(move || {
        if at >= end {
            return None;
        }
        let start = at;
        // Below 1 << 48 plus one entry of at most 1 << 39: no overflow.
        at = ((at & !(size - 1)) + size).min(end);
        Some((start, at))
    })
}
