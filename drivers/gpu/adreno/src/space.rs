//! Address spaces: one page table per process, with the kernel's buffers at
//! the same place in each.
//!
//! The command processor changes the table in the middle of the ring, so
//! the next ring word is fetched through the new one. A table without the
//! kernel's buffers would fault there. [`Space::new`] maps them, and
//! [`Space::map`] and [`Space::unmap`] refuse to touch them.
//!
//! # When an ASID may be used again
//!
//! TLB entries are tagged with the ASID and outlive the table. A second
//! table may take an ASID only after the first was [retired](Space::retire)
//! **and** the invalidation that asks for has completed. While both are
//! alive every space needs its own; [`Queue::submit`](crate::Queue::submit)
//! refuses a clash among the spaces it knows.
use crate::chip::Chip;
use crate::error::table;
use crate::{Error, Feature, Invalid, Queue, Result, Unsupported};
use hw::{Barrier, DmaBuffer};
use iommu::PageSizes;
use iommu::arm::Request;
use iommu::arm::pte::prot_to_pte;
use iommu::arm::tree::{Extent, Flush, Layout, Tree};
use iommu::prot::Prot;

/// Bytes per page.
pub const PAGE: usize = 4096;

/// Where the kernel's buffers are, in every space and in memory.
///
/// Made by [`Queue::globals`](crate::Queue::globals).
#[derive(Debug, Clone, Copy)]
pub struct Globals {
    pub(crate) chip: &'static Chip,
    pub(crate) base: u64,
    pub(crate) parts: [Part; 4],
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Part {
    pub offset: u64,
    pub pa: u64,
    pub len: u64,
    pub prot: Prot,
}

impl Globals {
    /// Bytes set aside in every space, whatever the buffers need.
    pub const SPAN: u64 = 0x4_0000;

    /// Where the vendor puts them.
    pub const VENDOR_BASE: u64 = 0xfc00_0000;

    /// First address.
    #[must_use]
    pub const fn base(&self) -> u64 {
        self.base
    }

    /// Each buffer: its address in every space, where it is, its length and
    /// who may do what there. For an embedder whose page tables are made by
    /// somebody else, a kernel for example. [`Space::new`] does it for the
    /// others.
    pub fn parts(&self) -> impl Iterator<Item = (u64, Extent, Prot)> + use<> {
        let base = self.base;
        self.parts.into_iter().map(move |p| {
            let at = Extent {
                pa: p.pa,
                len: p.len,
            };
            (base + p.offset, at, p.prot)
        })
    }

    /// Does `va..va + len` meet the globals or the on-chip memory? Of the
    /// latter only what the chip decodes: accesses there never reach the
    /// page table.
    fn reserved(&self, va: u64, len: u64) -> bool {
        let meets = |start: u64, size: u64| {
            va < start.saturating_add(size) && start < va.saturating_add(len)
        };
        meets(self.base, Self::SPAN) || meets(self.chip.gmem_base, self.chip.gmem_len.into())
    }

    /// Can the globals be at `base`?
    pub(crate) fn fits(chip: &Chip, base: u64) -> bool {
        base.is_multiple_of(PAGE as u64)
            && base >= chip.gmem_base + u64::from(chip.gmem_len)
            && base
                .checked_add(Self::SPAN)
                .is_some_and(|end| end <= 1 << chip.va_bits)
    }
}

/// An address space as the ring names it. Plain data: it stays valid until
/// the space is retired.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Table {
    /// Root table and ASID, as `TTBR0` wants them.
    pub ttbr0: u64,
    /// The caller's name for the space. The switch puts it in `CONTEXTIDR`,
    /// and the SMMU reports it with a fault.
    pub tag: u32,
}

impl Table {
    /// The ASID.
    #[must_use]
    pub const fn asid(self) -> u16 {
        (self.ttbr0 >> 48) as u16
    }
}

/// An address space whose page table lives in up to `C` donated chunks.
#[derive(Debug)]
pub struct Space<D, const C: usize> {
    tree: Tree<D, C>,
    globals: Globals,
    tag: u32,
}

impl<D: DmaBuffer, const C: usize> Space<D, C> {
    /// An address space that holds only the globals. `chunk` supplies table
    /// pages; five always hold the globals. `asid` and `tag` are
    /// the caller's choice. The SMMU's other banks own ASIDs 2 to 8.
    ///
    /// A refused chunk comes back.
    pub fn new<B: Barrier + ?Sized>(
        b: &B,
        chunk: D,
        globals: &Globals,
        asid: u16,
        tag: u32,
    ) -> core::result::Result<Self, (Error, D)> {
        let chip = globals.chip;
        let (first, last) = chip.bank_asids;
        // `TTBR0` has room for 16 bits; without 16-bit ASIDs in the SMMU
        // only 8 count, and two spaces could share those.
        if asid > 0xff || (first..=last).contains(&asid) {
            return Err((Invalid::Asid(asid).into(), chunk));
        }
        let layout = Layout {
            ias: chip.va_bits,
            oas: chip.pa_bits,
            leaves: PageSizes::SZ_4K
                .with(PageSizes::SZ_2M)
                .with(PageSizes::SZ_1G),
            table_attrs: 0,
            asid,
        };
        let mut tree = Tree::new(chunk, layout).map_err(|(e, d)| (table(e), d))?;
        for (va, at, prot) in globals.parts() {
            let backing = core::iter::once(at);
            if let Err(e) = tree.map(b, va, backing, prot_to_pte(prot)) {
                let chunk = tree.into_chunks().into_iter().flatten().next();
                return Err((table(e), chunk.expect("the first chunk")));
            }
        }
        Ok(Self {
            tree,
            globals: *globals,
            tag,
        })
    }

    /// Donate more table pages.
    pub fn give(&mut self, chunk: D) -> core::result::Result<(), D> {
        self.tree.give(chunk)
    }

    /// The name to submit work under.
    #[must_use]
    pub const fn table(&self) -> Table {
        Table {
            ttbr0: self.tree.root() | (self.tree.layout().asid as u64) << 48,
            tag: self.tag,
        }
    }

    /// The page table, to plan with ([`Tree::tables_needed`]) and to look
    /// up what an address maps to.
    #[must_use]
    pub const fn tree(&self) -> &Tree<D, C> {
        &self.tree
    }

    fn check(&self, va: u64, len: u64) -> Result<()> {
        if self.globals.reserved(va, len) {
            return Err(Invalid::Reserved { va }.into());
        }
        Ok(())
    }

    /// Map `backing` at `va`. Ready for work submitted afterwards; an empty
    /// entry is never cached, so nothing in the TLB has to be invalidated.
    ///
    /// The shader cache is another matter. It is indexed by address, and a
    /// submission in the space that ran last does not empty it. If something
    /// else was mapped at `va` before, the first stream to read there has to
    /// invalidate the cache itself (event `CACHE_INVALIDATE`), or it may see
    /// the old contents. A change of space invalidates it.
    ///
    /// `prot` may have `READ`, `WRITE` and `NOEXEC`.
    pub fn map<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        va: u64,
        backing: impl Iterator<Item = Extent> + Clone,
        prot: Prot,
    ) -> Result<()> {
        if prot.contains(Prot::CACHE) {
            return Err(Unsupported::Feature(Feature::IoCoherency).into());
        }
        if !prot.contains(Prot::READ) || prot.intersects(Prot::PRIV.with(Prot::MMIO)) {
            return Err(Invalid::Protection.into());
        }
        let len = backing.clone().fold(0u64, |n, e| n.saturating_add(e.len));
        self.check(va, len)?;
        self.tree
            .map(b, va, backing, prot_to_pte(prot))
            .map_err(table)
    }

    /// Unmap whatever is in the range. The backing may be reused once the
    /// returned [`Flush`]'s request has been carried out; then hand it to
    /// [`flushed`](Self::flushed).
    ///
    /// Work in flight that still uses the range faults. That is the
    /// caller's to avoid. A finished stream that left data for the range in
    /// the colour or depth cache makes the GPU fault too, at the next change
    /// of space. That is the stream's own mistake.
    pub fn unmap<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        va: u64,
        len: u64,
    ) -> Result<Option<Flush>> {
        self.check(va, len)?;
        self.tree.unmap(b, va, len).map_err(table)
    }

    /// The invalidation is complete: the table pages may be reused too.
    pub fn flushed(&mut self, flush: Flush) {
        self.tree.flushed(flush);
    }

    /// [`unmap`](Self::unmap) and wait for the invalidation. On success the
    /// backing is free. If this fails or is cancelled the backing must be
    /// kept until the space is retired.
    pub async fn release<H, I>(
        &mut self,
        hal: &H,
        smmu: &mut I,
        va: u64,
        len: u64,
    ) -> Result<core::result::Result<(), I::Error>>
    where
        H: hw::Hal + ?Sized,
        I: iommu::Invalidate<Request>,
    {
        let Some(flush) = self.unmap(hal, va, len)? else {
            return Ok(Ok(()));
        };
        if let Err(e) = smmu.invalidate(hal, &flush.request).await {
            return Ok(Err(e));
        }
        self.flushed(flush);
        Ok(Ok(()))
    }

    /// Stop using the space. Refused, and handed back, while the GPU may
    /// still walk it. The GPU stays on the last space it ran until another
    /// takes over, so an idle GPU can hold one too: submit an empty job in
    /// the kernel's space to move it off.
    // The space itself comes back, and there is no box to put it in.
    #[allow(clippy::result_large_err)]
    pub fn retire<Q: DmaBuffer, const N: usize, const S: usize>(
        self,
        queue: &Queue<Q, N, S>,
    ) -> core::result::Result<Retired<D, C>, Self> {
        if queue.holds(self.table()) {
            return Err(self);
        }
        Ok(Retired(self.tree))
    }
}

/// A space the GPU will not enter again, whose translations may still be
/// cached.
#[derive(Debug)]
#[must_use = "carry out the request, then take the memory back"]
pub struct Retired<D, const C: usize>(Tree<D, C>);

impl<D: DmaBuffer, const C: usize> Retired<D, C> {
    /// The invalidation of everything under the space's ASID.
    #[must_use]
    pub const fn request(&self) -> Request {
        let layout = self.0.layout();
        Request {
            asid: layout.asid,
            iova: 0,
            size: 1 << layout.ias,
            leaf_size: PAGE as u64,
            leaf: false,
            uniform: false,
        }
    }

    /// The request is complete. The ASID, the backing and the table memory
    /// are the caller's again.
    #[must_use]
    pub fn flushed(self) -> [Option<D>; C] {
        self.0.into_chunks()
    }
}
