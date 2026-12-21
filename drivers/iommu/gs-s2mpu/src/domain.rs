//! Protection table ownership. linux: __set_fmpt_range and
//! __set_smpt_range. A coarse descriptor expands into a caller page
//! only for a partial update. Population counts allow recompression
//! without rescanning the full secondary table.
use crate::{
    Error, Granule, Invalid, Permission, Result,
    wire::{self, Entry, REGION, WRITABLE, slot},
};
use hw::{Barrier, DmaBuffer, Fence};
use iommu::Prot;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Key {
    pub id: u64,
    pub seq: u64,
}
/// One prepared update. Apply to every unit using this domain before
/// releasing the affected memory or making another change.
#[derive(Debug)]
#[must_use = "complete the invalidations before releasing the affected memory"]
pub struct Flush {
    pub(crate) key: Key,
    pub(crate) image: [Entry; WRITABLE],
    pub(crate) changed: u64,
    pub(crate) first: u64,
    pub(crate) last: u64,
}
impl Flush {
    /// Inclusive physical byte interval.
    #[must_use]
    pub const fn range(&self) -> (u64, u64) {
        (self.first, self.last)
    }
    /// Bit per physical gigabyte whose first-level entry changed.
    #[must_use]
    pub const fn changed(&self) -> u64 {
        self.changed
    }
}
#[derive(Debug, Clone, Copy)]
struct Meta {
    uniform: Option<Permission>,
    counts: [u32; 4],
}
impl Meta {
    const fn coarse(g: Granule, p: Permission) -> Self {
        let mut counts = [0; 4];
        counts[p as usize] = g.count();
        Self {
            uniform: Some(p),
            counts,
        }
    }
    fn update(&mut self, word: u32, mask: u32, g: Granule, perm: Permission) {
        for i in 0..4 {
            let value = word ^ Permission::from_bits(i).word(g);
            // Nonzero nibble -> set bit zero of this lane.
            let mismatch = (value | (value >> 1) | (value >> 2) | (value >> 3)) & 0x1111_1111;
            let matches = (!mismatch & 0x1111_1111 & mask).count_ones();
            self.counts[i as usize] -= matches;
        }
        self.counts[perm as usize] += mask.count_ones() / 4;
    }
}
#[derive(Debug, Clone, Copy)]
struct Span {
    gb: u8,
    slot: usize,
    first: u32,
    end: u32,
}
fn spans(start: u64, last: u64, g: Granule) -> impl Iterator<Item = Span> {
    ((start >> 30) as u8..=(last >> 30) as u8).filter_map(move |gb| {
        let base = u64::from(gb) * REGION;
        let first = (start.saturating_sub(base) / g.bytes()) as u32;
        let end = ((last + 1 - base).min(REGION) / g.bytes()) as u32;
        Some(Span {
            gb,
            slot: slot(gb)?,
            first,
            end,
        })
    })
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Change {
    Map,
    Unmap,
    Replace,
}

/// One identity domain, initially denying every access. Give one
/// second-level table to each region needing finer-grained grants.
#[derive(Debug)]
pub struct Domain<D> {
    key: Key,
    granule: Granule,
    meta: [Meta; WRITABLE],
    pages: [Option<D>; WRITABLE],
    pending: bool,
}
impl<D: DmaBuffer> Domain<D> {
    /// Choose an ID unique among domains that may share hardware.
    pub fn new(id: u64, granule: Granule) -> Self {
        Self {
            key: Key { id, seq: 0 },
            granule,
            meta: [Meta::coarse(granule, Permission::None); WRITABLE],
            pages: core::array::from_fn(|_| None),
            pending: false,
        }
    }
    /// Install a secondary table. The backing buffer must be
    /// aligned to its full table size and distinct from every other table.
    pub fn give(&mut self, gb: u8, page: D) -> core::result::Result<(), D> {
        let Some(i) = slot(gb) else {
            return Err(page);
        };
        let bytes = self.granule.table_bytes();
        let addr = page.bus_addr().0;
        if self.pages[i].is_some()
            || self.pending
            || page.len() < bytes
            || !page.bus_addr().is_aligned(bytes as u64)
            || addr > wire::LIMIT - bytes as u64
            || self
                .pages
                .iter()
                .flatten()
                .any(|d| addr.abs_diff(d.bus_addr().0) < bytes as u64)
        {
            return Err(page);
        }
        self.pages[i] = Some(page);
        Ok(())
    }
    /// Recover pages after detaching or blocking every device.
    pub fn into_buffers(self) -> [Option<D>; WRITABLE] {
        self.pages
    }
    /// Domain granule.
    #[must_use]
    pub const fn granule(&self) -> Granule {
        self.granule
    }
    /// An update awaits synchronization.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.pending
    }
    pub(crate) const fn key(&self) -> Key {
        self.key
    }
    pub(crate) fn descriptor(&self, i: usize) -> Entry {
        match self.meta[i].uniform {
            Some(p) => Entry {
                address: 0,
                attr: p.coarse(),
            },
            None => Entry {
                address: (self.pages[i]
                    .as_ref()
                    .expect("fine region has a table")
                    .bus_addr()
                    .0
                    >> 4) as u32,
                attr: self.granule.link(),
            },
        }
    }
    /// Inspect the desired permission, including unsynchronized changes.
    #[inline]
    #[must_use]
    pub fn permission(&self, pa: u64) -> Permission {
        if pa >= wire::LIMIT {
            return Permission::None;
        }
        let Some(i) = slot((pa >> 30) as u8) else {
            return Permission::None;
        };
        if let Some(p) = self.meta[i].uniform {
            return p;
        }
        let Some(d) = self.pages[i].as_ref() else {
            return Permission::None;
        };
        let lane = ((pa & (REGION - 1)) / self.granule.bytes()) as u32;
        let at = (lane / 8) as usize * 4;
        d.sync_for_cpu(at, 4);
        wire::extract(d.read_u32_le(at), lane)
    }

    fn preflight(&self, span: Span, change: Change, p: Permission) -> Result<()> {
        let meta = self.meta[span.slot];
        let full = span.first == 0 && span.end == self.granule.count();
        let check = |mapped: bool| match (change, mapped) {
            (Change::Map, true) => Err(Error::Invalid(Invalid::Overlap)),
            (Change::Unmap, false) => Err(Error::Invalid(Invalid::Missing)),
            _ => Ok(()),
        };
        if let Some(old) = meta.uniform {
            check(old != Permission::None)?;
            if old != p && !full && self.pages[span.slot].is_none() {
                return Err(Invalid::Table(span.gb).into());
            }
            return Ok(());
        }
        if change == Change::Replace {
            return Ok(());
        }
        if full {
            if change == Change::Map {
                return Err(Invalid::Overlap.into());
            }
            return check(meta.counts[0] == 0);
        }
        if change == Change::Unmap && meta.counts[0] == 0 {
            return Ok(());
        }
        let d = self.pages[span.slot]
            .as_ref()
            .ok_or(Error::Invalid(Invalid::Table(span.gb)))?;
        let first = span.first / 8;
        let end = span.end.div_ceil(8);
        d.sync_for_cpu(first as usize * 4, (end - first) as usize * 4);
        for word in first..end {
            let raw = d.read_u32_le(word as usize * 4);
            let mask = wire::lanes(word, span.first, span.end) & 0x4444_4444;
            let live = (raw | (raw >> 1)) & mask;
            match change {
                Change::Map if live != 0 => return Err(Invalid::Overlap.into()),
                Change::Unmap if live != mask => return Err(Invalid::Missing.into()),
                _ => {}
            }
        }
        Ok(())
    }
    fn apply(&mut self, span: Span, p: Permission) {
        let g = self.granule;
        let i = span.slot;
        let meta = &mut self.meta[i];
        if meta.uniform == Some(p) {
            return;
        }
        if span.first == 0 && span.end == g.count() {
            *meta = Meta::coarse(g, p);
            return;
        }
        let d = self.pages[i]
            .as_mut()
            .expect("preflight checked the secondary table");
        let start = span.first / 8;
        let end = span.end.div_ceil(8);
        let previous = meta.uniform.take();
        if let Some(old) = previous {
            // The SMPT was invisible to hardware. Initialize the
            // unmodified lanes before exposing the link.
            let byte = old.word(g) as u8;
            let chunk = [byte; 256];
            for pos in (0..g.table_bytes()).step_by(chunk.len()) {
                d.write_bytes(pos, &chunk);
            }
        } else {
            d.sync_for_cpu(start as usize * 4, (end - start) as usize * 4);
        }
        for word in start..end {
            let off = word as usize * 4;
            let old = previous.map_or_else(|| d.read_u32_le(off), |value| value.word(g));
            let mask = wire::lanes(word, span.first, span.end);
            let new = old & !mask | p.word(g) & mask;
            if old != new {
                meta.update(old, mask, g, p);
                d.write_u32_le(off, new);
            }
        }
        if meta.counts[p as usize] == g.count() {
            meta.uniform = Some(p);
        }
        if previous.is_some() {
            d.sync_for_device(0, g.table_bytes());
        } else {
            d.sync_for_device(start as usize * 4, (end - start) as usize * 4);
        }
    }
    fn edit(&mut self, start: u64, len: u64, p: Permission, change: Change) -> Result<Flush> {
        if self.pending {
            return Err(Invalid::Pending.into());
        }
        let last = wire::last(start, len, self.granule)?;
        for span in spans(start, last, self.granule) {
            self.preflight(span, change, p)?;
        }
        self.key.seq = self.key.seq.wrapping_add(1);
        let mut flush = Flush {
            key: self.key,
            image: [Entry::DENY; WRITABLE],
            changed: 0,
            first: start,
            last,
        };
        for span in spans(start, last, self.granule) {
            let before = self.descriptor(span.slot);
            self.apply(span, p);
            let after = self.descriptor(span.slot);
            if before != after {
                flush.image[span.slot] = after;
                flush.changed |= 1 << span.gb;
            }
        }
        self.pending = true;
        Ok(flush)
    }
    /// Replace permissions across mapped or unmapped memory. The caller
    /// must apply the token on every attached unit and wait for success.
    pub fn protect(&mut self, start: u64, len: u64, p: Permission) -> Result<Flush> {
        self.edit(start, len, p, Change::Replace)
    }
    /// Mark this update globally visible after all barriers complete.
    #[allow(clippy::needless_pass_by_value)] // Retire the update token.
    pub fn complete(&mut self, flush: Flush) -> Result<()> {
        if !self.pending || self.key != flush.key {
            return Err(Invalid::Stale.into());
        }
        self.pending = false;
        Ok(())
    }
}
impl<D: DmaBuffer> iommu::Domain for Domain<D> {
    type Error = Error;
    type Flush = Flush;
    fn page_sizes(&self) -> iommu::PageSizes {
        iommu::PageSizes(self.granule.bytes() | REGION)
    }
    fn iova_bits(&self) -> u8 {
        36
    }
    fn map<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        iova: u64,
        pa: u64,
        len: u64,
        prot: Prot,
    ) -> Result<Option<Flush>> {
        if iova != pa {
            return Err(Invalid::Identity.into());
        }
        let p = Permission::from_prot(prot);
        if p == Permission::None {
            return Err(Invalid::Access.into());
        }
        let flush = self.edit(pa, len, p, Change::Map)?;
        b.fence(Fence::DmaWrite);
        Ok(Some(flush))
    }
    fn unmap(&mut self, iova: u64, len: u64) -> Result<Flush> {
        self.edit(iova, len, Permission::None, Change::Unmap)
    }
    fn flushed(&mut self, flush: Flush) {
        if self.key == flush.key {
            self.pending = false;
        }
    }
    fn iova_to_phys(&self, iova: u64) -> Option<u64> {
        (self.permission(iova) != Permission::None).then_some(iova)
    }
}
