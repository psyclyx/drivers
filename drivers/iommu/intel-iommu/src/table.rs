//! The root table and its context tables, in one caller-provided buffer
//! (Linux `iommu_alloc_root_entry()`, `iommu_context_addr()`,
//! `domain_context_mapping_one()`, `context_setup_pass_through()`,
//! `domain_context_clear_one()`).
//!
//! Page 0 of the buffer is the root table (256 root entries, one per bus);
//! every further page is a context table handed to a bus the first time a
//! device on it is attached. Attaching a requester writes its context
//! entry; detaching clears its present bit. Both return the [`Flush`] the
//! change owes, which the caller applies through the controller or the
//! invalidation queue.

use hw::{Barrier, BusAddr, DmaBuffer, Fence};

use crate::ctrl::Unit;
use crate::error::{Invalid, Result, Unsupported};
use crate::wire::caps::{SourceId, VTD_PAGE_SIZE};
use crate::wire::entry::{ContextEntry, ENTRY_SIZE, RootEntry, TranslationType};
use crate::wire::inv::Flush;

const PAGE: usize = VTD_PAGE_SIZE as usize;
/// Most pages a root table uses: the root plus one context table per bus.
pub const MAX_PAGES: usize = 1 + 256;

/// A legacy-mode root table with its context tables.
#[derive(Debug)]
pub struct RootTable<D> {
    buf: D,
    pages: u32,
    /// Context tables handed out (pages `1..=used`).
    used: u32,
}

impl<D: DmaBuffer> RootTable<D> {
    /// Take `buf` (4 KiB aligned, at least two pages: the root table and
    /// one context table; at most 257 are used) and clear the root table.
    pub fn new(mut buf: D) -> Result<Self> {
        if !buf.bus_addr().is_aligned(VTD_PAGE_SIZE) {
            return Err(Invalid::BufferMisaligned {
                align: VTD_PAGE_SIZE,
            }
            .into());
        }
        if buf.len() < 2 * PAGE {
            return Err(Invalid::BufferTooSmall {
                need: 2 * PAGE,
                have: buf.len(),
            }
            .into());
        }
        let pages = (buf.len() / PAGE).min(MAX_PAGES) as u32;
        buf.zero(0, PAGE);
        buf.sync_for_device(0, PAGE);
        Ok(Self {
            buf,
            pages,
            used: 0,
        })
    }

    /// Bus address of the root table (what `RTADDR` takes).
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// Context tables in use and the most the buffer holds.
    #[must_use]
    pub const fn context_tables(&self) -> (u32, u32) {
        (self.used, self.pages - 1)
    }
    /// Give the buffer back. The unit must no longer use it (translation
    /// off, or another root table programmed).
    pub fn into_buffer(self) -> D {
        self.buf
    }

    fn read_entry(&self, off: usize) -> (u64, u64) {
        self.buf.sync_for_cpu(off, ENTRY_SIZE);
        (self.buf.read_u64_le(off), self.buf.read_u64_le(off + 8))
    }

    /// The root entry of `bus`.
    #[must_use]
    pub fn root_entry(&self, bus: u8) -> RootEntry {
        let (lo, hi) = self.read_entry(usize::from(bus) * ENTRY_SIZE);
        RootEntry { lo, hi }
    }

    /// Byte offset of `sid`'s context entry, if its bus has a context table.
    fn context_offset(&self, sid: SourceId) -> Result<Option<usize>> {
        let root = self.root_entry(sid.bus());
        if !root.is_present() {
            return Ok(None);
        }
        let ctp = root.context_table().0;
        let base = self.buf.bus_addr().0;
        let page = ctp.wrapping_sub(base) / VTD_PAGE_SIZE;
        if ctp < base || page == 0 || page > u64::from(self.used) {
            return Err(Invalid::TablePointer { addr: ctp }.into());
        }
        Ok(Some(
            page as usize * PAGE + usize::from(sid.devfn()) * ENTRY_SIZE,
        ))
    }

    /// `sid`'s context entry (zero if its bus has no context table).
    pub fn entry(&self, sid: SourceId) -> Result<ContextEntry> {
        Ok(match self.context_offset(sid)? {
            Some(off) => {
                let (lo, hi) = self.read_entry(off);
                ContextEntry { lo, hi }
            }
            None => ContextEntry::default(),
        })
    }

    /// Linux `iommu_context_addr(.., alloc = 1)`: find or create the
    /// context table of `sid`'s bus. A new table is cleared and published
    /// before the root entry that points at it.
    fn context_offset_alloc<B: Barrier + ?Sized>(&mut self, b: &B, sid: SourceId) -> Result<usize> {
        if let Some(off) = self.context_offset(sid)? {
            return Ok(off);
        }
        if self.used + 1 >= self.pages {
            return Err(Invalid::OutOfContextTables { bus: sid.bus() }.into());
        }
        self.used += 1;
        let page = self.used as usize * PAGE;
        self.buf.zero(page, PAGE);
        self.buf.sync_for_device(page, PAGE);
        b.fence(Fence::DmaWrite);
        let root = RootEntry::present(self.buf.bus_addr_at(page));
        let off = usize::from(sid.bus()) * ENTRY_SIZE;
        self.buf.write_u64_le(off + 8, root.hi);
        self.buf.write_u64_le(off, root.lo);
        self.buf.sync_for_device(off, ENTRY_SIZE);
        Ok(page + usize::from(sid.devfn()) * ENTRY_SIZE)
    }

    /// Write `entry` (present) for `sid` (Linux
    /// `domain_context_mapping_one()` / `context_setup_pass_through()`):
    /// the upper quadword and the lower without `P`, a
    /// [`Fence::DmaWrite`], then `P` (`context_set_present()`'s
    /// `dma_wmb()`). Returns what the change owes
    /// ([`Flush::context_present`]).
    ///
    /// Fails if `sid` already has a present entry (detach it first), if
    /// the entry's domain id is beyond the unit's, or if it is a
    /// pass-through entry and the unit lacks `ECAP.PT`.
    pub fn attach<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        unit: &Unit,
        sid: SourceId,
        entry: ContextEntry,
    ) -> Result<Flush> {
        if !entry.is_present() {
            return Err(Invalid::NotPresent.into());
        }
        let did = entry.domain_id();
        if u32::from(did) >= unit.caps.num_domains() {
            return Err(Invalid::DomainId {
                did,
                max: unit.caps.num_domains(),
            }
            .into());
        }
        if entry.translation_type() == TranslationType::PassThrough && !unit.caps.pass_through() {
            return Err(Unsupported::PassThrough.into());
        }
        let off = self.context_offset_alloc(b, sid)?;
        let (lo, _) = self.read_entry(off);
        if lo & 1 != 0 {
            return Err(Invalid::Attached { sid: sid.0 }.into());
        }
        self.buf.write_u64_le(off + 8, entry.hi);
        self.buf.write_u64_le(off, entry.lo & !1);
        self.buf.sync_for_device(off, ENTRY_SIZE);
        b.fence(Fence::DmaWrite);
        self.buf.write_u64_le(off, entry.lo);
        self.buf.sync_for_device(off, 8);
        Ok(Flush::context_present(&unit.caps, did, sid, unit.rwbf))
    }

    /// Clear `sid`'s present bit (Linux `domain_context_clear_one()`:
    /// `context_clear_present()`). Returns what the change owes
    /// ([`Flush::context_cleared`]: the device's context-cache entry and
    /// its domain's IOTLB); [`Flush::NONE`] if nothing was attached. Once
    /// the flush is applied the unit blocks `sid`'s DMA.
    pub fn detach(&mut self, sid: SourceId) -> Result<Flush> {
        let Some(off) = self.context_offset(sid)? else {
            return Ok(Flush::NONE);
        };
        let (lo, hi) = self.read_entry(off);
        let entry = ContextEntry { lo, hi };
        if !entry.is_present() {
            return Ok(Flush::NONE);
        }
        self.buf.write_u64_le(off, entry.without_present().lo);
        self.buf.sync_for_device(off, 8);
        Ok(Flush::context_cleared(entry.domain_id(), sid))
    }
}
