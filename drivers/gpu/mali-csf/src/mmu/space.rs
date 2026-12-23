//! [`Space`]: one address space, owned by the caller.

use super::encode::Attributes;
use crate::chip::Chip;
use crate::error::{Error, Invalid, Result};
use gpu::Fault;
use hw::{Barrier, DmaBuffer};
use iommu::PageSizes;
use iommu::arm::tree::{Extent, Flush, Layout, Tree};

/// Access flag. The vendor sets it on table entries too, and the walker
/// ignores it there. linux: kbase `entry_set_pte()`
const TABLE_ATTRS: u64 = 1 << 10;

/// Page tables and what is known about them. Whether a hardware slot
/// currently points here is the `Mmu`'s business.
///
/// `D` holds table pages, in up to `C` chunks.
#[derive(Debug)]
pub struct Space<D, const C: usize> {
    pub(super) tree: Tree<D, C>,
    id: u64,
    /// What the last unmap owes. Its table pages come back once the
    /// hardware edit has run to its end.
    pub(super) owed: Option<Flush>,
    fault: Option<Fault>,
    /// Did any of this ever reach the hardware since it was last released?
    used: bool,
}

/// What a group needs to know about its space.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct SpaceKey {
    pub(crate) id: u64,
    pub(crate) root: u64,
}

impl<D: DmaBuffer, const C: usize> Space<D, C> {
    /// Leaves are 4 KiB. The vendor kernel refuses larger ones on this chip.
    /// kbase: b/407731257, `gpu_pixel_late_init()`
    pub(super) fn new(chunk: D, id: u64, chip: &Chip) -> core::result::Result<Self, (Error, D)> {
        let layout = Layout {
            ias: chip.va_bits,
            oas: chip.pa_bits,
            leaves: PageSizes::SZ_4K,
            table_attrs: TABLE_ATTRS,
            // The hardware names spaces by slot, never by this.
            asid: 0,
        };
        match Tree::new(chunk, layout) {
            Ok(tree) => Ok(Self {
                tree,
                id,
                owed: None,
                fault: None,
                used: false,
            }),
            Err((e, d)) => Err((Invalid::Table(e).into(), d)),
        }
    }

    /// What a group needs. From here on hardware may use the tables.
    pub(crate) const fn key(&mut self) -> SpaceKey {
        self.used = true;
        SpaceKey {
            id: self.id,
            root: self.tree.root(),
        }
    }
    /// The identity, as faults report it. Never reused.
    #[must_use]
    pub const fn id(&self) -> u64 {
        self.id
    }
    /// The fault that ended this space.
    #[must_use]
    pub const fn fault(&self) -> Option<&Fault> {
        self.fault.as_ref()
    }
    /// Record the fault that ended a group in this space, if its scope is
    /// [`gpu::Scope::Space`]. New groups are refused from then on. The first
    /// fault is kept.
    pub const fn fail(&mut self, fault: Fault) {
        if self.fault.is_none() {
            self.fault = Some(fault);
        }
    }

    /// Donate table pages. An unsuitable chunk comes back.
    pub fn give(&mut self, chunk: D) -> core::result::Result<(), D> {
        self.tree.give(chunk)
    }
    /// Table pages that mapping `backing` at `va` would take.
    pub fn tables_needed(
        &self,
        va: u64,
        backing: impl Iterator<Item = Extent> + Clone,
    ) -> Result<u32> {
        Ok(self
            .tree
            .tables_needed(va, backing)
            .map_err(Invalid::Table)?)
    }
    /// Table pages ready for use.
    #[must_use]
    pub const fn free_tables(&self) -> u32 {
        self.tree.free_pages()
    }

    /// Fill in entries for a range that is unmapped.
    pub(super) fn write<B: Barrier>(
        &mut self,
        b: &B,
        va: u64,
        backing: impl Iterator<Item = Extent> + Clone,
        attributes: Attributes,
    ) -> Result<()> {
        let bits = attributes.encode().ok_or(Invalid::Attributes)?;
        Ok(self
            .tree
            .map(b, va, backing, bits)
            .map_err(Invalid::Table)?)
    }

    /// No slot points here, and no group will bring it back.
    pub(super) fn released(&mut self) {
        self.settle();
        self.used = false;
    }

    /// Every hardware edit has run to its end: nothing walks the old tables.
    pub(super) fn settle(&mut self) {
        if let Some(flush) = self.owed.take() {
            self.tree.flushed(flush);
        }
    }

    /// The same for the firmware's space, whose slot died with the reset.
    pub(crate) fn dismantle(self) -> [Option<D>; C] {
        self.tree.into_chunks()
    }
    /// Give the table pages back. Refused, with the space returned, until it
    /// has been released: the hardware could still be walking them.
    #[allow(clippy::result_large_err)]
    pub fn into_chunks(self) -> core::result::Result<[Option<D>; C], Self> {
        if self.used {
            return Err(self);
        }
        Ok(self.tree.into_chunks())
    }
}
