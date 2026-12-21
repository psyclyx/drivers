//! A checked SMEM payload. Offsets include neither the item header nor
//! any data padding. The firmware never moves live items.
use crate::{Error, Invalid, Result};
pub use hw::dma::View;
use hw::{BusAddr, DmaBuffer};
/// A payload descriptor valid during one SMEM generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Item {
    pub(crate) base: BusAddr,
    pub(crate) start: u32,
    pub(crate) length: u32,
    pub(crate) cached: bool,
}
impl Item {
    /// Byte offset within the SMEM mapping.
    pub const fn offset(self) -> usize {
        self.start as usize
    }
    /// Unpadded payload length. The legacy v11 global heap includes padding.
    pub const fn len(self) -> usize {
        self.length as usize
    }
    /// True for a zero-sized record.
    pub const fn is_empty(self) -> bool {
        self.length == 0
    }
    /// Whether this is in the cache-line-aligned reverse-growing region.
    pub const fn cached(self) -> bool {
        self.cached
    }
    /// Device address. A platform with an IOMMU supplies its own translation
    /// if a service needs a physical address.
    pub fn bus_addr(self) -> BusAddr {
        self.base.offset(self.offset() as u64)
    }
    /// Reject descriptors from a different mapping.
    pub fn valid_for(self, mem: &(impl DmaBuffer + ?Sized)) -> bool {
        self.base == mem.bus_addr()
            && self.offset() <= mem.len()
            && self.len() <= mem.len() - self.offset()
    }
    /// Overlap check for clients that need multiple disjoint items.
    pub fn overlaps(self, other: Self) -> bool {
        self.base == other.base
            && self.offset() < other.offset() + other.len()
            && other.offset() < self.offset() + self.len()
    }
    /// Borrow a payload as a buffer at offset zero.
    pub fn view<B: DmaBuffer + ?Sized>(self, mem: &mut B) -> Result<View<'_, B>> {
        if !self.valid_for(mem) {
            return Err(Error::Invalid(Invalid::Mapping));
        }
        View::new(mem, self.offset(), self.len()).ok_or(Error::Invalid(Invalid::Mapping))
    }
}
