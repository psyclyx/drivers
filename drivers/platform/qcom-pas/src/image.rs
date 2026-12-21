//! Physical memory validation and cache ownership.
use crate::{
    Config, Error, Invalid, Result,
    error::{SCRATCH, WINDOW},
};
use hw::{Barrier, DmaBuffer, Fence};
use mdt::{Metadata, PAGE, Plan, Segment};
use scm::memory::{HLOS, Region, scratch_bytes};

/// Dedicated physical allocations held for the full remote lifetime.
/// Bus addresses must be physical addresses in the monitor's domain.
pub struct Buffers<'a, D> {
    /// Primary carveout, including the optional PAS tail.
    pub image: D,
    /// Page-aligned, uncached contiguous metadata storage.
    pub metadata: D,
    /// Optional 64-byte-aligned VM assignment descriptors.
    pub assignment: Option<D>,
    /// Disjoint fixed-address windows for mixed PIL images.
    pub extra: &'a mut [D],
}
fn region(d: &impl DmaBuffer) -> Region {
    Region {
        base: d.bus_addr().0,
        size: d.len() as u64,
    }
}
pub(crate) fn contains(outer: Region, inner: Region) -> bool {
    outer.base <= inner.base && outer.end().zip(inner.end()).is_some_and(|(a, b)| a >= b)
}
fn disjoint(a: Region, b: Region) -> bool {
    a.end()
        .zip(b.end())
        .is_some_and(|(x, y)| x <= b.base || y <= a.base)
}
impl<D: DmaBuffer> Buffers<'_, D> {
    fn windows(&self) -> impl Iterator<Item = &D> {
        core::iter::once(&self.image)
            .chain(core::iter::once(&self.metadata))
            .chain(self.assignment.iter())
            .chain(self.extra.iter())
    }
    pub(crate) fn valid(&self, vm: Option<u8>) -> Result<()> {
        if !self.metadata.bus_addr().is_aligned(PAGE) {
            return Err(SCRATCH);
        }
        for (i, b) in self.windows().enumerate() {
            let r = region(b);
            if r.end().is_none() || self.windows().take(i).any(|d| !disjoint(r, region(d))) {
                return Err(WINDOW);
            }
        }
        if let Some(id) = vm {
            if id >= 64 || id == HLOS {
                return Err(Error::Invalid(Invalid::Vm));
            }
            let d = self.assignment.as_ref().ok_or(SCRATCH)?;
            let length = scratch_bytes(1 << HLOS, 1, 2).ok_or(SCRATCH)?;
            if !d.bus_addr().is_aligned(64) || d.len() < length {
                return Err(SCRATCH);
            }
        }
        Ok(())
    }
    fn target(&self, s: Segment<'_>) -> Option<(usize, usize)> {
        core::iter::once(&self.image)
            .chain(self.extra.iter())
            .enumerate()
            .find_map(|(i, b)| s.offset(b.bus_addr().0, b.len()).map(|offset| (i, offset)))
    }
    pub(crate) fn validate<'a>(
        &self,
        plan: Plan<'a, '_>,
        cfg: Config,
    ) -> Result<(Region, Metadata<'a>)> {
        let metadata = plan
            .metadata()
            .map_err(|e| Error::Invalid(Invalid::Metadata(e)))?;
        if metadata.size() > self.metadata.len() {
            return Err(SCRATCH);
        }
        let r = Region {
            base: plan.base(),
            size: plan.layout().size(),
        };
        if cfg.vm.is_some() && (!r.base.is_multiple_of(PAGE) || !r.size.is_multiple_of(PAGE)) {
            return Err(WINDOW);
        }
        let total = Region {
            size: r.size.checked_add(cfg.tail).ok_or(WINDOW)?,
            ..r
        };
        if !contains(region(&self.image), total) {
            return Err(WINDOW);
        }
        for s in plan.segments() {
            let (i, _) = self
                .target(*s)
                .ok_or(Error::Invalid(Invalid::Segment(s.index())))?;
            if s.primary() && i != 0 {
                return Err(WINDOW);
            }
            if !s.primary()
                && !disjoint(
                    total,
                    Region {
                        base: s.address(),
                        size: s.size() as u64,
                    },
                )
            {
                return Err(WINDOW);
            }
        }
        Ok((r, metadata))
    }
    pub(crate) fn publish<H: Barrier + ?Sized>(&mut self, h: &H, md: Metadata<'_>) {
        let split = md.header().len();
        self.metadata.write_bytes(0, md.header());
        self.metadata.write_bytes(split, md.hash());
        self.metadata.sync_for_device(0, md.size());
        h.fence(Fence::DmaWrite);
    }
    pub(crate) fn load<H: Barrier + ?Sized>(&mut self, h: &H, plan: Plan<'_, '_>) -> Result<()> {
        for s in plan.segments() {
            let (i, off) = self.target(*s).ok_or(WINDOW)?;
            let target = if i == 0 {
                &mut self.image
            } else {
                &mut self.extra[i - 1]
            };
            if !s.bytes().is_empty() {
                target.write_bytes(off, s.bytes());
            }
            if s.zeros() != 0 {
                target.zero(off + s.bytes().len(), s.zeros());
            }
            target.sync_for_device(off, s.size());
        }
        h.fence(Fence::DmaWrite);
        Ok(())
    }
    pub(crate) fn release<H: Barrier + ?Sized>(&self, h: &H) {
        h.fence(Fence::DmaRead);
        for d in self.windows() {
            d.sync_for_cpu(0, d.len());
        }
    }
}
