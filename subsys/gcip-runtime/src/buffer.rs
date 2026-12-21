use crate::{Access, Grant, Invalid, Result};
use gcip::image::Region;
use hw::{Barrier, DmaBuffer, Fence};

/// Caller-owned contiguous firmware allocation. The caller supplies
/// both the CPU physical address required by the security processor and
/// the independently translated bus address of the DMA view.
pub struct Window<D> {
    dma: D,
    physical: Region,
    device: Region,
}
impl<D: DmaBuffer> Window<D> {
    /// Validate both 36-bit page spans. A pinned DMA view must cover the
    /// whole allocation without unrelated trailing pages.
    pub fn new(dma: D, physical: u64) -> Result<Self> {
        let bytes = u32::try_from(dma.len()).map_err(|_| Invalid::Buffer)?;
        let pa = Region::new(physical, bytes).map_err(Invalid::Image)?;
        let device = Region::new(dma.bus_addr().0, bytes).map_err(Invalid::Image)?;
        if !pa.paged() || !device.paged() || device.start() == 0 {
            return Err(Invalid::Buffer.into());
        }
        Ok(Self {
            dma,
            physical: pa,
            device,
        })
    }
    /// Physical extent for authentication and secondary mappings.
    pub const fn physical(&self) -> Region {
        self.physical
    }
    /// Device-scoped bus mapping.
    pub const fn device(&self) -> Region {
        self.device
    }
    /// A domain grant covering these pages at the same device address.
    pub fn grant(&self, access: Access) -> Result<Grant> {
        Grant::new(
            self.device.start(),
            self.physical.start(),
            self.device.bytes(),
            access,
        )
    }
    /// Same physical allocation or overlapping bus mappings.
    pub const fn overlaps(&self, other: &Self) -> bool {
        self.device.overlaps(other.device) || self.physical.overlaps(other.physical)
    }
    fn range(&self, offset: usize, len: usize) -> Result<()> {
        if len == 0 || offset > self.dma.len() || len > self.dma.len() - offset {
            return Err(Invalid::Buffer.into());
        }
        Ok(())
    }
    /// Copy a body or segment, zero the explicit remainder and publish
    /// it. The caller must own the entire affected extent.
    pub fn stage(
        &mut self,
        h: &(impl Barrier + ?Sized),
        offset: usize,
        data: &[u8],
        extent: usize,
    ) -> Result<()> {
        self.range(offset, extent)?;
        if data.len() > extent {
            return Err(Invalid::Buffer.into());
        }
        if !data.is_empty() {
            self.dma.write_bytes(offset, data);
        }
        if data.len() != extent {
            self.dma.zero(offset + data.len(), extent - data.len());
        }
        self.dma.sync_for_device(offset, extent);
        h.fence(Fence::DmaWrite);
        Ok(())
    }
    /// Read a processor-published extent after an ordered completion.
    pub fn snapshot(
        &self,
        h: &(impl Barrier + ?Sized),
        offset: usize,
        out: &mut [u8],
    ) -> Result<()> {
        self.range(offset, out.len())?;
        h.fence(Fence::DmaRead);
        self.dma.sync_for_cpu(offset, out.len());
        self.dma.read_bytes(offset, out);
        Ok(())
    }
    /// Return the DMA allocation after shutdown.
    pub fn into_buffers(self) -> D {
        self.dma
    }
}
