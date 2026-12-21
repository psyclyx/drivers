//! Enrolled buffer range and ownership checks. Linux
//! `lwis_buffer_cpu_access` and `lwis_io_buffer.c`. The embedder maps
//! the buffer before enrollment and owns the IOMMU lifetime.
use crate::{Invalid, Result};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, dma::Remap};
use iommu::{
    Domain, Prot,
    lease::{Lease, Mapping},
};

/// Permitted device direction on an enrolled mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// Commands or source frames written by the CPU.
    ToDevice,
    /// Destination frames supplied by hardware.
    FromDevice,
    /// The device and CPU alternate as producers.
    Bidirectional,
}

impl Direction {
    /// Minimum RAM access from the device's point of view. Add coherent
    /// or non-executable attributes appropriate for the platform.
    #[must_use]
    pub const fn protection(self) -> Prot {
        match self {
            Self::ToDevice => Prot::READ,
            Self::FromDevice => Prot::WRITE,
            Self::Bidirectional => Prot::RW,
        }
    }

    const fn permits(self, prot: Prot) -> bool {
        !prot.intersects(Prot::MMIO.with(Prot::PRIV)) && prot.contains(self.protection())
    }
}

/// A contiguous, nonempty range in one device mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Span {
    address: BusAddr,
    offset: usize,
    len: usize,
}
impl Span {
    /// True if these published byte ranges have any byte in common.
    #[must_use]
    pub const fn overlaps(self, other: Self) -> bool {
        let a = self.address.0;
        let b = other.address.0;
        (a <= b && b - a < self.len as u64) || (b < a && a - b < other.len as u64)
    }
    /// Translate a checked subrange to its displacement within the buffer.
    pub fn position(self, offset: usize, bytes: usize) -> Result<usize> {
        if bytes == 0 || offset.checked_add(bytes).is_none_or(|n| n > self.len) {
            return Err(Invalid::Span.into());
        }
        Ok(self.offset + offset)
    }

    /// Check both the CPU offset arithmetic and the entire bus interval.
    pub fn new(base: BusAddr, capacity: usize, offset: usize, len: usize) -> Result<Self> {
        let end = offset.checked_add(len).ok_or(Invalid::Span)?;
        if len == 0 || end > capacity || base.0.checked_add((end - 1) as u64).is_none() {
            return Err(Invalid::Span.into());
        }
        Ok(Self {
            address: BusAddr(base.0 + offset as u64),
            offset,
            len,
        })
    }
    /// First byte visible to the device.
    #[must_use]
    pub const fn address(self) -> BusAddr {
        self.address
    }
    /// Position within the mapped object.
    #[must_use]
    pub const fn offset(self) -> usize {
        self.offset
    }
    /// Size of the enrolled range.
    #[must_use]
    pub const fn bytes(self) -> usize {
        self.len
    }
}

/// One enrolled image or command buffer. The whole mapping remains
/// exclusively device-owned while a published span may be in flight.
pub struct Buffer<D> {
    dma: D,
    direction: Direction,
    active: Option<Span>,
}
impl<D: DmaBuffer> Buffer<Remap<D>> {
    /// Enroll a physically addressed buffer under an active IOMMU lease.
    /// Check the requested hardware directions against the original
    /// unprivileged RAM grant and recheck all intersected translations.
    /// Any refusal returns the physical buffer to its caller.
    ///
    /// Keep this lease, its grants and the backing in place until the
    /// final DMA completion and idle stop. The caller coordinates the
    /// same mapping on every participating translation and protection
    /// unit. Recover the physical allocation with [`Self::into_buffers`]
    /// followed by [`Remap::into_inner`].
    pub fn from_lease<F, E: Copy + Into<Mapping>>(
        dma: D,
        direction: Direction,
        lease: &Lease<'_, F, E>,
        domain: &(impl Domain<Flush = F> + ?Sized),
        index: usize,
    ) -> core::result::Result<Self, D> {
        let Some(&entry) = lease.mappings().get(index) else {
            return Err(dma);
        };
        if !direction.permits(entry.into().prot) {
            return Err(dma);
        }
        // Remap validates a nonempty, linear, nonwrapping address range.
        let dma = lease.remap(domain, index, dma)?;
        Ok(Self {
            dma,
            direction,
            active: None,
        })
    }
}

impl<D: DmaBuffer> Buffer<D> {
    /// Check a mapped contiguous device address range. The caller must
    /// guarantee no aliases are being accessed by another DMA engine.
    pub fn new(dma: D, direction: Direction) -> Result<Self> {
        Span::new(dma.bus_addr(), dma.len(), 0, dma.len())?;
        Ok(Self {
            dma,
            direction,
            active: None,
        })
    }
    /// Current device ownership.
    #[must_use]
    pub const fn active(&self) -> Option<Span> {
        self.active
    }
    /// Permitted hardware access.
    #[must_use]
    pub const fn direction(&self) -> Direction {
        self.direction
    }
    /// Validate a mapped region and derive its address without publishing it.
    pub fn span(&self, offset: usize, len: usize) -> Result<Span> {
        Span::new(self.dma.bus_addr(), self.dma.len(), offset, len)
    }
    fn writable(&self, offset: usize, len: usize) -> Result<()> {
        if self.active.is_some() || self.direction == Direction::FromDevice {
            return Err(Invalid::Ownership.into());
        }
        self.span(offset, len)?;
        Ok(())
    }
    /// Stage command or source bytes. Make each change visible before
    /// any following MMIO, including a write later in the same program.
    #[inline]
    pub fn write<B: Barrier + ?Sized>(&mut self, b: &B, offset: usize, data: &[u8]) -> Result<()> {
        self.writable(offset, data.len())?;
        self.dma.write_bytes(offset, data);
        self.dma.sync_for_device(offset, data.len());
        b.fence(Fence::DmaWrite);
        Ok(())
    }
    // A caller-provided command packet is written exactly once before
    // ownership passes to hardware. Combine copy and publication so the
    // entire packet needs just one cache operation.
    pub(crate) fn publish_bytes<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        offset: usize,
        data: &[u8],
    ) -> Result<Span> {
        self.writable(offset, data.len())?;
        self.dma.write_bytes(offset, data);
        self.publish(b, offset, data.len())
    }
    /// Publish a prepared range before ringing a caller-selected doorbell.
    pub fn publish<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        offset: usize,
        len: usize,
    ) -> Result<Span> {
        if self.active.is_some() {
            return Err(Invalid::Ownership.into());
        }
        let range = self.span(offset, len)?;
        self.dma.sync_for_device(offset, len);
        b.fence(Fence::DmaWrite);
        self.active = Some(range);
        Ok(range)
    }
    /// Reclaim the currently published range after the caller has
    /// observed completion or revoked all device access.
    pub fn complete<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Span> {
        let span = self.active.take().ok_or(Invalid::Ownership)?;
        b.fence(Fence::DmaRead);
        if self.direction != Direction::ToDevice {
            self.dma.sync_for_cpu(span.offset, span.len);
        }
        Ok(span)
    }
    /// Copy destination bytes after completion.
    pub fn read<B: Barrier + ?Sized>(&self, b: &B, offset: usize, out: &mut [u8]) -> Result<()> {
        if self.active.is_some() || self.direction == Direction::ToDevice {
            return Err(Invalid::Ownership.into());
        }
        self.span(offset, out.len())?;
        b.fence(Fence::DmaRead);
        self.dma.sync_for_cpu(offset, out.len());
        self.dma.read_bytes(offset, out);
        Ok(())
    }
    /// Return the mapped buffer. Complete in-flight work or revoke the
    /// device's access before releasing the mapping.
    pub fn into_buffers(self) -> D {
        self.dma
    }
}

// Keep the register-only path independent of a concrete DMA type.
pub(crate) trait Targets {
    fn check(&self, index: usize, offset: usize, len: usize) -> Result<()>;
    fn put<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        index: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<()>;
}
impl Targets for () {
    fn check(&self, index: usize, _: usize, _: usize) -> Result<()> {
        Err(Invalid::Buffer(index).into())
    }
    fn put<B: Barrier + ?Sized>(&mut self, _: &B, index: usize, _: usize, _: &[u8]) -> Result<()> {
        Err(Invalid::Buffer(index).into())
    }
}
impl<D: DmaBuffer> Targets for [Buffer<D>] {
    fn check(&self, index: usize, offset: usize, len: usize) -> Result<()> {
        self.get(index)
            .ok_or(Invalid::Buffer(index))?
            .writable(offset, len)
    }
    fn put<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        index: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<()> {
        self.get_mut(index)
            .ok_or(Invalid::Buffer(index))?
            .write(b, offset, data)
    }
}

#[cfg(kani)]
#[kani::proof]
fn enrolled_ram_grants_match_device_directions() {
    let raw: u32 = kani::any();
    let grants = Prot(raw);
    let ordinary = raw & 0x30 == 0;
    assert_eq!(
        Direction::ToDevice.permits(grants),
        ordinary && raw & 1 != 0
    );
    assert_eq!(
        Direction::FromDevice.permits(grants),
        ordinary && raw & 2 != 0
    );
    assert_eq!(
        Direction::Bidirectional.permits(grants),
        ordinary && raw & 3 == 3
    );
}
