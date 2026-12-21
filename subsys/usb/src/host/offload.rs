//! Exclusive isochronous transfer-ring handoff to another DMA master.
//! linux: xhci_get_xfer_ring_phys_addr and setup_transfer_ring.

use super::{DeviceHandle, Speed, TransferError};
use hw::{Barrier, BusAddr, Hal, Segment};

/// An empty, controller-visible, contiguous isochronous TRB ring.
/// The HCD retains ownership of the memory and prevents concurrent use.
/// The address must be translated for the remote master as necessary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsochRing<S = Speed> {
    /// Device slot, nonzero.
    pub slot: u8,
    /// Endpoint address including direction.
    pub endpoint: u8,
    /// Endpoint context index and doorbell target.
    pub dci: u8,
    /// Negotiated link speed in the host controller's encoding.
    pub speed: S,
    /// Controller bus address of the first TRB.
    pub first: BusAddr,
    /// Number of contiguous segments.
    pub segments: u32,
    /// TRBs per segment, including the Link TRB.
    pub per_segment: u32,
    /// Maximum packet size without transaction multiplier bits.
    pub max_packet: u16,
    /// Producer cycle state at the first TRB.
    pub cycle: bool,
    /// TRBs available to the remote producer.
    pub free: u32,
}
impl<S> IsochRing<S> {
    /// Confirm the identity of the reserved endpoint, including DCI.
    #[must_use]
    pub const fn matches(&self, dev: DeviceHandle, endpoint: u8) -> bool {
        let ep = endpoint & 15;
        self.slot != 0
            && self.slot == dev.0
            && ep != 0
            && endpoint & 0x70 == 0
            && self.endpoint == endpoint
            && self.dci == (ep << 1) | (endpoint >> 7)
    }
    /// Entire ring including Link TRBs. Reject empty or wrapping ranges
    /// and a mapping larger than a single [`Segment`].
    #[must_use]
    pub fn mapping(&self) -> Option<Segment> {
        if self.segments == 0 || self.per_segment < 2 || !self.first.0.is_multiple_of(64) {
            return None;
        }
        let bytes = self
            .segments
            .checked_mul(self.per_segment)?
            .checked_mul(16)?;
        self.first.0.checked_add(u64::from(bytes))?;
        Some(Segment::new(self.first, bytes))
    }
}

/// Optional HCD operations for one remote isochronous producer.
/// Serialize with [`super::HostController`]. Hold all mappings and the
/// event consumer until both masters have stopped. An abandoned reclaim
/// keeps the ring lent and must be retried or recovered by full reset.
pub trait IsochOffload {
    /// HCD-specific link speed code.
    type Speed;
    /// Device context base address array for this host.
    fn dcbaa_addr(&self) -> BusAddr;
    /// Reserve a configured, idle isochronous endpoint and synchronize
    /// the entire ring for external use. Errors leave the owner unchanged.
    fn lend_isoch(
        &mut self,
        h: &(impl Barrier + ?Sized),
        dev: DeviceHandle,
        endpoint: u8,
    ) -> Result<IsochRing<Self::Speed>, TransferError>;
    /// After remote traffic and its event consumer are quiescent,
    /// stop the endpoint and reinitialize its dequeue pointer.
    fn reclaim_isoch<H: Hal>(
        &mut self,
        h: &H,
        dev: DeviceHandle,
        endpoint: u8,
    ) -> impl Future<Output = Result<(), TransferError>>;
}
impl<T: IsochOffload + ?Sized> IsochOffload for &mut T {
    type Speed = T::Speed;
    fn dcbaa_addr(&self) -> BusAddr {
        (**self).dcbaa_addr()
    }
    fn lend_isoch(
        &mut self,
        h: &(impl Barrier + ?Sized),
        dev: DeviceHandle,
        endpoint: u8,
    ) -> Result<IsochRing<Self::Speed>, TransferError> {
        (**self).lend_isoch(h, dev, endpoint)
    }
    fn reclaim_isoch<H: Hal>(
        &mut self,
        h: &H,
        dev: DeviceHandle,
        endpoint: u8,
    ) -> impl Future<Output = Result<(), TransferError>> {
        (**self).reclaim_isoch(h, dev, endpoint)
    }
}
