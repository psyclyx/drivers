//! DMA storage with explicit mapping and device-only ownership.
//!
//! Use [`Memory`] for a payload that can reside either in a normal
//! [`DmaBuffer`] or in a protected allocation. Hold the allocator lease
//! while any device can access it. Initialization, cache coherency and
//! access control of device-only storage belong to its secure domain.
//! Both kinds of storage still require DMA barriers around ownership
//! changes. A device driver must check address width and range before use.

use super::{BusAddr, DmaBuffer, Segment};

mod private {
    pub trait Sealed {}
    impl<D: super::DmaBuffer> Sealed for D {}
    impl<L, W> Sealed for super::Protected<L, W> {}
    impl<D: super::DmaBuffer, L, W> Sealed for super::Allocation<D, L, W> {}
}

/// An allocation with a stable device address for its lifetime.
/// Supported storage includes ordinary `DmaBuffer`s, [`Protected`]
/// leases and [`Allocation`] for a table containing both kinds.
pub trait Memory: private::Sealed {
    /// CPU mapping type, uninhabited for a protected allocation.
    type Mapping: DmaBuffer;
    /// Secure allocator ownership, independent of engine protection.
    #[inline]
    fn is_protected(&self) -> bool {
        self.mapping().is_none()
    }
    /// IOVA of byte zero in the device address space.
    fn iova(&self) -> BusAddr;
    /// Complete mapped length in bytes.
    fn bytes(&self) -> usize;
    /// Borrow the normal-world mapping, if one exists.
    fn mapping(&self) -> Option<&Self::Mapping>;
    /// Borrow the normal-world mapping for mutation, if one exists.
    fn mapping_mut(&mut self) -> Option<&mut Self::Mapping>;

    /// Publish a CPU-managed range before the device barrier.
    #[inline]
    fn clean(&self, offset: usize, len: usize) {
        if let Some(d) = self.mapping() {
            d.sync_for_device(offset, len);
        }
    }

    /// Reacquire a CPU-managed range after the device barrier.
    #[inline]
    fn invalidate(&self, offset: usize, len: usize) {
        if let Some(d) = self.mapping() {
            d.sync_for_cpu(offset, len);
        }
    }
}

impl<D: DmaBuffer> Memory for D {
    type Mapping = D;
    #[inline]
    fn iova(&self) -> BusAddr {
        self.bus_addr()
    }
    #[inline]
    fn bytes(&self) -> usize {
        self.len()
    }
    #[inline]
    fn mapping(&self) -> Option<&D> {
        Some(self)
    }
    #[inline]
    fn mapping_mut(&mut self) -> Option<&mut D> {
        Some(self)
    }
}

/// A device-only allocation. This handle cannot be cloned or used with
/// CPU staging, readback, or descriptor access. Constructing it does
/// not apply hardware protection. The platform must already have done so.
///
/// ```compile_fail
/// use hw::dma::memory::{Mappable, Protected};
/// fn needs_mapping(_: impl Mappable) {}
/// fn stage(p: Protected<()>) {
///     needs_mapping(p);
/// }
/// ```
#[derive(Debug)]
#[must_use]
pub struct Protected<L, W = Segment> {
    lease: L,
    window: W,
}

impl<L, W: Copy + Into<Segment>> Protected<L, W> {
    /// Take ownership of a pinned lease for exactly this authorized IOVA.
    /// Supply clean, initialized storage in the device's secure domain.
    /// The window may be a [`Segment`] or a checked address type that
    /// always converts to the same segment. It must remain valid and
    /// pinned for the lifetime of this handle.
    pub const fn new(lease: L, window: W) -> Self {
        Self { lease, window }
    }

    /// Return the lease after the engine and all other readers have stopped.
    pub fn into_inner(self) -> L {
        self.lease
    }
}

/// No value inhabits this type. A protected [`Memory`] therefore has
/// no CPU mapping, including for queues requiring CPU descriptors.
#[derive(Debug)]
pub enum Unmapped {}

impl DmaBuffer for Unmapped {
    fn bus_addr(&self) -> BusAddr {
        match *self {}
    }
    fn len(&self) -> usize {
        match *self {}
    }
    fn read_bytes(&self, _: usize, _: &mut [u8]) {
        match *self {}
    }
    fn write_bytes(&mut self, _: usize, _: &[u8]) {
        match *self {}
    }
}

impl<L, W: Copy + Into<Segment>> Memory for Protected<L, W> {
    type Mapping = Unmapped;
    #[inline]
    fn iova(&self) -> BusAddr {
        self.window.into().addr
    }
    #[inline]
    fn bytes(&self) -> usize {
        self.window.into().len as usize
    }
    #[inline]
    fn mapping(&self) -> Option<&Unmapped> {
        None
    }
    #[inline]
    fn mapping_mut(&mut self) -> Option<&mut Unmapped> {
        None
    }
}

/// Store ordinary and protected allocations together in one table.
/// A queue that takes ownership can prevent changes to the allocation
/// while the device has access.
#[derive(Debug)]
pub enum Allocation<D, L, W = Segment> {
    /// CPU staging and cache maintenance are supported.
    Mapped(D),
    /// Only the device and the protected allocator may access bytes.
    Protected(Protected<L, W>),
}

impl<D: DmaBuffer, L, W: Copy + Into<Segment>> Memory for Allocation<D, L, W> {
    type Mapping = D;
    #[inline]
    fn iova(&self) -> BusAddr {
        match self {
            Self::Mapped(d) => d.bus_addr(),
            Self::Protected(p) => p.iova(),
        }
    }
    #[inline]
    fn bytes(&self) -> usize {
        match self {
            Self::Mapped(d) => d.len(),
            Self::Protected(p) => p.bytes(),
        }
    }
    #[inline]
    fn mapping(&self) -> Option<&D> {
        match self {
            Self::Mapped(d) => Some(d),
            Self::Protected(_) => None,
        }
    }
    #[inline]
    fn mapping_mut(&mut self) -> Option<&mut D> {
        match self {
            Self::Mapped(d) => Some(d),
            Self::Protected(_) => None,
        }
    }
}

/// Queues with this storage *can* have a CPU mapping. For [`Allocation`]
/// each individual client access still verifies the current variant.
/// Statically device-only [`Protected`] queues lack CPU methods entirely.
pub trait Mappable: Memory {}
impl<D: DmaBuffer> Mappable for D {}
impl<D: DmaBuffer, L, W: Copy + Into<Segment>> Mappable for Allocation<D, L, W> {}

#[cfg(kani)]
#[kani::proof]
fn device_only_handles_preserve_lease_and_window() {
    let addr = BusAddr(kani::any());
    let len: u32 = kani::any();
    let lease: u64 = kani::any();
    let p = Protected::new(lease, Segment::new(addr, len));
    let mut a: Allocation<super::HostDma<[u8; 1]>, _> = Allocation::Protected(p);
    assert!(a.is_protected());
    assert!(a.mapping_mut().is_none());
    assert_eq!(a.iova(), addr);
    assert_eq!(a.bytes(), len as usize);
    if let Allocation::Protected(p) = a {
        assert_eq!(p.into_inner(), lease);
    } else {
        panic!("protected allocation changed");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dma::HostDma;
    use proptest::prelude::*;

    #[test]
    fn ordinary_and_device_only_ownership() {
        let d = HostDma::new([0; 16], BusAddr(32));
        let session = Protected::new([7; 3], Segment::new(BusAddr(100), 20));
        let mut allocations = [Allocation::Mapped(d), Allocation::Protected(session)];
        let [plain, protected] = &mut allocations;
        assert!(!plain.is_protected());
        plain.mapping_mut().unwrap().write_u32_le(8, 45);
        plain.clean(8, 4);
        plain.invalidate(8, 4);
        assert_eq!(plain.mapping().unwrap().read_u32_le(8), 45);
        assert_eq!((plain.iova(), plain.bytes()), (BusAddr(32), 16));
        assert!(protected.is_protected());
        assert!(protected.mapping_mut().is_none());
        assert_eq!((protected.iova(), protected.bytes()), (BusAddr(100), 20));
        protected.clean(0, 20);
        protected.invalidate(0, 20);
        let [_, Allocation::Protected(loan)] = allocations else {
            panic!()
        };
        assert_eq!(loan.into_inner(), [7; 3]);
    }

    proptest! {
        #[test]
        fn exact_window_and_lease(addr in any::<u64>(),len in any::<u32>(),lease in any::<u64>()) {
            let mut p=Protected::new(lease, Segment::new(BusAddr(addr),len));
            prop_assert!(p.mapping().is_none() && p.mapping_mut().is_none());
            prop_assert_eq!(p.iova(),BusAddr(addr));
            prop_assert_eq!(p.bytes(),len as usize);
            prop_assert_eq!(p.into_inner(),lease);
        }
    }
}
