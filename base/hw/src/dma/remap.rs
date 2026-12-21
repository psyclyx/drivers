//! Alternate DMA addresses and checked 32-bit address-space tags.
use super::{BusAddr, DmaBuffer};

impl BusAddr {
    /// Place a nonempty 32-bit range under an upper-word address tag.
    /// Reject truncation, any byte crossing into a different tag, and
    /// a nonrepresentable exclusive end of the resulting bus range.
    #[inline]
    #[must_use]
    pub const fn with_tag32(self, tag: u32, len: u64) -> Option<Self> {
        if self.0 > u32::MAX as u64 || len == 0 || len > (1u64 << 32) - self.0 {
            return None;
        }
        let base = (tag as u64) << 32 | self.0;
        if base.checked_add(len).is_none() {
            return None;
        }
        Some(Self(base))
    }
    /// Check the tag and entire byte range, returning the untagged
    /// 32-bit bus address. Length is in bytes.
    #[inline]
    #[must_use]
    pub const fn untag32(self, tag: u32, len: u64) -> Option<Self> {
        let low = Self(self.0 & u32::MAX as u64);
        match low.with_tag32(tag, len) {
            Some(full) if full.0 == self.0 => Some(low),
            _ => None,
        }
    }
}

/// Lend a DMA buffer at an alternate, already established bus address.
///
/// The caller owns translation, mapping lifetime and permissions. This
/// changes only the address exposed through [`DmaBuffer`]. All typed
/// operations and cache maintenance still reach the original backing.
/// For a subrange, apply this adapter to a [`super::View`]. Retain the
/// mapping until the device and all users of the adapter have quiesced.
///
/// ```
/// use hw::{BusAddr,DmaBuffer,dma::{HostDma,Remap}};
/// let mut data=HostDma::new([0;32],BusAddr(0x8000));
/// let translated=BusAddr(0x1000).with_tag32(3,32).unwrap();
/// let mut view=Remap::new(&mut data,translated).ok().unwrap();
/// view.write_u32_le(8,0x55);
/// assert_eq!(view.bus_addr_at(8),BusAddr(0x3_0000_1008));
/// assert_eq!(data.read_u32_le(8),0x55);
/// ```
pub struct Remap<D> {
    buffer: D,
    address: BusAddr,
}
impl<D: DmaBuffer> Remap<D> {
    /// Check both nonempty address ranges and require that every
    /// naturally aligned 8-, 16-, 32- or 64-bit access stays aligned in
    /// the backing buffer. Return ownership on failure.
    #[inline]
    pub fn new(buffer: D, address: BusAddr) -> Result<Self, D> {
        let len = buffer.len() as u64;
        let old = buffer.bus_addr();
        if len == 0
            || old.0.checked_add(len).is_none()
            || address.0.checked_add(len).is_none()
            || (old.0 ^ address.0) & 7 != 0
        {
            return Err(buffer);
        }
        Ok(Self { buffer, address })
    }
    /// Address as seen by the original DMA client.
    #[inline]
    pub fn original(&self) -> BusAddr {
        self.buffer.bus_addr()
    }
    /// Return the backing object. This does not change any mappings.
    #[inline]
    pub fn into_inner(self) -> D {
        self.buffer
    }
    #[inline]
    fn index(&self, i: usize, n: usize) -> usize {
        let len = self.buffer.len();
        assert!(i <= len && n <= len - i);
        i
    }
}
impl<D: DmaBuffer> DmaBuffer for Remap<D> {
    #[inline]
    fn bus_addr(&self) -> BusAddr {
        self.address
    }
    #[inline]
    fn bus_addr_at(&self, i: usize) -> BusAddr {
        self.address.offset(self.index(i, 0) as u64)
    }
    #[inline]
    fn len(&self) -> usize {
        self.buffer.len()
    }
    forward_io!(self, self.buffer, |i, n| self.index(i, n));
}

#[cfg(kani)]
mod proofs {
    use super::{BusAddr, DmaBuffer, Remap};
    use crate::dma::HostDma;
    #[kani::proof]
    fn address_tag() {
        let a = BusAddr(kani::any());
        let tag: u32 = kani::any();
        let len: u64 = kani::any();
        if let Some(w) = a.with_tag32(tag, len) {
            assert!(len > 0);
            assert_eq!(w.0 >> 32, u64::from(tag));
            assert_eq!((w.0 + len - 1) >> 32, u64::from(tag));
            assert_eq!(w.untag32(tag, len), Some(a));
            assert!(w.untag32(!tag, len).is_none());
            assert!(a.0 + len <= 1u64 << 32);
        }
    }
    #[kani::proof]
    fn translated_extent() {
        let src = BusAddr(kani::any());
        let dst = BusAddr(kani::any());
        let i: usize = kani::any();
        if let Ok(v) = Remap::new(HostDma::new([0; 32], src), dst) {
            if i <= v.len() {
                assert_eq!(v.bus_addr_at(i).0, dst.0 + i as u64);
                assert_eq!((src.0 + i as u64) & 7, v.bus_addr_at(i).0 & 7);
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::dma::{HostDma, View};
    use proptest::prelude::*;
    #[test]
    fn tag_boundaries() {
        let last = BusAddr(u64::from(u32::MAX));
        let t = last.with_tag32(3, 1).unwrap();
        assert_eq!(t, BusAddr(0x3_ffff_ffff));
        assert_eq!(t.untag32(3, 1), Some(last));
        assert_eq!(t.untag32(2, 1), None);
        assert_eq!(t.untag32(3, 2), None);
        assert_eq!(last.with_tag32(3, 2), None);
        assert_eq!(last.with_tag32(u32::MAX, 1), None);
        assert_eq!(BusAddr(0).with_tag32(u32::MAX, 1 << 32), None);
        assert_eq!(BusAddr(0).with_tag32(1, 1 << 32), Some(BusAddr(1 << 32)));
        assert_eq!(BusAddr(1 << 32).with_tag32(0, 1), None);
        assert_eq!(BusAddr(0).with_tag32(1, 0), None);
        assert_eq!(BusAddr(0).with_tag32(1, u64::MAX), None);
    }
    #[test]
    fn remap_validation_returns_the_buffer() {
        for (source, target) in [(1, 8), (8, 12), (u64::MAX - 7, 0), (0, u64::MAX - 7)] {
            let d = HostDma::new([0; 8], BusAddr(source));
            let Err(v) = Remap::new(d, BusAddr(target)) else {
                panic!()
            };
            assert_eq!(v.bus_addr(), BusAddr(source));
        }
        assert!(Remap::new(HostDma::new([], BusAddr(0)), BusAddr(0)).is_err());
        assert!(Remap::new(HostDma::new([0; 8], BusAddr(1)), BusAddr(9)).is_ok());
    }
    #[test]
    fn subrange_at_an_alternate_bus_address() {
        let mut d = HostDma::new([0x42; 32], BusAddr(0x8000));
        let v = View::aligned(&mut d, 8, 16, 8).unwrap();
        let mut mapped = Remap::new(v, BusAddr(0x2000)).ok().unwrap();
        assert_eq!(mapped.original(), BusAddr(0x8008));
        assert_eq!(mapped.bus_addr_at(16), BusAddr(0x2010));
        mapped.zero(0, 16);
        let inner = mapped.into_inner();
        assert_eq!(inner.read_u64_le(8), 0);
        assert_eq!(&d.bytes()[..8], &[0x42; 8]);
        assert_eq!(&d.bytes()[24..], &[0x42; 8]);
    }
    #[test]
    fn remap_rejects_out_of_bounds_before_forwarding() {
        use core::panic::AssertUnwindSafe;
        use std::panic::catch_unwind;
        let mut d = HostDma::new([0; 16], BusAddr(0x1000));
        let mut v = Remap::new(&mut d, BusAddr(0x2000)).ok().unwrap();
        assert!(catch_unwind(AssertUnwindSafe(|| v.bus_addr_at(17))).is_err());
        assert!(catch_unwind(AssertUnwindSafe(|| v.sync_for_device(16, 1))).is_err());
        assert!(catch_unwind(AssertUnwindSafe(|| v.write_u64_le(usize::MAX, 1))).is_err());
        assert_eq!(d.bytes(), &[0; 16]);
    }
    proptest! {
        #[test]
        fn tag_reference_matches_wide_arithmetic(low:u32,high:u32,len in 0u64..=1u64<<32){
            let a=BusAddr(u64::from(low));
            let base=(u128::from(high)<<32)+u128::from(low);
            let valid=len!=0&&u64::from(low)+len<=1u64<<32&&base+u128::from(len)<=u128::from(u64::MAX);
            prop_assert_eq!(a.with_tag32(high,len),valid.then_some(BusAddr(base as u64)));
        }
    }
}
