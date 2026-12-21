//! Contiguous DMA subranges.
use super::{BusAddr, DmaBuffer};

/// Scoped access to a contiguous part of a DMA buffer. Byte zero is
/// `offset` in the parent. Typed accesses keep the original width, and
/// cache maintenance affects the same relative range as a data access.
///
/// Like the backing [`DmaBuffer`], callers must validate device-provided
/// lengths and satisfy the mapping's alignment requirements. This adapter
/// panics before forwarding an out-of-range access to the parent.
///
/// ```
/// use hw::{BusAddr,DmaBuffer,dma::{HostDma,View}};
/// let mut ring=HostDma::new([0;128],BusAddr(0x4000));
/// let mut slot=View::aligned(&mut ring,64,32,16).unwrap();
/// slot.write_u32_le(4,42);
/// slot.sync_for_device(4,4);
/// assert_eq!(slot.bus_addr_at(4),BusAddr(0x4044));
/// assert_eq!(ring.read_u32_le(68),42);
/// ```
pub struct View<'a, D: ?Sized> {
    buffer: &'a mut D,
    offset: usize,
    len: usize,
}
impl<'a, D: DmaBuffer + ?Sized> View<'a, D> {
    /// Borrow a subrange. Reject an extent outside the mapping or one
    /// whose end-exclusive bus address cannot be represented.
    #[inline]
    pub fn new(buffer: &'a mut D, offset: usize, len: usize) -> Option<Self> {
        let end = offset.checked_add(len)?;
        if end > buffer.len() {
            return None;
        }
        buffer.bus_addr().0.checked_add(end as u64)?;
        Some(Self {
            buffer,
            offset,
            len,
        })
    }
    /// Like [`Self::new`], also require an aligned starting bus address.
    /// `align` is a nonzero power of two. Length is in bytes.
    #[inline]
    pub fn aligned(buffer: &'a mut D, offset: usize, len: usize, align: u64) -> Option<Self> {
        let v = Self::new(buffer, offset, len)?;
        (align.is_power_of_two() && v.bus_addr().is_aligned(align)).then_some(v)
    }
    /// Byte offset in the immediate parent.
    #[inline]
    pub const fn offset(&self) -> usize {
        self.offset
    }
    #[inline]
    fn index(&self, i: usize, n: usize) -> usize {
        assert!(i <= self.len && n <= self.len - i);
        self.offset + i
    }
}

impl<D: DmaBuffer + ?Sized> DmaBuffer for View<'_, D> {
    #[inline]
    fn bus_addr(&self) -> BusAddr {
        self.buffer.bus_addr_at(self.offset)
    }
    #[inline]
    fn bus_addr_at(&self, i: usize) -> BusAddr {
        self.buffer.bus_addr_at(self.index(i, 0))
    }
    #[inline]
    fn len(&self) -> usize {
        self.len
    }
    forward_io!(self, self.buffer, |i, n| self.index(i, n));
}

#[cfg(kani)]
#[kani::proof]
fn any_slice_lies_inside_parent() {
    use super::HostDma;
    let bus = BusAddr(kani::any());
    let offset = kani::any::<usize>();
    let len = kani::any::<usize>();
    let mut buf = HostDma::new([0u8; 64], bus);
    if let Some(v) = View::new(&mut buf, offset, len) {
        assert!(offset + len <= 64);
        assert_eq!(v.bus_addr().0, bus.0 + offset as u64);
        let i = kani::any::<usize>();
        let n = kani::any::<usize>();
        if i <= len && n <= len - i {
            assert!(v.index(i, n) + n <= 64);
            assert!(v.bus_addr_at(i).0 + n as u64 <= bus.0 + (offset + len) as u64);
        }
    } else if offset <= 64 && len <= 64 - offset {
        assert!(bus.0.checked_add((offset + len) as u64).is_none());
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::dma::HostDma;
    use proptest::prelude::*;
    struct Checked;
    impl DmaBuffer for Checked {
        fn bus_addr(&self) -> BusAddr {
            BusAddr(8)
        }
        fn len(&self) -> usize {
            64
        }
        fn read_bytes(&self, _: usize, _: &mut [u8]) {
            panic!("split read")
        }
        fn write_bytes(&mut self, _: usize, _: &[u8]) {
            panic!("split write")
        }
        fn sync_for_cpu(&self, i: usize, n: usize) {
            assert_eq!((i, n), (19, 11));
        }
        fn sync_for_device(&self, i: usize, n: usize) {
            assert_eq!((i, n), (24, 8));
        }
        fn read_u8(&self, i: usize) -> u8 {
            assert_eq!(i, 17);
            1
        }
        fn write_u8(&mut self, i: usize, v: u8) {
            assert_eq!((i, v), (17, 1));
        }
        fn read_u16_le(&self, i: usize) -> u16 {
            assert_eq!(i, 18);
            2
        }
        fn write_u16_le(&mut self, i: usize, v: u16) {
            assert_eq!((i, v), (18, 2));
        }
        fn read_u32_le(&self, i: usize) -> u32 {
            assert_eq!(i, 20);
            4
        }
        fn write_u32_le(&mut self, i: usize, v: u32) {
            assert_eq!((i, v), (20, 4));
        }
        fn read_u64_le(&self, i: usize) -> u64 {
            assert_eq!(i, 24);
            8
        }
        fn write_u64_le(&mut self, i: usize, v: u64) {
            assert_eq!((i, v), (24, 8));
        }
    }
    fn widths_and_sync(v: &mut impl DmaBuffer) {
        v.write_u8(1, v.read_u8(1));
        v.write_u16_le(2, v.read_u16_le(2));
        v.write_u32_le(4, v.read_u32_le(4));
        v.write_u64_le(8, v.read_u64_le(8));
        v.sync_for_device(8, 8);
        v.sync_for_cpu(3, 11);
    }
    #[test]
    fn remapped_width_and_sync() {
        let mut d = Checked;
        let mut v = View::aligned(&mut d, 16, 16, 8).unwrap();
        let mut r = crate::dma::Remap::new(&mut v, BusAddr(0x8000))
            .ok()
            .unwrap();
        widths_and_sync(&mut r);
    }
    #[test]
    fn nested_width_and_sync() {
        let mut d = Checked;
        let mut outer = View::new(&mut d, 5, 32).unwrap();
        let mut v = View::aligned(&mut outer, 11, 16, 8).unwrap();
        assert_eq!(v.bus_addr(), BusAddr(24));
        assert_eq!(v.offset(), 11);
        widths_and_sync(&mut v);
    }
    #[test]
    fn address_and_alignment() {
        let mut d = HostDma::new([0; 16], BusAddr(7));
        for align in [0, 3, 16, u64::MAX] {
            assert!(View::aligned(&mut d, 1, 1, align).is_none());
        }
        assert!(View::aligned(&mut d, 1, 3, 8).is_some());
        assert!(View::aligned(&mut d, 0, 8, 8).is_none());
        assert!(View::new(&mut d, usize::MAX, 1).is_none());
        assert!(View::new(&mut d, 16, 1).is_none());
        assert!(View::new(&mut d, 16, 0).unwrap().is_empty());
        let mut d = HostDma::new([0; 16], BusAddr(u64::MAX - 15));
        assert!(View::new(&mut d, 0, 16).is_none());
        assert!(View::new(&mut d, 8, 7).is_some());
    }
    #[test]
    fn no_access_to_adjacent_memory() {
        use core::panic::AssertUnwindSafe;
        use std::panic::catch_unwind;
        let mut d = HostDma::new([0x55; 128], BusAddr(32));
        let mut v = View::new(&mut d, 8, 76).unwrap();
        let mut check = |f: fn(&mut View<'_, HostDma<[u8; 128]>>)| {
            assert!(catch_unwind(AssertUnwindSafe(|| f(&mut v))).is_err());
        };
        check(|v| v.sync_for_cpu(64, 13));
        check(|v| v.sync_for_device(usize::MAX, 2));
        check(|v| v.write_u64_le(72, 0));
        check(|v| v.read_bytes(75, &mut [0; 2]));
        check(|v| v.zero(2, 75));
        assert_eq!(d.bytes(), &[0x55; 128]);
    }
    proptest! {
        #[test]
        fn arbitrary_subrange(off in 0..=64usize,n in 0..=64usize){
            let mut d=HostDma::new([1;64],BusAddr(0));
            let view=View::new(&mut d,off,n);
            prop_assert_eq!(view.is_some(),off+n<=64);
            if let Some(mut v)=view{
                v.zero(0,n);
                prop_assert!(d.bytes()[..off].iter().chain(&d.bytes()[off+n..]).all(|&x|x==1));
                prop_assert!(d.bytes()[off..off+n].iter().all(|&x|x==0));
            }
        }
    }
}
