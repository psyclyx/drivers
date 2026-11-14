//! Reading little-endian fields out of a byte container without copying it.
//!
//! Spec structures that arrive by DMA (an NVMe Identify page, an ATA
//! IDENTIFY block, a descriptor blob) are hundreds or thousands of bytes of
//! which a driver wants a few fields. [`ByteSource`] is the smallest
//! interface that lets the same accessor code run over a `&[u8]` (tests,
//! fuzzers, packet dumps) and over a [`DmaBuffer`] (the driver, which may
//! not hold a slice into device-shared memory), one field at a time.

use crate::dma::DmaBuffer;

/// A container of bytes addressable by offset.
pub trait ByteSource {
    /// Total length in bytes.
    fn len(&self) -> usize;
    /// Copy `dst.len()` bytes starting at `offset` into `dst`.
    fn read_into(&self, offset: usize, dst: &mut [u8]);

    /// Is the container empty?
    #[inline]
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// The byte at `offset`.
    #[inline]
    fn u8_at(&self, offset: usize) -> u8 {
        let mut b = [0; 1];
        self.read_into(offset, &mut b);
        b[0]
    }
    /// Little-endian `u16` at `offset`.
    #[inline]
    fn u16_at(&self, offset: usize) -> u16 {
        let mut b = [0; 2];
        self.read_into(offset, &mut b);
        u16::from_le_bytes(b)
    }
    /// Little-endian `u32` at `offset`.
    #[inline]
    fn u32_at(&self, offset: usize) -> u32 {
        let mut b = [0; 4];
        self.read_into(offset, &mut b);
        u32::from_le_bytes(b)
    }
    /// Little-endian `u64` at `offset`.
    #[inline]
    fn u64_at(&self, offset: usize) -> u64 {
        let mut b = [0; 8];
        self.read_into(offset, &mut b);
        u64::from_le_bytes(b)
    }
    /// `N` bytes at `offset` as an array.
    #[inline]
    fn array_at<const N: usize>(&self, offset: usize) -> [u8; N] {
        let mut b = [0; N];
        self.read_into(offset, &mut b);
        b
    }
}

impl ByteSource for [u8] {
    #[inline]
    fn len(&self) -> usize {
        <[u8]>::len(self)
    }
    #[inline]
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        dst.copy_from_slice(&self[offset..offset + dst.len()]);
    }
}

impl<const N: usize> ByteSource for [u8; N] {
    #[inline]
    fn len(&self) -> usize {
        N
    }
    #[inline]
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        dst.copy_from_slice(&self[offset..offset + dst.len()]);
    }
}

impl<T: ByteSource + ?Sized> ByteSource for &T {
    #[inline]
    fn len(&self) -> usize {
        (**self).len()
    }
    #[inline]
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        (**self).read_into(offset, dst);
    }
}

/// A [`DmaBuffer`] viewed as a [`ByteSource`].
///
/// A newtype rather than a blanket impl so that a type can implement both
/// traits without a coherence clash.
#[derive(Debug, Clone, Copy)]
pub struct DmaBytes<'a, D: ?Sized>(pub &'a D);

impl<D: DmaBuffer + ?Sized> ByteSource for DmaBytes<'_, D> {
    #[inline]
    fn len(&self) -> usize {
        self.0.len()
    }
    #[inline]
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        self.0.read_bytes(offset, dst);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dma::{BusAddr, HostDma};
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn slice_array_and_dma_agree() {
        let a = [1u8, 2, 3, 4, 5, 6, 7, 8, 9];
        let s: &[u8] = &a;
        let d = HostDma::new(a, BusAddr(0));
        let dm = DmaBytes(&d);
        assert_eq!(s.u16_at(1), 0x0302);
        assert_eq!(a.u32_at(2), 0x0605_0403);
        assert_eq!(dm.u64_at(0), 0x0807_0605_0403_0201);
        assert_eq!(s.array_at::<3>(6), [7, 8, 9]);
        assert_eq!(dm.array_at::<3>(6), [7, 8, 9]);
        assert_eq!(a.u8_at(8), 9);
        assert_eq!((&s).len(), 9);
        assert!(!dm.is_empty());
    }

    proptest! {
        /// Every typed accessor equals `from_le_bytes` of the same bytes
        /// read as a slice, over a slice and over a `DmaBuffer`.
        #[test]
        fn accessors_match_from_le_bytes(bytes in prop::collection::vec(any::<u8>(), 8..64), off in 0usize..56) {
            prop_assume!(off + 8 <= bytes.len());
            let s: &[u8] = &bytes;
            let d = HostDma::new(bytes.clone(), BusAddr(0));
            let dm = DmaBytes(&d);
            let want16 = u16::from_le_bytes([bytes[off], bytes[off + 1]]);
            let want32 = u32::from_le_bytes(bytes[off..off + 4].try_into().unwrap());
            let want64 = u64::from_le_bytes(bytes[off..off + 8].try_into().unwrap());
            prop_assert_eq!(s.u16_at(off), want16);
            prop_assert_eq!(dm.u16_at(off), want16);
            prop_assert_eq!(s.u32_at(off), want32);
            prop_assert_eq!(dm.u32_at(off), want32);
            prop_assert_eq!(s.u64_at(off), want64);
            prop_assert_eq!(dm.u64_at(off), want64);
            prop_assert_eq!(s.array_at::<8>(off).to_vec(), bytes[off..off + 8].to_vec());
            let _: Vec<u8> = Vec::new();
        }
    }
}
