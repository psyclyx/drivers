//! Reading little-endian fields out of a byte container without copying it.
//!
//! Identify data is 4 KiB and lives in a DMA buffer the driver may not hold a
//! slice into. [`ByteSource`] is the smallest interface that lets the same
//! accessor code run over a `&[u8]` (tests, fuzzers, packet dumps) and over a
//! [`DmaBuffer`] (the driver), one field at a time.

use pure_hw::DmaBuffer;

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

/// Trim the space padding NVMe uses in ASCII identify strings (SN, MN, FR).
/// Returns the bytes up to the last non-space, non-NUL byte.
#[must_use]
pub fn trim_ascii(field: &[u8]) -> &[u8] {
    let mut end = field.len();
    while end > 0 && matches!(field[end - 1], b' ' | 0) {
        end -= 1;
    }
    &field[..end]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slice_and_array_agree() {
        let a = [1u8, 2, 3, 4, 5, 6, 7, 8, 9];
        let s: &[u8] = &a;
        assert_eq!(s.u16_at(1), 0x0302);
        assert_eq!(a.u32_at(2), 0x0605_0403);
        assert_eq!(a.u64_at(0), 0x0807_0605_0403_0201);
        assert_eq!(s.array_at::<3>(6), [7, 8, 9]);
        assert_eq!(a.u8_at(8), 9);
    }

    #[test]
    fn trim() {
        assert_eq!(trim_ascii(b"ABC   "), b"ABC");
        assert_eq!(trim_ascii(b"ABC\0\0"), b"ABC");
        assert_eq!(trim_ascii(b"    "), b"");
        assert_eq!(trim_ascii(b"A B"), b"A B");
    }
}
