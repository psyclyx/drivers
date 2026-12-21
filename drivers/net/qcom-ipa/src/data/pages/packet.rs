//! Borrowed datagram over an interleaved page chain.
use super::{Buffer, ByteSource, DmaBuffer, Frame, Phase};
/// Exact valid bytes of one downlink message. Use [`Self::parts`]
/// to process sequentially without rescanning the fragment list.
pub struct Packet<'a, D> {
    pub(super) buffers: &'a [Buffer<D>],
    pub(super) first: usize,
    pub(super) pages: usize,
    pub(super) bytes: usize,
}
impl<'a, D: DmaBuffer> Packet<'a, D> {
    /// Borrow page fragments in wire order.
    pub fn parts(&self) -> Parts<'a, D> {
        Parts {
            buffers: self.buffers,
            at: self.first,
            left: self.pages,
        }
    }
    /// Copy if the whole datagram fits. A short destination is untouched.
    pub fn copy(&self, dst: &mut [u8]) -> Option<usize> {
        self.read_into(0, dst.get_mut(..self.bytes)?);
        Some(self.bytes)
    }
}
impl<D: DmaBuffer> ByteSource for Packet<'_, D> {
    fn len(&self) -> usize {
        self.bytes
    }
    fn read_into(&self, mut at: usize, mut dst: &mut [u8]) {
        assert!(at <= self.bytes && dst.len() <= self.bytes - at);
        for (_, piece) in self.parts() {
            if dst.is_empty() {
                break;
            }
            if at >= piece.len() {
                at -= piece.len();
                continue;
            }
            let n = dst.len().min(piece.len() - at);
            piece.read_into(at, &mut dst[..n]);
            dst = &mut dst[n..];
            at = 0;
        }
    }
}
/// DMA fragments of a checked page chain.
pub struct Parts<'a, D> {
    buffers: &'a [Buffer<D>],
    at: usize,
    left: usize,
}
impl<'a, D: DmaBuffer> Iterator for Parts<'a, D> {
    type Item = (usize, Frame<'a, D>);
    fn next(&mut self) -> Option<Self::Item> {
        if self.left == 0 {
            return None;
        }
        let slot = self.at;
        let buffer = &self.buffers[slot];
        let Phase::Page { length, next } = buffer.phase else {
            unreachable!("retained page chain")
        };
        self.at = next;
        self.left -= 1;
        Some((
            slot,
            Frame {
                data: &buffer.dma,
                offset: 0,
                bytes: usize::from(length),
            },
        ))
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        (self.left, Some(self.left))
    }
}
impl<D: DmaBuffer> ExactSizeIterator for Parts<'_, D> {}
impl<D: DmaBuffer> core::iter::FusedIterator for Parts<'_, D> {}
