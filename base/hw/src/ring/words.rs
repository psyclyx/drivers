//! A host-produced ring of command words, for devices whose commands have
//! no fixed size (GPU command processors).
//!
//! Positions are word counts that never wrap: `u64`, masked only to touch
//! memory. A device that wants an index gets `position % len`; one that
//! wants a running byte count (Mali CSF) gets `position * W::BYTES`.
//!
//! A command is written through a [`Batch`], which holds the space it asked
//! for before the first word is stored. Committing makes the words part of
//! the ring. Dropping the batch leaves the ring as it was. Nothing reaches
//! the device before [`WordRing::publish`].

use crate::{Barrier, BusAddr, DmaBuffer, Fence, RingError};

mod sealed {
    pub trait Sealed {}
    impl Sealed for u32 {}
    impl Sealed for u64 {}
}

/// The unit a command processor fetches: `u32` or `u64`, little endian.
pub trait Word: Copy + sealed::Sealed {
    /// Bytes per word.
    const BYTES: usize;
    /// Store at byte `offset` of `buf`.
    fn store<D: DmaBuffer>(self, buf: &mut D, offset: usize);
}

impl Word for u32 {
    const BYTES: usize = 4;
    #[inline(always)]
    fn store<D: DmaBuffer>(self, buf: &mut D, offset: usize) {
        buf.write_u32_le(offset, self);
    }
}

impl Word for u64 {
    const BYTES: usize = 8;
    #[inline(always)]
    fn store<D: DmaBuffer>(self, buf: &mut D, offset: usize) {
        buf.write_u64_le(offset, self);
    }
}

/// The ring. See the [module documentation](self).
#[derive(Debug)]
pub struct WordRing<D, W> {
    buf: D,
    size: u32,
    head: u64,
    rung: u64,
    tail: u64,
    word: core::marker::PhantomData<W>,
}

impl<D: DmaBuffer, W: Word> WordRing<D, W> {
    /// A ring of `size` words, a power of two of at least 2, over `buf`,
    /// whose bus address must be `align`-byte aligned.
    pub fn new(buf: D, size: u32, align: u64) -> Result<Self, RingError> {
        let need = size as usize * W::BYTES;
        if size < 2 || !size.is_power_of_two() || buf.len() < need {
            return Err(RingError::TooSmall {
                need: need.max(2 * W::BYTES),
                have: buf.len(),
            });
        }
        if !buf.bus_addr().is_aligned(align) {
            return Err(RingError::Misaligned { align });
        }
        Ok(Self {
            buf,
            size,
            head: 0,
            rung: 0,
            tail: 0,
            word: core::marker::PhantomData,
        })
    }

    /// The ring in any state that use can bring about: `head`, then up to
    /// `size - 1` committed words, the first of them published.
    #[cfg(kani)]
    pub(crate) fn any(buf: D, size: u32) -> Self {
        let mut r = Self::new(buf, size, W::BYTES as u64).expect("suitable");
        (r.head, r.rung, r.tail) = (kani::any(), kani::any(), kani::any());
        kani::assume(r.head <= r.rung && r.rung <= r.tail && r.tail < 1 << 63);
        kani::assume(r.tail - r.head < u64::from(size));
        r
    }

    /// Words in the ring.
    #[inline(always)]
    #[must_use]
    pub const fn size(&self) -> u32 {
        self.size
    }
    /// Bus address of word 0.
    #[inline(always)]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// Position of the oldest word the device may still read.
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> u64 {
        self.head
    }
    /// Position after the last committed word.
    #[inline(always)]
    #[must_use]
    pub const fn tail(&self) -> u64 {
        self.tail
    }
    /// Position last [`publish`](Self::publish)ed.
    #[inline(always)]
    #[must_use]
    pub const fn published(&self) -> u64 {
        self.rung
    }
    /// The index in the ring of a position.
    #[inline(always)]
    #[must_use]
    pub const fn index(&self, position: u64) -> u32 {
        (position & (self.size as u64 - 1)) as u32
    }
    /// Words a [`batch`](Self::batch) can have. One word stays unused, so
    /// equal indices always mean an empty ring.
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.size - 1 - (self.tail - self.head) as u32
    }

    /// Space for up to `words` words, or `None` while there is less.
    #[inline]
    pub fn batch(&mut self, words: u32) -> Option<Batch<'_, D, W>> {
        (words <= self.free()).then(|| Batch {
            at: self.tail,
            end: self.tail + u64::from(words),
            overrun: false,
            ring: self,
        })
    }

    /// Hand every committed word to the device: a [`Fence::DmaWrite`], then
    /// `kick` with the tail position, to be written as the device wants it.
    #[inline]
    pub fn publish<B: Barrier + ?Sized>(&mut self, b: &B, kick: impl FnOnce(u64)) {
        b.fence(Fence::DmaWrite);
        kick(self.tail);
        self.rung = self.tail;
    }

    /// The device has consumed everything before `position`. `false` (ring
    /// unchanged) if that was never published or was released already.
    #[inline]
    #[must_use]
    pub fn release(&mut self, position: u64) -> bool {
        let ok = position >= self.head && position <= self.rung;
        if ok {
            self.head = position;
        }
        ok
    }

    /// [`release`](Self::release) from a device that reports an index: the
    /// first position at or after the head with that index.
    #[inline]
    #[must_use]
    pub fn release_index(&mut self, index: u32) -> bool {
        if index >= self.size {
            return false;
        }
        let ahead = index.wrapping_sub(self.index(self.head)) & (self.size - 1);
        self.release(self.head + u64::from(ahead))
    }

    /// Empty the ring and start again at index 0, as a device that has been
    /// reset does. Positions restart too.
    pub fn reset(&mut self) {
        (self.head, self.rung, self.tail) = (0, 0, 0);
    }

    /// The memory.
    #[inline(always)]
    pub const fn buffer(&self) -> &D {
        &self.buf
    }
    /// Give the memory back.
    pub fn into_buffer(self) -> D {
        self.buf
    }
}

/// Words being written into space the ring has set aside.
#[derive(Debug)]
#[must_use = "a batch that is not committed writes nothing"]
pub struct Batch<'a, D, W> {
    ring: &'a mut WordRing<D, W>,
    at: u64,
    end: u64,
    overrun: bool,
}

impl<D: DmaBuffer, W: Word> Batch<'_, D, W> {
    /// Append a word.
    #[inline(always)]
    pub fn push(&mut self, word: W) {
        if self.at == self.end {
            self.overrun = true;
            return;
        }
        let off = self.ring.index(self.at) as usize * W::BYTES;
        word.store(&mut self.ring.buf, off);
        self.at += 1;
    }
    /// Append words.
    #[inline]
    pub fn extend(&mut self, words: impl IntoIterator<Item = W>) {
        for w in words {
            self.push(w);
        }
    }
    /// Append `word` until the position is a multiple of `align`, a power
    /// of two.
    #[inline]
    pub fn pad_to(&mut self, align: u32, word: W) {
        debug_assert!(align.is_power_of_two());
        while !self.overrun && self.at & (u64::from(align) - 1) != 0 {
            self.push(word);
        }
    }
    /// Position of the next word.
    #[inline(always)]
    #[must_use]
    pub const fn position(&self) -> u64 {
        self.at
    }

    /// Make the words part of the ring and visible to the device
    /// (`sync_for_device`). Returns the new tail, or `None` (nothing
    /// committed) if more words were pushed than were asked for.
    #[inline]
    #[must_use]
    pub fn commit(self) -> Option<u64> {
        if self.overrun {
            return None;
        }
        let ring = self.ring;
        let first = ring.index(ring.tail) as usize;
        let count = (self.at - ring.tail) as usize;
        let head = count.min(ring.size as usize - first);
        if head > 0 {
            ring.buf.sync_for_device(first * W::BYTES, head * W::BYTES);
        }
        if count > head {
            ring.buf.sync_for_device(0, (count - head) * W::BYTES);
        }
        ring.tail = self.at;
        Some(self.at)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{NopHal, dma::HostDma};
    use proptest::prelude::*;
    extern crate std;
    use std::{collections::VecDeque, vec, vec::Vec};

    fn ring(size: u32) -> WordRing<HostDma<Vec<u8>>, u32> {
        WordRing::new(
            HostDma::new(vec![0; size as usize * 4], BusAddr(0)),
            size,
            4,
        )
        .unwrap()
    }

    #[test]
    fn dropping_or_overrunning_a_batch_changes_nothing() {
        let mut r = ring(8);
        let mut b = r.batch(3).unwrap();
        b.push(1);
        drop(b);
        assert_eq!((r.tail(), r.free()), (0, 7));
        let mut b = r.batch(1).unwrap();
        b.extend([1, 2]);
        assert_eq!(b.commit(), None);
        assert_eq!(r.tail(), 0);
        assert!(r.batch(8).is_none());
        assert!(WordRing::<_, u32>::new(HostDma::new(vec![0; 48], BusAddr(0)), 12, 4).is_err());
    }

    #[test]
    fn unpublished_words_cannot_be_released() {
        let mut r = ring(8);
        let mut b = r.batch(4).unwrap();
        b.extend([1, 2, 3]);
        b.pad_to(4, 0);
        assert_eq!(b.commit(), Some(4));
        assert!(!r.release(1) && !r.release_index(1));
        r.publish(&NopHal::new(), |t| assert_eq!(t, 4));
        assert!(r.release_index(3) && !r.release_index(8) && !r.release_index(5));
        assert_eq!(r.head(), 3);
    }

    proptest! {
        /// A consumer that sees only the memory and the kicks reads exactly
        /// the committed words, whatever the wraps.
        #[test]
        fn the_consumer_reads_what_was_committed(
            steps in prop::collection::vec((0u32..9, 0u32..9, any::<bool>()), 1..80),
        ) {
            let h = NopHal::new();
            let (mut r, mut sent, mut read, mut wptr) = (ring(16), VecDeque::new(), 0u64, 0u64);
            let mut next = 0u32;
            for (n, eat, keep) in steps {
                if let Some(mut b) = r.batch(n) {
                    let words: Vec<u32> = (next..next + n).collect();
                    b.extend(words.iter().copied());
                    if keep {
                        prop_assert!(b.commit().is_some());
                        sent.extend(words);
                        next += n;
                    }
                } else {
                    prop_assert!(sent.len() as u32 + n > 15);
                }
                r.publish(&h, |t| wptr = t);
                for _ in 0..eat {
                    if read == wptr { break; }
                    let w = r.buffer().read_u32_le(r.index(read) as usize * 4);
                    prop_assert_eq!(Some(w), sent.pop_front());
                    read += 1;
                }
                let index = r.index(read);
                prop_assert!(r.release_index(index));
                prop_assert_eq!(r.head(), read);
            }
        }
    }
}
