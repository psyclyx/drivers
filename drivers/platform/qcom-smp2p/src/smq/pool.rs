//! Local transmit ownership. A free descriptor names a block, not a
//! length. Only the head of an already consumed message can release it.
use super::{
    BAD, Result,
    wire::{self, FREE, Half, SENT, Span, node},
};
use hw::{Barrier, DmaBuffer, Fence};

const TAIL: u16 = u16::MAX;

/// Caller-owned storage. Supply one entry per block in one direction.
#[derive(Clone, Copy, Default, Debug)]
pub struct Slot {
    length: u16,
    consumed: bool,
    // A separate index space in the same allocation. Entry i records
    // the block assigned to the i-th sent descriptor until it is read.
    posted: u16,
}

impl Slot {
    /// Unassigned block.
    pub const EMPTY: Self = Self {
        length: 0,
        consumed: false,
        posted: 0,
    };
}

pub(super) struct Pool<'a> {
    slots: &'a mut [Slot],
    search: usize,
    read: usize,
    free: usize,
    pub sent: usize,
}

impl<'a> Pool<'a> {
    pub(super) fn new(slots: &'a mut [Slot]) -> Self {
        let mut pool = Self {
            slots,
            search: 0,
            read: 0,
            free: 0,
            sent: 0,
        };
        pool.reset();
        pool
    }
    pub(super) fn reset(&mut self) {
        self.slots.fill(Slot::EMPTY);
        // smq_blockmap_ctor reserves the final block. All descriptor
        // positions, including the last one, still participate in wrap.
        if let Some(last) = self.slots.last_mut() {
            last.length = TAIL;
        }
        self.search = 0;
        self.read = 0;
        self.free = 0;
        self.sent = 0;
    }

    fn run(&self, first: usize, n: usize) -> Option<usize> {
        let mut found = 0;
        for (i, s) in self.slots.iter().enumerate().skip(first) {
            if s.length == 0 {
                found += 1;
                if found == n {
                    return Some(i + 1 - n);
                }
            } else {
                found = 0;
            }
        }
        None
    }

    pub(super) fn find(&self, half: Half, count: usize) -> Option<Span> {
        // One empty slot disambiguates the two wrapped cursor values.
        if half.next(self.sent) == self.read {
            return None;
        }
        let start = self
            .run(self.search, count)
            .or_else(|| self.run(0, count))?;
        Some(Span { start, count })
    }

    pub(super) fn post(&mut self, half: Half, span: Span) {
        let end = span.start + span.count;
        self.slots[span.start].length = span.count as u16;
        for slot in &mut self.slots[span.start + 1..end] {
            slot.length = TAIL;
        }
        self.slots[self.sent].posted = span.start as u16;
        self.sent = half.next(self.sent);
        self.search = if span.count == 1 {
            end % (half.count - 1)
        } else {
            end - 1
        };
    }

    fn confirm(&mut self, half: Half, index: usize) -> Result<()> {
        let distance = |to: usize| (to + half.count - self.read) % half.count;
        if distance(index) > distance(self.sent) {
            return Err(BAD);
        }
        let mut next = self.read;
        while next != index {
            let block = self.slots[next].posted;
            self.slots[usize::from(block)].consumed = true;
            next = half.next(next);
        }
        self.read = next;
        Ok(())
    }

    fn release(&mut self, word: u32) -> Result<()> {
        let start = word as usize;
        let first = self.slots.get(start).ok_or(BAD)?;
        if !first.consumed || matches!(first.length, 0 | TAIL) {
            return Err(BAD);
        }
        let end = start + usize::from(first.length);
        for slot in &mut self.slots[start..end] {
            slot.length = 0;
            slot.consumed = false;
        }
        Ok(())
    }

    pub(super) fn reclaim(
        &mut self,
        half: Half,
        mem: &mut impl DmaBuffer,
        h: &(impl Barrier + ?Sized),
    ) -> Result<()> {
        let tail = half.cursor(mem, half.consumer + FREE)?;
        h.fence(Fence::DmaRead);
        self.confirm(half, half.cursor(mem, half.consumer + SENT)?)?;
        while self.free != tail {
            let word = wire::read(mem, node(half.consumer, self.free));
            self.release(word)?;
            self.free = half.next(self.free);
            wire::publish(mem, h, half.producer + FREE, self.free as u32);
        }
        Ok(())
    }
}

/// Blocks go back once, by the head of a message that was read, and no two
/// messages share one.
#[cfg(kani)]
#[kani::proof]
#[kani::unwind(5)]
fn block_ownership() {
    let half = Half::pair(1168).unwrap()[0];
    let mut slots = [Slot::EMPTY; 4];
    let mut pool = Pool::new(&mut slots);
    let amount: usize = kani::any();
    kani::assume((1..=3).contains(&amount));
    let first = pool.find(half, amount).unwrap();
    assert!(first.start == 0 && first.count == amount);
    pool.post(half, first);
    let block: u32 = kani::any();
    assert!(pool.release(block).is_err());
    assert!(pool.confirm(half, 2).is_err());
    let next: usize = kani::any();
    kani::assume((1..=3).contains(&next));
    if let Some(span) = pool.find(half, next) {
        assert!(span.start >= amount && span.start + span.count <= 3);
        pool.post(half, span);
    }
    pool.confirm(half, 1).unwrap();
    assert!(pool.release(block).is_ok() == (block == 0));
    assert!(pool.release(block).is_err());
}
