//! [`Heap`]: memory for the tiler, in chunks the hardware links itself.
//!
//! The caller donates the chunks and maps them, cached and writable, in the
//! group's address space. Some are linked before the first use. When the
//! tiler runs out, the firmware asks, and [`Heap::answer`] decides with
//! [`oom::answer`] whether to hand over another. A chunk once handed over
//! belongs to the GPU until the group is gone and its caches were flushed:
//! then [`Heap::reclaim`].
//!
//! The firmware does not say when it has taken a chunk. One that arrives while
//! the group leaves its slot may be forgotten there: the firmware asks again
//! afterwards, and the first stays lent. Linux has the same leak. Allow for a
//! few chunks more than the streams need.
//!
//! linux: `panthor_heap.c`; kbase `mali_kbase_csf_tiler_heap.c`

pub mod oom;

use crate::error::{Error, Invalid, Result};
use crate::fw::layout::LINE;
use hw::DmaBuffer;
use oom::{Answer, Limits, Passes, chunk_pointer};

/// Smallest and largest chunk. linux: `panthor_heap_create()`
const CHUNK: core::ops::RangeInclusive<u32> = 128 << 10..=8 << 20;
/// Bytes at the start of a chunk that software fills in: the next chunk,
/// then zeros. linux: `struct panthor_heap_chunk_header`
const HEADER: usize = 64;
/// Bytes of a heap context. It gets cache lines of its own, because the GPU
/// writes it at any time. linux: `HEAP_CONTEXT_SIZE`
const CONTEXT: usize = LINE as usize;

#[derive(Debug)]
struct Chunk<D> {
    memory: D,
    va: u64,
    /// The GPU has it.
    lent: bool,
}

/// One tiler heap with room for `N` chunks.
#[derive(Debug)]
pub struct Heap<D, const N: usize> {
    chunks: [Option<Chunk<D>>; N],
    size: u32,
    limits: Limits,
    context: D,
    context_va: u64,
}

impl<D: DmaBuffer, const N: usize> Heap<D, N> {
    /// An empty heap with chunks of `size` bytes. `context` is 128 bytes,
    /// aligned to as much and mapped at `context_va`. It comes back if a
    /// parameter is unsuitable.
    pub fn new(
        mut context: D,
        context_va: u64,
        size: u32,
        limits: Limits,
    ) -> core::result::Result<Self, (Error, D)> {
        let line = u64::from(LINE);
        let good = CHUNK.contains(&size)
            && size.is_multiple_of(0x1000)
            && limits.chunks > 0
            && limits.in_flight > 0
            && context.len() >= CONTEXT
            && context.bus_addr().is_aligned(line)
            && context_va.is_multiple_of(line)
            && context_va != 0;
        if !good {
            return Err((Invalid::Heap.into(), context));
        }
        context.zero(0, CONTEXT);
        context.sync_for_device(0, CONTEXT);
        Ok(Self {
            chunks: [const { None }; N],
            size,
            limits,
            context,
            context_va,
        })
    }

    /// Donate a chunk that is mapped at `va`. It comes back if it does not
    /// fit or there is no room.
    pub fn give(&mut self, memory: D, va: u64) -> core::result::Result<(), D> {
        let end = va.checked_add(self.size.into());
        let good = memory.len() >= self.size as usize
            && va != 0
            && va.is_multiple_of(0x1000)
            && end.is_some_and(|e| e <= 1 << 48);
        match self.chunks.iter_mut().find(|c| c.is_none()) {
            Some(free) if good => {
                *free = Some(Chunk {
                    memory,
                    va,
                    lent: false,
                });
                Ok(())
            }
            _ => Err(memory),
        }
    }

    /// Address of the heap context: what the stream names the heap by.
    #[must_use]
    pub const fn context(&self) -> u64 {
        self.context_va
    }
    /// Chunks the GPU has.
    #[must_use]
    pub fn lent(&self) -> u32 {
        self.chunks.iter().flatten().filter(|c| c.lent).count() as u32
    }

    /// Lend a chunk whose header points to `next`.
    fn lend(&mut self, next: u64) -> Option<u64> {
        let size = self.size;
        let c = self.chunks.iter_mut().flatten().find(|c| !c.lent)?;
        c.memory.zero(0, HEADER);
        c.memory.write_u64_le(0, next);
        c.memory.sync_for_device(0, HEADER);
        c.lent = true;
        Some(chunk_pointer(c.va, size))
    }

    /// Link the first `count` chunks and return the address of the first
    /// one, which the stream sets its heap up with.
    ///
    /// linux: `panthor_heap_create()`, `panthor_alloc_heap_chunk()`
    pub fn start(&mut self, count: u32) -> Result<u64> {
        let spare = self.chunks.iter().flatten().filter(|c| !c.lent).count();
        if self.lent() != 0 || count == 0 || count > self.limits.chunks || count as usize > spare {
            return Err(Invalid::Heap.into());
        }
        let first = (0..count).try_fold(0, |next, _| self.lend(next));
        Ok(first.ok_or(Invalid::Heap)? & !0xfff)
    }

    /// Decide what a queue that ran out gets: a chunk pointer, or `None` to
    /// make do. An error means its counters are impossible: condemn the
    /// group. A chunk the driver could not deliver goes back with
    /// [`put_back`](Self::put_back).
    ///
    /// linux: `panthor_heap_grow()`
    pub fn answer(&mut self, passes: Passes) -> Result<Option<u64>> {
        let spare = self.chunks.iter().flatten().any(|c| !c.lent);
        match oom::answer(passes, self.limits, self.lent(), spare) {
            Answer::Grow => Ok(self.lend(0)),
            Answer::Wait => Ok(None),
            Answer::Broken => Err(Invalid::Heap.into()),
        }
    }

    /// Undo an [`answer`](Self::answer) that never reached the firmware.
    /// linux: `panthor_heap_return_chunk()`
    pub fn put_back(&mut self, pointer: u64) {
        let size = self.size;
        for c in self.chunks.iter_mut().flatten() {
            if chunk_pointer(c.va, size) == pointer {
                c.lent = false;
            }
        }
    }

    /// The group that used the heap has been detached: every chunk is ours
    /// again, and the heap can be started afresh.
    pub fn reclaim(&mut self) {
        for c in self.chunks.iter_mut().flatten() {
            c.lent = false;
        }
        self.context.zero(0, CONTEXT);
        self.context.sync_for_device(0, CONTEXT);
    }

    /// The memory, once nothing is lent.
    #[allow(clippy::result_large_err)]
    pub fn into_buffers(self) -> core::result::Result<(D, [Option<D>; N]), Self> {
        if self.lent() != 0 {
            return Err(self);
        }
        Ok((self.context, self.chunks.map(|c| c.map(|c| c.memory))))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use hw::dma::HostDma;
    use std::vec::Vec;

    const SIZE: u32 = 128 << 10;
    type Mem = HostDma<Vec<u8>>;

    fn memory(at: u64) -> Mem {
        HostDma::new(std::vec![0xaa; SIZE as usize], BusAddr(at))
    }
    fn heap(chunks: u64, limits: Limits) -> Heap<Mem, 4> {
        let mut h = Heap::new(memory(0x1000), 0x9000, SIZE, limits).unwrap();
        for n in 0..chunks {
            assert!(
                h.give(
                    memory(0x10_0000 * (n + 1)),
                    0x4000_0000 + n * u64::from(SIZE)
                )
                .is_ok()
            );
        }
        h
    }
    const LIMITS: Limits = Limits {
        chunks: 3,
        in_flight: 2,
    };
    const PASSES: Passes = Passes {
        started: 2,
        tiled: 1,
        finished: 0,
    };

    #[test]
    fn initial_chunks_form_a_list() {
        let mut h = heap(3, LIMITS);
        let mut at = h.start(3).unwrap();
        for left in (0..3).rev() {
            let c = h.chunks.iter().flatten().find(|c| c.va == at).unwrap();
            let next = c.memory.read_u64_le(0);
            assert_eq!((8..HEADER).map(|i| c.memory.read_u8(i)).max(), Some(0));
            if left == 0 {
                assert_eq!(next, 0);
            } else {
                assert_eq!(next & 0xfff, u64::from(SIZE >> 12));
                at = next & !0xfff;
            }
        }
        assert!(h.start(1).is_err());
    }

    #[test]
    fn an_undelivered_chunk_is_not_lost() {
        let mut h = heap(4, LIMITS);
        h.start(2).unwrap();
        for _ in 0..10 {
            let c = h.answer(PASSES).unwrap().unwrap();
            assert_eq!(h.lent(), 3);
            h.put_back(c);
            assert_eq!(h.lent(), 2);
        }
        assert!(h.answer(PASSES).unwrap().is_some());
        // The limit, though a spare chunk is left.
        assert_eq!(h.answer(PASSES), Ok(None));
        let h = h.into_buffers().unwrap_err();
        let mut h = h;
        h.reclaim();
        assert!(h.into_buffers().is_ok());
    }

    #[test]
    fn unsuitable_memory_comes_back() {
        assert!(Heap::<_, 4>::new(memory(0x1000), 0x9000, SIZE - 1, LIMITS).is_err());
        assert!(Heap::<_, 4>::new(memory(0x1040), 0x9000, SIZE, LIMITS).is_err());
        let mut h = heap(4, LIMITS);
        assert!(h.give(memory(0), 0x8000_0000).is_err());
        let mut h2 = heap(0, LIMITS);
        assert!(h2.give(memory(0), 0x8000_0010).is_err());
        assert!(h2.start(1).is_err() && h.start(4).is_err());
    }
}
