//! What to answer when the tiler runs out of heap.
//!
//! The counters come from the firmware on behalf of a user's stream, so they
//! are checked, not trusted.
//!
//! linux: `group_process_tiler_oom()`, `panthor_heap_grow()`; kbase
//! `validate_allocation_request()`

/// The render pass counters of one queue, as its output page reports them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Passes {
    /// Vertex and tiling started. linux: `heap_vt_start`
    pub started: u32,
    /// Vertex and tiling ended. linux: `heap_vt_end`
    pub tiled: u32,
    /// Fragment ended. linux: `heap_frag_end`
    pub finished: u32,
}

/// How far a heap may grow.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    /// Most chunks.
    pub chunks: u32,
    /// Most render passes in flight that still earn a new chunk.
    pub in_flight: u32,
}

/// The answer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Answer {
    /// Hand over another chunk.
    Grow,
    /// Hand over nothing. The firmware waits for passes in flight, or runs
    /// the stream's own handler, or fails the queue.
    Wait,
    /// The counters are impossible: the group cannot be trusted.
    Broken,
}

/// Decide. `held` is how many chunks the heap has, `spare` whether the pool
/// has one to give.
#[inline]
#[must_use]
pub const fn answer(p: Passes, limits: Limits, held: u32, spare: bool) -> Answer {
    if p.finished > p.tiled || p.tiled >= p.started {
        return Answer::Broken;
    }
    if p.started - p.finished <= limits.in_flight && held < limits.chunks && spare {
        Answer::Grow
    } else {
        Answer::Wait
    }
}

/// A chunk as the hardware links it: its page address and, in the low twelve
/// bits, its size in pages. linux: kbase `encode_chunk_ptr()`
///
/// `va` and `size` are multiples of 4 KiB and `size` is at most 8 MiB.
#[inline]
#[must_use]
pub const fn chunk_pointer(va: u64, size: u32) -> u64 {
    (va & !0xfff) | (size >> 12) as u64
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_case() {
        let l = Limits {
            chunks: 4,
            in_flight: 2,
        };
        let p = |started, tiled, finished| Passes {
            started,
            tiled,
            finished,
        };
        assert_eq!(answer(p(3, 2, 1), l, 3, true), Answer::Grow);
        assert_eq!(answer(p(3, 2, 1), l, 3, false), Answer::Wait);
        assert_eq!(answer(p(3, 2, 1), l, 4, true), Answer::Wait);
        assert_eq!(answer(p(4, 2, 1), l, 0, true), Answer::Wait);
        assert_eq!(answer(p(2, 2, 1), l, 0, true), Answer::Broken);
        assert_eq!(answer(p(3, 1, 2), l, 0, true), Answer::Broken);
        assert_eq!(answer(p(0, 0, 0), l, 0, true), Answer::Broken);
        assert_eq!(chunk_pointer(0x7_0020_0000, 2 << 20), 0x7_0020_0200);
    }
}
