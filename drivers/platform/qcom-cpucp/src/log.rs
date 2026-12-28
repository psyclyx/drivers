//! Text logs of the processors in reserved memory.
//! linux: cpucp_log.c.
//!
//! CPUCP fills two buffers in turn and rings. The first word of the first
//! buffer says which one, and how full it is. A PDP sends the place in the
//! command of the ring.
use crate::{Error, Fault, Result};
use hw::{Mmio, Reg};

/// Part of a buffer with new text.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Region {
    /// Buffer number.
    pub buffer: usize,
    /// First byte, a multiple of four.
    pub offset: usize,
    /// Bytes.
    pub len: usize,
}
impl Region {
    /// From the marker of CPUCP, for two buffers of `size` bytes. The
    /// marker itself is not text.
    pub const fn from_marker(marker: u32, size: usize) -> Option<Self> {
        let end = marker as usize;
        if end >= 4 && end <= size {
            Some(Self {
                buffer: 0,
                offset: 4,
                len: end - 4,
            })
        } else if end > size && end <= 2 * size {
            Some(Self {
                buffer: 1,
                offset: 0,
                len: end - size,
            })
        } else {
            None
        }
    }
    /// From the ring of a PDP, for one buffer of `size` bytes at physical
    /// address `base`. Text past the end is cut off.
    pub const fn from_ring(command: u64, base: u32, size: usize) -> Option<Self> {
        let word = (command >> 32) as u32;
        let start = word << 8;
        if start < base {
            return None;
        }
        let offset = (start - base) as usize;
        if offset >= size || !offset.is_multiple_of(4) {
            return None;
        }
        let len = ((word >> 24) as usize + 1) << 8;
        let left = size - offset;
        Some(Self {
            buffer: 0,
            offset,
            len: if len < left { len } else { left },
        })
    }
}
/// Value for the log channel of a PDP that switches its log on or off.
/// linux: `set_log_enabled()`.
pub const fn switch(on: bool) -> u32 {
    on as u32
}

/// Read the marker of the first CPUCP buffer after the ring.
pub fn marker<M: Mmio>(first: &M, size: usize) -> Result<Region> {
    match first.read(Reg::<u32>::new(0)) {
        u32::MAX => Err(Error::Gone),
        v => Region::from_marker(v, size).ok_or(Fault::Log(v).into()),
    }
}
/// Copy text out of a buffer. Returns the bytes copied. The memory is
/// ordinary DRAM. If the reader is slow, the processor writes over it.
pub fn copy<M: Mmio>(buffer: &M, region: Region, out: &mut [u8]) -> usize {
    let n = region.len.min(out.len());
    for (i, part) in out[..n].chunks_mut(4).enumerate() {
        let word: u32 = buffer.read(Reg::new(region.offset + 4 * i));
        part.copy_from_slice(&word.to_le_bytes()[..part.len()]);
    }
    n
}
