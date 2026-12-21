//! linux: samsung_heap.c, chunk_heap.c, cma_heap.c, carveout_heap.c,
//! gcma_heap.c, secure_buffer.c and samsung-secure-iova.c.
use crate::{Invalid, Result};
use hw::{BusAddr, Segment};

/// Start of the secure domain. MFC addresses the next 3 GiB.
pub const BASE: u64 = 0x4000_0000;
/// Exclusive upper bound of the 32-bit secure domain.
pub const END: u64 = 1 << 32;
/// Largest useful SysMMU security granule.
pub const MAX_ALIGN: u32 = 16 * 1024 * 1024;

/// Physical allocation strategy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Fixed-sized scatterlist chunks.
    Chunks,
    /// One CMA, reserved-memory or fixed GCMA extent.
    Contiguous,
}

/// Placement in the shared secure device address space.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Placement {
    /// Lowest aligned free address.
    First,
    /// Fixed firmware ABI location.
    At(BusAddr),
}

/// Heap properties supplied by the platform.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Firmware protection class, never zero.
    pub protection_id: u32,
    /// Physical allocation granule in bytes, a power of two.
    pub alignment: u32,
    /// Chunk or contiguous storage.
    pub kind: Kind,
    /// Request the contiguous video heap's 512-byte tail allowance.
    pub video_padding: bool,
    /// Reserve space for an external mapping owner without a static loan.
    pub dynamic: bool,
}

/// Required physical storage for one request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Allocation including alignment and any video padding.
    pub bytes: u32,
    /// Number of separately provided chunks.
    pub count: u32,
    /// Physical bytes in each chunk.
    pub chunk_size: u32,
}

impl Config {
    /// Linux chunk heaps round the request directly to a multiple of
    /// the chunk size. Contiguous heaps optionally add video padding first.
    pub fn layout(self, request: u32) -> Result<Layout> {
        let a = self.alignment;
        if self.protection_id == 0 || a < trusty::PAGE || !a.is_power_of_two() {
            return Err(Invalid::Config.into());
        }
        let extra = if self.video_padding && self.kind == Kind::Contiguous {
            512
        } else {
            0
        };
        let bytes = request
            .checked_add(extra)
            .and_then(|n| n.checked_next_multiple_of(a))
            .ok_or(Invalid::Size)?;
        if request == 0 || u64::from(bytes) > END - BASE {
            return Err(Invalid::Size.into());
        }
        let chunk_size = if self.kind == Kind::Chunks { a } else { bytes };
        Ok(Layout {
            bytes,
            chunk_size,
            count: bytes / chunk_size,
        })
    }
}

/// linux: buffer_protect_trusty. The upper word is the device IOVA.
#[inline]
pub const fn tag(address: u32, protection_id: u32) -> u64 {
    ((address as u64) << 32) | protection_id as u64
}

pub(crate) fn window(start: u64, bytes: u32, align: u32) -> Result<Segment> {
    if !start.is_multiple_of(u64::from(align)) || start < BASE || start > END - u64::from(bytes) {
        return Err(Invalid::Address.into());
    }
    Ok(Segment::new(BusAddr(start), bytes))
}

pub(crate) const fn overlaps(a: Segment, b: Segment) -> bool {
    a.addr.0 < b.end() && b.addr.0 < a.end()
}
