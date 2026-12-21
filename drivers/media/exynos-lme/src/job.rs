//! Luma and motion format geometry from `lme_hw_s_cache_size`,
//! `lme_hw_s_{r,w}dma_init` and `is_hw_lme_set_i_subdev_config`.
use crate::{Invalid, Result, Tuning};
use blit::{Access, Address, Plan};
use hw::DmaBuffer;

/// A single two-dimensional DMA view.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Plane {
    /// Hardware distance between starts of adjacent rows, in bytes.
    pub pitch: u32,
    /// Row count.
    pub rows: u32,
    /// Minimum mapped length including end padding.
    pub bytes: u32,
}
impl Plane {
    const fn linear(pitch: u32, rows: u32) -> Self {
        Self {
            pitch,
            rows,
            bytes: (pitch * rows).next_multiple_of(16),
        }
    }
    const fn history(pitch: u32, rows: u32) -> Self {
        // Internal allocations use 32-byte row alignment. The client
        // walks by the active width even on the reverse scan.
        Self {
            pitch,
            rows,
            bytes: pitch.next_multiple_of(32) * rows,
        }
    }
    pub(crate) const fn last(self) -> u32 {
        self.pitch * (self.rows - 1)
    }
}
/// Storage required for one temporal comparison.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Layout {
    /// Same layout for the previous and current luma buffers.
    pub luma: Plane,
    /// Two signed 16-bit lanes per 8×4 tile.
    pub vectors: Plane,
    /// One 16-bit sum of absolute differences per tile.
    pub sad: Plane,
    /// Two 8-bit motion lanes per 16×16 cell, one allocation per bank.
    pub history: Plane,
}
impl Layout {
    /// Compute all row and allocation lengths. Partial edge tiles
    /// and partial macroblocks each need a result slot.
    pub fn new(width: u32, height: u32) -> Result<Self> {
        if !(16..=2047).contains(&width) || !(16..=2047).contains(&height) {
            return Err(Invalid::Size.into());
        }
        let columns = width.div_ceil(8);
        let rows = height.div_ceil(4);
        Ok(Self {
            luma: Plane::linear(width.next_multiple_of(16), height),
            vectors: Plane::linear(4 * columns, rows),
            sad: Plane::linear(2 * columns, rows),
            history: Plane::history(2 * width.div_ceil(16), height.div_ceil(16)),
        })
    }
    /// Byte offset of a vector within its plane, indexed by tile.
    #[must_use]
    pub const fn vector_offset(self, column: u32, row: u32) -> Option<u32> {
        if column >= self.vectors.pitch / 4 || row >= self.vectors.rows {
            return None;
        }
        let Some(start) = row.checked_mul(self.vectors.pitch) else {
            return None;
        };
        let Some(offset) = start.checked_add(column * 4) else {
            return None;
        };
        if self.vectors.bytes < 4 || offset > self.vectors.bytes - 4 {
            return None;
        }
        Some(offset)
    }
}
/// Hardware output lanes. Values are returned at the programmed
/// formatter precision. Consumers supply their own coordinate convention.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Vector {
    /// First signed component.
    pub x: i16,
    /// Second signed component.
    pub y: i16,
}
impl Vector {
    /// Decode a little-endian 32-bit motion record.
    #[inline]
    #[must_use]
    pub const fn from_bytes([x0, x1, y0, y1]: [u8; 4]) -> Self {
        Self {
            x: i16::from_le_bytes([x0, x1]),
            y: i16::from_le_bytes([y0, y1]),
        }
    }
}
/// Cache routing in `__is_hw_lme_set_rdma`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Order {
    /// Previous luma on cache zero, current on cache one.
    Temporal,
    /// Swap the inputs for still-image reprocessing.
    Reprocess,
}
/// One frame, using two source images and a pair of history surfaces.
/// [Layout::new] reports the required sizes. Use a fresh pair or mark
/// the first frame after changing dimensions or resetting the engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Job {
    /// Active pixels in each input row.
    pub width: u32,
    /// Input row count.
    pub height: u32,
    /// Previous eight-bit luma.
    pub previous: Address,
    /// Current eight-bit luma.
    pub current: Address,
    /// Motion result.
    pub vectors: Address,
    /// Optional absolute difference output.
    pub sad: Option<Address>,
    /// The two macroblock motion buffers in logical bank order.
    pub history: [Address; 2],
    /// Reset hardware history rotation.
    pub first: bool,
    /// Which direction to compare.
    pub order: Order,
    /// Cost function, range and noise threshold.
    pub tuning: Tuning,
}
impl Job {
    /// First temporal frame with both motion and absolute-difference
    /// outputs. Buffers 0 and 1 hold luma, 2 holds vectors, 3 holds
    /// costs and 4 and 5 are writable history.
    #[must_use]
    pub const fn new(width: u32, height: u32) -> Self {
        Self {
            width,
            height,
            previous: Address::base(0),
            current: Address::base(1),
            vectors: Address::base(2),
            sad: Some(Address::base(3)),
            history: [Address::base(4), Address::base(5)],
            first: true,
            order: Order::Temporal,
            tuning: Tuning::V21,
        }
    }
    /// Check geometry and tuning and calculate storage requirements.
    pub fn layout(&self) -> Result<Layout> {
        self.tuning.validate()?;
        Layout::new(self.width, self.height)
    }
}

pub(crate) struct Program {
    pub job: Job,
    pub layout: Layout,
    pub input: [u32; 2],
    pub vectors: u32,
    pub sad: Option<u32>,
    pub read: [u32; 2],
    pub write: [u32; 2],
}
impl Program {
    pub(crate) fn bind<D: DmaBuffer, const N: usize>(
        plan: &mut Plan<'_, D, N, 1>,
        job: Job,
    ) -> Result<Self> {
        let layout = job.layout()?;
        let mut map = |a, p: Plane, access| -> Result<u32> {
            let region = plan.bind(a, p.bytes, 16, access).map_err(Invalid::Buffer)?;
            // The enclosing pool requires every mapping below 4 GiB.
            Ok(region.addr.0 as u32)
        };
        let mut input = [
            map(job.previous, layout.luma, Access::Read)?,
            map(job.current, layout.luma, Access::Read)?,
        ];
        if job.order == Order::Reprocess {
            input.reverse();
        }
        let vectors = map(job.vectors, layout.vectors, Access::Write)?;
        let sad = job
            .sad
            .map(|a| map(a, layout.sad, Access::Write))
            .transpose()?;
        // Hardware reads and updates these surfaces within the frame.
        // An exclusive lease covers both directions.
        let zero = map(job.history[0], layout.history, Access::Write)?;
        let one = map(job.history[1], layout.history, Access::Write)?;
        let tail = layout.history.last();
        Ok(Self {
            job,
            layout,
            input,
            vectors,
            sad,
            read: [one + tail, zero],
            write: [one, zero + tail],
        })
    }
    pub(crate) fn size(&self) -> u32 {
        self.job.width | (self.job.height << 11)
    }
    pub(crate) fn prefetch(&self) -> u32 {
        (self.job.width * 15 / 100).div_ceil(16) | 128
    }
}
