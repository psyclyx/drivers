//! Paired input and shared DMA geometries. Linux
//! `cam_isp_tfe_dual_stripe_config`, `cam_tfe_update_dual_config`,
//! `cam_tfe_bus_update_stripe_cfg` and `cam_tfe_bus_update_wm`.

use crate::{Invalid, Result, Stream, Sync};

/// End of a synchronized CAMIF path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    /// Left stripe, update source and completion owner.
    Left,
    /// Right stripe, externally triggered.
    Right,
}

/// Paired static configuration. Supply the same frame timing, slot count,
/// outputs and per-output cadence. Select the local crop, tuning, status
/// checks and statistics capacity independently on each side.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Left frontend.
    pub left: crate::Config,
    /// Right frontend.
    pub right: crate::Config,
}

/// Two sets of register geometry over a single arena. The corresponding
/// image planes have the same address and occupy adjoining horizontal
/// stripes. Statistics use separate nonoverlapping allocations.
#[derive(Debug, Clone, Copy)]
pub struct Layout {
    /// Left register programming and statistics offsets.
    pub left: crate::Layout,
    /// Right register programming and statistics offsets.
    pub right: crate::Layout,
}
impl Layout {
    /// Total mapped bytes for all slots and outputs on both sides.
    #[must_use]
    pub const fn bytes(&self) -> usize {
        self.left.bytes
    }
    /// Sum of the slot strides in all allocations. Use each side's
    /// `stride(port)` to advance a particular plane.
    #[must_use]
    pub const fn slot_bytes(&self) -> usize {
        self.left.slot_bytes
    }
}

// The two capacities may differ for statistics. Image rows must fill a
// common stride with no gap or overlap. Packing group boundaries and
// per-stripe limits are checked by Stream::geometry.
pub(super) fn compatible(l: Stream, r: Stream) -> bool {
    l.port == r.port
        && l.sampling == r.sampling
        && (l.port.statistics()
            || l.stripe == 0
                && r.stripe == l.width
                && l.height == r.height
                && l.stride == r.stride
                && l.slice_height == r.slice_height
                && l.format == r.format)
}

impl Config {
    /// Bind the two CAMIF resources. Both indices are zero based. The
    /// master selects the slave index, the slave selects the master
    /// index. Set each right pixel stream's `stripe` to the corresponding
    /// left width in output samples. Decoder crops may include extra
    /// border samples consumed by processing before the write bus.
    pub fn new(
        [left_id, right_id]: [u8; 2],
        mut left: crate::Config,
        mut right: crate::Config,
    ) -> Result<Self> {
        if left_id >= 3 || right_id >= 3 || left_id == right_id {
            return Err(Invalid::Pair.into());
        }
        left.camif.as_mut().ok_or(Invalid::Paths)?.sync = Sync::Master(right_id);
        right.camif.as_mut().ok_or(Invalid::Paths)?.sync = Sync::Slave(left_id);
        Ok(Self { left, right })
    }

    /// Validate the coupled paths and allocate both sets of offsets.
    /// Uses one frame address per image and two per statistics output.
    pub fn layout(&self) -> Result<Layout> {
        self.partition(false)
    }

    /// All image writers share the same protected frame. Left and right
    /// statistics retain separate offsets within the ordinary allocation.
    pub fn secure_layout(&self) -> Result<Layout> {
        self.partition(true)
    }

    fn partition(&self, secure: bool) -> Result<Layout> {
        let mut left = self.left.partition(secure)?;
        let mut right = self.right.partition(secure)?;
        let a = self.left.camif.ok_or(Invalid::Pair)?;
        let b = self.right.camif.ok_or(Invalid::Pair)?;
        if !matches!((a.sync,b.sync),(Sync::Master(i),Sync::Slave(j)) if i!=j)
            || self.left.slots != self.right.slots
            || left.outputs != right.outputs
            || a.lines != b.lines
            || a.vbi != b.vbi
        {
            return Err(Invalid::Pair.into());
        }
        for p in right.planes.iter_mut().flatten() {
            let l = self.left.stream(p.port).ok_or(Invalid::Pair)?;
            let r = self.right.stream(p.port).ok_or(Invalid::Pair)?;
            if !compatible(l, r) {
                return Err(Invalid::Pair.into());
            }
            if p.port.statistics() {
                p.offset = left.stride(p.port);
                left.append(p.geometry.bytes)?;
            } else {
                p.offset = left.plane(p.port).ok_or(Invalid::Pair)?.offset;
            }
        }
        left.finish(self.left.slots)?;
        right.slot_bytes = left.slot_bytes;
        right.finish(self.right.slots)?;
        Ok(Layout { left, right })
    }
}
