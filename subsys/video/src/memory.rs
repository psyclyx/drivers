//! Codec storage with explicit device-only ownership.
//!
//! Ordinary `DmaBuffer` mappings support staging and cache maintenance.
//! A `Protected` region owns the caller's secure allocator lease.
//! The producer and consumer arrange initialization, coherence and
//! protection in their own domain. Queue publication uses DMA barriers.
//! linux: exynos/mfc/mfc_mem.c, mfc_buf.c, bigo.c and msm/vidc/msm_smem.c.

use crate::Arena;
pub use hw::dma::memory::{Mappable, Memory, Unmapped};

/// Device-only lease in a checked 32-bit codec address window.
/// Hardware protection must already be active before use.
///
/// ```compile_fail
/// use video::{Client, Protected, Ticket};
/// fn readback(mut c: Client<'_, Protected<()>, 2>, t: Ticket) {
///     c.read(&hw::NopHal, t, 0, &mut [0; 16]).unwrap();
/// }
/// ```
pub type Protected<L> = hw::dma::memory::Protected<L, Arena>;

/// One ordinary or device-only allocation in a mixed session table.
pub type Allocation<D, L> = hw::dma::memory::Allocation<D, L, Arena>;

impl From<Arena> for hw::Segment {
    fn from(value: Arena) -> Self {
        value.segment()
    }
}
