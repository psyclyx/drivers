//! The application processor's power state for remote processors.
//!
//! SM8850 publishes it in a global SMEM item next to the awake bit of
//! [`crate::sleep`]. A remote processor reads when the last suspend and
//! resume happened. Write the state before changing the awake bit.
//! linux: smp2p_sleepstate.c, struct qcom_power_state.
use crate::{Error, Fault, Result, error::smem};
use hw::{Barrier, DmaBuffer, Fence, Hal, Mmio};
use qcom_smem::{Controller as Smem, Item, Target};

/// QCOM_POWER_STATE_SMEM_ID.
pub const ITEM: u16 = 512;
/// Size of the record.
pub const SIZE: usize = 32;
const STATE: usize = 8;
const RESUMED: usize = 16;
const SUSPENDED: usize = 24;

/// What the application processor is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Power {
    /// Running, or about to after a suspend.
    Resume = 1,
    /// Entering system suspend.
    Suspend = 2,
}

/// The published record.
#[derive(Debug)]
pub struct PowerState {
    item: Item,
}
impl PowerState {
    /// Create or adopt the record, and report a running processor. `ticks`
    /// is the architected virtual counter.
    /// linux: smp2p_sleepstate_probe.
    pub async fn start<L: Mmio, B: DmaBuffer>(
        h: &(impl Hal + ?Sized),
        memory: &mut Smem<L, B>,
        ticks: u64,
    ) -> Result<Self> {
        let item = memory
            .ensure(h, Target::Global, ITEM, SIZE)
            .await
            .map_err(smem)?;
        if !item.offset().is_multiple_of(4) {
            return Err(Error::Device(Fault::Header));
        }
        let mut view = memory.view(item).map_err(smem)?;
        // Version 1, subsystem 0.
        view.write_u32_le(0, 1);
        view.write_u32_le(4, 0);
        view.sync_for_device(0, 8);
        let this = Self { item };
        this.publish(h, memory.memory().map_err(smem)?, Power::Resume, ticks)?;
        Ok(this)
    }
    /// Report a transition at `ticks`.
    /// linux: sleepstate_pm_notifier.
    pub fn publish(
        &self,
        h: &(impl Barrier + ?Sized),
        memory: &mut impl DmaBuffer,
        power: Power,
        ticks: u64,
    ) -> Result<()> {
        let mut view = self.item.view(memory).map_err(smem)?;
        let at = match power {
            Power::Resume => RESUMED,
            Power::Suspend => SUSPENDED,
        };
        view.write_u32_le(at, ticks as u32);
        view.write_u32_le(at + 4, (ticks >> 32) as u32);
        view.write_u32_le(STATE, power as u32);
        view.sync_for_device(STATE, SIZE - STATE);
        h.fence(Fence::DmaWrite);
        Ok(())
    }
}
