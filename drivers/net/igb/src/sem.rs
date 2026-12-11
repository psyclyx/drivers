//! igb's use of the shared hardware semaphores
//! ([`intel_eth::sem::Semaphore`]): which `SMBI` policy each MAC has and
//! how the NVM is taken (`igb_acquire_nvm_82575()`,
//! `igb_release_nvm_82575()`).

use hw::{Diag, Mmio, Sleep};
use intel_eth::sem::{SmbiPolicy, release_eecd_grant};

use crate::ctrl::Timeouts;
use crate::ctx::Hw;
use crate::error::{Result, Vocab};
use crate::quirks::MacType;
use crate::regs::swfw;

/// The semaphore state for one port, reporting in igb's vocabulary.
pub type Semaphore = intel_eth::sem::Semaphore<Vocab>;

/// The semaphore for `mac` with an NVM of `word_size` words. I210 and
/// newer may clear a stuck `SMBI` once (`dev_spec->clear_semaphore_once`).
#[must_use]
pub const fn semaphore(mac: MacType, word_size: u16, t: &Timeouts) -> Semaphore {
    let policy = if mac.at_least(MacType::I210) {
        SmbiPolicy::ClearOnce
    } else {
        SmbiPolicy::Fail
    };
    Semaphore::new(word_size, policy, t.swsm_poll, t.swfw_sync, t.nvm_grant)
}

/// `igb_acquire_nvm_82575()`: the `EEP_SM` resource, then (before I210)
/// the `EECD.REQ`/`GNT` grant.
pub async fn acquire_nvm<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    sem: &mut Semaphore,
    mac: MacType,
) -> Result<()> {
    sem.acquire_swfw_sync(hw.hal, hw.regs, swfw::EEP_SM).await?;
    if !mac.at_least(MacType::I210)
        && let Err(e) = sem.acquire_eecd_grant(hw.hal, hw.regs).await
    {
        sem.release_swfw_sync(hw.hal, hw.regs, swfw::EEP_SM).await;
        return Err(e);
    }
    Ok(())
}

/// `igb_release_nvm_82575()`: end the SPI command and drop the grant
/// (before I210), then the `EEP_SM` resource.
pub async fn release_nvm<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    sem: &mut Semaphore,
    mac: MacType,
) {
    if !mac.at_least(MacType::I210) {
        release_eecd_grant(hw.regs, true);
    }
    sem.release_swfw_sync(hw.hal, hw.regs, swfw::EEP_SM).await;
}
