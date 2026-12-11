//! The hardware semaphores that guard the PHY and the NVM against the
//! management firmware, as pure protocols over `SWSM` and `SW_FW_SYNC`
//! (Linux `igc_i225.c` `igc_get_hw_semaphore_i225()`,
//! `igc_acquire_swfw_sync_i225()`, `igc_release_swfw_sync_i225()`,
//! `igc_acquire_nvm_i225()`, `igc_release_nvm_i225()`; `igc_mac.c`
//! `igc_put_hw_semaphore()`).
//!
//! The I225 has one port, so the inter-port `SMBI` bit only ever races
//! firmware or a stale holder; the "clear it once" escape
//! (`dev_spec._base.clear_semaphore_once`) is the I225's semaphore quirk.
//! There is exactly one owner of a [`Semaphore`] (the controller), so the
//! Linux mutex around these is not needed.

use pure_hw::{Hal, log};

use crate::error::{Error, SemaphoreKind, Wait};
use crate::hw::{Hw, Timeouts};
use crate::regs::{SW_FW_SYNC, SWSM, Swsm, val};

/// Semaphore state: the NVM size that bounds the `SWSM` polls, and the
/// one-shot permission to clear a stuck `SMBI`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Semaphore {
    word_size: u16,
    clear_semaphore_once: bool,
}

impl Semaphore {
    /// For an NVM of `word_size` words. `igc_init_mac_params_base()`:
    /// "Allow a single clear of the SW semaphore on I225".
    #[must_use]
    pub const fn new(word_size: u16) -> Self {
        Self {
            word_size,
            clear_semaphore_once: true,
        }
    }

    /// May the next stuck `SMBI` still be cleared once?
    #[must_use]
    pub const fn clear_semaphore_once(&self) -> bool {
        self.clear_semaphore_once
    }

    /// The `SWSM` attempt count (`hw->nvm.word_size + 1`).
    #[must_use]
    pub const fn swsm_attempts(&self) -> u32 {
        self.word_size as u32 + 1
    }

    /// `igc_get_hw_semaphore_i225()`: wait for `SMBI` to read clear (the
    /// read that sees it clear sets it), clearing it once if it never
    /// does; then set `SWESMBI` and read it back until it latches.
    pub async fn get_hw_semaphore<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<(), Error> {
        let t = hw.t;
        let bound = t.swsm(self.word_size);
        let mut smbi = hw
            .wait_bit(Wait::SwsmSmbi, SWSM, Swsm::SMBI, false, bound, t.swsm_poll)
            .await;
        if matches!(smbi, Err(Error::Timeout { .. })) && self.clear_semaphore_once {
            // "In rare circumstances, the SW semaphore may already be held
            // unintentionally. Clear the semaphore once before giving up."
            self.clear_semaphore_once = false;
            put_hw_semaphore(hw);
            smbi = hw
                .wait_bit(Wait::SwsmSmbi, SWSM, Swsm::SMBI, false, bound, t.swsm_poll)
                .await;
        }
        match smbi {
            Ok(_) => {}
            Err(Error::ControllerGone) => return Err(Error::ControllerGone),
            Err(_) => {
                log!(
                    hw.hal,
                    Debug,
                    "igc: Driver can't access device - SMBI bit is set."
                );
                return Err(Error::SemaphoreBusy(SemaphoreKind::Swsm));
            }
        }
        // Get the FW semaphore: set SWESMBI, acquired if the bit latched.
        let latched = hw
            .wait(Wait::SwsmSwesmbi, bound, t.swsm_poll, || {
                let swsm = hw.read(SWSM);
                hw.write(SWSM, swsm.with(Swsm::SWESMBI, 1));
                hw.read(SWSM).is_set(Swsm::SWESMBI).then_some(())
            })
            .await;
        if latched.is_err() {
            put_hw_semaphore(hw);
            log!(hw.hal, Debug, "igc: Driver can't access the NVM");
            return Err(Error::SemaphoreBusy(SemaphoreKind::Swsm));
        }
        Ok(())
    }

    /// `igc_acquire_swfw_sync_i225()`: under the hardware semaphore, check
    /// that neither software (`mask`) nor firmware (`mask << 16`) holds
    /// the resource and set our bit. 200 tries, 5 ms apart.
    pub async fn acquire_swfw_sync<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        mask: u16,
    ) -> Result<(), Error> {
        let t = hw.t;
        let swmask = u32::from(mask);
        let fwmask = swmask << 16;
        let attempts = Timeouts::attempts(t.swfw_sync, t.swfw_sync_poll);
        let mut i = 0;
        let swfw_sync = loop {
            if let Err(e) = self.get_hw_semaphore(hw).await {
                return Err(match e {
                    Error::ControllerGone => e,
                    _ => Error::SemaphoreBusy(SemaphoreKind::SwFwSync),
                });
            }
            let swfw_sync = hw.read(SW_FW_SYNC);
            if swfw_sync & (fwmask | swmask) == 0 {
                break swfw_sync;
            }
            // Firmware currently using resource (fwmask)
            put_hw_semaphore(hw);
            i += 1;
            if i >= attempts {
                log!(
                    hw.hal,
                    Debug,
                    "igc: Driver can't access resource, SW_FW_SYNC timeout."
                );
                return Err(Error::SemaphoreBusy(SemaphoreKind::SwFwSync));
            }
            hw.sleep(t.swfw_sync_poll).await;
        };
        hw.write(SW_FW_SYNC, swfw_sync | swmask);
        put_hw_semaphore(hw);
        Ok(())
    }

    /// `igc_release_swfw_sync_i225()`: "Releasing the resource requires
    /// first getting the HW semaphore. If we fail to get the semaphore,
    /// there is nothing we can do, except log an error and quit."
    pub async fn release_swfw_sync<H: Hal>(&mut self, hw: &Hw<'_, H>, mask: u16) {
        if self.get_hw_semaphore(hw).await.is_err() {
            log!(hw.hal, Debug, "igc: Failed to release SW_FW_SYNC.");
            return;
        }
        let swfw_sync = hw.read(SW_FW_SYNC);
        hw.write(SW_FW_SYNC, swfw_sync & !u32::from(mask));
        put_hw_semaphore(hw);
    }

    /// `igc_acquire_nvm_i225()`: the `EEP_SM` resource (the I225 has no
    /// `EECD.REQ`/`GNT` handshake).
    pub async fn acquire_nvm<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<(), Error> {
        self.acquire_swfw_sync(hw, val::SWFW_EEP_SM).await
    }

    /// `igc_release_nvm_i225()`.
    pub async fn release_nvm<H: Hal>(&mut self, hw: &Hw<'_, H>) {
        self.release_swfw_sync(hw, val::SWFW_EEP_SM).await;
    }

    /// `igc_acquire_phy_base()`: the `PHY0` resource.
    pub async fn acquire_phy<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<(), Error> {
        self.acquire_swfw_sync(hw, val::SWFW_PHY0_SM).await
    }

    /// `igc_release_phy_base()`.
    pub async fn release_phy<H: Hal>(&mut self, hw: &Hw<'_, H>) {
        self.release_swfw_sync(hw, val::SWFW_PHY0_SM).await;
    }
}

/// `igc_put_hw_semaphore()`: clear `SMBI` and `SWESMBI`.
pub fn put_hw_semaphore<H: Hal>(hw: &Hw<'_, H>) {
    hw.modify(SWSM, |s| s.without(Swsm::SMBI).without(Swsm::SWESMBI));
}
