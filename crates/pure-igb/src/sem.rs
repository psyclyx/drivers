//! Hardware semaphores guarding the PHY and NVM against firmware and the
//! other ports, as pure protocols over `SWSM`, `SW_FW_SYNC` and `EECD`
//! (Linux `igb_get_hw_semaphore()`, `igb_put_hw_semaphore()`,
//! `igb_acquire_swfw_sync_82575()`, `igb_release_swfw_sync_82575()`,
//! `igb_get_hw_semaphore_i210()`, `igb_acquire_swfw_sync_i210()`,
//! `igb_acquire_nvm()`, `igb_release_nvm()`).
//!
//! Linux wraps these in a `mutex` as well, to serialise its own threads.
//! There is exactly one owner of a [`Semaphore`] here (the controller,
//! `&mut self`), so only the part the *hardware* needs remains: the bit
//! dance that tells firmware and the sibling ports that software holds the
//! resource.

use pure_hw::Hal;

use crate::error::{Error, SemaphoreKind, Wait};
use crate::hw::Hw;
use crate::quirks::MacType;
use crate::regs::{EECD, Eecd, SW_FW_SYNC, SWSM, Swsm};

/// The semaphore state for one MAC: the NVM size that bounds the `SWSM`
/// polls, and the I210's one-shot "clear a stuck semaphore" permission
/// (`dev_spec->clear_semaphore_once`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Semaphore {
    mac: MacType,
    word_size: u16,
    clear_semaphore_once: bool,
}

impl Semaphore {
    /// For `mac` with an NVM of `word_size` words.
    #[must_use]
    pub const fn new(mac: MacType, word_size: u16) -> Self {
        Self {
            mac,
            word_size,
            clear_semaphore_once: mac.at_least(MacType::I210),
        }
    }

    /// Record the NVM geometry once it is known: the size scales the
    /// `SWSM` bound.
    pub fn set_nvm_word_size(&mut self, word_size: u16) {
        self.word_size = word_size;
    }

    /// May the next stuck `SMBI` be cleared once (I210+)?
    #[must_use]
    pub const fn clear_semaphore_once(&self) -> bool {
        self.clear_semaphore_once
    }

    /// `igb_get_hw_semaphore()` / `igb_get_hw_semaphore_i210()`: wait for
    /// the inter-port `SMBI` bit to clear, then latch `SWESMBI` against
    /// firmware. Both polls are bounded by `word_size + 1` attempts.
    pub async fn get_hw_semaphore<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<(), Error> {
        let t = hw.t;
        let bound = t.swsm(self.word_size);
        let mut smbi = hw
            .wait_bit(Wait::SwsmSmbi, SWSM, Swsm::SMBI, false, bound, t.swsm_poll)
            .await;
        if smbi.is_err() && self.clear_semaphore_once {
            // "In rare circumstances, the SW semaphore may already be held
            // unintentionally. Clear the semaphore once before giving up."
            self.clear_semaphore_once = false;
            put_hw_semaphore(hw);
            smbi = hw
                .wait_bit(Wait::SwsmSmbi, SWSM, Swsm::SMBI, false, bound, t.swsm_poll)
                .await;
        }
        if let Err(e) = smbi {
            // linux: hw_dbg("Driver can't access device - SMBI bit is set.");
            return Err(match e {
                Error::ControllerGone => e,
                _ => Error::SemaphoreBusy(SemaphoreKind::Swsm),
            });
        }
        // Get the FW semaphore: set SWESMBI and read it back; acquired if latched.
        let latched = hw
            .wait(Wait::SwsmSwesmbi, bound, t.swsm_poll, || {
                let swsm = hw.read(SWSM);
                hw.write(SWSM, swsm.with(Swsm::SWESMBI, 1));
                hw.read(SWSM).is_set(Swsm::SWESMBI).then_some(())
            })
            .await;
        if latched.is_err() {
            put_hw_semaphore(hw);
            // linux: hw_dbg("Driver can't access the NVM");
            return Err(Error::SemaphoreBusy(SemaphoreKind::Swsm));
        }
        Ok(())
    }

    /// `igb_acquire_swfw_sync_82575()` / `_i210()`: take the hardware
    /// semaphore, check that neither software (`mask`) nor firmware
    /// (`mask << 16`) owns the resource, set our bit, release the
    /// semaphore. Retries 200 times with a 5 ms sleep while the resource
    /// is busy.
    pub async fn acquire_swfw_sync<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        mask: u16,
    ) -> Result<(), Error> {
        let t = hw.t;
        let swmask = u32::from(mask);
        let fwmask = swmask << 16;
        let attempts = (t.swfw_sync.as_nanos() / t.swfw_sync_poll.as_nanos().max(1)).max(1);
        let mut i: u128 = 0;
        let swfw_sync = loop {
            self.get_hw_semaphore(hw).await?;
            let swfw_sync = hw.read(SW_FW_SYNC);
            if swfw_sync & (fwmask | swmask) == 0 {
                break swfw_sync;
            }
            // Firmware currently using resource (fwmask) or other software
            // thread using resource (swmask)
            put_hw_semaphore(hw);
            i += 1;
            if i >= attempts {
                // linux: hw_dbg("Driver can't access resource, SW_FW_SYNC timeout.");
                return Err(Error::SemaphoreBusy(SemaphoreKind::SwFwSync));
            }
            hw.sleep(t.swfw_sync_poll).await;
        };
        hw.write(SW_FW_SYNC, swfw_sync | swmask);
        put_hw_semaphore(hw);
        Ok(())
    }

    /// `igb_release_swfw_sync_82575()`: take the hardware semaphore (Linux
    /// spins until it gets it; here the bounded wait's failure is ignored
    /// and the bit cleared anyway), clear our bit, release.
    pub async fn release_swfw_sync<H: Hal>(&mut self, hw: &Hw<'_, H>, mask: u16) {
        let _ = self.get_hw_semaphore(hw).await;
        let swfw_sync = hw.read(SW_FW_SYNC);
        hw.write(SW_FW_SYNC, swfw_sync & !u32::from(mask));
        put_hw_semaphore(hw);
    }

    /// `igb_acquire_nvm_82575()`: the `EEP_SM` resource, then (before
    /// I210) the `EECD.REQ`/`GNT` grant.
    pub async fn acquire_nvm<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<(), Error> {
        self.acquire_swfw_sync(hw, crate::regs::swfw::EEP_SM)
            .await?;
        if !self.mac.at_least(MacType::I210)
            && let Err(e) = acquire_eecd_grant(hw).await
        {
            self.release_swfw_sync(hw, crate::regs::swfw::EEP_SM).await;
            return Err(e);
        }
        Ok(())
    }

    /// `igb_release_nvm_82575()`.
    pub async fn release_nvm<H: Hal>(&mut self, hw: &Hw<'_, H>) {
        if !self.mac.at_least(MacType::I210) {
            release_eecd_grant(hw);
        }
        self.release_swfw_sync(hw, crate::regs::swfw::EEP_SM).await;
    }
}

/// `igb_put_hw_semaphore()`: clear `SMBI` and `SWESMBI`.
pub fn put_hw_semaphore<H: Hal>(hw: &Hw<'_, H>) {
    hw.modify(SWSM, |s| s.without(Swsm::SMBI).without(Swsm::SWESMBI));
}

/// `igb_acquire_nvm()`: set `EECD.REQ` and wait for `GNT`.
pub async fn acquire_eecd_grant<H: Hal>(hw: &Hw<'_, H>) -> Result<(), Error> {
    let t = hw.t;
    hw.modify(EECD, |e| e.with(Eecd::REQ, 1));
    let r = hw
        .wait_bit(
            Wait::NvmGrant,
            EECD,
            Eecd::GNT,
            true,
            t.nvm_grant,
            t.nvm_grant_poll,
        )
        .await;
    if r.is_err() {
        hw.modify(EECD, |e| e.without(Eecd::REQ));
        // linux: hw_dbg("Could not acquire NVM grant");
        return Err(Error::SemaphoreBusy(SemaphoreKind::NvmGrant));
    }
    Ok(())
}

/// `igb_release_nvm()`: `e1000_stop_nvm()` (`CS` high, clock low) then
/// clear `REQ`.
pub fn release_eecd_grant<H: Hal>(hw: &Hw<'_, H>) {
    hw.modify(EECD, |e| e.with(Eecd::CS, 1).without(Eecd::SK));
    hw.modify(EECD, |e| e.without(Eecd::REQ));
}
