//! The hardware semaphores that tell firmware and the sibling ports that
//! software holds the PHY or the NVM, as protocols over `SWSM`,
//! `SW_FW_SYNC` and `EECD` (Linux `e1000_get_hw_semaphore_82571()`,
//! `igb_get_hw_semaphore()`, `igb_get_hw_semaphore_i210()`,
//! `igc_get_hw_semaphore_i225()`, `*_acquire_swfw_sync_*()`,
//! `*_release_swfw_sync_*()`, `e1000e_acquire_nvm()`, `igb_acquire_nvm()`,
//! `*_put_hw_semaphore()`).
//!
//! Linux wraps these in a `mutex` as well, to serialise its own threads.
//! A [`Semaphore`] has one owner (the controller, `&mut self`), so only
//! the part the hardware needs remains. What differs between families is
//! what happens when the inter-port `SMBI` bit stays set
//! ([`SmbiPolicy`]); e1000e's `EXTCNF_CTRL` flags (`MDIO_SW_OWNERSHIP`,
//! `SWFLAG`) are not `SWSM` and stay in e1000e.

use core::marker::PhantomData;
use core::time::Duration;

use hw::error::Timeout;
use hw::{Bound, Diag, Mmio, Sleep, Waited, wait};

use crate::error::{Vocab, Wait, label};
use crate::regs::{EECD, Eecd, STATUS, SW_FW_SYNC, SWSM, Swsm};

/// What to do when `SWSM.SMBI` does not clear within the bound.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SmbiPolicy {
    /// Fail the acquisition (82575..82580, I350).
    Fail,
    /// Clear `SMBI` once and try again, then fail (I210+, I225:
    /// `clear_semaphore_once`, "In rare circumstances, the SW semaphore may
    /// already be held unintentionally"). Becomes [`Fail`](Self::Fail)
    /// once used.
    ClearOnce,
    /// Count the timeout and go on to `SWESMBI` anyway; after three, wait
    /// one poll only (82571/82572 `smb_counter`: "there is old code
    /// operating on the other port, and it is not releasing SMBI").
    Tolerate,
}

/// The semaphore state for one port, reporting in the driver's vocabulary
/// `V`.
pub struct Semaphore<V> {
    /// NVM words: the `SWSM` bound is `word_size + 1` polls.
    word_size: u16,
    policy: SmbiPolicy,
    smbi_timeouts: u32,
    /// Per-attempt sleep while polling `SWSM` (`udelay(50)`).
    pub swsm_poll: Duration,
    /// `SW_FW_SYNC` resource free: e.g. 200 × `mdelay(5)` (igb, igc).
    pub swfw: Bound,
    /// `EECD.GNT`: `E1000_NVM_GRANT_ATTEMPTS` (1000) × `udelay(5)`.
    pub grant: Bound,
    _v: PhantomData<fn() -> V>,
}

impl<V> Clone for Semaphore<V> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<V> Copy for Semaphore<V> {}
impl<V> core::fmt::Debug for Semaphore<V> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Semaphore")
            .field("word_size", &self.word_size)
            .field("policy", &self.policy)
            .field("smbi_timeouts", &self.smbi_timeouts)
            .finish_non_exhaustive()
    }
}
impl<V> PartialEq for Semaphore<V> {
    fn eq(&self, o: &Self) -> bool {
        self.word_size == o.word_size
            && self.policy == o.policy
            && self.smbi_timeouts == o.smbi_timeouts
            && self.swsm_poll == o.swsm_poll
            && self.swfw == o.swfw
            && self.grant == o.grant
    }
}
impl<V> Eq for Semaphore<V> {}

/// The `SWSM` bound for an NVM of `word_size` words: `word_size + 1`
/// attempts of `poll` (`timeout = hw->nvm.word_size + 1`).
#[inline]
#[must_use]
pub fn swsm_bound(word_size: u16, poll: Duration) -> Bound {
    Bound::new(poll * (u32::from(word_size) + 1), poll)
}

/// Clear `SMBI` and `SWESMBI` (`*_put_hw_semaphore()`).
#[inline]
pub fn put_hw_semaphore<M: Mmio>(regs: &M) {
    regs.modify(SWSM, |s| s.without(Swsm::SMBI).without(Swsm::SWESMBI));
}

/// Release the NVM grant (`*_release_nvm()`): for an SPI EEPROM end any
/// command first (`e1000_stop_nvm()`: `CS` high, clock low), then clear
/// `REQ`.
#[inline]
pub fn release_eecd_grant<M: Mmio>(regs: &M, stop_spi: bool) {
    if stop_spi {
        regs.modify(EECD, |e| e.with(Eecd::CS, 1).without(Eecd::SK));
        let _ = regs.read(STATUS); // e1e_flush()
    }
    regs.modify(EECD, |e| e.without(Eecd::REQ));
}

impl<V: Vocab> Semaphore<V> {
    /// For an NVM of `word_size` words. The bounds are the driver's
    /// (`Timeouts::LINUX`).
    #[must_use]
    pub const fn new(
        word_size: u16,
        policy: SmbiPolicy,
        swsm_poll: Duration,
        swfw: Bound,
        grant: Bound,
    ) -> Self {
        Self {
            word_size,
            policy,
            smbi_timeouts: 0,
            swsm_poll,
            swfw,
            grant,
            _v: PhantomData,
        }
    }

    /// Record the NVM geometry once it is known: it scales the `SWSM`
    /// bound.
    pub fn set_word_size(&mut self, word_size: u16) {
        self.word_size = word_size;
    }

    /// The NVM size the bound uses.
    #[must_use]
    pub const fn word_size(&self) -> u16 {
        self.word_size
    }

    /// The current `SMBI` policy ([`SmbiPolicy::ClearOnce`] becomes
    /// [`SmbiPolicy::Fail`] once used).
    #[must_use]
    pub const fn policy(&self) -> SmbiPolicy {
        self.policy
    }

    /// `SMBI` timeouts tolerated so far (`smb_counter`).
    #[must_use]
    pub const fn smbi_timeouts(&self) -> u32 {
        self.smbi_timeouts
    }

    /// The `SWSM` bound for this NVM.
    #[must_use]
    pub fn swsm(&self) -> Bound {
        swsm_bound(self.word_size, self.swsm_poll)
    }

    /// `*_get_hw_semaphore()`: wait for the inter-port `SMBI` bit to read
    /// clear (reading it sets it), then latch `SWESMBI` against firmware.
    /// Both waits are bounded by [`swsm`](Self::swsm).
    pub async fn get_hw_semaphore<H, M>(&mut self, hal: &H, regs: &M) -> Result<(), hw::Error<V>>
    where
        H: Sleep + Diag + ?Sized,
        M: Mmio,
    {
        let full = self.swsm();
        let smbi_bound = if self.policy == SmbiPolicy::Tolerate && self.smbi_timeouts > 2 {
            Bound::new(self.swsm_poll, self.swsm_poll)
        } else {
            full
        };
        let what = label::<V>(Wait::SwsmSmbi);
        let mut r = wait::bit(hal, what, regs, SWSM, Swsm::SMBI, false, smbi_bound).await;
        if matches!(r, Err(Waited::TimedOut { .. })) && self.policy == SmbiPolicy::ClearOnce {
            self.policy = SmbiPolicy::Fail;
            put_hw_semaphore(regs);
            r = wait::bit(hal, what, regs, SWSM, Swsm::SMBI, false, smbi_bound).await;
        }
        match r {
            Ok(_) => {}
            Err(w @ Waited::Gone { .. }) => return Err(w.into()),
            Err(w @ Waited::TimedOut { .. }) => {
                if self.policy == SmbiPolicy::Tolerate {
                    self.smbi_timeouts = self.smbi_timeouts.saturating_add(1);
                } else {
                    // linux: hw_dbg("Driver can't access device - SMBI bit is set.")
                    return Err(w.into());
                }
            }
        }
        let latched = wait::until(hal, label::<V>(Wait::SwsmSwesmbi), full, || {
            let s = regs.read(SWSM);
            regs.write(SWSM, s.with(Swsm::SWESMBI, 1));
            regs.read(SWSM).is_set(Swsm::SWESMBI).then_some(())
        })
        .await;
        if let Err(w) = latched {
            put_hw_semaphore(regs);
            // linux: hw_dbg("Driver can't access the NVM")
            return Err(w.into());
        }
        Ok(())
    }

    /// `*_acquire_swfw_sync_*()`: under the hardware semaphore, check that
    /// neither software (`mask`) nor firmware (`mask << 16`) owns the
    /// resource and set our bit; while it is busy, release the semaphore
    /// and try again every `swfw.poll` until `swfw.limit` has passed.
    pub async fn acquire_swfw_sync<H, M>(
        &mut self,
        hal: &H,
        regs: &M,
        mask: u16,
    ) -> Result<(), hw::Error<V>>
    where
        H: Sleep + Diag + ?Sized,
        M: Mmio,
    {
        let swmask = u32::from(mask);
        let fwmask = swmask << 16;
        let deadline = self.swfw.deadline(hal.now());
        loop {
            self.get_hw_semaphore(hal, regs).await?;
            let sync = regs.read(SW_FW_SYNC);
            if sync & (fwmask | swmask) == 0 {
                regs.write(SW_FW_SYNC, sync | swmask);
                put_hw_semaphore(regs);
                return Ok(());
            }
            // "Firmware currently using resource (fwmask) or other software
            // thread using resource (swmask)"
            put_hw_semaphore(regs);
            if hal.now() >= deadline {
                // linux: hw_dbg("Driver can't access resource, SW_FW_SYNC timeout.")
                return Err(hw::Error::Timeout {
                    waiting_for: label::<V>(Wait::SwFwSync),
                    timeout: Timeout {
                        after: self.swfw.limit,
                        last: Some(u64::from(sync)),
                    },
                });
            }
            hal.sleep(self.swfw.poll).await;
        }
    }

    /// `*_release_swfw_sync_*()`: take the hardware semaphore (Linux spins
    /// until it gets it; a bounded failure here is reported through
    /// [`hw::ignore`] and the bit cleared anyway), clear our bit, release.
    pub async fn release_swfw_sync<H, M>(&mut self, hal: &H, regs: &M, mask: u16)
    where
        H: Sleep + Diag + ?Sized,
        M: Mmio,
    {
        let r = self.get_hw_semaphore(hal, regs).await;
        hw::ignore(hal, label::<V>(Wait::SwsmSmbi), r);
        let sync = regs.read(SW_FW_SYNC);
        regs.write(SW_FW_SYNC, sync & !u32::from(mask));
        put_hw_semaphore(regs);
    }

    /// `e1000e_acquire_nvm()` / `igb_acquire_nvm()`: set `EECD.REQ` and
    /// wait for `GNT`; on a timeout clear `REQ` again.
    pub async fn acquire_eecd_grant<H, M>(&self, hal: &H, regs: &M) -> Result<(), hw::Error<V>>
    where
        H: Sleep + Diag + ?Sized,
        M: Mmio,
    {
        regs.modify(EECD, |e| e.with(Eecd::REQ, 1));
        let r = wait::bit(
            hal,
            label::<V>(Wait::NvmGrant),
            regs,
            EECD,
            Eecd::GNT,
            true,
            self.grant,
        )
        .await;
        if let Err(w) = r {
            regs.modify(EECD, |e| e.without(Eecd::REQ));
            // linux: hw_dbg("Could not acquire NVM grant")
            return Err(w.into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::time::us;

    #[test]
    fn swsm_bound_is_word_size_plus_one_polls() {
        let b = swsm_bound(255, us(50));
        assert_eq!(b.limit, us(256 * 50));
        assert_eq!(b.poll, us(50));
    }
}
