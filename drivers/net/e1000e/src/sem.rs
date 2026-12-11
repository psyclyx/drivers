//! Hardware semaphores guarding the PHY and NVM against firmware and the
//! other port, as pure protocols over `SWSM`, `EXTCNF_CTRL` and `EECD`
//! (Linux `e1000e_get_hw_semaphore()`, `e1000_get_hw_semaphore_82571()`,
//! `e1000_get_hw_semaphore_82573()`, `e1000_acquire_swflag_ich8lan()`,
//! `e1000e_acquire_nvm()`).
//!
//! Linux wraps two of these in a `mutex` as well, to serialise its own
//! threads. There is exactly one owner of a [`Semaphore`] here (the
//! controller, `&mut self`), so only the part the *hardware* needs remains:
//! the bit dance that tells firmware and the sibling port that software holds
//! the resource.

use hw::{Diag, Mmio, Sleep};
use intel_eth::sem::SmbiPolicy;

use crate::ctrl::Timeouts;
use crate::ctx::Hw;
use crate::error::{Error, Fault, SemaphoreKind, Vocab, Wait};
use crate::quirks::MacType;
use crate::regs::{EXTCNF_CTRL, ExtcnfCtrl};

/// Which protocol a MAC uses for a resource.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Protocol {
    /// Nothing (ICH NVM: Linux uses only a mutex).
    None,
    /// `SWSM.SMBI` then `SWSM.SWESMBI` (82571/82572, and 82573 for PHY/NVM).
    Swsm,
    /// `EXTCNF_CTRL.MDIO_SW_OWNERSHIP` (82573 at reset; 82574/82583 for
    /// PHY and NVM).
    MdioOwnership,
    /// `EXTCNF_CTRL.SWFLAG` (ICH/PCH PHY).
    SwFlag,
}

/// The semaphore state for one MAC: which protocols it speaks, and the
/// shared `SWSM`/`EECD` protocol (`intel_eth::sem`) with the 82571's
/// tolerant `SMBI` policy (`hw->dev_spec.e82571.smb_counter`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Semaphore {
    mac: MacType,
    /// `SWSM` `SMBI`/`SWESMBI` and the `EECD` grant, shared with igb/igc.
    swsm: intel_eth::sem::Semaphore<Vocab>,
    /// Is the NVM an SPI EEPROM (so releasing it ends an SPI command)?
    spi: bool,
}

impl Semaphore {
    /// For `mac` with an NVM of `word_size` words, bounded by `t`.
    #[must_use]
    pub const fn new(mac: MacType, word_size: u16, t: &Timeouts) -> Self {
        Self {
            mac,
            swsm: intel_eth::sem::Semaphore::new(
                word_size,
                SmbiPolicy::Tolerate,
                t.swsm_poll,
                // SW_FW_SYNC is the 80003ES2LAN's, which is not ported.
                t.nvm_grant,
                t.nvm_grant,
            ),
            spi: false,
        }
    }

    /// Record the NVM geometry once it is known: the size scales the
    /// `SWSM` bound, and SPI EEPROMs get their command terminated on release.
    pub fn set_nvm(&mut self, word_size: u16, spi: bool) {
        self.swsm.set_word_size(word_size);
        self.spi = spi;
    }

    /// `smb_counter`.
    #[must_use]
    pub const fn smbi_timeouts(&self) -> u32 {
        self.swsm.smbi_timeouts()
    }

    /// The protocol guarding PHY register access (`phy.ops.acquire`).
    #[must_use]
    pub const fn phy_protocol(&self) -> Protocol {
        crate::chip::Chip::of(self.mac).phy_lock
    }

    /// The protocol guarding NVM access (`nvm.ops.acquire`), before the
    /// `EECD.REQ/GNT` handshake that EEPROM parts add on top.
    #[must_use]
    pub const fn nvm_protocol(&self) -> Protocol {
        crate::chip::Chip::of(self.mac).nvm_lock
    }

    /// Does NVM access on this MAC also need `EECD.REQ`/`GNT`
    /// (`e1000_acquire_nvm_82571()`: everything in the family but 82573)?
    #[must_use]
    pub const fn nvm_needs_eecd_grant(&self) -> bool {
        crate::chip::Chip::of(self.mac).nvm_grant
    }

    /// Acquire the PHY semaphore.
    pub async fn acquire_phy<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
    ) -> Result<(), Error> {
        self.acquire(hw, self.phy_protocol()).await
    }
    /// Release the PHY semaphore.
    pub fn release_phy<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        self.release(hw, self.phy_protocol());
    }

    /// Acquire the NVM semaphore, then (EEPROM parts) request the NVM and
    /// wait for the grant (`e1000_acquire_nvm_82571()`).
    pub async fn acquire_nvm<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
    ) -> Result<(), Error> {
        let p = self.nvm_protocol();
        self.acquire(hw, p).await?;
        if self.nvm_needs_eecd_grant()
            && let Err(e) = self.swsm.acquire_eecd_grant(hw.hal, hw.regs).await
        {
            self.release(hw, p);
            return Err(e);
        }
        Ok(())
    }
    /// Release the NVM: `e1000e_release_nvm()` (stop any SPI command, clear
    /// `REQ`) then the semaphore (`e1000_release_nvm_82571()`).
    pub fn release_nvm<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        if self.nvm_needs_eecd_grant() {
            intel_eth::sem::release_eecd_grant(hw.regs, self.spi);
        }
        self.release(hw, self.nvm_protocol());
    }

    /// Acquire by protocol.
    pub async fn acquire<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        p: Protocol,
    ) -> Result<(), Error> {
        match p {
            Protocol::None => Ok(()),
            Protocol::Swsm => self.swsm.get_hw_semaphore(hw.hal, hw.regs).await,
            Protocol::MdioOwnership => acquire_mdio_ownership(hw).await,
            Protocol::SwFlag => acquire_swflag(hw).await,
        }
    }
    /// Release by protocol.
    pub fn release<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>, p: Protocol) {
        match p {
            Protocol::None => {}
            Protocol::Swsm => intel_eth::sem::put_hw_semaphore(hw.regs),
            Protocol::MdioOwnership => release_mdio_ownership(hw),
            Protocol::SwFlag => release_swflag(hw),
        }
    }
}

/// `e1000_get_hw_semaphore_82573()`: set `MDIO_SW_OWNERSHIP` and read it
/// back until it latches, up to `MDIO_OWNERSHIP_TIMEOUT` times.
pub async fn acquire_mdio_ownership<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
) -> Result<(), Error> {
    let t = hw.t;
    let r = hw::wait::until(hw.hal, Wait::SwFlag, t.mdio_ownership, || {
        hw.modify(EXTCNF_CTRL, |e| e.with(ExtcnfCtrl::SWFLAG, 1));
        hw.read(EXTCNF_CTRL)
            .is_set(ExtcnfCtrl::SWFLAG)
            .then_some(())
    })
    .await;
    if r.is_err() {
        release_mdio_ownership(hw);
        return Err(Error::Device(Fault::SemaphoreBusy(
            SemaphoreKind::MdioOwnership,
        )));
    }
    Ok(())
}

/// `e1000_put_hw_semaphore_82573()`.
pub fn release_mdio_ownership<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) {
    hw.modify(EXTCNF_CTRL, |e| e.without(ExtcnfCtrl::SWFLAG));
}

/// `e1000_acquire_swflag_ich8lan()`: wait for `SWFLAG` to be free, set it,
/// wait for it to latch.
pub async fn acquire_swflag<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
) -> Result<(), Error> {
    let t = hw.t;
    // "SW has already locked the resource."
    hw::wait::bit(
        hw.hal,
        Wait::SwFlag,
        hw.regs,
        EXTCNF_CTRL,
        ExtcnfCtrl::SWFLAG,
        false,
        t.swflag_clear,
    )
    .await
    .map_err(|_| Error::Device(Fault::SemaphoreBusy(SemaphoreKind::SwFlag)))?;
    hw.modify(EXTCNF_CTRL, |e| e.with(ExtcnfCtrl::SWFLAG, 1));
    let latched = hw::wait::bit(
        hw.hal,
        Wait::SwFlag,
        hw.regs,
        EXTCNF_CTRL,
        ExtcnfCtrl::SWFLAG,
        true,
        t.swflag_set,
    )
    .await;
    if latched.is_err() {
        // "Failed to acquire the semaphore, FW or HW has it"
        hw.modify(EXTCNF_CTRL, |e| e.without(ExtcnfCtrl::SWFLAG));
        return Err(Error::Device(Fault::SemaphoreBusy(SemaphoreKind::SwFlag)));
    }
    Ok(())
}

/// `e1000_release_swflag_ich8lan()`.
pub fn release_swflag<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) {
    let e = hw.read(EXTCNF_CTRL);
    if e.is_set(ExtcnfCtrl::SWFLAG) {
        hw.write(EXTCNF_CTRL, e.without(ExtcnfCtrl::SWFLAG));
    }
    // else: "Semaphore unexpectedly released by sw/fw/hw"
}
