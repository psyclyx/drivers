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

use pure_hw::Hal;

use crate::error::{Error, SemaphoreKind, Wait};
use crate::hw::Hw;
use crate::quirks::{Family, MacType};
use crate::regs::{EECD, EXTCNF_CTRL, Eecd, ExtcnfCtrl, SWSM, Swsm};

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

/// The semaphore state for one MAC: which protocol it speaks and how many
/// times the inter-port `SMBI` wait has timed out
/// (`hw->dev_spec.e82571.smb_counter`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Semaphore {
    mac: MacType,
    /// NVM word count: the `SWSM` bound is `word_size + 1` polls.
    word_size: u16,
    /// Is the NVM an SPI EEPROM (so releasing it ends an SPI command)?
    spi: bool,
    /// `smb_counter`: after three `SMBI` timeouts, "there is old code
    /// operating on the other port, and it is not releasing SMBI", so the
    /// wait collapses to one attempt.
    smb_counter: u32,
}

impl Semaphore {
    /// For `mac` with an NVM of `word_size` words.
    #[must_use]
    pub const fn new(mac: MacType, word_size: u16) -> Self {
        Self {
            mac,
            word_size,
            spi: false,
            smb_counter: 0,
        }
    }

    /// Record the NVM geometry once it is known: the size scales the
    /// `SWSM` bound, and SPI EEPROMs get their command terminated on release.
    pub fn set_nvm(&mut self, word_size: u16, spi: bool) {
        self.word_size = word_size;
        self.spi = spi;
    }

    /// `smb_counter`.
    #[must_use]
    pub const fn smbi_timeouts(&self) -> u32 {
        self.smb_counter
    }

    /// The protocol guarding PHY register access (`phy.ops.acquire`).
    #[must_use]
    pub const fn phy_protocol(&self) -> Protocol {
        match self.mac {
            MacType::I82571 | MacType::I82572 | MacType::I82573 | MacType::I80003es2lan => {
                Protocol::Swsm
            }
            MacType::I82574 | MacType::I82583 => Protocol::MdioOwnership,
            _ => Protocol::SwFlag,
        }
    }

    /// The protocol guarding NVM access (`nvm.ops.acquire`), before the
    /// `EECD.REQ/GNT` handshake that EEPROM parts add on top.
    #[must_use]
    pub const fn nvm_protocol(&self) -> Protocol {
        match self.mac {
            MacType::I82571 | MacType::I82572 | MacType::I82573 | MacType::I80003es2lan => {
                Protocol::Swsm
            }
            MacType::I82574 | MacType::I82583 => Protocol::MdioOwnership,
            _ => Protocol::None,
        }
    }

    /// Does NVM access on this MAC also need `EECD.REQ`/`GNT`
    /// (`e1000_acquire_nvm_82571()`: everything in the family but 82573)?
    #[must_use]
    pub const fn nvm_needs_eecd_grant(&self) -> bool {
        matches!(self.mac.family(), Family::I82571) && !matches!(self.mac, MacType::I82573)
    }

    /// Acquire the PHY semaphore.
    pub async fn acquire_phy<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<(), Error> {
        self.acquire(hw, self.phy_protocol()).await
    }
    /// Release the PHY semaphore.
    pub fn release_phy<H: Hal>(&self, hw: &Hw<'_, H>) {
        self.release(hw, self.phy_protocol());
    }

    /// Acquire the NVM semaphore, then (EEPROM parts) request the NVM and
    /// wait for the grant (`e1000_acquire_nvm_82571()`).
    pub async fn acquire_nvm<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<(), Error> {
        let p = self.nvm_protocol();
        self.acquire(hw, p).await?;
        if self.nvm_needs_eecd_grant()
            && let Err(e) = acquire_eecd_grant(hw).await
        {
            self.release(hw, p);
            return Err(e);
        }
        Ok(())
    }
    /// Release the NVM: `e1000e_release_nvm()` (stop any SPI command, clear
    /// `REQ`) then the semaphore (`e1000_release_nvm_82571()`).
    pub fn release_nvm<H: Hal>(&self, hw: &Hw<'_, H>) {
        if self.nvm_needs_eecd_grant() {
            release_eecd_grant(hw, self.spi);
        }
        self.release(hw, self.nvm_protocol());
    }

    /// Acquire by protocol.
    pub async fn acquire<H: Hal>(&mut self, hw: &Hw<'_, H>, p: Protocol) -> Result<(), Error> {
        match p {
            Protocol::None => Ok(()),
            Protocol::Swsm => self.acquire_swsm(hw).await,
            Protocol::MdioOwnership => acquire_mdio_ownership(hw).await,
            Protocol::SwFlag => acquire_swflag(hw).await,
        }
    }
    /// Release by protocol.
    pub fn release<H: Hal>(&self, hw: &Hw<'_, H>, p: Protocol) {
        match p {
            Protocol::None => {}
            Protocol::Swsm => release_swsm(hw),
            Protocol::MdioOwnership => release_mdio_ownership(hw),
            Protocol::SwFlag => release_swflag(hw),
        }
    }

    /// `e1000_get_hw_semaphore_82571()`: wait for the inter-port `SMBI`
    /// bit to clear (a timeout here is tolerated and counted), then latch
    /// `SWESMBI` against firmware.
    async fn acquire_swsm<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<(), Error> {
        let t = hw.t;
        let full = t.swsm(self.word_size);
        // "If we have timedout 3 times on trying to acquire the inter-port
        // SMBI semaphore, there is old code operating on the other port ...
        // Modify the number of times that we try for the semaphore"
        let sw_bound = if self.smb_counter > 2 {
            t.swsm_poll
        } else {
            full
        };
        let smbi_clear = hw
            .wait_bit(
                Wait::SwsmSmbi,
                SWSM,
                Swsm::SMBI,
                false,
                sw_bound,
                t.swsm_poll,
            )
            .await;
        if smbi_clear.is_err() {
            // linux: e_dbg("Driver can't access device - SMBI bit is set.");
            // smb_counter++ and carry on to the FW semaphore anyway.
            self.smb_counter = self.smb_counter.saturating_add(1);
        }
        // Get the FW semaphore: set SWESMBI and read it back; acquired if latched.
        let latched = hw
            .wait(Wait::SwsmSwesmbi, full, t.swsm_poll, || {
                let swsm = hw.read(SWSM);
                hw.write(SWSM, swsm.with(Swsm::SWESMBI, 1));
                hw.read(SWSM).is_set(Swsm::SWESMBI).then_some(())
            })
            .await;
        if latched.is_err() {
            release_swsm(hw);
            return Err(Error::SemaphoreBusy(SemaphoreKind::Swsm));
        }
        Ok(())
    }
}

/// `e1000_put_hw_semaphore_82571()`: clear `SMBI` and `SWESMBI`.
pub fn release_swsm<H: Hal>(hw: &Hw<'_, H>) {
    hw.modify(SWSM, |s| s.without(Swsm::SMBI).without(Swsm::SWESMBI));
}

/// `e1000_get_hw_semaphore_82573()`: set `MDIO_SW_OWNERSHIP` and read it
/// back until it latches, up to `MDIO_OWNERSHIP_TIMEOUT` times.
pub async fn acquire_mdio_ownership<H: Hal>(hw: &Hw<'_, H>) -> Result<(), Error> {
    let t = hw.t;
    let r = hw
        .wait(
            Wait::SwFlag,
            t.mdio_ownership,
            t.mdio_ownership_poll,
            || {
                hw.modify(EXTCNF_CTRL, |e| e.with(ExtcnfCtrl::SWFLAG, 1));
                hw.read(EXTCNF_CTRL)
                    .is_set(ExtcnfCtrl::SWFLAG)
                    .then_some(())
            },
        )
        .await;
    if r.is_err() {
        release_mdio_ownership(hw);
        return Err(Error::SemaphoreBusy(SemaphoreKind::MdioOwnership));
    }
    Ok(())
}

/// `e1000_put_hw_semaphore_82573()`.
pub fn release_mdio_ownership<H: Hal>(hw: &Hw<'_, H>) {
    hw.modify(EXTCNF_CTRL, |e| e.without(ExtcnfCtrl::SWFLAG));
}

/// `e1000_acquire_swflag_ich8lan()`: wait for `SWFLAG` to be free, set it,
/// wait for it to latch.
pub async fn acquire_swflag<H: Hal>(hw: &Hw<'_, H>) -> Result<(), Error> {
    let t = hw.t;
    // "SW has already locked the resource."
    hw.wait_bit(
        Wait::SwFlag,
        EXTCNF_CTRL,
        ExtcnfCtrl::SWFLAG,
        false,
        t.swflag_clear,
        t.swflag_poll,
    )
    .await
    .map_err(|_| Error::SemaphoreBusy(SemaphoreKind::SwFlag))?;
    hw.modify(EXTCNF_CTRL, |e| e.with(ExtcnfCtrl::SWFLAG, 1));
    let latched = hw
        .wait_bit(
            Wait::SwFlag,
            EXTCNF_CTRL,
            ExtcnfCtrl::SWFLAG,
            true,
            t.swflag_set,
            t.swflag_poll,
        )
        .await;
    if latched.is_err() {
        // "Failed to acquire the semaphore, FW or HW has it"
        hw.modify(EXTCNF_CTRL, |e| e.without(ExtcnfCtrl::SWFLAG));
        return Err(Error::SemaphoreBusy(SemaphoreKind::SwFlag));
    }
    Ok(())
}

/// `e1000_release_swflag_ich8lan()`.
pub fn release_swflag<H: Hal>(hw: &Hw<'_, H>) {
    let e = hw.read(EXTCNF_CTRL);
    if e.is_set(ExtcnfCtrl::SWFLAG) {
        hw.write(EXTCNF_CTRL, e.without(ExtcnfCtrl::SWFLAG));
    }
    // else: "Semaphore unexpectedly released by sw/fw/hw"
}

/// `e1000e_acquire_nvm()`: set `EECD.REQ` and wait for `GNT`.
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
        return Err(Error::SemaphoreBusy(SemaphoreKind::NvmGrant));
    }
    Ok(())
}

/// `e1000e_release_nvm()`: terminate any SPI command (`CS` high, clock
/// low; `e1000_stop_nvm()`, SPI EEPROMs only) and clear `REQ`.
pub fn release_eecd_grant<H: Hal>(hw: &Hw<'_, H>, spi: bool) {
    if spi {
        hw.modify(EECD, |e| e.with(Eecd::CS, 1).without(Eecd::SK));
        hw.flush();
    }
    hw.modify(EECD, |e| e.without(Eecd::REQ));
}
