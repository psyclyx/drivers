//! The hardware semaphores that tell firmware and the sibling port that
//! software holds the PHY, the NVM, the MAC CSRs or the host interface
//! (Linux `ixgbe_common.c` `ixgbe_get_eeprom_semaphore()`,
//! `ixgbe_release_eeprom_semaphore()`, `ixgbe_acquire_swfw_sync()`,
//! `ixgbe_release_swfw_sync()`; `ixgbe_x540.c`
//! `ixgbe_get_swfw_sync_semaphore()`, `ixgbe_release_swfw_sync_semaphore()`,
//! `ixgbe_acquire_swfw_sync_X540()`, `ixgbe_release_swfw_sync_X540()`).
//!
//! The protocol is the `e1000` one in outline (`SWSM.SMBI` between
//! drivers, then a register-level semaphore against firmware, then the
//! resource bits) but not in detail, which is why it is not
//! `intel_eth::sem`: firmware's bits sit 5 above software's in `GSSR`
//! (16 in `e1000`), an `SMBI` timeout releases and looks once more rather
//! than waiting again, and from the X540 on the register semaphore is
//! `SW_FW_SYNC.REGSMP`, a held `FLASH_SM` blocks the NVM, and a resource
//! firmware never releases is taken anyway after the bound.
//!
//! Linux also wraps these in a mutex for its own threads; a
//! [`Semaphore`] has one owner (the controller, `&mut self`), so only the
//! part the hardware needs remains.

use hw::error::Timeout;
use hw::wait;
use hw::{Diag, Mmio, Sleep, Waited};

use crate::ctx::Hw;
use crate::error::{Error, Result, Wait};
use crate::quirks::{MacRegs, SemKind};
use crate::regs::Swsm;

/// `SW_FW_SYNC` resource masks (`IXGBE_GSSR_*`).
pub mod gssr {
    /// The NVM (`IXGBE_GSSR_EEP_SM`).
    pub const EEP_SM: u32 = 0x0001;
    /// PHY of port 0 (`IXGBE_GSSR_PHY0_SM`).
    pub const PHY0_SM: u32 = 0x0002;
    /// PHY of port 1 (`IXGBE_GSSR_PHY1_SM`).
    pub const PHY1_SM: u32 = 0x0004;
    /// MAC CSRs: `AUTOC` with LESM firmware, `CORECTL` (`IXGBE_GSSR_MAC_CSR_SM`).
    pub const MAC_CSR_SM: u32 = 0x0008;
    /// Flash (`IXGBE_GSSR_FLASH_SM`), hardware-owned on X540+.
    pub const FLASH_SM: u32 = 0x0010;
    /// The host interface (`IXGBE_GSSR_SW_MNG_SM`), software only.
    pub const SW_MNG_SM: u32 = 0x0400;
    /// The two I2C buses (`IXGBE_GSSR_I2C_MASK`).
    pub const I2C_MASK: u32 = 0x1800;
    /// `IXGBE_GSSR_NVM_PHY_MASK`: the bits with a firmware twin.
    pub const NVM_PHY_MASK: u32 = 0xF;
    /// `IXGBE_SWFW_REGSMP`: the X540 register semaphore.
    pub const REGSMP: u32 = 0x8000_0000;
}

/// The masks `ixgbe_acquire_swfw_sync*()` test for a request: software's
/// own bits, firmware's, and (X540+) hardware's.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SwFwMasks {
    /// Software's bits (set when acquired).
    pub sw: u32,
    /// Firmware's bits.
    pub fw: u32,
    /// Hardware's bits (`FLASH_SM` while the NVM is requested, X540+).
    pub hw: u32,
}

/// The masks for `mask` under `kind` (`ixgbe_acquire_swfw_sync()`:
/// `fwmask = mask << 5`; `_X540()`: the NVM/PHY bits shifted, the I2C
/// bits shifted by 2, `SW_MNG_SM` software-only, `FLASH_SM` for the NVM).
#[inline]
#[must_use]
pub const fn masks(kind: SemKind, mask: u32) -> SwFwMasks {
    match kind {
        SemKind::Gssr => SwFwMasks {
            sw: mask,
            fw: mask << 5,
            hw: 0,
        },
        SemKind::X540 => {
            let nvm_phy = mask & gssr::NVM_PHY_MASK;
            let i2c = mask & gssr::I2C_MASK;
            let mut sw = nvm_phy | i2c;
            if mask & gssr::SW_MNG_SM != 0 {
                sw |= gssr::SW_MNG_SM;
            }
            SwFwMasks {
                sw,
                fw: (nvm_phy << 5) | (i2c << 2),
                hw: if nvm_phy & gssr::EEP_SM != 0 {
                    gssr::FLASH_SM
                } else {
                    0
                },
            }
        }
    }
}

/// The semaphore protocol of one MAC: which registers and which variant.
/// Holds no state: the hardware is the state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Semaphore {
    /// The protocol.
    pub kind: SemKind,
    /// Where `SWSM` and `SW_FW_SYNC` are.
    pub regs: MacRegs,
}

impl Semaphore {
    /// The protocol for a MAC row.
    #[must_use]
    pub const fn new(kind: SemKind, regs: MacRegs) -> Self {
        Self { kind, regs }
    }

    /// `ixgbe_release_eeprom_semaphore()`: clear `SMBI` and `SWESMBI`.
    pub fn release_eeprom_semaphore<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        hw.modify(self.regs.swsm, |s| {
            s.without(Swsm::SMBI).without(Swsm::SWESMBI)
        });
        hw.flush();
    }

    /// `ixgbe_get_eeprom_semaphore()` (82599): `SMBI` (reading it clear
    /// sets it), released and looked at once more on timeout ("our
    /// attempts above to get the semaphore may have succeeded"); then
    /// `SWESMBI` against firmware.
    pub async fn get_eeprom_semaphore<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
    ) -> Result<()> {
        let swsm = self.regs.swsm;
        let r = wait::bit(
            hw.hal,
            Wait::SwsmSmbi,
            hw.regs,
            swsm,
            Swsm::SMBI,
            false,
            hw.t.swsm,
        )
        .await;
        match r {
            Ok(_) => {}
            Err(w @ Waited::Gone { .. }) => return Err(w.into()),
            Err(Waited::TimedOut { timeout, .. }) => {
                // linux: "SMBI Semaphore not granted"; release, one last try.
                self.release_eeprom_semaphore(hw);
                hw.sleep(hw.t.swsm.poll).await;
                let s = hw.read(swsm);
                if s.is_all_ones() {
                    return Err(Error::Gone);
                }
                if s.is_set(Swsm::SMBI) {
                    return Err(Error::Timeout {
                        waiting_for: Wait::SwsmSmbi,
                        timeout,
                    });
                }
            }
        }
        let latched = wait::until(hw.hal, Wait::SwsmSwesmbi, hw.t.swsm, || {
            let s = hw.read(swsm);
            if s.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            hw.write(swsm, s.with(Swsm::SWESMBI, 1));
            let s = hw.read(swsm);
            if s.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            s.is_set(Swsm::SWESMBI).then_some(Ok(()))
        })
        .await;
        match latched {
            Ok(r) => r,
            Err(w) => {
                // linux: "SWESMBI Software EEPROM semaphore not granted."
                self.release_eeprom_semaphore(hw);
                Err(w.into())
            }
        }
    }

    /// `ixgbe_get_swfw_sync_semaphore()` (X540+): `SMBI`, then
    /// `SW_FW_SYNC.REGSMP` (reading it clear sets it).
    pub async fn get_swfw_sync_semaphore<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
    ) -> Result<()> {
        let t = hw.t.swsm;
        wait::bit(
            hw.hal,
            Wait::SwsmSmbi,
            hw.regs,
            self.regs.swsm,
            Swsm::SMBI,
            false,
            t,
        )
        .await?;
        let r = wait::bit(
            hw.hal,
            Wait::SwFwRegsmp,
            hw.regs,
            self.regs.swfw_sync,
            hw::bits::Field::bit(31),
            false,
            t,
        )
        .await;
        if let Err(w) = r {
            // linux: "REGSMP Software NVM semaphore not granted"
            self.release_swfw_sync_semaphore(hw);
            return Err(w.into());
        }
        Ok(())
    }

    /// `ixgbe_release_swfw_sync_semaphore()`: clear `REGSMP`, then `SMBI`.
    pub fn release_swfw_sync_semaphore<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
    ) {
        hw.modify(self.regs.swfw_sync, |s| s & !gssr::REGSMP);
        hw.modify(self.regs.swsm, |s| s.without(Swsm::SMBI));
        hw.flush();
    }

    async fn lock<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) -> Result<()> {
        match self.kind {
            SemKind::Gssr => self.get_eeprom_semaphore(hw).await,
            SemKind::X540 => self.get_swfw_sync_semaphore(hw).await,
        }
    }

    fn unlock<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        match self.kind {
            SemKind::Gssr => self.release_eeprom_semaphore(hw),
            SemKind::X540 => self.release_swfw_sync_semaphore(hw),
        }
    }

    /// Read `SW_FW_SYNC`, reporting a device that left the bus.
    fn read_sync<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) -> Result<u32> {
        let v = hw.read(self.regs.swfw_sync);
        if v == u32::MAX {
            Err(Error::Gone)
        } else {
            Ok(v)
        }
    }

    /// `ixgbe_acquire_swfw_sync()` / `_X540()`: under the register
    /// semaphore, take `mask` if neither firmware, hardware nor another
    /// driver holds it; otherwise release and look again every
    /// `swfw_sync.poll` for `swfw_sync.limit`.
    ///
    /// After the bound the variants differ, as in Linux: the 82599 clears
    /// the bits that blocked it and fails; the X540+ takes a resource
    /// firmware or hardware never released ("the SW can assume that the
    /// FW/HW malfunctions"), and clears every software bit and fails when
    /// another driver held it.
    pub async fn acquire<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        mask: u32,
    ) -> Result<()> {
        let m = masks(self.kind, mask);
        let busy = m.sw | m.fw | m.hw;
        let bound = hw.t.swfw_sync;
        let deadline = bound.deadline(hw.hal.now());
        let mut last;
        loop {
            self.lock(hw).await?;
            let sync = self.read_sync(hw)?;
            last = sync;
            if sync & busy == 0 {
                hw.write(self.regs.swfw_sync, sync | m.sw);
                self.unlock(hw);
                if self.kind == SemKind::X540 {
                    hw.sleep(hw.t.swfw_settle).await;
                }
                return Ok(());
            }
            // "Resource is currently in use by FW or SW"
            self.unlock(hw);
            if hw.hal.now() >= deadline {
                break;
            }
            hw.sleep(bound.poll).await;
        }
        let timeout = Error::Timeout {
            waiting_for: Wait::SwFwSync,
            timeout: Timeout {
                after: bound.limit,
                last: Some(u64::from(last)),
            },
        };
        match self.kind {
            SemKind::Gssr => {
                // "If time expired clear the bits holding the lock and retry"
                self.release(hw, last & (m.fw | m.sw)).await;
                hw.sleep(bound.poll).await;
                Err(timeout)
            }
            SemKind::X540 => {
                self.lock(hw).await?;
                let sync = self.read_sync(hw)?;
                if sync & (m.fw | m.hw) != 0 {
                    hw.write(self.regs.swfw_sync, sync | m.sw);
                    self.unlock(hw);
                    hw.sleep(hw.t.swfw_settle).await;
                    return Ok(());
                }
                if sync & m.sw != 0 {
                    // "clear all SW flags that it does not own"; Linux
                    // calls the release (which re-takes the semaphore it
                    // holds and times out on it); the bits are cleared
                    // under the semaphore we hold.
                    let mut rmask = gssr::EEP_SM
                        | gssr::PHY0_SM
                        | gssr::PHY1_SM
                        | gssr::MAC_CSR_SM
                        | gssr::SW_MNG_SM;
                    if mask & gssr::I2C_MASK != 0 {
                        rmask |= gssr::I2C_MASK;
                    }
                    hw.write(self.regs.swfw_sync, sync & !rmask);
                }
                self.unlock(hw);
                Err(timeout)
            }
        }
    }

    /// `ixgbe_release_swfw_sync()` / `_X540()`: take the register
    /// semaphore (Linux ignores a failure here and clears the bits
    /// anyway; the failure is reported through [`hw::ignore`]), clear
    /// `mask`, release.
    pub async fn release<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>, mask: u32) {
        let r = self.lock(hw).await;
        hw::ignore(hw.hal, Wait::SwFwSync, r);
        let clear = match self.kind {
            SemKind::Gssr => mask,
            SemKind::X540 => {
                (mask & (gssr::NVM_PHY_MASK | gssr::SW_MNG_SM)) | (mask & gssr::I2C_MASK)
            }
        };
        hw.modify(self.regs.swfw_sync, |s| s & !clear);
        self.unlock(hw);
        if self.kind == SemKind::X540 {
            hw.sleep(hw.t.swfw_settle).await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn masks_follow_linux() {
        let g = masks(SemKind::Gssr, gssr::PHY1_SM);
        assert_eq!((g.sw, g.fw, g.hw), (0x4, 0x80, 0));
        let x = masks(SemKind::X540, gssr::EEP_SM | gssr::SW_MNG_SM);
        assert_eq!((x.sw, x.fw, x.hw), (0x401, 0x20, gssr::FLASH_SM));
        let i = masks(SemKind::X540, gssr::I2C_MASK | gssr::PHY0_SM);
        assert_eq!((i.sw, i.fw), (0x1802, 0x40 | 0x6000));
    }
}
