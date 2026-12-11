//! The NVM through the I225 flash interface: geometry from `EECD`,
//! shadow-RAM reads through `EERD` and writes through `EEWR` (`SRWR`) in
//! bursts under the `EEP_SM` semaphore, the `0xBABA` checksum, and the
//! commit of the shadow RAM to flash (`FLUPD`/`FLUDONE`) (Linux
//! `igc_nvm.c` `igc_read_nvm_eerd()`, `igc_poll_eerd_eewr_done()`,
//! `igc_validate_nvm_checksum()`, `igc_read_mac_addr()`; `igc_i225.c`
//! `igc_read_nvm_srrd_i225()`, `igc_write_nvm_srwr()`,
//! `igc_write_nvm_srwr_i225()`, `igc_validate_nvm_checksum_i225()`,
//! `igc_update_nvm_checksum_i225()`, `igc_update_flash_i225()`,
//! `igc_pool_flash_update_done_i225()`, `igc_get_flash_presence_i225()`,
//! `igc_init_nvm_params_i225()`; `igc_base.c` `igc_init_nvm_params_base()`).
//!
//! Without flash (`EECD.FLASH_DETECTED` clear: an I225 running from its
//! iNVM, or a blank part) Linux reads `EERD` without the semaphore and has
//! no write, validate or update; so does this.

use pure_hw::{Hal, log};

use crate::error::{Error, Wait};
use crate::hw::Hw;
use crate::regs::{EECD, EERD, EEWR, Eecd, Eerd, rah, ral, val};
use crate::sem::Semaphore;

/// `IGC_NVM_RW_REG_START`.
const RW_START: u32 = 1;
/// `IGC_NVM_RW_ADDR_SHIFT`.
const RW_ADDR_SHIFT: u32 = 2;
/// `IGC_NVM_RW_REG_DATA`.
const RW_DATA_SHIFT: u32 = 16;

/// `igc_init_nvm_params_base()`: `1 << (SIZE_EX + 6)` words, the exponent
/// capped at 15.
#[inline]
#[must_use]
pub const fn word_size_from_eecd(eecd: Eecd) -> u16 {
    let mut size = eecd.get(Eecd::SIZE_EX) + 6;
    if size > 15 {
        size = 15;
    }
    1 << size
}

/// `igc_get_flash_presence_i225()`.
#[inline]
#[must_use]
pub const fn flash_present(eecd: Eecd) -> bool {
    eecd.is_set(Eecd::FLASH_DETECTED)
}

/// The `EERD` value that starts a read of word `addr`.
#[inline]
#[must_use]
pub const fn eerd_start(addr: u16) -> Eerd {
    Eerd(((addr as u32) << RW_ADDR_SHIFT) | RW_START)
}

/// The `EEWR` value that starts a write of `data` to word `addr`.
#[inline]
#[must_use]
pub const fn eewr_start(addr: u16, data: u16) -> Eerd {
    Eerd(((addr as u32) << RW_ADDR_SHIFT) | ((data as u32) << RW_DATA_SHIFT) | RW_START)
}

/// The words `0..NVM_CHECKSUM_REG` summed (wrapping).
#[inline]
#[must_use]
pub fn checksum_of(words: &[u16]) -> u16 {
    words.iter().fold(0u16, |a, w| a.wrapping_add(*w))
}

/// `igc_update_nvm_checksum()`: the checksum word that completes
/// `words_before_checksum` (words `0..0x3F`) to `NVM_SUM`.
#[inline]
#[must_use]
pub fn checksum_word(words_before_checksum: &[u16]) -> u16 {
    val::NVM_SUM.wrapping_sub(checksum_of(words_before_checksum))
}

/// `igc_read_mac_addr()`: the station address from `RAL(0)`/`RAH(0)`
/// (loaded from the NVM by the hardware at reset).
#[inline]
#[must_use]
pub const fn mac_from_rar(ral: u32, rah: u32) -> [u8; 6] {
    [
        ral as u8,
        (ral >> 8) as u8,
        (ral >> 16) as u8,
        (ral >> 24) as u8,
        rah as u8,
        (rah >> 8) as u8,
    ]
}

/// `is_valid_ether_addr()`: not multicast, not all zeros.
#[inline]
#[must_use]
pub const fn is_valid_ether_addr(a: &[u8; 6]) -> bool {
    a[0] & 1 == 0 && !(a[0] == 0 && a[1] == 0 && a[2] == 0 && a[3] == 0 && a[4] == 0 && a[5] == 0)
}

/// The NVM: its size and whether it is backed by flash.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Nvm {
    /// Words (`nvm->word_size`).
    pub word_size: u16,
    /// Flash detected: reads take the semaphore; writes, validation and
    /// flash update exist.
    pub flash: bool,
}

impl Nvm {
    /// From `EECD` (`igc_init_nvm_params_base()` + `_i225()`).
    #[must_use]
    pub const fn probe(eecd: Eecd) -> Self {
        Self {
            word_size: word_size_from_eecd(eecd),
            flash: flash_present(eecd),
        }
    }

    /// "nvm parameter(s) out of bounds": offset past the end, too many
    /// words, or none.
    pub fn check_bounds(&self, offset: u16, words: usize) -> Result<(), Error> {
        let ws = usize::from(self.word_size);
        if usize::from(offset) >= ws || words > ws - usize::from(offset) || words == 0 {
            return Err(Error::NvmBounds {
                offset,
                words: u16::try_from(words).unwrap_or(u16::MAX),
                word_size: self.word_size,
            });
        }
        Ok(())
    }

    /// `igc_read_nvm_eerd()`: one `EERD` transaction per word, no
    /// semaphore.
    pub async fn read_eerd<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        offset: u16,
        data: &mut [u16],
    ) -> Result<(), Error> {
        self.check_bounds(offset, data.len())?;
        let t = hw.t;
        for (i, w) in data.iter_mut().enumerate() {
            hw.write(EERD, eerd_start(offset + i as u16));
            let r = hw
                .wait_bit(
                    Wait::EerdDone,
                    EERD,
                    Eerd::DONE,
                    true,
                    t.eerd_done,
                    t.eerd_poll,
                )
                .await?;
            *w = (r.0 >> RW_DATA_SHIFT) as u16;
        }
        Ok(())
    }

    /// `nvm.ops.read`: `igc_read_nvm_srrd_i225()` with flash (bursts of
    /// `IGC_EERD_EEWR_MAX_COUNT` words, each under the `EEP_SM` semaphore:
    /// "We cannot hold synchronization semaphores for too long, because
    /// of forceful takeover procedure"), plain `igc_read_nvm_eerd()`
    /// without.
    pub async fn read<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        offset: u16,
        data: &mut [u16],
    ) -> Result<(), Error> {
        if !self.flash {
            return self.read_eerd(hw, offset, data).await;
        }
        self.check_bounds(offset, data.len())?;
        for (k, chunk) in data
            .chunks_mut(usize::from(val::EERD_EEWR_MAX_COUNT))
            .enumerate()
        {
            sem.acquire_nvm(hw).await?;
            let at = offset + (k * usize::from(val::EERD_EEWR_MAX_COUNT)) as u16;
            let r = self.read_eerd(hw, at, chunk).await;
            sem.release_nvm(hw).await;
            r?;
        }
        Ok(())
    }

    /// `igc_write_nvm_srwr()`: one `EEWR` transaction per word, polling
    /// `DONE`, no semaphore.
    pub async fn write_srwr<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        offset: u16,
        data: &[u16],
    ) -> Result<(), Error> {
        self.check_bounds(offset, data.len())?;
        let t = hw.t;
        for (i, w) in data.iter().enumerate() {
            hw.write(EEWR, eewr_start(offset + i as u16, *w));
            if let Err(e) = hw
                .wait_bit(
                    Wait::EewrDone,
                    EEWR,
                    Eerd::DONE,
                    true,
                    t.eerd_done,
                    t.eerd_poll,
                )
                .await
            {
                log!(hw.hal, Debug, "igc: Shadow RAM write EEWR timed out");
                return Err(e);
            }
        }
        Ok(())
    }

    /// `nvm.ops.write` (`igc_write_nvm_srwr_i225()`): bursts under the
    /// semaphore. Writes the shadow RAM only; [`update_checksum`](Self::update_checksum)
    /// commits it to flash. [`Error::NoFlash`] without flash.
    pub async fn write<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        offset: u16,
        data: &[u16],
    ) -> Result<(), Error> {
        if !self.flash {
            return Err(Error::NoFlash);
        }
        self.check_bounds(offset, data.len())?;
        for (k, chunk) in data
            .chunks(usize::from(val::EERD_EEWR_MAX_COUNT))
            .enumerate()
        {
            sem.acquire_nvm(hw).await?;
            let at = offset + (k * usize::from(val::EERD_EEWR_MAX_COUNT)) as u16;
            let r = self.write_srwr(hw, at, chunk).await;
            sem.release_nvm(hw).await;
            r?;
        }
        Ok(())
    }

    /// `igc_validate_nvm_checksum_i225()`: under one semaphore hold, sum
    /// words `0..=0x3F` and compare with `0xBABA`. Without flash there is
    /// nothing to validate (`igc_probe()` only validates when
    /// `igc_get_flash_presence_i225()`).
    pub async fn validate_checksum<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        if !self.flash {
            return Ok(());
        }
        sem.acquire_nvm(hw).await?;
        let mut words = [0u16; val::NVM_CHECKSUM_REG as usize + 1];
        let r = self.read_eerd(hw, 0, &mut words).await;
        sem.release_nvm(hw).await;
        r?;
        let sum = checksum_of(&words);
        if sum != val::NVM_SUM {
            log!(hw.hal, Debug, "igc: NVM Checksum Invalid");
            return Err(Error::NvmChecksum { sum });
        }
        Ok(())
    }

    /// `igc_update_nvm_checksum_i225()`: probe word 0 ("If this times out
    /// or fails, do not continue"), then under one semaphore hold sum words
    /// `0..0x3F` and write the completing checksum to `0x3F`; release, and
    /// commit the shadow RAM to flash.
    pub async fn update_checksum<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        if !self.flash {
            return Err(Error::NoFlash);
        }
        let mut w0 = [0u16; 1];
        if let Err(e) = self.read_eerd(hw, 0, &mut w0).await {
            log!(hw.hal, Debug, "igc: EEPROM read failed");
            return Err(e);
        }
        sem.acquire_nvm(hw).await?;
        let r = async {
            let mut words = [0u16; val::NVM_CHECKSUM_REG as usize];
            self.read_eerd(hw, 0, &mut words).await?;
            self.write_srwr(hw, val::NVM_CHECKSUM_REG, &[checksum_word(&words)])
                .await
        }
        .await;
        sem.release_nvm(hw).await;
        r?;
        Self::update_flash(hw).await
    }

    /// `igc_update_flash_i225()`: wait for any update in flight, set
    /// `EECD.FLUPD`, wait for `FLUDONE`.
    pub async fn update_flash<H: Hal>(hw: &Hw<'_, H>) -> Result<(), Error> {
        let t = hw.t;
        let poll = || async {
            hw.wait_bit(
                Wait::FlashUpdate,
                EECD,
                Eecd::FLUDONE,
                true,
                t.flash_update,
                t.flash_update_poll,
            )
            .await
        };
        if let Err(e) = poll().await {
            log!(hw.hal, Debug, "igc: Flash update time out");
            return Err(e);
        }
        hw.modify(EECD, |e| e.with(Eecd::FLUPD, 1));
        match poll().await {
            Ok(_) => {
                log!(hw.hal, Debug, "igc: Flash update complete");
                Ok(())
            }
            Err(e) => {
                log!(hw.hal, Debug, "igc: Flash update time out");
                Err(e)
            }
        }
    }

    /// `igc_read_mac_addr()`: `RAR[0]` as the hardware loaded it.
    pub fn read_mac_addr_rar0<H: Hal>(hw: &Hw<'_, H>) -> [u8; 6] {
        mac_from_rar(hw.read(ral(0)), hw.read(rah(0)).0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn geometry_and_encodings() {
        assert_eq!(word_size_from_eecd(Eecd(0)), 64);
        assert_eq!(word_size_from_eecd(Eecd(0).with(Eecd::SIZE_EX, 6)), 4096);
        assert_eq!(word_size_from_eecd(Eecd(0).with(Eecd::SIZE_EX, 15)), 32768);
        assert_eq!(eerd_start(0x3F).0, (0x3F << 2) | 1);
        assert_eq!(eewr_start(0x3F, 0xBEEF).0, 0xBEEF_0000 | (0x3F << 2) | 1);
        let n = Nvm {
            word_size: 64,
            flash: true,
        };
        assert!(n.check_bounds(0, 64).is_ok());
        assert!(n.check_bounds(63, 1).is_ok());
        assert!(n.check_bounds(64, 1).is_err());
        assert!(n.check_bounds(10, 55).is_err());
        assert!(n.check_bounds(0, 0).is_err());
        assert_eq!(
            mac_from_rar(0x0012_1B00, 0x8000_5634),
            [0x00, 0x1B, 0x12, 0x00, 0x34, 0x56]
        );
        assert!(is_valid_ether_addr(&[0x00, 0x1B, 0x21, 1, 2, 3]));
        assert!(!is_valid_ether_addr(&[0x01, 0, 0x5E, 0, 0, 1]));
        assert!(!is_valid_ether_addr(&[0; 6]));
    }

    proptest! {
        #[test]
        fn checksum_word_completes_any_image(words in proptest::collection::vec(any::<u16>(), 63)) {
            let c = checksum_word(&words);
            let mut all = words.clone();
            all.push(c);
            prop_assert_eq!(checksum_of(&all), val::NVM_SUM);
        }
    }
}
