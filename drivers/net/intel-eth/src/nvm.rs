//! NVM word access through `EERD`/`EEWR` and the checksum every family
//! validates (Linux `e1000e_read_nvm_eerd()`, `igb_read_nvm_eerd()`,
//! `igc_read_nvm_eerd()`, `igb_write_nvm_srwr()`,
//! `*_validate_nvm_checksum_generic()`).
//!
//! Which NVM a part has (SPI EEPROM, flash shadow RAM, iNVM), its size and
//! which semaphore guards it are the driver's; [`Eerd`] is the word
//! transaction and the pure checksum arithmetic.

use core::marker::PhantomData;

use hw::{Bound, Diag, Mmio, Reg, Sleep, wait};

use crate::error::{Invalid, Vocab, Wait, invalid, label};
use crate::regs::Eerd as EerdReg;

/// `NVM_*` word addresses every family shares (`e1000_defines.h`,
/// `igc_defines.h`).
pub mod word {
    /// `NVM_MAC_ADDR`: three words of station address.
    pub const MAC_ADDR: u16 = 0x0000;
    /// `NVM_COMPAT`.
    pub const COMPAT: u16 = 0x0003;
    /// `NVM_ID_LED_SETTINGS`.
    pub const ID_LED_SETTINGS: u16 = 0x0004;
    /// `NVM_VERSION`.
    pub const VERSION: u16 = 0x0005;
    /// `NVM_INIT_CONTROL2_REG`: the pause bits.
    pub const INIT_CONTROL2_REG: u16 = 0x000F;
    /// `NVM_ALT_MAC_ADDR_PTR`.
    pub const ALT_MAC_ADDR_PTR: u16 = 0x0037;
    /// `NVM_CHECKSUM_REG`: the last word of the checksummed region.
    pub const CHECKSUM_REG: u16 = 0x003F;
    /// `NVM_SUM`: what words `0..=CHECKSUM_REG` add up to.
    pub const SUM: u16 = 0xBABA;
    /// `NVM_WORD0F_PAUSE_MASK`.
    pub const WORD0F_PAUSE_MASK: u16 = 0x3000;
    /// `NVM_WORD0F_ASM_DIR`.
    pub const WORD0F_ASM_DIR: u16 = 0x2000;
    /// `E1000_EERD_EEWR_MAX_COUNT`: words per semaphore hold (I210, I225).
    pub const EERD_EEWR_MAX_COUNT: u16 = 512;
}

/// `*_read_nvm_eerd()`'s bounds check: `words` words at `offset` must lie
/// inside an NVM of `word_size` words, and be at least one.
#[inline]
pub const fn check_range(word_size: u16, offset: u16, words: u16) -> Result<(), Invalid> {
    if offset >= word_size || words > word_size - offset || words == 0 {
        Err(Invalid::NvmRange {
            offset,
            words,
            word_size,
        })
    } else {
        Ok(())
    }
}

/// The wrapping sum `*_validate_nvm_checksum()` compares with
/// [`word::SUM`].
#[inline]
#[must_use]
pub fn checksum_of(words: &[u16]) -> u16 {
    words.iter().fold(0u16, |a, w| a.wrapping_add(*w))
}

/// The checksum word that completes `words_before_checksum` (the first
/// `0x3F` words) to [`word::SUM`] (`*_update_nvm_checksum()`).
#[inline]
#[must_use]
pub fn checksum_word(words_before_checksum: &[u16]) -> u16 {
    word::SUM.wrapping_sub(checksum_of(words_before_checksum))
}

/// The station address as the hardware loaded it into `RAL[0]`/`RAH[0]`
/// (`e1000_read_mac_addr_generic()`): bytes in little-endian order.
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

/// The station address from the three NVM words at [`word::MAC_ADDR`]
/// (`e1000_read_mac_addr_generic()`'s NVM path): low byte first.
#[inline]
#[must_use]
pub const fn mac_from_words(w: [u16; 3]) -> [u8; 6] {
    [
        w[0] as u8,
        (w[0] >> 8) as u8,
        w[1] as u8,
        (w[1] >> 8) as u8,
        w[2] as u8,
        (w[2] >> 8) as u8,
    ]
}

/// One-word NVM transactions through an `EERD`-shaped register (read) or
/// `EEWR` (write), reporting in the driver's vocabulary `V`.
pub struct Eerd<V> {
    /// The register: `EERD`/`EEWR` at `0x14`/`0x102C`, or the I225's
    /// `0x12014`/`0x12018`.
    pub reg: Reg<EerdReg>,
    /// `DONE`: 100000 iterations of `udelay(5)` (`E1000_NVM_POLL_READ`)
    /// in every family.
    pub done: Bound,
    _v: PhantomData<fn() -> V>,
}

impl<V> Clone for Eerd<V> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<V> Copy for Eerd<V> {}
impl<V> core::fmt::Debug for Eerd<V> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Eerd")
            .field("reg", &self.reg.offset)
            .field("done", &self.done)
            .finish()
    }
}
impl<V> PartialEq for Eerd<V> {
    fn eq(&self, o: &Self) -> bool {
        self.reg == o.reg && self.done == o.done
    }
}
impl<V> Eq for Eerd<V> {}

/// The `EERD` value that starts a read of word `addr`.
#[inline]
#[must_use]
pub const fn read_command(addr: u16) -> EerdReg {
    EerdReg(0)
        .with(EerdReg::ADDR, addr as u32)
        .with(EerdReg::START, 1)
}

/// The `EEWR` value that writes `data` to word `addr`.
#[inline]
#[must_use]
pub const fn write_command(addr: u16, data: u16) -> EerdReg {
    EerdReg(0)
        .with(EerdReg::DATA, data as u32)
        .with(EerdReg::ADDR, addr as u32)
        .with(EerdReg::START, 1)
}

impl<V: Vocab> Eerd<V> {
    /// Transactions through `reg`, each `DONE` within `done`.
    #[must_use]
    pub const fn new(reg: Reg<EerdReg>, done: Bound) -> Self {
        Self {
            reg,
            done,
            _v: PhantomData,
        }
    }

    /// Read `data.len()` words from `offset`, one transaction each. The
    /// caller has checked the range ([`check_range`]) and holds the NVM
    /// semaphore where its part needs one.
    pub async fn read<H, M>(
        &self,
        hal: &H,
        regs: &M,
        offset: u16,
        data: &mut [u16],
    ) -> Result<(), hw::Error<V>>
    where
        H: Sleep + Diag + ?Sized,
        M: Mmio,
    {
        for (i, d) in data.iter_mut().enumerate() {
            regs.write(self.reg, read_command(offset.wrapping_add(i as u16)));
            let r = wait::bit(
                hal,
                label::<V>(Wait::EerdDone),
                regs,
                self.reg,
                EerdReg::DONE,
                true,
                self.done,
            )
            .await?;
            *d = r.get(EerdReg::DATA) as u16;
        }
        Ok(())
    }

    /// Read `data.len()` words from `offset` of an NVM of `word_size`
    /// words, checking the range first.
    pub async fn read_checked<H, M>(
        &self,
        hal: &H,
        regs: &M,
        word_size: u16,
        offset: u16,
        data: &mut [u16],
    ) -> Result<(), hw::Error<V>>
    where
        H: Sleep + Diag + ?Sized,
        M: Mmio,
    {
        check_range(word_size, offset, data.len() as u16).map_err(invalid)?;
        self.read(hal, regs, offset, data).await
    }

    /// Write `data` from `offset`, one transaction each
    /// (`igb_write_nvm_srwr()`'s inner loop; `self.reg` is `EEWR`).
    pub async fn write<H, M>(
        &self,
        hal: &H,
        regs: &M,
        offset: u16,
        data: &[u16],
    ) -> Result<(), hw::Error<V>>
    where
        H: Sleep + Diag + ?Sized,
        M: Mmio,
    {
        for (i, d) in data.iter().enumerate() {
            regs.write(self.reg, write_command(offset.wrapping_add(i as u16), *d));
            wait::bit(
                hal,
                label::<V>(Wait::EewrDone),
                regs,
                self.reg,
                EerdReg::DONE,
                true,
                self.done,
            )
            .await?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn commands_and_checksum() {
        assert_eq!(read_command(0x3F).0, 0xFD);
        assert_eq!(write_command(1, 0xBEEF).0, 0xBEEF_0005);
        let words: [u16; 0x3F] = core::array::from_fn(|i| i as u16 * 7);
        let c = checksum_word(&words);
        assert_eq!(checksum_of(&words).wrapping_add(c), word::SUM);
        assert_eq!(
            mac_from_rar(0x5634_1200, 0x9A78),
            [0, 0x12, 0x34, 0x56, 0x78, 0x9A]
        );
        assert_eq!(
            mac_from_words([0x1200, 0x5634, 0x9A78]),
            [0, 0x12, 0x34, 0x56, 0x78, 0x9A]
        );
        assert!(check_range(64, 0, 64).is_ok());
        assert!(check_range(64, 63, 2).is_err());
        assert!(check_range(64, 0, 0).is_err());
    }

    proptest! {
        #[test]
        fn range_check_matches_interval_arithmetic(ws: u16, off: u16, n: u16) {
            let ok = n > 0 && u32::from(off) + u32::from(n) <= u32::from(ws);
            prop_assert_eq!(check_range(ws, off, n).is_ok(), ok);
        }

        #[test]
        fn checksum_word_completes_the_sum(words in proptest::collection::vec(any::<u16>(), 0..64)) {
            prop_assert_eq!(checksum_of(&words).wrapping_add(checksum_word(&words)), word::SUM);
        }
    }
}
