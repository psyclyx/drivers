//! Non-volatile memory: EEPROM/flash geometry, `EERD` word reads, checksum
//! validation, the MAC address, and the configuration words the driver
//! consults (Linux `nvm.c`, `e1000_init_nvm_params_82571()`,
//! `e1000_init_nvm_params_ich8lan()`).
//!
//! Reads on 82571-class parts go through the `EERD` register and need no
//! semaphore (`e82571_nvm_ops.read = e1000e_read_nvm_eerd`). ICH parts read
//! the flash through the ICH flash interface ([`crate::ich8lan`]). Writes
//! (SPI bit-banging, `EEWR`, flash erase/program) are a documented gap.

use pure_hw::{Hal, Mmio, log};

use crate::error::Error;
use crate::hw::Hw;
use crate::mac::FcMode;
use crate::quirks::{Family, MacType};
use crate::regs::{EERD, Eecd, Eerd, STRAP, led, nvm_word, rah, ral};
use crate::sem::Semaphore;

/// `enum e1000_nvm_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NvmKind {
    /// No NVM.
    None,
    /// SPI EEPROM on `EECD` (82571/82572, and 82573-class without flash).
    EepromSpi,
    /// Flash with hardware auto-update (82573/82574/82583 with
    /// `EECD[16:15] == 3`); reads still go through `EERD`.
    FlashHw,
    /// Flash through the ICH flash interface (software sequencing).
    FlashSw,
}

/// `struct e1000_nvm_info`, minus the function pointers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Nvm {
    /// Type.
    pub kind: NvmKind,
    /// Words.
    pub word_size: u16,
    /// SPI page size in bytes (8 or 32).
    pub page_size: u16,
    /// SPI address bits (8 or 16).
    pub address_bits: u16,
    /// ICH: byte offset of the GbE region in the flash (`flash_base_addr`).
    pub flash_base_addr: u32,
    /// ICH: words per bank (`flash_bank_size`).
    pub flash_bank_size: u32,
    mac: MacType,
}

/// Default `EECD` sizing when the device cannot be read (the 82574L has a
/// 64-word EEPROM: `SIZE_EX` = 0, `ADDR_BITS` = 0).
pub const DEFAULT_WORD_SIZE: u16 = 64;

impl Nvm {
    /// `e1000_init_nvm_params_82571()`: decode `EECD` into type and size.
    /// Returns the parameters and whether `EECD.AUPDEN` must be cleared
    /// ("Autonomous Flash update bit must be cleared due to Flash update
    /// issue", a write the controller performs at reset, not at probe).
    #[must_use]
    pub fn probe_82571(eecd: Eecd, mac: MacType) -> (Self, bool) {
        let (page_size, address_bits) = if eecd.is_set(Eecd::ADDR_BITS) {
            (32, 16)
        } else {
            (8, 8)
        };
        let flash = mac.is_82573_class() && eecd.get(Eecd::NVM_TYPE) == 0x3;
        let (kind, word_size) = if flash {
            (NvmKind::FlashHw, 2048)
        } else {
            // "Added to a constant, size becomes the left-shift value for
            // setting word_size"; "EEPROM access above 16k is unsupported".
            let shift = (eecd.get(Eecd::SIZE_EX) + nvm_word::WORD_SIZE_BASE_SHIFT).min(14);
            (NvmKind::EepromSpi, 1u16 << shift)
        };
        (
            Self {
                kind,
                word_size,
                page_size,
                address_bits,
                flash_base_addr: 0,
                flash_bank_size: 0,
                mac,
            },
            flash,
        )
    }

    /// `e1000_init_nvm_params_ich8lan()`: flash geometry from `GFPREG`
    /// (pre-SPT, read through the flash window) or `STRAP` (SPT+).
    /// Register reads only, so it runs at probe time.
    pub fn probe_ich8lan<M: Mmio>(
        regs: &M,
        flash: Option<&M>,
        mac: MacType,
    ) -> Result<Self, Error> {
        let (flash_base_addr, flash_bank_size) = if mac >= MacType::PchSpt {
            // "in SPT, gfpreg doesn't exist. NVM size is taken from the STRAP register."
            let nvm_size =
                (((regs.read(STRAP) >> 1) & 0x1F) + 1) * crate::regs::ich::NVM_SIZE_MULTIPLIER;
            (0, nvm_size / 2 / 2)
        } else {
            let flash = flash.ok_or(Error::FlashNotMapped)?;
            let gfpreg = flash.read(crate::regs::flash::GFPREG);
            let sector_base = gfpreg & crate::regs::flash::GFPREG_BASE_MASK;
            let sector_end = ((gfpreg >> 16) & crate::regs::flash::GFPREG_BASE_MASK) + 1;
            let base = sector_base << crate::regs::flash::SECTOR_ADDR_SHIFT;
            // total size represents two separate NVM banks; adjust to words
            let bank =
                ((sector_end - sector_base) << crate::regs::flash::SECTOR_ADDR_SHIFT) / 2 / 2;
            (base, bank)
        };
        Ok(Self::flash_sw(mac, flash_base_addr, flash_bank_size))
    }

    /// An ICH software-sequenced flash NVM with the given geometry
    /// (`flash_base_addr` in bytes, `flash_bank_size` in words).
    #[must_use]
    pub const fn flash_sw(mac: MacType, flash_base_addr: u32, flash_bank_size: u32) -> Self {
        Self {
            kind: NvmKind::FlashSw,
            word_size: crate::regs::ich::SHADOW_RAM_WORDS,
            page_size: 0,
            address_bits: 0,
            flash_base_addr,
            flash_bank_size,
            mac,
        }
    }

    /// Parameters for a part whose `EECD` has not been read: a 64-word SPI
    /// EEPROM, which is what the 82574L (and QEMU's model of it) has.
    #[must_use]
    pub const fn default_for(mac: MacType) -> Self {
        Self {
            kind: NvmKind::EepromSpi,
            word_size: DEFAULT_WORD_SIZE,
            page_size: 8,
            address_bits: 8,
            flash_base_addr: 0,
            flash_bank_size: 0,
            mac,
        }
    }

    /// Is this an SPI EEPROM?
    #[must_use]
    pub const fn is_spi(&self) -> bool {
        matches!(self.kind, NvmKind::EepromSpi)
    }

    /// The MAC this NVM belongs to.
    #[must_use]
    pub const fn mac(&self) -> MacType {
        self.mac
    }

    /// Bounds check shared by every read path ("nvm parameter(s) out of bounds").
    fn check_bounds(&self, offset: u16, words: u16) -> Result<(), Error> {
        if offset >= self.word_size || words > self.word_size - offset || words == 0 {
            return Err(Error::NvmBounds {
                offset,
                words,
                word_size: self.word_size,
            });
        }
        Ok(())
    }

    /// `e1000e_poll_eerd_eewr_done()`: wait for `DONE` on `EERD`.
    pub async fn poll_eerd_done<H: Hal>(hw: &Hw<'_, H>) -> Result<Eerd, Error> {
        let t = hw.t;
        hw.wait(
            crate::error::Wait::EerdDone,
            t.eerd_done,
            t.eerd_poll,
            || {
                let r = hw.read(EERD);
                r.is_set(Eerd::DONE).then_some(r)
            },
        )
        .await
    }

    /// `e1000e_read_nvm_eerd()`: read `data.len()` words starting at
    /// `offset` through `EERD`.
    pub async fn read_eerd<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        offset: u16,
        data: &mut [u16],
    ) -> Result<(), Error> {
        self.check_bounds(offset, data.len() as u16)?;
        for (i, d) in data.iter_mut().enumerate() {
            hw.write(
                EERD,
                Eerd(0)
                    .with(Eerd::ADDR, u32::from(offset) + i as u32)
                    .with(Eerd::START, 1),
            );
            let r = Self::poll_eerd_done(hw).await?;
            *d = r.get(Eerd::DATA) as u16;
        }
        Ok(())
    }

    /// `e1000_read_nvm()`: `data.len()` words at `offset` via whichever
    /// path this part uses.
    pub async fn read<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        offset: u16,
        data: &mut [u16],
    ) -> Result<(), Error> {
        match self.mac.family() {
            Family::I82571 | Family::Es2lan => self.read_eerd(hw, offset, data).await,
            Family::Ich8lan => {
                self.check_bounds(offset, data.len() as u16)?;
                crate::ich8lan::read_nvm_ich8lan(hw, self, sem, offset, data).await
            }
        }
    }

    /// One word.
    pub async fn read_word<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        offset: u16,
    ) -> Result<u16, Error> {
        let mut w = [0u16; 1];
        self.read(hw, sem, offset, &mut w).await?;
        Ok(w[0])
    }

    /// `e1000e_validate_nvm_checksum_generic()`: words 0..=0x3F sum to
    /// `NVM_SUM`. On TGP an uninitialised (0xFFFF) checksum word is
    /// accepted.
    pub async fn validate_checksum<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        let mut words = [0u16; nvm_word::CHECKSUM_REG as usize + 1];
        self.read(hw, sem, 0, &mut words).await?;
        if self.mac == MacType::PchTgp
            && words[nvm_word::CHECKSUM_REG as usize] == nvm_word::CHECKSUM_UNINITIALIZED
        {
            // "Uninitialized NVM Checksum on TGP platform - ignoring"
            return Ok(());
        }
        let sum = checksum_of(&words);
        if sum == nvm_word::SUM {
            Ok(())
        } else {
            log!(hw.hal, Debug, "e1000e: NVM Checksum Invalid");
            Err(Error::NvmChecksum { sum })
        }
    }

    /// `e1000_read_mac_addr_generic()`: the address hardware loaded into
    /// `RAR[0]` from the NVM at reset.
    pub fn read_mac_addr_rar0<H: Hal>(hw: &Hw<'_, H>) -> [u8; 6] {
        let lo = hw.read(ral(0));
        let hi = hw.read(rah(0)).0;
        mac_from_rar(lo, hi)
    }

    /// The MAC address words 0..3 of the NVM, as the EEPROM stores them
    /// (byte 0 in the low byte of word 0). For the second port of a
    /// dual-port 82571 Linux instead relies on the alternate address
    /// pointer ([`Nvm::check_alt_mac_addr`]).
    pub async fn read_mac_addr_words<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<[u8; 6], Error> {
        let mut w = [0u16; 3];
        self.read(hw, sem, 0, &mut w).await?;
        Ok([
            w[0] as u8,
            (w[0] >> 8) as u8,
            w[1] as u8,
            (w[1] >> 8) as u8,
            w[2] as u8,
            (w[2] >> 8) as u8,
        ])
    }

    /// `e1000_check_alt_mac_addr_generic()`: an alternate MAC address set
    /// up by pre-boot software, to be installed in `RAR[0]` over the
    /// permanent one. `None` when absent, on 82573, or multicast.
    pub async fn check_alt_mac_addr<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        port_b: bool,
    ) -> Result<Option<[u8; 6]>, Error> {
        let _compat = self.read_word(hw, sem, nvm_word::COMPAT).await?;
        if self.mac == MacType::I82573 {
            return Ok(None);
        }
        let ptr = self.read_word(hw, sem, nvm_word::ALT_MAC_ADDR_PTR).await?;
        if ptr == 0xFFFF || ptr == 0 {
            return Ok(None);
        }
        let base = if port_b { ptr + 3 } else { ptr };
        let mut w = [0u16; 3];
        self.read(hw, sem, base, &mut w).await?;
        let addr = [
            w[0] as u8,
            (w[0] >> 8) as u8,
            w[1] as u8,
            (w[1] >> 8) as u8,
            w[2] as u8,
            (w[2] >> 8) as u8,
        ];
        // if multicast bit is set, the alternate address will not be used
        if addr[0] & 1 != 0 {
            return Ok(None);
        }
        Ok(Some(addr))
    }

    /// `e1000_set_default_fc_generic()`: the flow control mode NVM word
    /// 0x0F encodes.
    pub async fn default_fc<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<FcMode, Error> {
        let w = self.read_word(hw, sem, nvm_word::INIT_CONTROL2_REG).await?;
        Ok(fc_from_word0f(w))
    }

    /// `nvm.ops.valid_led_default`: the ID LED settings word, with the
    /// reserved values replaced by the family default
    /// (`e1000_valid_led_default_82571()`, `e1000_valid_led_default_ich8lan()`,
    /// `e1000e_valid_led_default()`).
    pub async fn valid_led_default<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<u16, Error> {
        let w = self.read_word(hw, sem, nvm_word::ID_LED_SETTINGS).await?;
        Ok(led_default(self.mac, w))
    }

    /// `e1000_check_mng_mode_82574()`: manageability enabled per NVM init
    /// control word 2.
    pub async fn mng_mode_82574<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<bool, Error> {
        let w = self.read_word(hw, sem, nvm_word::INIT_CONTROL2_REG).await?;
        Ok(w & nvm_word::INIT_CTRL2_MNGM != 0)
    }
}

/// Sum of the NVM words modulo 2^16 (`e1000e_validate_nvm_checksum_generic()`).
#[must_use]
pub fn checksum_of(words: &[u16]) -> u16 {
    words.iter().fold(0u16, |a, w| a.wrapping_add(*w))
}

/// The word that makes `words[..0x3F]` plus it sum to `NVM_SUM`
/// (`e1000e_update_nvm_checksum_generic()`); for building EEPROM images.
#[must_use]
pub fn checksum_word(words_before_checksum: &[u16]) -> u16 {
    nvm_word::SUM.wrapping_sub(checksum_of(words_before_checksum))
}

/// `e1000_read_mac_addr_generic()`'s byte order: `RAL` holds bytes 0..4
/// little-endian, `RAH` bytes 4..6.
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

/// `e1000_set_default_fc_generic()`'s decode of `NVM_WORD0F_PAUSE_MASK`.
#[must_use]
pub const fn fc_from_word0f(w: u16) -> FcMode {
    if w & nvm_word::WORD0F_PAUSE_MASK == 0 {
        FcMode::None
    } else if w & nvm_word::WORD0F_PAUSE_MASK == nvm_word::WORD0F_ASM_DIR {
        FcMode::TxPause
    } else {
        FcMode::Full
    }
}

/// `valid_led_default` per family.
#[must_use]
pub const fn led_default(mac: MacType, word: u16) -> u16 {
    match mac.family() {
        Family::I82571 if mac.is_82573_class() => {
            if word == led::ID_LED_RESERVED_F746 {
                led::ID_LED_DEFAULT_82573
            } else {
                word
            }
        }
        Family::Ich8lan => {
            if word == led::ID_LED_RESERVED_0000 || word == led::ID_LED_RESERVED_FFFF {
                led::ID_LED_DEFAULT_ICH8LAN
            } else {
                word
            }
        }
        _ => {
            if word == led::ID_LED_RESERVED_0000 || word == led::ID_LED_RESERVED_FFFF {
                led::ID_LED_DEFAULT
            } else {
                word
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eecd_decoding_follows_init_nvm_params_82571() {
        let (n, clear) = Nvm::probe_82571(Eecd(0), MacType::I82574);
        assert_eq!(
            (n.kind, n.word_size, n.page_size, n.address_bits, clear),
            (NvmKind::EepromSpi, 64, 8, 8, false)
        );
        let (n, _) = Nvm::probe_82571(
            Eecd(0).with(Eecd::SIZE_EX, 4).with(Eecd::ADDR_BITS, 1),
            MacType::I82571,
        );
        assert_eq!((n.word_size, n.page_size, n.address_bits), (1024, 32, 16));
        let (n, _) = Nvm::probe_82571(Eecd(0).with(Eecd::SIZE_EX, 15), MacType::I82571);
        assert_eq!(n.word_size, 1 << 14);
        let (n, clear) = Nvm::probe_82571(Eecd(0).with(Eecd::NVM_TYPE, 3), MacType::I82574);
        assert_eq!((n.kind, n.word_size, clear), (NvmKind::FlashHw, 2048, true));
        let (n, _) = Nvm::probe_82571(Eecd(0).with(Eecd::NVM_TYPE, 3), MacType::I82571);
        assert_eq!(n.kind, NvmKind::EepromSpi);
    }

    #[test]
    fn checksum_and_mac() {
        let mut words = [0x1234u16; 0x40];
        words[0x3F] = checksum_word(&words[..0x3F]);
        assert_eq!(checksum_of(&words), nvm_word::SUM);
        assert_eq!(
            mac_from_rar(0x4433_2211, 0x8000_6655),
            [0x11, 0x22, 0x33, 0x44, 0x55, 0x66]
        );
        assert_eq!(fc_from_word0f(0), FcMode::None);
        assert_eq!(fc_from_word0f(0x2000), FcMode::TxPause);
        assert_eq!(fc_from_word0f(0x3000), FcMode::Full);
        assert_eq!(fc_from_word0f(0x1000), FcMode::Full);
        assert_eq!(
            led_default(MacType::I82574, 0xF746),
            led::ID_LED_DEFAULT_82573
        );
        assert_eq!(led_default(MacType::I82574, 0xFFFF), 0xFFFF);
        assert_eq!(led_default(MacType::I82571, 0xFFFF), led::ID_LED_DEFAULT);
        assert_eq!(
            led_default(MacType::Ich9lan, 0),
            led::ID_LED_DEFAULT_ICH8LAN
        );
        assert_eq!(led_default(MacType::Ich9lan, 0x1234), 0x1234);
    }
}
