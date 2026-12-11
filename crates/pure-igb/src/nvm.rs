//! The non-volatile memory: geometry from `EECD`, `EERD` word reads, the
//! I210 shadow RAM and iNVM paths, checksum validation per MAC, the MAC
//! address and the configuration words Linux consults (`e1000_nvm.c`,
//! `e1000_82575.c` `igb_init_nvm_params_82575()` and the checksum
//! variants, `e1000_i210.c`).
//!
//! Only reads are implemented: Linux's igb writes the NVM solely from
//! ethtool (`igb_set_eeprom`), which is out of scope.

use pure_hw::Hal;

use crate::error::{Error, Wait};
use crate::hw::Hw;
use crate::mac::FcMode;
use crate::quirks::{MacType, MediaType};
use crate::regs::{EECD, EERD, Eecd, Eerd, INVM_SIZE, invm_data, rah, ral};
use crate::sem::Semaphore;

/// Which NVM this part has (`enum e1000_nvm_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NvmKind {
    /// SPI EEPROM read through `EERD` (`e1000_nvm_eeprom_spi`).
    EepromSpi,
    /// I210 flash with a shadow RAM, read through `EERD` under the
    /// `EEP_SM` semaphore (`e1000_nvm_flash_hw`).
    FlashHw,
    /// I210/I211 without flash: the OTP iNVM records (`e1000_nvm_invm`).
    Invm,
}

/// `NVM_*` word addresses (`e1000_defines.h`).
#[allow(missing_docs)]
pub mod word {
    pub const MAC_ADDR: u16 = 0x0000;
    pub const COMPAT: u16 = 0x0003;
    pub const ID_LED_SETTINGS: u16 = 0x0004;
    pub const VERSION: u16 = 0x0005;
    pub const SUB_DEV_ID: u16 = 0x000B;
    pub const SUB_VEN_ID: u16 = 0x000C;
    pub const DEV_ID: u16 = 0x000D;
    pub const VEN_ID: u16 = 0x000E;
    pub const INIT_CONTROL2_REG: u16 = 0x000F;
    pub const INIT_CTRL_4: u16 = 0x0013;
    pub const INIT_CONTROL3_PORT_B: u16 = 0x0014;
    pub const LED_1_CFG: u16 = 0x001C;
    pub const LED_0_2_CFG: u16 = 0x001F;
    pub const INIT_CONTROL3_PORT_A: u16 = 0x0024;
    pub const ALT_MAC_ADDR_PTR: u16 = 0x0037;
    pub const CHECKSUM_REG: u16 = 0x003F;
    /// `NVM_SUM`: what words 0..=0x3F add up to.
    pub const SUM: u16 = 0xBABA;
    /// `NVM_WORD0F_PAUSE_MASK`.
    pub const WORD0F_PAUSE_MASK: u16 = 0x3000;
    /// `NVM_WORD0F_ASM_DIR`.
    pub const WORD0F_ASM_DIR: u16 = 0x2000;
    /// `NVM_WORD24_COM_MDIO`.
    pub const WORD24_COM_MDIO: u16 = 0x0008;
    /// `NVM_WORD24_EXT_MDIO`.
    pub const WORD24_EXT_MDIO: u16 = 0x0004;
    /// `NVM_COMPATIBILITY_BIT_MASK` in `NVM_COMPATIBILITY_REG_3`.
    pub const COMPATIBILITY_BIT_MASK: u16 = 0x8000;
    /// `E1000_EERD_EEWR_MAX_COUNT`: words per semaphore hold on I210.
    pub const EERD_EEWR_MAX_COUNT: u16 = 512;
}

/// `NVM_82580_LAN_FUNC_OFFSET(a)`: the per-port NVM region offset.
#[inline]
#[must_use]
pub const fn lan_func_offset(func: u8) -> u16 {
    if func == 0 {
        0
    } else {
        0x40 + 0x40 * func as u16
    }
}

/// LED defaults (`ID_LED_DEFAULT*`).
pub mod led {
    /// `ID_LED_DEFAULT`.
    pub const DEFAULT: u16 = (0x8 << 12) | (0x9 << 8) | (0x1 << 4) | 0x1;
    /// `ID_LED_DEFAULT_82575_SERDES`.
    pub const DEFAULT_82575_SERDES: u16 = (0x1 << 12) | (0x1 << 8) | (0x1 << 4) | 0x8;
    /// `ID_LED_DEFAULT_I210`.
    pub const DEFAULT_I210: u16 = (0x8 << 8) | (0x1 << 4) | 0x9;
    /// `ID_LED_DEFAULT_I210_SERDES`.
    pub const DEFAULT_I210_SERDES: u16 = (0x1 << 8) | (0x1 << 4) | 0x8;
}

/// The NVM of one port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Nvm {
    /// What it is.
    pub kind: NvmKind,
    /// Words it holds (`nvm->word_size`).
    pub word_size: u16,
    /// 16-bit addresses (`EECD.ADDR_BITS`).
    pub address_bits_16: bool,
    mac: MacType,
    /// PCI function (`hw->bus.func`): selects the checksum region and the
    /// alternate MAC slot.
    pub func: u8,
}

/// `igb_init_nvm_params_82575()`'s size decode: `EECD.SIZE_EX + 6`, capped
/// at 15, as a power of two.
#[inline]
#[must_use]
pub const fn word_size_from_eecd(eecd: Eecd) -> u16 {
    let mut size = eecd.get(Eecd::SIZE_EX) + 6;
    if size > 15 {
        size = 15;
    }
    1u16 << size
}

/// `igb_get_flash_presence_i210()`.
#[inline]
#[must_use]
pub const fn flash_present(eecd: Eecd) -> bool {
    eecd.is_set(Eecd::FLASH_DETECTED_I210)
}

impl Nvm {
    /// `igb_init_nvm_params_82575()` and `igb_init_nvm_params_i210()`
    /// from `EECD`.
    #[must_use]
    pub fn probe(eecd: Eecd, mac: MacType, func: u8) -> Self {
        let kind = if mac.at_least(MacType::I210) {
            if flash_present(eecd) {
                NvmKind::FlashHw
            } else {
                NvmKind::Invm
            }
        } else {
            NvmKind::EepromSpi
        };
        Self {
            kind,
            word_size: word_size_from_eecd(eecd),
            address_bits_16: eecd.is_set(Eecd::ADDR_BITS),
            mac,
            func,
        }
    }

    /// The MAC.
    #[must_use]
    pub const fn mac(&self) -> MacType {
        self.mac
    }

    /// `igb_read_nvm_eerd()`'s bounds check.
    pub fn check_bounds(&self, offset: u16, words: u16) -> Result<(), Error> {
        if offset >= self.word_size || words > self.word_size - offset || words == 0 {
            return Err(Error::NvmBounds {
                offset,
                words,
                word_size: self.word_size,
            });
        }
        Ok(())
    }

    /// `igb_poll_eerd_eewr_done()`: wait for `EERD.DONE`.
    async fn poll_eerd_done<H: Hal>(hw: &Hw<'_, H>) -> Result<Eerd, Error> {
        let t = hw.t;
        hw.wait_bit(
            Wait::EerdDone,
            EERD,
            Eerd::DONE,
            true,
            t.eerd_done,
            t.eerd_poll,
        )
        .await
    }

    /// `igb_read_nvm_eerd()`: `data.len()` words at `offset`, one `EERD`
    /// transaction each, no semaphore (the 82575..I354 `nvm.ops.read`).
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

    /// `igb_read_invm_word_i210()`: walk the OTP records for `address`.
    pub fn read_invm_word<H: Hal>(hw: &Hw<'_, H>, address: u8) -> Result<u16, Error> {
        let mut i = 0;
        while i < INVM_SIZE {
            let dword = hw.read(invm_data(i));
            match invm::record_type(dword) {
                invm::UNINITIALIZED => break,
                invm::CSR_AUTOLOAD => i += invm::CSR_AUTOLOAD_DATA_SIZE_IN_DWORDS,
                invm::RSA_KEY_SHA256 => i += invm::RSA_KEY_SHA256_DATA_SIZE_IN_DWORDS,
                invm::WORD_AUTOLOAD if invm::word_address(dword) == address => {
                    return Ok(invm::word_data(dword));
                }
                _ => {}
            }
            i += 1;
        }
        // linux: hw_dbg("Requested word 0x%02x not found in OTP");
        Err(Error::InvmWordNotFound { address })
    }

    /// `igb_read_invm_i210()`: the words Linux maps onto the iNVM. The MAC
    /// address words must exist; configuration words that are missing
    /// leave `data` untouched (Linux returns success with the buffer as
    /// it was); unmapped words are an error.
    pub fn read_invm<H: Hal>(hw: &Hw<'_, H>, offset: u16, data: &mut [u16]) -> Result<(), Error> {
        match offset {
            word::MAC_ADDR => {
                for (i, d) in data.iter_mut().take(3).enumerate() {
                    *d = Self::read_invm_word(hw, i as u8)?;
                }
                Ok(())
            }
            word::INIT_CONTROL2_REG
            | word::INIT_CTRL_4
            | word::LED_1_CFG
            | word::LED_0_2_CFG
            | word::ID_LED_SETTINGS => {
                if let Ok(w) = Self::read_invm_word(hw, offset as u8)
                    && let Some(d) = data.first_mut()
                {
                    *d = w;
                }
                Ok(())
            }
            word::SUB_DEV_ID | word::SUB_VEN_ID | word::DEV_ID | word::VEN_ID => Ok(()),
            _ => Err(Error::NvmBounds {
                offset,
                words: data.len() as u16,
                word_size: 0,
            }),
        }
    }

    /// `hw->nvm.ops.read`: `data.len()` words at `offset` through whichever
    /// path this part uses (`igb_read_nvm_eerd`, `igb_read_nvm_srrd_i210`
    /// in `E1000_EERD_EEWR_MAX_COUNT` bursts under the semaphore, or
    /// `igb_read_invm_i210`).
    pub async fn read<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        offset: u16,
        data: &mut [u16],
    ) -> Result<(), Error> {
        match self.kind {
            NvmKind::EepromSpi => self.read_eerd(hw, offset, data).await,
            NvmKind::FlashHw => {
                let mut i = 0usize;
                while i < data.len() {
                    let count = (data.len() - i).min(usize::from(word::EERD_EEWR_MAX_COUNT));
                    sem.acquire_nvm(hw).await?;
                    let r = self
                        .read_eerd(hw, offset + i as u16, &mut data[i..i + count])
                        .await;
                    sem.release_nvm(hw).await;
                    r?;
                    i += count;
                }
                Ok(())
            }
            NvmKind::Invm => Self::read_invm(hw, offset, data),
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

    /// `igb_validate_nvm_checksum_with_offset()`: words
    /// `offset..=offset+0x3F` sum to `NVM_SUM`.
    async fn validate_region<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        offset: u16,
    ) -> Result<(), Error> {
        let mut sum = 0u16;
        for i in offset..=offset + word::CHECKSUM_REG {
            sum = sum.wrapping_add(self.read_word(hw, sem, i).await?);
        }
        if sum != word::SUM {
            // linux: hw_dbg("NVM Checksum Invalid");
            return Err(Error::NvmChecksum { sum, offset });
        }
        Ok(())
    }

    /// `hw->nvm.ops.validate`: `igb_validate_nvm_checksum()` (82575/82576),
    /// `_82580()` (one or four port regions by the compatibility bit),
    /// `_i350()` (four regions), `_i210()` (one region, under the
    /// semaphore). iNVM parts have no checksum (Linux leaves `validate`
    /// `NULL` and `igb_probe` skips the check).
    pub async fn validate_checksum<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        match self.kind {
            NvmKind::Invm => Ok(()),
            NvmKind::FlashHw => {
                sem.acquire_nvm(hw).await?;
                let r = self.validate_eerd_region(hw, 0).await;
                sem.release_nvm(hw).await;
                r
            }
            NvmKind::EepromSpi => match self.mac {
                MacType::I82580 => {
                    let compat = self.read_word(hw, sem, word::COMPAT).await?;
                    let regions = if compat & word::COMPATIBILITY_BIT_MASK != 0 {
                        4
                    } else {
                        1
                    };
                    for j in 0..regions {
                        self.validate_region(hw, sem, lan_func_offset(j)).await?;
                    }
                    Ok(())
                }
                MacType::I350 | MacType::I354 => {
                    for j in 0..4 {
                        self.validate_region(hw, sem, lan_func_offset(j)).await?;
                    }
                    Ok(())
                }
                _ => self.validate_region(hw, sem, 0).await,
            },
        }
    }

    /// The I210 variant's inner loop: `igb_validate_nvm_checksum()` with
    /// the read op swapped for the plain `EERD` read while the semaphore is
    /// already held.
    async fn validate_eerd_region<H: Hal>(&self, hw: &Hw<'_, H>, offset: u16) -> Result<(), Error> {
        let mut sum = 0u16;
        let mut w = [0u16; 1];
        for i in offset..=offset + word::CHECKSUM_REG {
            self.read_eerd(hw, i, &mut w).await?;
            sum = sum.wrapping_add(w[0]);
        }
        if sum != word::SUM {
            return Err(Error::NvmChecksum { sum, offset });
        }
        Ok(())
    }

    /// `igb_read_mac_addr()`: the address the hardware loaded into `RAR[0]`.
    #[must_use]
    pub fn read_mac_addr_rar0<H: Hal>(hw: &Hw<'_, H>) -> [u8; 6] {
        mac_from_rar(hw.read(ral(0)), hw.read(rah(0)).0)
    }

    /// `igb_check_alt_mac_addr()`: on 82575/82576, the alternate MAC
    /// address the NVM points to for this port, if there is one and it is
    /// not multicast. The caller programs it into `RAR[0]`. 82580 and newer
    /// leave this to the option ROM.
    pub async fn check_alt_mac_addr<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<Option<[u8; 6]>, Error> {
        if self.mac.at_least(MacType::I82580) {
            return Ok(None);
        }
        let ptr = self.read_word(hw, sem, word::ALT_MAC_ADDR_PTR).await?;
        if ptr == 0xFFFF || ptr == 0x0000 {
            return Ok(None);
        }
        let offset = ptr + alt_mac_offset(self.func);
        let mut addr = [0u8; 6];
        for i in 0..3 {
            let w = self.read_word(hw, sem, offset + i).await?;
            addr[2 * i as usize] = w as u8;
            addr[2 * i as usize + 1] = (w >> 8) as u8;
        }
        if addr[0] & 1 != 0 {
            // linux: hw_dbg("Ignoring Alternate Mac Address with MC bit set");
            return Ok(None);
        }
        Ok(Some(addr))
    }

    /// `igb_set_default_fc()`: the flow control mode word 0x0F (per port
    /// on I350) asks for.
    pub async fn default_fc<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<FcMode, Error> {
        let lan_offset = if self.mac == MacType::I350 {
            lan_func_offset(self.func)
        } else {
            0
        };
        let w = self
            .read_word(hw, sem, word::INIT_CONTROL2_REG + lan_offset)
            .await?;
        Ok(fc_from_word0f(w))
    }

    /// `igb_valid_led_default()` / `igb_valid_led_default_i210()`: word 4,
    /// or the family default when it is blank.
    pub async fn led_default<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        media: MediaType,
    ) -> Result<u16, Error> {
        let mut data = 0xFFFFu16;
        let mut w = [0xFFFFu16; 1];
        self.read(hw, sem, word::ID_LED_SETTINGS, &mut w).await?;
        if w[0] != 0xFFFF {
            data = w[0];
        }
        Ok(led_default_for(self.mac, media, data))
    }

    /// `igb_reset_mdicnfg_82580()`'s NVM word: `NVM_INIT_CONTROL3_PORT_A`
    /// of this port's region.
    pub async fn init_control3<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<u16, Error> {
        self.read_word(
            hw,
            sem,
            word::INIT_CONTROL3_PORT_A + lan_func_offset(self.func),
        )
        .await
    }

    /// Is the EEPROM marked present (`EECD.PRES`)? When not,
    /// `igb_reset_hw_82575()` runs the init script and
    /// `igb_get_cfg_done_82575()` the IGP3 PHY script.
    #[must_use]
    pub fn present<H: Hal>(hw: &Hw<'_, H>) -> bool {
        hw.read(EECD).is_set(Eecd::PRES)
    }
}

/// `E1000_ALT_MAC_ADDRESS_OFFSET_LANn`: three words per port.
#[inline]
#[must_use]
pub const fn alt_mac_offset(func: u8) -> u16 {
    3 * (func as u16 & 3)
}

/// The iNVM record format (`e1000_i210.h`).
pub mod invm {
    /// `INVM_DWORD_TO_RECORD_TYPE`.
    #[inline]
    #[must_use]
    pub const fn record_type(dword: u32) -> u8 {
        (dword & 0x7) as u8
    }
    /// `INVM_DWORD_TO_WORD_ADDRESS`.
    #[inline]
    #[must_use]
    pub const fn word_address(dword: u32) -> u8 {
        ((dword & 0x0000_FE00) >> 9) as u8
    }
    /// `INVM_DWORD_TO_WORD_DATA`.
    #[inline]
    #[must_use]
    pub const fn word_data(dword: u32) -> u16 {
        (dword >> 16) as u16
    }
    /// A word-autoload record for `address` holding `data` (the inverse,
    /// for models and tests).
    #[inline]
    #[must_use]
    pub const fn word_record(address: u8, data: u16) -> u32 {
        WORD_AUTOLOAD as u32 | ((address as u32 & 0x7F) << 9) | ((data as u32) << 16)
    }
    /// `E1000_INVM_UNINITIALIZED_STRUCTURE`.
    pub const UNINITIALIZED: u8 = 0x00;
    /// `E1000_INVM_WORD_AUTOLOAD_STRUCTURE`.
    pub const WORD_AUTOLOAD: u8 = 0x01;
    /// `E1000_INVM_CSR_AUTOLOAD_STRUCTURE`.
    pub const CSR_AUTOLOAD: u8 = 0x02;
    /// `E1000_INVM_PHY_REGISTER_AUTOLOAD_STRUCTURE`.
    pub const PHY_REGISTER_AUTOLOAD: u8 = 0x03;
    /// `E1000_INVM_RSA_KEY_SHA256_STRUCTURE`.
    pub const RSA_KEY_SHA256: u8 = 0x04;
    /// `E1000_INVM_INVALIDATED_STRUCTURE`.
    pub const INVALIDATED: u8 = 0x0F;
    /// `E1000_INVM_CSR_AUTOLOAD_DATA_SIZE_IN_DWORDS`.
    pub const CSR_AUTOLOAD_DATA_SIZE_IN_DWORDS: usize = 1;
    /// `E1000_INVM_RSA_KEY_SHA256_DATA_SIZE_IN_DWORDS`.
    pub const RSA_KEY_SHA256_DATA_SIZE_IN_DWORDS: usize = 8;
    /// `E1000_INVM_AUTOLOAD`: the PLL workaround's word.
    pub const AUTOLOAD_WORD: u8 = 0x0A;
    /// `E1000_INVM_DEFAULT_AL`.
    pub const DEFAULT_AL: u16 = 0x202F;
    /// `E1000_INVM_PLL_WO_VAL`.
    pub const PLL_WO_VAL: u16 = 0x0010;
}

/// `igb_validate_nvm_checksum()`'s sum over `words` (wrapping).
#[inline]
#[must_use]
pub fn checksum_of(words: &[u16]) -> u16 {
    words.iter().fold(0u16, |a, w| a.wrapping_add(*w))
}

/// The checksum word that completes `words_before_checksum` (the first
/// 0x3F words) to `NVM_SUM`.
#[inline]
#[must_use]
pub fn checksum_word(words_before_checksum: &[u16]) -> u16 {
    word::SUM.wrapping_sub(checksum_of(words_before_checksum))
}

/// `igb_read_mac_addr()`: `RAL`/`RAH` to bytes.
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

/// `igb_set_default_fc()`'s decode of init control word 2.
#[inline]
#[must_use]
pub const fn fc_from_word0f(w: u16) -> FcMode {
    let pause = w & word::WORD0F_PAUSE_MASK;
    if pause == 0 {
        FcMode::None
    } else if pause == word::WORD0F_ASM_DIR {
        FcMode::TxPause
    } else {
        FcMode::Full
    }
}

/// `igb_valid_led_default*()`: `word` from the NVM, or the default for
/// the MAC and medium when it is `0x0000`/`0xFFFF`.
#[inline]
#[must_use]
pub const fn led_default_for(mac: MacType, media: MediaType, word: u16) -> u16 {
    if word != 0 && word != 0xFFFF {
        return word;
    }
    match (mac, media) {
        (MacType::I210 | MacType::I211, MediaType::InternalSerdes) => led::DEFAULT_I210_SERDES,
        (MacType::I210 | MacType::I211, _) => led::DEFAULT_I210,
        (_, MediaType::InternalSerdes) => led::DEFAULT_82575_SERDES,
        _ => led::DEFAULT,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn geometry_and_words() {
        // QEMU's 82576: SIZE_EX = 2 -> 256 words, EEPROM present.
        let eecd = Eecd(0).with(Eecd::SIZE_EX, 2).with(Eecd::PRES, 1);
        let n = Nvm::probe(eecd, MacType::I82576, 0);
        assert_eq!((n.kind, n.word_size), (NvmKind::EepromSpi, 256));
        assert!(n.check_bounds(0x3F, 1).is_ok());
        assert!(n.check_bounds(256, 1).is_err());
        assert!(n.check_bounds(0, 0).is_err());
        assert_eq!(
            word_size_from_eecd(Eecd(0).with(Eecd::SIZE_EX, 15)),
            1 << 15
        );
        let i210 = Nvm::probe(Eecd(0).with(Eecd::FLASH_DETECTED_I210, 1), MacType::I210, 0);
        assert_eq!(i210.kind, NvmKind::FlashHw);
        assert_eq!(Nvm::probe(Eecd(0), MacType::I211, 0).kind, NvmKind::Invm);
        assert_eq!(lan_func_offset(0), 0);
        assert_eq!(lan_func_offset(1), 0x80);
        assert_eq!(lan_func_offset(3), 0x100);
        assert_eq!(alt_mac_offset(2), 6);
        assert_eq!(fc_from_word0f(0x70C3), FcMode::Full);
        assert_eq!(fc_from_word0f(0x2000), FcMode::TxPause);
        assert_eq!(fc_from_word0f(0x0FFF), FcMode::None);
        assert_eq!(led::DEFAULT, 0x8911);
        assert_eq!(led::DEFAULT_82575_SERDES, 0x1118);
        assert_eq!(led::DEFAULT_I210, 0x0819);
        assert_eq!(
            led_default_for(MacType::I82576, MediaType::Copper, 0xFFFF),
            led::DEFAULT
        );
        assert_eq!(
            led_default_for(MacType::I82576, MediaType::Copper, 0x1234),
            0x1234
        );
        assert_eq!(
            led_default_for(MacType::I210, MediaType::InternalSerdes, 0),
            led::DEFAULT_I210_SERDES
        );
        assert_eq!(mac_from_rar(0x0403_0201, 0x8000_0605), [1, 2, 3, 4, 5, 6]);
        let r = invm::word_record(0x0A, 0x202F);
        assert_eq!(invm::record_type(r), invm::WORD_AUTOLOAD);
        assert_eq!(invm::word_address(r), 0x0A);
        assert_eq!(invm::word_data(r), 0x202F);
    }

    proptest! {
        #[test]
        fn checksum_word_completes(words in proptest::collection::vec(any::<u16>(), 63)) {
            let c = checksum_word(&words);
            let mut all = words.clone();
            all.push(c);
            prop_assert_eq!(checksum_of(&all), word::SUM);
        }

        #[test]
        fn invm_record_roundtrip(addr in 0u8..128, data: u16) {
            let r = invm::word_record(addr, data);
            prop_assert_eq!(invm::word_address(r), addr);
            prop_assert_eq!(invm::word_data(r), data);
        }
    }
}
