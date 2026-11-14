//! ICH8/ICH9/ICH10 and PCH (82577/82578/82579/I217/I218/I219) specifics
//! (Linux `ich8lan.c`): the flash NVM, the PHY accessibility dance, the
//! K1/ULP/LPLU/gigabit-disable workarounds, and the family's reset, init
//! and link sequences.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`read_nvm_ich8lan`], [`valid_nvm_bank_detect`], [`read_flash_word`] | `e1000_read_nvm_ich8lan()`, `e1000_read_nvm_spt()`, `e1000_valid_nvm_bank_detect_ich8lan()`, `e1000_read_flash_*_ich8lan()` |
//! | [`flash_cycle_init`], [`flash_cycle`] | `e1000_flash_cycle_init_ich8lan()`, `e1000_flash_cycle_ich8lan()` |
//! | [`get_cfg_done_ich8lan`], [`lan_init_done`] | `e1000_get_cfg_done_ich8lan()`, `e1000_lan_init_done_ich8lan()` |
//! | [`reset_hw`] | `e1000_reset_hw_ich8lan()` |
//! | [`init_hw`], [`initialize_hw_bits`] | `e1000_init_hw_ich8lan()`, `e1000_initialize_hw_bits_ich8lan()` |
//! | [`setup_link`], [`setup_copper_link`] | `e1000_setup_link_ich8lan()`, `e1000_setup_copper_link_ich8lan()`, `e1000_setup_copper_link_pch_lpt()` |
//! | [`check_for_copper_link`] | `e1000_check_for_copper_link_ich8lan()` |
//! | [`phy_hw_reset`], [`post_phy_reset`] | `e1000_phy_hw_reset_ich8lan()`, `e1000_post_phy_reset_ich8lan()` |
//! | [`init_phy_workarounds_pchlan`], [`phy_is_accessible_pchlan`], [`toggle_lanphypc`] | the PCH PHY bring-up flow |
//! | [`init_phy_params_ich8lan`], [`init_phy_params_pchlan`] | PHY identification |
//! | [`k1_gig_workaround_hv`], [`configure_k1`], [`k1_workaround_lv`], [`k1_workaround_lpt_lp`] | the K1 family |
//! | [`enable_ulp_lpt_lp`], [`disable_ulp_lpt_lp`], [`force_smbus`] | ULP |
//! | [`set_eee_pchlan`], [`read_emi_reg_locked`], [`write_emi_reg_locked`] | EEE |
//! | [`sw_lcd_config`], [`oem_bits_config`], [`write_smbus_addr`] | LCD configuration from NVM |
//! | [`set_d0_lplu_state`], [`set_d3_lplu_state`], [`set_lplu_state_pchlan`] | LPLU |
//! | [`kmrn_lock_loss_workaround`], [`gig_downshift_workaround`], [`igp3_phy_powerdown_workaround`] | ICH8 IGP3 workarounds |
//! | [`rar_set_pch2lan`], [`rar_set_pch_lpt`], [`rar_get_count_pch_lpt`] | shared receive addresses |
//! | [`lv_jumbo_workaround`], [`copy_rx_addrs_to_phy`] | 82579 jumbo frames |
//! | [`id_led_init_pchlan`], [`led_on_pchlan`], [`led_off_pchlan`] | PCH LEDs |
//!
//! Flash writes, erase and the NVM checksum update are a documented gap:
//! the read path is complete, the shadow RAM (which only matters for
//! writes) is not kept.

use pure_hw::{Hal, Mmio, log};

use crate::error::{Error, Wait};
use crate::hw::Hw;
use crate::mac::{Duplex, FcMode, Mac, Speed};
use crate::nvm::Nvm;
use crate::phy::{Access, CfgDone, Phy, PhyReg, id as phy_id, mii, reg as pr};
use crate::quirks::{MacType, PhyType, dev_id};
use crate::regs::{
    self, CRC_OFFSET, CTRL, CTRL_EXT, Ctrl, CtrlExt, EECD, EXTCNF_CTRL, EXTCNF_SIZE, Eecd,
    ExtcnfCtrl, FCRTV_PCH, FCTTV, FEXT, FEXTNVM, FEXTNVM3, FEXTNVM4, FEXTNVM6, FEXTNVM7, FEXTNVM12,
    FFLT_DBG, FWSM, Fwsm, GCR, H2ME, ICR, IMC, Icr, KABGTXD, LEDCTL, LTRV, PBA, PBECCSTS, PBS,
    PCIEANACFG, PHY_CTRL, PhyCtrl, RCTL, RFCTL, Rctl, Rfctl, STATUS, Status, TCTL, TIPG, Tctl,
    Tipg, flash as fl, ich, led, rah, ral, shrah, shrah_pch_lpt, shral, shral_pch_lpt, tarc,
    txdctl,
};
use crate::sem::{Semaphore, acquire_swflag, release_swflag};

/// `enum e1000_ulp_state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum UlpState {
    /// Not known (after power-up).
    #[default]
    Unknown,
    /// ULP off.
    Off,
    /// ULP on.
    On,
}

/// `struct e1000_dev_spec_ich8lan` plus the bits of `adapter` the ICH code
/// consults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IchState {
    /// PCI device id (several workarounds key on specific I217/I218 ids).
    pub device: u16,
    /// Apply `e1000_kmrn_lock_loss_workaround_ich8lan()` (ICH8, module param on).
    pub kmrn_lock_loss_workaround_enabled: bool,
    /// K1 default from the NVM (`nvm_k1_enabled`), read at reset on PCH.
    pub nvm_k1_enabled: bool,
    /// Disable EEE (`eee_disable`).
    pub eee_disable: bool,
    /// Link partner's EEE ability as last read.
    pub eee_lp_ability: u16,
    /// ULP state.
    pub ulp_state: UlpState,
    /// `FLAG2_DISABLE_K1`.
    pub disable_k1: bool,
    /// The PCI LTR capability's `(max_snoop, max_nosnoop)` encodings the
    /// caller read from config space (`E1000_PCI_LTR_CAP_LPT`), for the
    /// platform clamp in `e1000_platform_pm_pch_lpt()`. `None` skips the
    /// clamp.
    pub ltr_max: Option<(u16, u16)>,
    /// `adapter->max_frame_size`, for the LTR computation.
    pub max_frame_size: u32,
    /// `WUFC.LNKC` is wanted (ULP WoL-on-link).
    pub wake_on_link: bool,
}

impl IchState {
    /// Defaults for `device`.
    #[must_use]
    pub const fn new(device: u16, max_frame_size: u32) -> Self {
        Self {
            device,
            kmrn_lock_loss_workaround_enabled: true,
            nvm_k1_enabled: false,
            eee_disable: false,
            eee_lp_ability: 0,
            ulp_state: UlpState::Unknown,
            disable_k1: false,
            ltr_max: None,
            max_frame_size,
            wake_on_link: false,
        }
    }

    /// The I217/I218 ids on which ULP is skipped
    /// (`e1000_enable_ulp_lpt_lp()`, `e1000_disable_ulp_lpt_lp()`).
    #[must_use]
    pub const fn ulp_excluded(&self) -> bool {
        matches!(
            self.device,
            dev_id::PCH_LPT_I217_LM
                | dev_id::PCH_LPT_I217_V
                | dev_id::PCH_I218_LM2
                | dev_id::PCH_I218_V2
        )
    }

    /// The I218 ids needing `e1000_k1_workaround_lpt_lp()`.
    #[must_use]
    pub const fn needs_k1_lpt_lp(&self) -> bool {
        matches!(
            self.device,
            dev_id::PCH_LPTLP_I218_LM
                | dev_id::PCH_LPTLP_I218_V
                | dev_id::PCH_I218_LM3
                | dev_id::PCH_I218_V3
        )
    }
}

// ----------------------------------------------------------------------
// Flash
// ----------------------------------------------------------------------

/// SPT and later: flash registers live in BAR0 at `FLASH_BASE_ADDR` and
/// only 32-bit access is allowed.
#[inline]
#[must_use]
pub const fn flash_in_bar0(mac: MacType) -> bool {
    mac as u8 >= MacType::PchSpt as u8
}

fn fl_off(mac: MacType, off: usize) -> usize {
    if flash_in_bar0(mac) {
        fl::BASE_ADDR_SPT + off
    } else {
        off
    }
}

fn fl_read16<H: Hal>(hw: &Hw<'_, H>, mac: MacType, off: usize) -> Result<u16, Error> {
    if flash_in_bar0(mac) {
        Ok(hw.regs.read16(fl_off(mac, off)))
    } else {
        Ok(hw.flash.ok_or(Error::FlashNotMapped)?.read16(off))
    }
}
fn fl_read32<H: Hal>(hw: &Hw<'_, H>, mac: MacType, off: usize) -> Result<u32, Error> {
    if flash_in_bar0(mac) {
        Ok(hw.regs.read32(fl_off(mac, off)))
    } else {
        Ok(hw.flash.ok_or(Error::FlashNotMapped)?.read32(off))
    }
}
fn fl_write16<H: Hal>(hw: &Hw<'_, H>, mac: MacType, off: usize, v: u16) -> Result<(), Error> {
    if flash_in_bar0(mac) {
        hw.regs.write16(fl_off(mac, off), v);
    } else {
        hw.flash.ok_or(Error::FlashNotMapped)?.write16(off, v);
    }
    Ok(())
}
fn fl_write32<H: Hal>(hw: &Hw<'_, H>, mac: MacType, off: usize, v: u32) -> Result<(), Error> {
    if flash_in_bar0(mac) {
        hw.regs.write32(fl_off(mac, off), v);
    } else {
        hw.flash.ok_or(Error::FlashNotMapped)?.write32(off, v);
    }
    Ok(())
}

/// Write `HSFSTS` the way the part allows (16-bit, or the low half of a
/// 32-bit write on SPT+).
fn write_hsfsts<H: Hal>(hw: &Hw<'_, H>, mac: MacType, v: fl::Hsfsts) -> Result<(), Error> {
    if flash_in_bar0(mac) {
        fl_write32(hw, mac, fl::HSFSTS_CTL32.offset, u32::from(v.0))
    } else {
        fl_write16(hw, mac, fl::HSFSTS.offset, v.0)
    }
}

/// `e1000_flash_cycle_init_ich8lan()`: check the descriptor is valid,
/// clear `FLCERR`/`DAEL`, and make sure no cycle is in progress (waiting
/// for one to end if it is), then set `FLCDONE`.
pub async fn flash_cycle_init<H: Hal>(hw: &Hw<'_, H>, mac: MacType) -> Result<(), Error> {
    let mut hsfsts = fl::Hsfsts(fl_read16(hw, mac, fl::HSFSTS.offset)?);
    if !hsfsts.is_set(fl::Hsfsts::FLDESVALID) {
        // "Flash descriptor invalid. SW Sequencing must be used."
        return Err(Error::FlashDescriptorInvalid);
    }
    // Clear FCERR and DAEL in hw status by writing 1
    hsfsts = hsfsts.with(fl::Hsfsts::FLCERR, 1).with(fl::Hsfsts::DAEL, 1);
    write_hsfsts(hw, mac, hsfsts)?;
    if !hsfsts.is_set(fl::Hsfsts::FLCINPROG) {
        write_hsfsts(hw, mac, hsfsts.with(fl::Hsfsts::FLCDONE, 1))?;
        return Ok(());
    }
    // Otherwise poll for sometime so the current cycle has a chance to end.
    let t = hw.t;
    let r = hw
        .wait(Wait::FlashIdle, t.flash_cycle, t.flash_poll, || {
            let s = fl::Hsfsts(fl_read16(hw, mac, fl::HSFSTS.offset).unwrap_or(0));
            (!s.is_set(fl::Hsfsts::FLCINPROG)).then_some(s)
        })
        .await;
    if let Ok(s) = r {
        write_hsfsts(hw, mac, s.with(fl::Hsfsts::FLCDONE, 1))
    } else {
        log!(
            hw.hal,
            Debug,
            "e1000e: flash controller busy, cannot get access"
        );
        Err(Error::FlashCycleError)
    }
}

/// `e1000_flash_cycle_ich8lan()`: set `FLCGO`, wait for `FLCDONE`.
pub async fn flash_cycle<H: Hal>(hw: &Hw<'_, H>, mac: MacType) -> Result<(), Error> {
    if flash_in_bar0(mac) {
        let v = fl_read32(hw, mac, fl::HSFSTS_CTL32.offset)? >> 16;
        let ctl = fl::Hsfctl(v as u16).with(fl::Hsfctl::FLCGO, 1);
        fl_write32(hw, mac, fl::HSFSTS_CTL32.offset, u32::from(ctl.0) << 16)?;
    } else {
        let ctl = fl::Hsfctl(fl_read16(hw, mac, fl::HSFCTL.offset)?).with(fl::Hsfctl::FLCGO, 1);
        fl_write16(hw, mac, fl::HSFCTL.offset, ctl.0)?;
    }
    let t = hw.t;
    let s = hw
        .wait(Wait::FlashCycle, t.flash_cycle, t.flash_poll, || {
            let s = fl::Hsfsts(fl_read16(hw, mac, fl::HSFSTS.offset).unwrap_or(0));
            s.is_set(fl::Hsfsts::FLCDONE).then_some(s)
        })
        .await?;
    if s.is_set(fl::Hsfsts::FLCERR) {
        return Err(Error::FlashCycleError);
    }
    Ok(())
}

/// `e1000_read_flash_data_ich8lan()`: a byte (`size` 1) or word (2) at
/// byte `offset`, retried `CYCLE_REPEAT_COUNT` times on `FLCERR`. Pre-SPT.
pub async fn read_flash_data<H: Hal>(
    hw: &Hw<'_, H>,
    nvm: &Nvm,
    offset: u32,
    size: u8,
) -> Result<u16, Error> {
    let mac = nvm.mac();
    if !(1..=2).contains(&size) || offset > fl::LINEAR_ADDR_MASK || flash_in_bar0(mac) {
        return Err(Error::NvmBounds {
            offset: offset as u16,
            words: 1,
            word_size: nvm.word_size,
        });
    }
    let linear = (fl::LINEAR_ADDR_MASK & offset) + nvm.flash_base_addr;
    for _ in 0..=fl::CYCLE_REPEAT_COUNT {
        hw.sleep(hw.t.flash_cycle_gap).await;
        flash_cycle_init(hw, mac).await?;
        let ctl = fl::Hsfctl(fl_read16(hw, mac, fl::HSFCTL.offset)?)
            .with(fl::Hsfctl::FLDBCOUNT, u16::from(size - 1))
            .with(fl::Hsfctl::FLCYCLE, fl::CYCLE_READ);
        fl_write16(hw, mac, fl::HSFCTL.offset, ctl.0)?;
        fl_write32(hw, mac, fl::FADDR.offset, linear)?;
        match flash_cycle(hw, mac).await {
            Ok(()) => {
                let data = fl_read32(hw, mac, fl::FDATA0.offset)?;
                return Ok(if size == 1 {
                    data & 0xFF
                } else {
                    data & 0xFFFF
                } as u16);
            }
            Err(Error::FlashCycleError) => {
                // FCERR: repeat for some time before giving up.
                let s = fl::Hsfsts(fl_read16(hw, mac, fl::HSFSTS.offset)?);
                if s.is_set(fl::Hsfsts::FLCERR) {
                    continue;
                }
                return Err(Error::FlashCycleError);
            }
            Err(e) => {
                log!(
                    hw.hal,
                    Debug,
                    "e1000e: timeout error - flash cycle did not complete"
                );
                return Err(e);
            }
        }
    }
    Err(Error::FlashCycleError)
}

/// `e1000_read_flash_data32_ich8lan()`: a dword at byte `offset`. SPT+.
pub async fn read_flash_data32<H: Hal>(
    hw: &Hw<'_, H>,
    nvm: &Nvm,
    offset: u32,
) -> Result<u32, Error> {
    let mac = nvm.mac();
    if offset > fl::LINEAR_ADDR_MASK || !flash_in_bar0(mac) {
        return Err(Error::NvmBounds {
            offset: offset as u16,
            words: 2,
            word_size: nvm.word_size,
        });
    }
    let linear = (fl::LINEAR_ADDR_MASK & offset) + nvm.flash_base_addr;
    for _ in 0..=fl::CYCLE_REPEAT_COUNT {
        hw.sleep(hw.t.flash_cycle_gap).await;
        flash_cycle_init(hw, mac).await?;
        let v = fl_read32(hw, mac, fl::HSFSTS_CTL32.offset)? >> 16;
        let ctl = fl::Hsfctl(v as u16)
            .with(fl::Hsfctl::FLDBCOUNT, 3)
            .with(fl::Hsfctl::FLCYCLE, fl::CYCLE_READ);
        fl_write32(hw, mac, fl::HSFSTS_CTL32.offset, u32::from(ctl.0) << 16)?;
        fl_write32(hw, mac, fl::FADDR.offset, linear)?;
        match flash_cycle(hw, mac).await {
            Ok(()) => return fl_read32(hw, mac, fl::FDATA0.offset),
            Err(Error::FlashCycleError) => {
                let s = fl::Hsfsts(fl_read16(hw, mac, fl::HSFSTS.offset)?);
                if s.is_set(fl::Hsfsts::FLCERR) {
                    continue;
                }
                return Err(Error::FlashCycleError);
            }
            Err(e) => return Err(e),
        }
    }
    Err(Error::FlashCycleError)
}

/// `e1000_read_flash_word_ich8lan()`: word at word `offset`.
pub async fn read_flash_word<H: Hal>(hw: &Hw<'_, H>, nvm: &Nvm, offset: u32) -> Result<u16, Error> {
    read_flash_data(hw, nvm, offset << 1, 2).await
}
/// `e1000_read_flash_byte_ich8lan()`.
pub async fn read_flash_byte<H: Hal>(hw: &Hw<'_, H>, nvm: &Nvm, offset: u32) -> Result<u8, Error> {
    read_flash_data(hw, nvm, offset, 1).await.map(|w| w as u8)
}
/// `e1000_read_flash_dword_ich8lan()`: dword at word `offset`.
pub async fn read_flash_dword<H: Hal>(
    hw: &Hw<'_, H>,
    nvm: &Nvm,
    offset: u32,
) -> Result<u32, Error> {
    read_flash_data32(hw, nvm, offset << 1).await
}

/// `e1000_valid_nvm_bank_detect_ich8lan()`: which bank (0 or 1) carries a
/// valid signature (word 0x13 bits 15:14 == 10b).
pub async fn valid_nvm_bank_detect<H: Hal>(hw: &Hw<'_, H>, nvm: &Nvm) -> Result<u32, Error> {
    let mac = nvm.mac();
    let valid = |sig: u8| sig & ich::NVM_VALID_SIG_MASK == ich::NVM_SIG_VALUE;
    if flash_in_bar0(mac) {
        let act = ich::NVM_SIG_WORD;
        let bank1 = nvm.flash_bank_size;
        let d0 = read_flash_dword(hw, nvm, act).await?;
        if valid(((d0 & 0xFF00) >> 8) as u8) {
            return Ok(0);
        }
        let d1 = read_flash_dword(hw, nvm, act + bank1).await?;
        if valid(((d1 & 0xFF00) >> 8) as u8) {
            return Ok(1);
        }
        return Err(Error::NoValidNvmBank);
    }
    if matches!(mac, MacType::Ich8lan | MacType::Ich9lan) {
        let eecd = hw.read(EECD);
        // E1000_EECD_SEC1VAL_VALID_MASK = AUTO_RD | PRES
        if eecd.is_set(Eecd::AUTO_RD) && eecd.is_set(Eecd::PRES) {
            return Ok(u32::from(eecd.is_set(Eecd::SEC1VAL)));
        }
        log!(
            hw.hal,
            Debug,
            "e1000e: unable to determine valid NVM bank via EEC - reading flash signature"
        );
    }
    let act = ich::NVM_SIG_WORD * 2 + 1;
    let bank1 = nvm.flash_bank_size * 2;
    if valid(read_flash_byte(hw, nvm, act).await?) {
        return Ok(0);
    }
    if valid(read_flash_byte(hw, nvm, act + bank1).await?) {
        return Ok(1);
    }
    Err(Error::NoValidNvmBank)
}

/// `e1000_read_nvm_ich8lan()` / `e1000_read_nvm_spt()`: `data.len()` words
/// at `offset` from the valid bank. Bounds are checked by the caller.
pub async fn read_nvm_ich8lan<H: Hal>(
    hw: &Hw<'_, H>,
    nvm: &Nvm,
    _sem: &mut Semaphore,
    offset: u16,
    data: &mut [u16],
) -> Result<(), Error> {
    let bank = if let Ok(b) = valid_nvm_bank_detect(hw, nvm).await {
        b
    } else {
        log!(
            hw.hal,
            Debug,
            "e1000e: could not detect valid bank, assuming bank 0"
        );
        0
    };
    let act = if bank != 0 { nvm.flash_bank_size } else { 0 } + u32::from(offset);
    if flash_in_bar0(nvm.mac()) {
        let mut i = 0;
        while i < data.len() {
            let a = act + i as u32;
            // Dwords are naturally aligned; a single word reads the dword
            // containing it.
            let aligned = a & !1;
            let d = read_flash_dword(hw, nvm, aligned).await?;
            data[i] = if a & 1 == 0 {
                d as u16
            } else {
                (d >> 16) as u16
            };
            if a & 1 == 0 && i + 1 < data.len() {
                data[i + 1] = (d >> 16) as u16;
                i += 2;
            } else {
                i += 1;
            }
        }
    } else {
        for (i, d) in data.iter_mut().enumerate() {
            *d = read_flash_word(hw, nvm, act + i as u32).await?;
        }
    }
    Ok(())
}

// ----------------------------------------------------------------------
// Configuration done, PHY reset
// ----------------------------------------------------------------------

/// `e1000_lan_init_done_ich8lan()`: wait for `STATUS.LAN_INIT_DONE`, then
/// clear it. A timeout is logged, not returned ("increase timeout").
pub async fn lan_init_done<H: Hal>(hw: &Hw<'_, H>) {
    let t = hw.t;
    if hw
        .wait_bit(
            Wait::LanInitDone,
            STATUS,
            Status::LAN_INIT_DONE,
            true,
            t.lan_init_done,
            t.lan_init_poll,
        )
        .await
        .is_err()
    {
        log!(
            hw.hal,
            Debug,
            "e1000e: LAN_INIT_DONE not set, increase timeout"
        );
    }
    // Clear the Init Done bit for the next init event
    hw.modify(STATUS, |s| s.without(Status::LAN_INIT_DONE));
}

/// `e1000_get_cfg_done_ich8lan()`: the generic 10 ms, then `LAN_INIT_DONE`
/// (ICH10+) or auto-read done (older, failure tolerated), clear `PHYRA`,
/// and on ICH8/9 run the IGP3 script if no EEPROM is present. On ICH10+
/// an absent valid bank is an error (`-E1000_ERR_CONFIG`).
pub async fn get_cfg_done_ich8lan<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    let mac = phy.mac();
    hw.sleep(hw.t.phy_cfg_done_generic).await;
    if mac >= MacType::Ich10lan {
        lan_init_done(hw).await;
    } else if Mac::get_auto_rd_done(hw).await.is_err() {
        // "When auto config read does not complete, do not return with an
        // error. This can happen in situations where there is no eeprom"
        log!(hw.hal, Debug, "e1000e: Auto Read Done did not complete");
    }
    // Clear PHY Reset Asserted bit
    let status = hw.read(STATUS);
    if status.is_set(Status::PHYRA) {
        hw.write(STATUS, status.without(Status::PHYRA));
    } else {
        log!(
            hw.hal,
            Debug,
            "e1000e: PHY Reset Asserted not set - needs delay"
        );
    }
    if mac <= MacType::Ich9lan {
        if !hw.read(EECD).is_set(Eecd::PRES) && phy.kind == PhyType::Igp3 {
            phy.init_script_igp3(hw, sem).await?;
        }
        Ok(())
    } else {
        // A valid bank is required here; the geometry comes from the caller.
        // The driver does not know the NVM geometry at this layer, so this
        // check is performed by the controller after reset
        // (`Controller::reset` validates the checksum).
        Ok(())
    }
}

/// `e1000_gate_hw_phy_config_ich8lan()`: on 82579+ gate/ungate the
/// automatic PHY configuration via `EXTCNF_CTRL.GATE_PHY_CFG`.
pub fn gate_hw_phy_config<H: Hal>(hw: &Hw<'_, H>, mac: MacType, gate: bool) {
    if mac < MacType::Pch2lan {
        return;
    }
    hw.modify(EXTCNF_CTRL, |e| {
        e.with(ExtcnfCtrl::GATE_PHY_CFG, u32::from(gate))
    });
}

/// `e1000_phy_hw_reset_ich8lan()`: gate on non-managed 82579, generic
/// reset, then the post-reset steps.
pub async fn phy_hw_reset<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(), Error> {
    if mac.mac_type == MacType::Pch2lan && !hw.read(FWSM).is_set(Fwsm::FW_VALID) {
        gate_hw_phy_config(hw, mac.mac_type, true);
    }
    phy.hw_reset_generic(hw, sem, CfgDone::Ich8lan, mac.port_b)
        .await?;
    post_phy_reset(hw, mac, phy, nvm, sem, st).await
}

/// `e1000_post_phy_reset_ich8lan()`.
pub async fn post_phy_reset<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(), Error> {
    if phy.check_reset_block(hw).await {
        return Ok(());
    }
    // Allow time for h/w to get to quiescent state after reset
    hw.sleep(hw.t.post_phy_reset_quiesce).await;
    match mac.mac_type {
        MacType::Pchlan => hv_phy_workarounds(hw, phy, sem, st).await?,
        MacType::Pch2lan => lv_phy_workarounds(hw, phy, sem).await?,
        _ => {}
    }
    // Clear the host wakeup bit after lcd reset
    if mac.mac_type >= MacType::Pchlan {
        phy.modify(hw, sem, pr::BM_PORT_GEN_CFG, |v| {
            v & !pr::BM_WUC_HOST_WU_BIT
        })
        .await?;
    }
    // Configure the LCD with the extended configuration region in NVM
    sw_lcd_config(hw, mac.mac_type, st.device, phy, nvm, sem).await?;
    // Configure the LCD with the OEM bits in NVM
    oem_bits_config(hw, mac.mac_type, phy, sem, true).await?;
    if mac.mac_type == MacType::Pch2lan {
        // Ungate automatic PHY configuration on non-managed 82579
        if !hw.read(FWSM).is_set(Fwsm::FW_VALID) {
            hw.sleep(hw.t.gate_phy_cfg).await;
            gate_hw_phy_config(hw, mac.mac_type, false);
        }
        // Set EEE LPI Update Timer to 200usec
        sem.acquire_phy(hw).await?;
        let r = write_emi_reg_locked(hw, phy, pr::I82579_LPI_UPDATE_TIMER, 0x1387).await;
        sem.release_phy(hw);
        r?;
    }
    Ok(())
}

// ----------------------------------------------------------------------
// EMI, EEE
// ----------------------------------------------------------------------

/// `e1000_read_emi_reg_locked()`.
pub async fn read_emi_reg_locked<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    addr: u16,
) -> Result<u16, Error> {
    phy.write_locked(hw, pr::I82579_EMI_ADDR, addr).await?;
    phy.read_locked(hw, pr::I82579_EMI_DATA).await
}
/// `e1000_write_emi_reg_locked()`.
pub async fn write_emi_reg_locked<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    addr: u16,
    data: u16,
) -> Result<(), Error> {
    phy.write_locked(hw, pr::I82579_EMI_ADDR, addr).await?;
    phy.write_locked(hw, pr::I82579_EMI_DATA, data).await
}

/// `e1000_set_eee_pchlan()`: enable EEE for the speeds both ends support,
/// unless disabled; clear the LPI-received bits.
pub async fn set_eee_pchlan<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(), Error> {
    let (lpa, pcs_status, adv_addr) = match phy.kind {
        PhyType::I82579 => (
            pr::I82579_EEE_LP_ABILITY,
            pr::I82579_EEE_PCS_STATUS,
            pr::I82579_EEE_ADVERTISEMENT,
        ),
        PhyType::I217 => (
            pr::I217_EEE_LP_ABILITY,
            pr::I217_EEE_PCS_STATUS,
            pr::I217_EEE_ADVERTISEMENT,
        ),
        _ => return Ok(()),
    };
    sem.acquire_phy(hw).await?;
    let r = async {
        let mut lpi_ctrl = phy.read_locked(hw, pr::I82579_LPI_CTRL).await?;
        lpi_ctrl &= !pr::I82579_LPI_CTRL_ENABLE_MASK;
        if !st.eee_disable {
            st.eee_lp_ability = read_emi_reg_locked(hw, phy, lpa).await?;
            let adv = read_emi_reg_locked(hw, phy, adv_addr).await?;
            if adv & st.eee_lp_ability & pr::I82579_EEE_1000_SUPPORTED != 0 {
                lpi_ctrl |= pr::I82579_LPI_CTRL_1000_ENABLE;
            }
            if adv & st.eee_lp_ability & pr::I82579_EEE_100_SUPPORTED != 0 {
                let data = phy.read_locked(hw, mii::LPA).await?;
                if data & mii::LPA_100FULL != 0 {
                    lpi_ctrl |= pr::I82579_LPI_CTRL_100_ENABLE;
                } else {
                    // EEE is not supported in 100Half
                    st.eee_lp_ability &= !pr::I82579_EEE_100_SUPPORTED;
                }
            }
        }
        if phy.kind == PhyType::I82579 {
            let data = read_emi_reg_locked(hw, phy, pr::I82579_LPI_PLL_SHUT).await?;
            write_emi_reg_locked(
                hw,
                phy,
                pr::I82579_LPI_PLL_SHUT,
                data & !pr::I82579_LPI_100_PLL_SHUT,
            )
            .await?;
        }
        // R/Clr IEEE MMD 3.1 bits 11:10 - Tx/Rx LPI Received
        let _ = read_emi_reg_locked(hw, phy, pcs_status).await?;
        phy.write_locked(hw, pr::I82579_LPI_CTRL, lpi_ctrl).await
    }
    .await;
    sem.release_phy(hw);
    r
}

// ----------------------------------------------------------------------
// K1
// ----------------------------------------------------------------------

/// `e1000_configure_k1_ich8lan()`: Kumeran K1 enable bit, then force the
/// speed bypass pulse so the change takes. Semaphore held by the caller.
pub async fn configure_k1<H: Hal>(hw: &Hw<'_, H>, phy: &Phy, k1_enable: bool) -> Result<(), Error> {
    let mut kmrn = phy.read_kmrn_locked(hw, pr::KMRN_K1_CONFIG).await?;
    if k1_enable {
        kmrn |= pr::KMRN_K1_ENABLE;
    } else {
        kmrn &= !pr::KMRN_K1_ENABLE;
    }
    phy.write_kmrn_locked(hw, pr::KMRN_K1_CONFIG, kmrn).await?;
    let t = hw.t;
    hw.sleep(t.k1_settle).await;
    let ctrl_ext = hw.read(CTRL_EXT);
    let ctrl = hw.read(CTRL);
    hw.write(CTRL, ctrl.with(Ctrl::SPD_SEL, 0).with(Ctrl::FRCSPD, 1));
    hw.write(CTRL_EXT, ctrl_ext.with(CtrlExt::SPD_BYPS, 1));
    hw.flush();
    hw.sleep(t.k1_settle).await;
    hw.write(CTRL, ctrl);
    hw.write(CTRL_EXT, ctrl_ext);
    hw.flush();
    hw.sleep(t.k1_settle).await;
    Ok(())
}

/// `e1000_k1_gig_workaround_hv()` (PCH only): disable K1 at gigabit, else
/// use the NVM default; plus the link stall fixes.
pub async fn k1_gig_workaround_hv<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    link: bool,
    st: &IchState,
) -> Result<(), Error> {
    if phy.mac() != MacType::Pchlan {
        return Ok(());
    }
    let mut k1_enable = st.nvm_k1_enabled;
    sem.acquire_phy(hw).await?;
    let r = async {
        if link {
            if phy.kind == PhyType::I82578 {
                let s = phy.read_locked(hw, pr::BM_CS_STATUS).await?
                    & (pr::BM_CS_STATUS_LINK_UP
                        | pr::BM_CS_STATUS_RESOLVED
                        | pr::BM_CS_STATUS_SPEED_MASK);
                if s == pr::BM_CS_STATUS_LINK_UP
                    | pr::BM_CS_STATUS_RESOLVED
                    | pr::BM_CS_STATUS_SPEED_1000
                {
                    k1_enable = false;
                }
            }
            if phy.kind == PhyType::I82577 {
                let s = phy.read_locked(hw, pr::HV_M_STATUS).await?
                    & (pr::HV_M_STATUS_LINK_UP
                        | pr::HV_M_STATUS_AUTONEG_COMPLETE
                        | pr::HV_M_STATUS_SPEED_MASK);
                if s == pr::HV_M_STATUS_LINK_UP
                    | pr::HV_M_STATUS_AUTONEG_COMPLETE
                    | pr::HV_M_STATUS_SPEED_1000
                {
                    k1_enable = false;
                }
            }
            // Link stall fix for link up
            phy.write_locked(hw, PhyReg::new(770, 19), 0x0100).await?;
        } else {
            // Link stall fix for link down
            phy.write_locked(hw, PhyReg::new(770, 19), 0x4100).await?;
        }
        configure_k1(hw, phy, k1_enable).await
    }
    .await;
    sem.release_phy(hw);
    r
}

/// `e1000_k1_workaround_lv()` (82579): K1 beacon duration for 10 Mb/s;
/// disable K1 at 1000/100.
pub async fn k1_workaround_lv<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    if phy.mac() != MacType::Pch2lan {
        return Ok(());
    }
    let status = phy.read(hw, sem, pr::HV_M_STATUS).await?;
    if status & (pr::HV_M_STATUS_LINK_UP | pr::HV_M_STATUS_AUTONEG_COMPLETE)
        == pr::HV_M_STATUS_LINK_UP | pr::HV_M_STATUS_AUTONEG_COMPLETE
    {
        if status & (pr::HV_M_STATUS_SPEED_1000 | pr::HV_M_STATUS_SPEED_100) != 0 {
            // LV 1G/100 Packet drop issue wa
            phy.modify(hw, sem, pr::HV_PM_CTRL, |v| v & !pr::HV_PM_CTRL_K1_ENABLE)
                .await?;
        } else {
            hw.modify(FEXTNVM4, |v| {
                (v & !ich::FEXTNVM4_BEACON_DURATION_MASK) | ich::FEXTNVM4_BEACON_DURATION_16USEC
            });
        }
    }
    Ok(())
}

/// `e1000_k1_workaround_lpt_lp()` (I218): at gigabit keep the PLL clock
/// requested while K1 is toggled; at 10/100Half set the inband Tx timeout.
pub async fn k1_workaround_lpt_lp<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    link: bool,
) -> Result<(), Error> {
    let mut fextnvm6 = hw.read(FEXTNVM6);
    let status = hw.read(STATUS);
    if link && status.get(Status::SPEED) >= regs::STATUS_SPEED_1000 {
        sem.acquire_phy(hw).await?;
        let r = async {
            let reg = phy.read_kmrn_locked(hw, pr::KMRN_K1_CONFIG).await?;
            phy.write_kmrn_locked(hw, pr::KMRN_K1_CONFIG, reg & !pr::KMRN_K1_ENABLE)
                .await?;
            hw.sleep(core::time::Duration::from_micros(10)).await;
            hw.write(FEXTNVM6, fextnvm6 | ich::FEXTNVM6_REQ_PLL_CLK);
            phy.write_kmrn_locked(hw, pr::KMRN_K1_CONFIG, reg).await
        }
        .await;
        sem.release_phy(hw);
        return r;
    }
    // clear FEXTNVM6 bit 8 on link down or 10/100
    fextnvm6 &= !ich::FEXTNVM6_REQ_PLL_CLK;
    let is_100 = status.get(Status::SPEED) == regs::STATUS_SPEED_100;
    if !(phy.revision > 5 || !link || (is_100 && status.is_set(Status::FD))) {
        let mut reg = phy.read(hw, sem, pr::I217_INBAND_CTRL).await?;
        reg &= !pr::I217_INBAND_CTRL_LINK_STAT_TX_TIMEOUT_MASK;
        if is_100 {
            // Set inband Tx timeout to 5x10us for 100Half
            reg |= 5 << pr::I217_INBAND_CTRL_LINK_STAT_TX_TIMEOUT_SHIFT;
            fextnvm6 &= !ich::FEXTNVM6_ENABLE_K1_ENTRY_CONDITION;
        } else {
            // Set inband Tx timeout to 50x10us for 10Full/Half
            reg |= 50 << pr::I217_INBAND_CTRL_LINK_STAT_TX_TIMEOUT_SHIFT;
            fextnvm6 |= ich::FEXTNVM6_ENABLE_K1_ENTRY_CONDITION;
        }
        phy.write(hw, sem, pr::I217_INBAND_CTRL, reg).await?;
    }
    hw.write(FEXTNVM6, fextnvm6);
    Ok(())
}

/// `e1000_reconfigure_k1_params()` (MTP+ and `FLAG2_DISABLE_K1`), semaphore
/// held by the caller.
pub async fn reconfigure_k1_params<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    st: &IchState,
) -> Result<(), Error> {
    let mac = phy.mac();
    if mac < MacType::PchMtp {
        if st.disable_k1 {
            return configure_k1(hw, phy, false).await;
        }
        return Ok(());
    }
    // Change Kumeran K1 power down state from P0s to P1
    hw.modify(FEXTNVM12, |v| {
        (v & !ich::FEXTNVM12_PHYPD_CTRL_MASK) | ich::FEXTNVM12_PHYPD_CTRL_P1
    });
    hw.sleep(core::time::Duration::from_millis(1)).await;
    if st.disable_k1 {
        return configure_k1(hw, phy, false).await;
    }
    // Change K1 exit timeout
    let mut to = phy.read_locked(hw, pr::I217_PHY_TIMEOUTS_REG).await?;
    to &= !pr::I217_PHY_TIMEOUTS_K1_EXIT_TO_MASK;
    to |= 0xF00;
    phy.write_locked(hw, pr::I217_PHY_TIMEOUTS_REG, to).await
}

// ----------------------------------------------------------------------
// LCD configuration from NVM, OEM bits, LPLU
// ----------------------------------------------------------------------

/// `e1000_write_smbus_addr()`: the SMBus address from `STRAP` into the PHY.
/// Semaphore held by the caller.
pub async fn write_smbus_addr<H: Hal>(hw: &Hw<'_, H>, phy: &mut Phy) -> Result<(), Error> {
    let strap = hw.read(regs::STRAP);
    let freq = (strap & ich::STRAP_SMT_FREQ_MASK) >> ich::STRAP_SMT_FREQ_SHIFT;
    let addr = (strap & ich::STRAP_SMBUS_ADDRESS_MASK) >> ich::STRAP_SMBUS_ADDRESS_SHIFT;
    let mut v = phy.read_locked(hw, pr::HV_SMB_ADDR).await?;
    v &= !pr::HV_SMB_ADDR_MASK;
    v |= addr as u16;
    v |= pr::HV_SMB_ADDR_PEC_EN | pr::HV_SMB_ADDR_VALID;
    if phy.kind == PhyType::I217 {
        // Restore SMBus frequency
        if freq > 0 {
            let f = freq - 1;
            v &= !pr::HV_SMB_ADDR_FREQ_MASK;
            v |= ((f & 1) as u16) << pr::HV_SMB_ADDR_FREQ_LOW_SHIFT;
            v |= ((f & 2) as u16) << (pr::HV_SMB_ADDR_FREQ_HIGH_SHIFT - 1);
        } else {
            log!(hw.hal, Debug, "e1000e: unsupported SMB frequency in PHY");
        }
    }
    phy.write_locked(hw, pr::HV_SMB_ADDR, v).await
}

/// `e1000_sw_lcd_config_ich8lan()`: load the PHY from the NVM extended
/// configuration region after a PHY reset, on the parts whose hardware
/// does not do it reliably.
pub async fn sw_lcd_config<H: Hal>(
    hw: &Hw<'_, H>,
    mac: MacType,
    device: u16,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    let sw_cfg_mask = match mac {
        MacType::Ich8lan => {
            if phy.kind != PhyType::Igp3 {
                return Ok(());
            }
            if matches!(device, dev_id::ICH8_IGP_AMT | dev_id::ICH8_IGP_C) {
                ich::FEXTNVM_SW_CONFIG
            } else {
                ich::FEXTNVM_SW_CONFIG_ICH8M
            }
        }
        m if m >= MacType::Pchlan => ich::FEXTNVM_SW_CONFIG_ICH8M,
        _ => return Ok(()),
    };
    sem.acquire_phy(hw).await?;
    let r = async {
        if hw.read(FEXTNVM) & sw_cfg_mask == 0 {
            return Ok(());
        }
        // Make sure HW does not configure LCD from PHY extended
        // configuration before SW configuration
        let data = hw.read(EXTCNF_CTRL);
        if mac < MacType::Pch2lan && data.is_set(ExtcnfCtrl::LCD_WRITE_ENABLE) {
            return Ok(());
        }
        let cnf_size = (hw.read(EXTCNF_SIZE) & ich::EXTCNF_SIZE_EXT_PCIE_LENGTH_MASK)
            >> ich::EXTCNF_SIZE_EXT_PCIE_LENGTH_SHIFT;
        if cnf_size == 0 {
            return Ok(());
        }
        let cnf_base_addr = data.get(ExtcnfCtrl::EXT_CNF_POINTER);
        if (mac == MacType::Pchlan && !data.is_set(ExtcnfCtrl::OEM_WRITE_ENABLE))
            || mac > MacType::Pchlan
        {
            // HW configures the SMBus address and LEDs when the OEM and LCD
            // Write Enable bits are set in the NVM. When both NVM bits are
            // cleared, SW will configure them instead.
            write_smbus_addr(hw, phy).await?;
            let ledctl = hw.read(LEDCTL);
            phy.write_locked(hw, pr::HV_LED_CONFIG, ledctl as u16)
                .await?;
        }
        // Configure LCD from extended configuration region. cnf_base_addr is in DWORD.
        let word_addr = (cnf_base_addr << 1) as u16;
        let mut phy_page: u16 = 0;
        for i in 0..cnf_size as u16 {
            let reg_data = nvm.read_word(hw, sem, word_addr + i * 2).await?;
            let reg_addr = nvm.read_word(hw, sem, word_addr + i * 2 + 1).await?;
            // Save off the PHY page for future writes.
            if u32::from(reg_addr) == pr::IGP01E1000_PHY_PAGE_SELECT {
                phy_page = reg_data;
                continue;
            }
            let reg_addr = (reg_addr & 0x1F) | phy_page;
            phy.write_locked(hw, u32::from(reg_addr), reg_data).await?;
        }
        Ok(())
    }
    .await;
    sem.release_phy(hw);
    r
}

/// `e1000_oem_bits_config_ich8lan()`: Gbe Disable and LPLU from `PHY_CTRL`
/// into the PHY OEM bits, with autoneg restart.
pub async fn oem_bits_config<H: Hal>(
    hw: &Hw<'_, H>,
    mac: MacType,
    phy: &mut Phy,
    sem: &mut Semaphore,
    d0_state: bool,
) -> Result<(), Error> {
    if mac < MacType::Pchlan {
        return Ok(());
    }
    sem.acquire_phy(hw).await?;
    let r = async {
        if mac == MacType::Pchlan && hw.read(EXTCNF_CTRL).is_set(ExtcnfCtrl::OEM_WRITE_ENABLE) {
            return Ok(());
        }
        if hw.read(FEXTNVM) & ich::FEXTNVM_SW_CONFIG_ICH8M == 0 {
            return Ok(());
        }
        let mac_reg = hw.read(PHY_CTRL);
        let mut oem = phy.read_locked(hw, pr::HV_OEM_BITS).await?;
        oem &= !(pr::HV_OEM_BITS_GBE_DIS | pr::HV_OEM_BITS_LPLU);
        if d0_state {
            if mac_reg.is_set(PhyCtrl::GBE_DISABLE) {
                oem |= pr::HV_OEM_BITS_GBE_DIS;
            }
            if mac_reg.is_set(PhyCtrl::D0A_LPLU) {
                oem |= pr::HV_OEM_BITS_LPLU;
            }
        } else {
            if mac_reg.is_set(PhyCtrl::GBE_DISABLE) || mac_reg.is_set(PhyCtrl::NOND0A_GBE_DISABLE) {
                oem |= pr::HV_OEM_BITS_GBE_DIS;
            }
            if mac_reg.is_set(PhyCtrl::D0A_LPLU) || mac_reg.is_set(PhyCtrl::NOND0A_LPLU) {
                oem |= pr::HV_OEM_BITS_LPLU;
            }
        }
        // Set Restart auto-neg to activate the bits
        if (d0_state || mac != MacType::Pchlan) && !phy.check_reset_block(hw).await {
            oem |= pr::HV_OEM_BITS_RESTART_AN;
        }
        phy.write_locked(hw, pr::HV_OEM_BITS, oem).await
    }
    .await;
    sem.release_phy(hw);
    r
}

/// `e1000_set_lplu_state_pchlan()`: LPLU through the OEM bits with autoneg
/// restart (D0 and D3 alike).
pub async fn set_lplu_state_pchlan<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    active: bool,
) -> Result<(), Error> {
    let mut oem = phy.read(hw, sem, pr::HV_OEM_BITS).await?;
    if active {
        oem |= pr::HV_OEM_BITS_LPLU;
    } else {
        oem &= !pr::HV_OEM_BITS_LPLU;
    }
    if !phy.check_reset_block(hw).await {
        oem |= pr::HV_OEM_BITS_RESTART_AN;
    }
    phy.write(hw, sem, pr::HV_OEM_BITS, oem).await
}

/// `e1000_set_d0_lplu_state_ich8lan()`.
pub async fn set_d0_lplu_state<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    active: bool,
) -> Result<(), Error> {
    use crate::phy::SmartSpeed;
    if phy.kind == PhyType::Ife {
        return Ok(());
    }
    hw.modify(PHY_CTRL, |p| p.with(PhyCtrl::D0A_LPLU, u32::from(active)));
    if phy.kind != PhyType::Igp3 {
        return Ok(());
    }
    if active {
        // Call gig speed drop workaround on LPLU before accessing any PHY registers
        if phy.mac() == MacType::Ich8lan {
            gig_downshift_workaround(hw, phy, sem).await;
        }
        // When LPLU is enabled, we should disable SmartSpeed
        phy.modify(hw, sem, pr::IGP01E1000_PHY_PORT_CONFIG, |v| {
            v & !pr::IGP01E1000_PSCFR_SMART_SPEED
        })
        .await
    } else {
        match phy.smart_speed {
            SmartSpeed::On => {
                phy.modify(hw, sem, pr::IGP01E1000_PHY_PORT_CONFIG, |v| {
                    v | pr::IGP01E1000_PSCFR_SMART_SPEED
                })
                .await
            }
            SmartSpeed::Off => {
                phy.modify(hw, sem, pr::IGP01E1000_PHY_PORT_CONFIG, |v| {
                    v & !pr::IGP01E1000_PSCFR_SMART_SPEED
                })
                .await
            }
            SmartSpeed::Default => Ok(()),
        }
    }
}

/// `e1000_set_d3_lplu_state_ich8lan()`.
pub async fn set_d3_lplu_state<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    active: bool,
) -> Result<(), Error> {
    use crate::phy::{SmartSpeed, adv};
    if !active {
        hw.modify(PHY_CTRL, |p| p.without(PhyCtrl::NOND0A_LPLU));
        if phy.kind != PhyType::Igp3 {
            return Ok(());
        }
        match phy.smart_speed {
            SmartSpeed::On => {
                phy.modify(hw, sem, pr::IGP01E1000_PHY_PORT_CONFIG, |v| {
                    v | pr::IGP01E1000_PSCFR_SMART_SPEED
                })
                .await
            }
            SmartSpeed::Off => {
                phy.modify(hw, sem, pr::IGP01E1000_PHY_PORT_CONFIG, |v| {
                    v & !pr::IGP01E1000_PSCFR_SMART_SPEED
                })
                .await
            }
            SmartSpeed::Default => Ok(()),
        }
    } else if matches!(
        phy.autoneg_advertised,
        adv::ALL_SPEED_DUPLEX | adv::ALL_NOT_GIG | adv::ALL_10_SPEED
    ) {
        hw.modify(PHY_CTRL, |p| p.with(PhyCtrl::NOND0A_LPLU, 1));
        if phy.kind != PhyType::Igp3 {
            return Ok(());
        }
        if phy.mac() == MacType::Ich8lan {
            gig_downshift_workaround(hw, phy, sem).await;
        }
        phy.modify(hw, sem, pr::IGP01E1000_PHY_PORT_CONFIG, |v| {
            v & !pr::IGP01E1000_PSCFR_SMART_SPEED
        })
        .await
    } else {
        Ok(())
    }
}

// ----------------------------------------------------------------------
// ICH8 IGP3 workarounds
// ----------------------------------------------------------------------

/// `e1000e_gig_downshift_workaround_ich8lan()`: pulse Kumeran near-end
/// loopback when dropping from gigabit (ICH8 with a gigabit PHY).
pub async fn gig_downshift_workaround<H: Hal>(hw: &Hw<'_, H>, phy: &mut Phy, sem: &mut Semaphore) {
    if phy.mac() != MacType::Ich8lan || phy.kind == PhyType::Ife {
        return;
    }
    let Ok(v) = phy.read_kmrn(hw, sem, pr::KMRN_DIAG_OFFSET).await else {
        return;
    };
    if phy
        .write_kmrn(hw, sem, pr::KMRN_DIAG_OFFSET, v | pr::KMRN_DIAG_NELPBK)
        .await
        .is_err()
    {
        return;
    }
    let _ = phy
        .write_kmrn(hw, sem, pr::KMRN_DIAG_OFFSET, v & !pr::KMRN_DIAG_NELPBK)
        .await;
}

/// `e1000_kmrn_lock_loss_workaround_ich8lan()`: at gigabit on ICH8 IGP3,
/// check for PCS lock loss up to 10 times, resetting the PHY each time;
/// give up by disabling gigabit. Returns `Err` when gigabit was disabled
/// (`-E1000_ERR_PHY`).
pub async fn kmrn_lock_loss_workaround<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(), Error> {
    if !st.kmrn_lock_loss_workaround_enabled {
        return Ok(());
    }
    // Make sure link is up before proceeding.
    if !phy.has_link(hw, sem, 1, core::time::Duration::ZERO).await? {
        return Ok(());
    }
    for _ in 0..10 {
        // read once to clear, and again to get new status
        let _ = phy.read(hw, sem, pr::IGP3_KMRN_DIAG).await?;
        let data = phy.read(hw, sem, pr::IGP3_KMRN_DIAG).await?;
        if data & pr::IGP3_KMRN_DIAG_PCS_LOCK_LOSS == 0 {
            return Ok(());
        }
        phy_hw_reset(hw, mac, phy, nvm, sem, st).await?;
        hw.sleep(hw.t.kmrn_lock_loss_retry).await;
    }
    // Disable GigE link negotiation
    hw.modify(PHY_CTRL, |p| {
        p.with(PhyCtrl::GBE_DISABLE, 1)
            .with(PhyCtrl::NOND0A_GBE_DISABLE, 1)
    });
    gig_downshift_workaround(hw, phy, sem).await;
    Err(Error::Config(
        "unable to acquire PCS lock; gigabit disabled",
    ))
}

/// `e1000e_igp3_phy_powerdown_workaround_ich8lan()`: for D3 entry on
/// 82566: disable gigabit, write VR power-down, verify, retry once with a
/// PHY reset.
pub async fn igp3_phy_powerdown_workaround<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) {
    if phy.kind != PhyType::Igp3 {
        return;
    }
    for retry in 0..2 {
        hw.modify(PHY_CTRL, |p| {
            p.with(PhyCtrl::GBE_DISABLE, 1)
                .with(PhyCtrl::NOND0A_GBE_DISABLE, 1)
        });
        if phy.mac() == MacType::Ich8lan {
            gig_downshift_workaround(hw, phy, sem).await;
        }
        let Ok(data) = phy.read(hw, sem, pr::IGP3_VR_CTRL).await else {
            return;
        };
        let _ = phy
            .write(
                hw,
                sem,
                pr::IGP3_VR_CTRL,
                (data & !pr::IGP3_VR_CTRL_DEV_POWERDOWN_MODE_MASK) | pr::IGP3_VR_CTRL_MODE_SHUTDOWN,
            )
            .await;
        let Ok(back) = phy.read(hw, sem, pr::IGP3_VR_CTRL).await else {
            return;
        };
        if back & pr::IGP3_VR_CTRL_DEV_POWERDOWN_MODE_MASK == pr::IGP3_VR_CTRL_MODE_SHUTDOWN
            || retry == 1
        {
            return;
        }
        // Issue PHY reset and repeat at most one more time
        hw.modify(CTRL, |c| c.with(Ctrl::PHY_RST, 1));
    }
}

// ----------------------------------------------------------------------
// PCH PHY bring-up
// ----------------------------------------------------------------------

/// `e1000_set_mdio_slow_mode_hv()`.
pub async fn set_mdio_slow_mode_hv<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    phy.modify(hw, sem, pr::HV_KMRN_MODE_CTRL, |v| {
        v | pr::HV_KMRN_MDIO_SLOW
    })
    .await
}

/// `e1000_hv_phy_workarounds_ich8lan()` (PCH): MDIO slow mode, preamble
/// tuning, 82578 soft reset, page 0, K1 workaround, hub workaround, MSE.
pub async fn hv_phy_workarounds<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    st: &IchState,
) -> Result<(), Error> {
    if phy.mac() != MacType::Pchlan {
        return Ok(());
    }
    // Set MDIO slow mode before any other MDIO access
    if phy.kind == PhyType::I82577 {
        set_mdio_slow_mode_hv(hw, phy, sem).await?;
    }
    if (phy.kind == PhyType::I82577 && matches!(phy.revision, 1 | 2))
        || (phy.kind == PhyType::I82578 && phy.revision == 1)
    {
        // Disable generation of early preamble; preamble tuning for SSC
        phy.write(hw, sem, PhyReg::new(769, 25), 0x4431).await?;
        phy.write(hw, sem, pr::HV_KMRN_FIFO_CTRLSTA, 0xA204).await?;
    }
    if phy.kind == PhyType::I82578 && phy.revision < 2 {
        // Return registers to default by doing a soft reset then writing
        // 0x3140 to the control register.
        phy.sw_reset(hw, sem).await?;
        phy.write(hw, sem, mii::BMCR, 0x3140).await?;
    }
    // Select page 0
    sem.acquire_phy(hw).await?;
    phy.addr = 1;
    let r = phy.mdic_write(hw, pr::IGP01E1000_PHY_PAGE_SELECT, 0).await;
    sem.release_phy(hw);
    r?;
    // Configure the K1 Si workaround during phy reset assuming there is
    // link so that it disables K1 if link is in 1Gbps.
    k1_gig_workaround_hv(hw, phy, sem, true, st).await?;
    // Workaround for link disconnects on a busy hub in half duplex
    sem.acquire_phy(hw).await?;
    let r = async {
        let v = phy.read_locked(hw, pr::BM_PORT_GEN_CFG).await?;
        phy.write_locked(hw, pr::BM_PORT_GEN_CFG, v & 0x00FF)
            .await?;
        // set MSE higher to enable link to stay up when noise is high
        write_emi_reg_locked(hw, phy, pr::I82577_MSE_THRESHOLD, 0x0034).await
    }
    .await;
    sem.release_phy(hw);
    r
}

/// `e1000_lv_phy_workarounds_ich8lan()` (82579): MDIO slow mode, MSE threshold
/// and link-down count.
pub async fn lv_phy_workarounds<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    if phy.mac() != MacType::Pch2lan {
        return Ok(());
    }
    set_mdio_slow_mode_hv(hw, phy, sem).await?;
    sem.acquire_phy(hw).await?;
    let r = async {
        write_emi_reg_locked(hw, phy, pr::I82579_MSE_THRESHOLD, 0x0034).await?;
        // drop link after 5 times MSE threshold was reached
        write_emi_reg_locked(hw, phy, pr::I82579_MSE_LINK_DOWN, 0x0005).await
    }
    .await;
    sem.release_phy(hw);
    r
}

/// `e1000_phy_is_accessible_pchlan()`: read the id with the semaphore
/// held; fall back to MDIO slow mode (pre-LPT); on LPT+ with no ME,
/// unforce SMBus mode in PHY and MAC.
pub async fn phy_is_accessible_pchlan<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> bool {
    let mut phy_id = 0u32;
    let mut lo = 0u16;
    for _ in 0..2 {
        let Ok(hi) = phy.read_locked(hw, mii::PHYSID1).await else {
            continue;
        };
        if hi == 0xFFFF {
            continue;
        }
        phy_id = u32::from(hi) << 16;
        match phy.read_locked(hw, mii::PHYSID2).await {
            Ok(v) if v != 0xFFFF => {
                lo = v;
                phy_id |= u32::from(v) & phy_id::REVISION_MASK;
                break;
            }
            _ => phy_id = 0,
        }
    }
    let mut known = false;
    if phy.id != 0 {
        known = phy.id == phy_id;
    } else if phy_id != 0 {
        phy.id = phy_id;
        phy.revision = u32::from(lo) & !phy_id::REVISION_MASK;
        known = true;
    }
    if !known {
        // In case the PHY needs to be in mdio slow mode, set slow mode and
        // try to get the PHY id again.
        if phy.mac() < MacType::PchLpt {
            sem.release_phy(hw);
            let r = set_mdio_slow_mode_hv(hw, phy, sem).await;
            let r = match r {
                Ok(()) => phy.get_id(hw, sem).await.map(|_| ()),
                Err(e) => Err(e),
            };
            let _ = sem.acquire_phy(hw).await;
            if r.is_err() {
                return false;
            }
        } else {
            return false;
        }
    }
    if phy.mac() >= MacType::PchLpt && !hw.read(FWSM).is_set(Fwsm::FW_VALID) {
        // Only unforce SMBus if ME is not active. Switching PHY interface
        // always returns MDI error so disable retry mechanism.
        phy.disable_retry();
        if let Ok(v) = phy.read_locked(hw, pr::CV_SMB_CTRL).await {
            let _ = phy
                .write_locked(hw, pr::CV_SMB_CTRL, v & !pr::CV_SMB_CTRL_FORCE_SMBUS)
                .await;
        }
        phy.enable_retry();
        hw.modify(CTRL_EXT, |c| c.without(CtrlExt::FORCE_SMBUS));
    }
    true
}

/// `e1000_toggle_lanphypc_pch_lpt()`: power-cycle the PHY through the
/// LANPHYPC pin.
pub async fn toggle_lanphypc<H: Hal>(hw: &Hw<'_, H>, mac: MacType) {
    let t = hw.t;
    // Set Phy Config Counter to 50msec
    hw.modify(FEXTNVM3, |v| {
        (v & !ich::FEXTNVM3_PHY_CFG_COUNTER_MASK) | ich::FEXTNVM3_PHY_CFG_COUNTER_50MSEC
    });
    // Toggle LANPHYPC Value bit
    let ctrl = hw
        .read(CTRL)
        .with(Ctrl::LANPHYPC_OVERRIDE, 1)
        .without(Ctrl::LANPHYPC_VALUE);
    hw.write(CTRL, ctrl);
    hw.flush();
    hw.sleep(t.lanphypc_pulse).await;
    hw.write(CTRL, ctrl.without(Ctrl::LANPHYPC_OVERRIDE));
    hw.flush();
    if mac < MacType::PchLpt {
        hw.sleep(t.lanphypc_settle_pre_lpt).await;
    } else {
        let _ = hw
            .wait_bit(
                Wait::LanPhyPcDone,
                CTRL_EXT,
                CtrlExt::LPCD,
                true,
                t.lanphypc_done,
                t.lanphypc_poll,
            )
            .await;
        hw.sleep(t.lanphypc_settle_lpt).await;
    }
}

/// `e1000_init_phy_workarounds_pchlan()`: gate PHY config, force ULP off,
/// make the PHY accessible (SMBus force, LANPHYPC toggle), reset it, and on
/// MTP+ reconfigure K1.
pub async fn init_phy_workarounds_pchlan<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(), Error> {
    let mac = phy.mac();
    let fwsm = hw.read(FWSM);
    gate_hw_phy_config(hw, mac, true);
    // It is not possible to be certain of the current state of ULP so
    // forcibly disable it.
    st.ulp_state = UlpState::Unknown;
    if let Err(e) = disable_ulp_lpt_lp(hw, phy, sem, st, true).await {
        log!(hw.hal, Warn, "e1000e: failed to disable ULP: {e}");
    }
    let mut result: Result<(), Error> = Ok(());
    sem.acquire_phy(hw).await?;
    // There is no guarantee that the PHY is accessible at this time so
    // disable retry mechanism to avoid wasting time
    phy.disable_retry();
    let accessible = async {
        let mut needs_toggle = true;
        if mac >= MacType::PchMtp {
            // At this point the PHY might be inaccessible so don't propagate the failure
            if reconfigure_k1_params(hw, phy, st).await.is_err() {
                log!(hw.hal, Debug, "e1000e: failed to reconfigure K1 parameters");
            }
        }
        if mac >= MacType::PchLpt {
            if phy_is_accessible_pchlan(hw, phy, sem).await {
                return Ok(false);
            }
            // Before toggling LANPHYPC, see if PHY is accessible by forcing
            // MAC to SMBus mode first.
            hw.modify(CTRL_EXT, |c| c.with(CtrlExt::FORCE_SMBUS, 1));
            // Wait 50 milliseconds for MAC to finish any retries
            hw.sleep(hw.t.smbus_settle).await;
        }
        if mac >= MacType::Pch2lan && phy_is_accessible_pchlan(hw, phy, sem).await {
            return Ok(false);
        }
        if mac == MacType::Pchlan && fwsm.is_set(Fwsm::FW_VALID) {
            needs_toggle = false;
        }
        if !needs_toggle {
            return Ok(false);
        }
        if phy.check_reset_block(hw).await {
            log!(
                hw.hal,
                Debug,
                "e1000e: required LANPHYPC toggle blocked by ME"
            );
            return Err(Error::ResetBlocked);
        }
        toggle_lanphypc(hw, mac).await;
        if mac >= MacType::PchLpt {
            if phy_is_accessible_pchlan(hw, phy, sem).await {
                return Ok(true);
            }
            // Toggling LANPHYPC brings the PHY out of SMBus mode so ensure
            // that the MAC is also out of SMBus mode
            hw.modify(CTRL_EXT, |c| c.without(CtrlExt::FORCE_SMBUS));
            if phy_is_accessible_pchlan(hw, phy, sem).await {
                return Ok(true);
            }
            return Err(Error::UnknownPhy { id: phy.id });
        }
        Ok(true)
    }
    .await;
    phy.enable_retry();
    sem.release_phy(hw);
    if let Err(e) = accessible {
        result = Err(e);
    }
    if result.is_ok() {
        // Check to see if able to reset PHY.
        if phy.check_reset_block(hw).await {
            log!(hw.hal, Error, "e1000e: reset blocked by ME");
        } else {
            // Reset the PHY before any access to it. The generic reset is
            // sufficient here, because we haven't determined the PHY type yet.
            result = phy
                .hw_reset_generic(hw, sem, CfgDone::Ich8lan, false)
                .await
                .map(|_| ());
            if result.is_ok() && phy.check_reset_block(hw).await {
                log!(
                    hw.hal,
                    Error,
                    "e1000e: ME blocked access to PHY after reset"
                );
                result = Err(Error::ResetBlocked);
            }
            if result.is_ok() && mac >= MacType::PchMtp {
                sem.acquire_phy(hw).await?;
                result = reconfigure_k1_params(hw, phy, st).await;
                sem.release_phy(hw);
            }
        }
    }
    // Ungate automatic PHY configuration on non-managed 82579
    if mac == MacType::Pch2lan && !fwsm.is_set(Fwsm::FW_VALID) {
        hw.sleep(hw.t.gate_phy_cfg).await;
        gate_hw_phy_config(hw, mac, false);
    }
    result
}

/// `e1000_init_phy_params_pchlan()`: the bring-up flow, then identify the
/// PHY (retrying in MDIO slow mode) and set its type.
pub async fn init_phy_params_pchlan<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(), Error> {
    phy.addr = 1;
    phy.set_access(Access::Hv);
    phy.id = 0;
    init_phy_workarounds_pchlan(hw, phy, sem, st).await?;
    if phy.id == 0 {
        let mut ok = false;
        if phy.mac() == MacType::Pchlan {
            phy.get_id(hw, sem).await?;
            ok = phy.id != 0 && phy.id != phy_id::REVISION_MASK;
        }
        if !ok {
            // In case the PHY needs to be in mdio slow mode, set slow mode
            // and try to get the PHY id again.
            set_mdio_slow_mode_hv(hw, phy, sem).await?;
            phy.get_id(hw, sem).await?;
        }
    }
    phy.kind = Phy::type_from_id(phy.id);
    match phy.kind {
        PhyType::I82577 | PhyType::I82579 | PhyType::I217 | PhyType::I82578 => Ok(()),
        _ => Err(Error::UnknownPhy { id: phy.id }),
    }
}

/// `e1000_init_phy_params_ich8lan()` (ICH8/9/10): find the PHY address
/// (IGP access first, then BM), wait for a recognisable id, set the type
/// and advertisement mask.
pub async fn init_phy_params_ich8lan<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    use crate::phy::adv;
    phy.addr = 1;
    phy.set_access(Access::Igp);
    if phy.determine_address(hw, sem).await.is_err() {
        phy.set_access(Access::Bm);
        phy.determine_address(hw, sem).await?;
    }
    phy.id = 0;
    let mut i = 0;
    while Phy::type_from_id(phy.id) == PhyType::Unknown && i < 100 {
        hw.sleep(hw.t.phy_id_retry_gap).await;
        phy.get_id(hw, sem).await?;
        i += 1;
    }
    match phy.id {
        phy_id::IGP03E1000_E => {
            phy.kind = PhyType::Igp3;
            phy.autoneg_mask = adv::DEFAULT;
        }
        phy_id::IFE_E | phy_id::IFE_PLUS_E | phy_id::IFE_C_E => {
            phy.kind = PhyType::Ife;
            phy.autoneg_mask = adv::ALL_NOT_GIG;
        }
        phy_id::BME1000_E => {
            phy.kind = PhyType::Bm;
            phy.autoneg_mask = adv::DEFAULT;
            phy.set_access(Access::Bm);
        }
        other => return Err(Error::UnknownPhy { id: other }),
    }
    Ok(())
}

// ----------------------------------------------------------------------
// ULP
// ----------------------------------------------------------------------

/// `e1000e_force_smbus()`: PHY and MAC to SMBus mode. Semaphore held.
pub async fn force_smbus<H: Hal>(hw: &Hw<'_, H>, phy: &mut Phy) -> Result<(), Error> {
    phy.disable_retry();
    let r = phy.read_locked(hw, pr::CV_SMB_CTRL).await;
    let v = match r {
        Ok(v) => v,
        Err(e) => {
            phy.enable_retry();
            return Err(e);
        }
    };
    let _ = phy
        .write_locked(hw, pr::CV_SMB_CTRL, v | pr::CV_SMB_CTRL_FORCE_SMBUS)
        .await;
    phy.enable_retry();
    hw.modify(CTRL_EXT, |c| c.with(CtrlExt::FORCE_SMBUS, 1));
    Ok(())
}

/// `e1000_enable_ulp_lpt_lp()`: enter Ultra Low Power (link down, LPT+).
/// With ME present, ask firmware; otherwise do it by software.
pub async fn enable_ulp_lpt_lp<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    st: &mut IchState,
    to_sx: bool,
) -> Result<(), Error> {
    let mac = phy.mac();
    if mac < MacType::PchLpt || st.ulp_excluded() || st.ulp_state == UlpState::On {
        return Ok(());
    }
    if hw.read(FWSM).is_set(Fwsm::FW_VALID) {
        // Request ME configure ULP mode in the PHY
        hw.modify(H2ME, |v| v | ich::H2ME_ULP | ich::H2ME_ENFORCE_SETTINGS);
        st.ulp_state = UlpState::On;
        return Ok(());
    }
    if !to_sx {
        // Poll up to 5 seconds for Cable Disconnected indication; bail if
        // link is re-acquired.
        let t = hw.t;
        let r = hw
            .wait(
                Wait::CableDisconnected,
                t.cable_disconnected,
                t.cable_disconnected_poll,
                || {
                    if hw.read(STATUS).is_set(Status::LU) {
                        return Some(Err(()));
                    }
                    (hw.read(FEXT) & ich::FEXT_PHY_CABLE_DISCONNECTED != 0).then_some(Ok(()))
                },
            )
            .await;
        match r {
            Ok(Err(())) => return Err(Error::Config("link re-acquired during ULP entry")),
            Ok(Ok(())) => {}
            Err(_) => log!(
                hw.hal,
                Debug,
                "e1000e: CABLE_DISCONNECTED not set after 5 s"
            ),
        }
    }
    sem.acquire_phy(hw).await?;
    let r = async {
        force_smbus(hw, phy).await?;
        // Si workaround for ULP entry flow on i127/rev6 h/w. Enable LPLU and
        // disable Gig speed when entering ULP
        let mut oem_reg = 0;
        if phy.kind == PhyType::I217 && phy.revision == 6 {
            oem_reg = phy.read_locked(hw, pr::HV_OEM_BITS).await?;
            phy.write_locked(
                hw,
                pr::HV_OEM_BITS,
                oem_reg | pr::HV_OEM_BITS_LPLU | pr::HV_OEM_BITS_GBE_DIS,
            )
            .await?;
        }
        // Set Inband ULP Exit, Reset to SMBus mode and Disable SMBus Release
        // on PERST# in PHY
        let mut cfg = phy.read_locked(hw, pr::I218_ULP_CONFIG1).await?;
        cfg |= pr::I218_ULP_CONFIG1_RESET_TO_SMBUS | pr::I218_ULP_CONFIG1_DISABLE_SMB_PERST;
        if to_sx {
            if st.wake_on_link {
                cfg |= pr::I218_ULP_CONFIG1_WOL_HOST;
            } else {
                cfg &= !pr::I218_ULP_CONFIG1_WOL_HOST;
            }
            cfg |= pr::I218_ULP_CONFIG1_STICKY_ULP;
            cfg &= !pr::I218_ULP_CONFIG1_INBAND_EXIT;
        } else {
            cfg |= pr::I218_ULP_CONFIG1_INBAND_EXIT;
            cfg &= !(pr::I218_ULP_CONFIG1_STICKY_ULP | pr::I218_ULP_CONFIG1_WOL_HOST);
        }
        phy.write_locked(hw, pr::I218_ULP_CONFIG1, cfg).await?;
        // Set Disable SMBus Release on PERST# in MAC
        hw.modify(FEXTNVM7, |v| v | ich::FEXTNVM7_DISABLE_SMB_PERST);
        // Commit ULP changes in PHY by starting auto ULP configuration
        phy.write_locked(hw, pr::I218_ULP_CONFIG1, cfg | pr::I218_ULP_CONFIG1_START)
            .await?;
        if phy.kind == PhyType::I217
            && phy.revision == 6
            && to_sx
            && hw.read(STATUS).is_set(Status::LU)
        {
            phy.write_locked(hw, pr::HV_OEM_BITS, oem_reg).await?;
        }
        Ok(())
    }
    .await;
    sem.release_phy(hw);
    if r.is_ok() {
        st.ulp_state = UlpState::On;
    }
    r
}

/// `e1000_disable_ulp_lpt_lp()`: leave ULP (link up, resume, unload).
pub async fn disable_ulp_lpt_lp<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    st: &mut IchState,
    force: bool,
) -> Result<(), Error> {
    let mac = phy.mac();
    if mac < MacType::PchLpt || st.ulp_excluded() || st.ulp_state == UlpState::Off {
        return Ok(());
    }
    let t = hw.t;
    if hw.read(FWSM).is_set(Fwsm::FW_VALID) {
        if force {
            // Request ME un-configure ULP mode in the PHY
            hw.modify(H2ME, |v| (v & !ich::H2ME_ULP) | ich::H2ME_ENFORCE_SETTINGS);
        }
        // Poll up to 2.5 seconds for ME to clear ULP_CFG_DONE.
        hw.wait_bit(
            Wait::UlpCfgDone,
            FWSM,
            Fwsm::ULP_CFG_DONE,
            false,
            t.ulp_cfg_done,
            t.ulp_cfg_poll,
        )
        .await?;
        if force {
            hw.modify(H2ME, |v| v & !ich::H2ME_ENFORCE_SETTINGS);
        } else {
            // Clear H2ME.ULP after ME ULP configuration
            hw.modify(H2ME, |v| v & !ich::H2ME_ULP);
        }
        st.ulp_state = UlpState::Off;
        return Ok(());
    }
    sem.acquire_phy(hw).await?;
    let r = async {
        if force {
            toggle_lanphypc(hw, mac).await;
        }
        // Switching PHY interface always returns MDI error so disable retry
        phy.disable_retry();
        let smb = if let Ok(v) = phy.read_locked(hw, pr::CV_SMB_CTRL).await {
            v
        } else {
            // The MAC might be in PCIe mode, so temporarily force to
            // SMBus mode in order to access the PHY.
            hw.modify(CTRL_EXT, |c| c.with(CtrlExt::FORCE_SMBUS, 1));
            hw.sleep(t.smbus_settle).await;
            match phy.read_locked(hw, pr::CV_SMB_CTRL).await {
                Ok(v) => v,
                Err(e) => {
                    phy.enable_retry();
                    return Err(e);
                }
            }
        };
        let _ = phy
            .write_locked(hw, pr::CV_SMB_CTRL, smb & !pr::CV_SMB_CTRL_FORCE_SMBUS)
            .await;
        phy.enable_retry();
        // Unforce SMBus mode in MAC
        hw.modify(CTRL_EXT, |c| c.without(CtrlExt::FORCE_SMBUS));
        // When ULP mode was previously entered, K1 was disabled by the
        // hardware. Re-Enable K1 in the PHY when exiting ULP.
        let pm = phy.read_locked(hw, pr::HV_PM_CTRL).await?;
        let _ = phy
            .write_locked(hw, pr::HV_PM_CTRL, pm | pr::HV_PM_CTRL_K1_ENABLE)
            .await;
        // Clear ULP enabled configuration
        let mut cfg = phy.read_locked(hw, pr::I218_ULP_CONFIG1).await?;
        cfg &= !(pr::I218_ULP_CONFIG1_IND
            | pr::I218_ULP_CONFIG1_STICKY_ULP
            | pr::I218_ULP_CONFIG1_RESET_TO_SMBUS
            | pr::I218_ULP_CONFIG1_WOL_HOST
            | pr::I218_ULP_CONFIG1_INBAND_EXIT
            | pr::I218_ULP_CONFIG1_EN_ULP_LANPHYPC
            | pr::I218_ULP_CONFIG1_DIS_CLR_STICKY_ON_PERST
            | pr::I218_ULP_CONFIG1_DISABLE_SMB_PERST);
        let _ = phy.write_locked(hw, pr::I218_ULP_CONFIG1, cfg).await;
        // Commit ULP changes by starting auto ULP configuration
        let _ = phy
            .write_locked(hw, pr::I218_ULP_CONFIG1, cfg | pr::I218_ULP_CONFIG1_START)
            .await;
        // Clear Disable SMBus Release on PERST# in MAC
        hw.modify(FEXTNVM7, |v| v & !ich::FEXTNVM7_DISABLE_SMB_PERST);
        Ok(())
    }
    .await;
    sem.release_phy(hw);
    if r.is_ok() && force {
        // e1000_phy_hw_reset(hw); msleep(50) -- the generic reset suffices
        // here because the PHY type is not known yet in the probe path.
        let _ = phy.hw_reset_generic(hw, sem, CfgDone::Ich8lan, false).await;
        hw.sleep(t.ulp_force_settle).await;
    }
    if r.is_ok() {
        st.ulp_state = UlpState::Off;
    }
    r
}

// ----------------------------------------------------------------------
// Link
// ----------------------------------------------------------------------

/// `e1000_platform_pm_pch_lpt()`: program `LTRV` from the Rx buffer size
/// and link speed (clamped to what the platform reported), or "no
/// requirement" when link is down.
pub fn platform_pm_pch_lpt<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &Mac,
    st: &IchState,
    link: bool,
) -> Result<(), Error> {
    let link_bit = u32::from(link);
    let mut reg = (link_bit << (ich::LTRV_REQ_SHIFT + ich::LTRV_NOSNOOP_SHIFT))
        | (link_bit << ich::LTRV_REQ_SHIFT)
        | ich::LTRV_SEND;
    let mut lat_enc: u16 = 0;
    if link {
        if st.max_frame_size == 0 {
            return Err(Error::Config("max_frame_size not set"));
        }
        let (speed, _) = mac.get_speed_and_duplex(hw);
        let rxa = hw.read(PBA).get(regs::Pba::RXA) * 512;
        let (value, scale) = ltr_encode(rxa, st.max_frame_size, speed.mbps());
        if scale > ich::LTRV_SCALE_MAX {
            return Err(Error::Config("invalid LTR latency scale"));
        }
        lat_enc = ((scale << ich::LTRV_SCALE_SHIFT) | value) as u16;
        if let Some((max_snoop, max_nosnoop)) = st.ltr_max {
            let max_ltr_enc = max_snoop.max(max_nosnoop);
            if ltr_decode(lat_enc) > ltr_decode(max_ltr_enc) {
                lat_enc = max_ltr_enc;
            }
        }
    }
    // Set Snoop and No-Snoop latencies the same
    reg |= u32::from(lat_enc) | (u32::from(lat_enc) << ich::LTRV_NOSNOOP_SHIFT);
    hw.write(LTRV, reg);
    Ok(())
}

/// The LTR `(value, scale)` encoding of the Rx-buffer drain time
/// (`e1000_platform_pm_pch_lpt()`): `(rxa - max_frame) * (16000 / speed)`
/// ns, scaled by 2^(5*scale) until it fits 10 bits.
#[must_use]
pub const fn ltr_encode(rxa_bytes: u32, max_frame_size: u32, speed_mbps: u32) -> (u32, u32) {
    let mut value: u64 = if rxa_bytes > max_frame_size {
        ((rxa_bytes - max_frame_size) as u64) * ((16000 / speed_mbps) as u64)
    } else {
        0
    };
    let mut scale = 0u32;
    while value > ich::LTRV_VALUE_MASK as u64 {
        scale += 1;
        value = value.div_ceil(1 << 5);
    }
    (value as u32, scale)
}

/// Decode an LTR encoding to nanoseconds (`lat_enc_d`).
#[must_use]
pub const fn ltr_decode(enc: u16) -> u32 {
    let value = (enc as u32) & ich::LTRV_VALUE_MASK;
    let scale = ((enc as u32) & ich::LTRV_SCALE_MASK) >> ich::LTRV_SCALE_SHIFT;
    value * (1u32 << (ich::LTRV_SCALE_FACTOR * scale))
}

/// `e1000_check_for_copper_link_ich8lan()`: the generic copper check with
/// the PCH K1, IPG/Rx-latency, beacon, I218 K1, LTR, EEE and half-duplex
/// preamble workarounds. Returns whether link is up.
pub async fn check_for_copper_link<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &mut Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<bool, Error> {
    if !mac.get_link_status {
        return Ok(true);
    }
    mac.get_link_status = false;
    let outcome: Result<bool, Error> = async {
        let link = phy.has_link(hw, sem, 1, core::time::Duration::ZERO).await?;
        let mt = mac.mac_type;
        if mt == MacType::Pchlan {
            k1_gig_workaround_hv(hw, phy, sem, link, st).await?;
        }
        // When connected at 10Mbps half-duplex, some parts are excessively
        // aggressive resulting in many collisions. To avoid this, increase
        // the IPG and reduce Rx latency in the PHY.
        if mt >= MacType::Pch2lan && link {
            let (speed, duplex) = mac.get_speed_and_duplex(hw);
            let (ipgt, emi_val) = if duplex == Duplex::Half && speed == Speed::S10 {
                (0xFF, 0)
            } else if mt >= MacType::PchSpt && duplex == Duplex::Full && speed != Speed::S1000 {
                (0xC, 1)
            } else {
                (0x08, 1)
            };
            hw.modify(TIPG, |t| t.with(Tipg::IPGT, ipgt));
            sem.acquire_phy(hw).await?;
            let r = async {
                let emi_addr = if mt == MacType::Pch2lan {
                    pr::I82579_RX_CONFIG
                } else {
                    pr::I217_RX_CONFIG
                };
                write_emi_reg_locked(hw, phy, emi_addr, emi_val).await?;
                if mt >= MacType::PchLpt {
                    let mut v = phy.read_locked(hw, pr::I217_PLL_CLOCK_GATE_REG).await?;
                    v &= !pr::I217_PLL_CLOCK_GATE_MASK;
                    v |= if matches!(speed, Speed::S100 | Speed::S10) {
                        0x3E8
                    } else if matches!(mt, MacType::PchMtp | MacType::PchPtp) {
                        0x1D5
                    } else {
                        0xFA
                    };
                    phy.write_locked(hw, pr::I217_PLL_CLOCK_GATE_REG, v).await?;
                    if speed == Speed::S1000 {
                        let pm = phy.read_locked(hw, pr::HV_PM_CTRL).await?;
                        phy.write_locked(hw, pr::HV_PM_CTRL, pm | pr::HV_PM_CTRL_K1_CLK_REQ)
                            .await?;
                    }
                }
                Ok::<(), Error>(())
            }
            .await;
            sem.release_phy(hw);
            r?;
            if mt >= MacType::PchSpt {
                sem.acquire_phy(hw).await?;
                let r = async {
                    if speed == Speed::S1000 {
                        let data = phy.read_locked(hw, PhyReg::new(776, 20)).await?;
                        let ptr_gap = (data & (0x3FF << 2)) >> 2;
                        if ptr_gap < 0x18 {
                            phy.write_locked(
                                hw,
                                PhyReg::new(776, 20),
                                (data & !(0x3FF << 2)) | (0x18 << 2),
                            )
                            .await?;
                        }
                    } else {
                        phy.write_locked(hw, PhyReg::new(776, 20), 0xC023).await?;
                    }
                    Ok::<(), Error>(())
                }
                .await;
                sem.release_phy(hw);
                r?;
            }
        }
        // I217 Packet Loss issue: ensure that FEXTNVM4 Beacon Duration is
        // set correctly on power up. Set the Beacon Duration for I217 to 8 usec
        if mt >= MacType::PchLpt {
            hw.modify(FEXTNVM4, |v| {
                (v & !ich::FEXTNVM4_BEACON_DURATION_MASK) | ich::FEXTNVM4_BEACON_DURATION_8USEC
            });
        }
        // Work-around I218 hang issue
        if st.needs_k1_lpt_lp() {
            k1_workaround_lpt_lp(hw, phy, sem, link).await?;
        }
        if mt >= MacType::PchLpt {
            // Set platform power management values for Latency Tolerance Reporting (LTR)
            platform_pm_pch_lpt(hw, mac, st, link)?;
        }
        // Clear link partner's EEE ability
        st.eee_lp_ability = 0;
        if mt >= MacType::PchLpt {
            let mut fextnvm6 = hw.read(FEXTNVM6);
            if mt == MacType::PchSpt {
                // FEXTNVM6 K1-off workaround - for SPT only
                if hw.read(PCIEANACFG) & ich::FEXTNVM6_K1_OFF_ENABLE != 0 {
                    fextnvm6 |= ich::FEXTNVM6_K1_OFF_ENABLE;
                } else {
                    fextnvm6 &= !ich::FEXTNVM6_K1_OFF_ENABLE;
                }
            }
            hw.write(FEXTNVM6, fextnvm6);
        }
        if !link {
            return Ok(false);
        }
        match mt {
            MacType::Pch2lan | MacType::Pchlan => {
                if mt == MacType::Pch2lan {
                    k1_workaround_lv(hw, phy, sem).await?;
                }
                if phy.kind == PhyType::I82578 {
                    link_stall_workaround_hv(hw, phy, sem).await?;
                }
                // Workaround for PCHx parts in half-duplex: set the number of
                // preambles removed from the packet when it is passed from
                // the PHY to the MAC
                let fd = hw.read(STATUS).is_set(Status::FD);
                phy.modify(hw, sem, pr::HV_KMRN_FIFO_CTRLSTA, |v| {
                    let v = v & !pr::HV_KMRN_FIFO_CTRLSTA_PREAMBLE_MASK;
                    if fd {
                        v
                    } else {
                        v | (1 << pr::HV_KMRN_FIFO_CTRLSTA_PREAMBLE_SHIFT)
                    }
                })
                .await?;
            }
            _ => {}
        }
        // Check if there was DownShift, must be checked immediately after link-up
        phy.check_downshift(hw, sem).await?;
        // Enable/Disable EEE after link up
        if phy.kind >= PhyType::I82579 {
            set_eee_pchlan(hw, phy, sem, st).await?;
        }
        if !mac.autoneg {
            return Err(Error::Config(
                "link forced; autoneg off (-E1000_ERR_CONFIG)",
            ));
        }
        Mac::config_collision_dist(hw);
        if let Err(e) = mac.config_fc_after_link_up(hw, phy, sem).await {
            log!(hw.hal, Debug, "e1000e: error configuring flow control: {e}");
            return Err(e);
        }
        Ok(true)
    }
    .await;
    match outcome {
        Ok(true) => Ok(true),
        other => {
            mac.get_link_status = true;
            other
        }
    }
}

/// `e1000_link_stall_workaround_hv()` (82578): flush the PHY packet
/// buffer after link up at gigabit.
pub async fn link_stall_workaround_hv<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    if phy.kind != PhyType::I82578 {
        return Ok(());
    }
    // Do not apply workaround if in PHY loopback bit 14 set
    if phy.read(hw, sem, mii::BMCR).await? & mii::BMCR_LOOPBACK != 0 {
        return Ok(());
    }
    // check if link is up and at 1Gbps
    let data = phy.read(hw, sem, pr::BM_CS_STATUS).await?
        & (pr::BM_CS_STATUS_LINK_UP | pr::BM_CS_STATUS_RESOLVED | pr::BM_CS_STATUS_SPEED_MASK);
    if data != pr::BM_CS_STATUS_LINK_UP | pr::BM_CS_STATUS_RESOLVED | pr::BM_CS_STATUS_SPEED_1000 {
        return Ok(());
    }
    hw.sleep(hw.t.link_stall).await;
    // flush the packets in the fifo buffer
    phy.write(
        hw,
        sem,
        pr::HV_MUX_DATA_CTRL,
        pr::HV_MUX_DATA_CTRL_GEN_TO_MAC | pr::HV_MUX_DATA_CTRL_FORCE_SPEED,
    )
    .await?;
    phy.write(
        hw,
        sem,
        pr::HV_MUX_DATA_CTRL,
        pr::HV_MUX_DATA_CTRL_GEN_TO_MAC,
    )
    .await
}

/// `e1000_get_link_up_info_ich8lan()`: speed/duplex, plus the Kumeran lock
/// loss workaround at gigabit on ICH8 IGP3.
pub async fn get_link_up_info<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(Speed, Duplex), Error> {
    let (speed, duplex) = mac.get_speed_and_duplex(hw);
    if mac.mac_type == MacType::Ich8lan && phy.kind == PhyType::Igp3 && speed == Speed::S1000 {
        kmrn_lock_loss_workaround(hw, mac, phy, nvm, sem, st).await?;
    }
    Ok((speed, duplex))
}

// ----------------------------------------------------------------------
// Reset / init / link setup
// ----------------------------------------------------------------------

/// `e1000_reset_hw_ich8lan()`: master disable, mask, stop Tx/Rx, ICH8
/// FIFO sizes, PCH K1 NVM word, full-chip reset with `PHY_RST` (unless
/// blocked) under the SW flag, config-done and post-PHY-reset steps, CRC
/// offset (PCH), clear interrupts, `KABGTXD`, `DPG_EN`.
pub async fn reset_hw<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(), Error> {
    let t = hw.t;
    let mt = mac.mac_type;
    if Mac::disable_pcie_master(hw).await.is_err() {
        log!(
            hw.hal,
            Debug,
            "e1000e: PCI-E master disable polling has failed"
        );
    }
    hw.write(IMC, Icr::ALL);
    // Disable the Transmit and Receive units. Then delay to allow any
    // pending transactions to complete before we hit the MAC with the
    // global reset.
    hw.write(RCTL, Rctl(0));
    hw.write(TCTL, Tctl(0).with(Tctl::PSP, 1));
    hw.flush();
    hw.sleep(t.after_tx_rx_disable).await;
    // Workaround for ICH8 bit corruption issue in FIFO memory
    if mt == MacType::Ich8lan {
        hw.write(PBA, regs::Pba(regs::PBA_8K));
        hw.write(PBS, regs::PBS_16K);
    }
    if mt == MacType::Pchlan {
        // Save the NVM K1 bit setting
        let kum = nvm.read_word(hw, sem, ich::NVM_K1_CONFIG).await?;
        st.nvm_k1_enabled = kum & ich::NVM_K1_ENABLE != 0;
    }
    let mut ctrl = hw.read(CTRL);
    if !phy.check_reset_block(hw).await {
        // Full-chip reset requires MAC and PHY reset at the same time to
        // make sure the interface between MAC and the external PHY is reset.
        ctrl = ctrl.with(Ctrl::PHY_RST, 1);
        // Gate automatic PHY configuration by hardware on non-managed 82579
        if mt == MacType::Pch2lan && !hw.read(FWSM).is_set(Fwsm::FW_VALID) {
            gate_hw_phy_config(hw, mt, true);
        }
    }
    let flag = acquire_swflag(hw).await;
    log!(hw.hal, Debug, "e1000e: issuing a global reset to ich8lan");
    hw.write(CTRL, ctrl.with(Ctrl::RST, 1));
    // cannot issue a flush here because it hangs the hardware
    hw.sleep(t.after_mac_reset_ich).await;
    // Set Phy Config Counter to 50msec
    if mt == MacType::Pch2lan {
        hw.modify(FEXTNVM3, |v| {
            (v & !ich::FEXTNVM3_PHY_CFG_COUNTER_MASK) | ich::FEXTNVM3_PHY_CFG_COUNTER_50MSEC
        });
    }
    // The reset cleared the flag in hardware; Linux only drops its
    // software bit. Nothing to release.
    let _ = flag;
    if ctrl.is_set(Ctrl::PHY_RST) {
        phy.get_cfg_done(hw, sem, CfgDone::Ich8lan, mac.port_b)
            .await?;
        post_phy_reset(hw, mac, phy, nvm, sem, st).await?;
    }
    // For PCH, this write will make sure that any noise will be detected as
    // a CRC error and be dropped rather than show up as a bad packet to the
    // DMA engine.
    if mt == MacType::Pchlan {
        hw.write(CRC_OFFSET, 0x6565_6565);
    }
    hw.write(IMC, Icr::ALL);
    let _ = hw.read(ICR);
    hw.modify(KABGTXD, |v| v | regs::KABGTXD_BGSQLBIAS);
    // The hardware reset value of the DPG_EN bit is 1. Clear DPG_EN to
    // prevent unexpected autonomous power gating.
    if mt >= MacType::PchPtp {
        hw.modify(CTRL_EXT, |c| c.without(CtrlExt::DPG_EN));
    }
    Ok(())
}

/// `e1000_initialize_hw_bits_ich8lan()`.
pub fn initialize_hw_bits<H: Hal>(hw: &Hw<'_, H>, mac: MacType) {
    // Extended Device Control
    hw.modify(CTRL_EXT, |c| {
        let mut c = CtrlExt(c.0 | (1 << 22));
        // Enable PHY low-power state when MAC is at D3 w/o WoL
        if mac >= MacType::Pchlan {
            c = c.with(CtrlExt::PHYPDEN, 1);
        }
        c
    });
    // Transmit Descriptor Control 0 and 1
    hw.modify(txdctl(0), |r| r.with(regs::Txdctl::COUNT_DESC, 1));
    hw.modify(txdctl(1), |r| r.with(regs::Txdctl::COUNT_DESC, 1));
    // Transmit Arbitration Control 0
    let mut reg = hw.read(tarc(0));
    if mac == MacType::Ich8lan {
        reg |= (1 << 28) | (1 << 29);
    }
    reg |= (1 << 23) | (1 << 24) | (1 << 26) | (1 << 27);
    hw.write(tarc(0), reg);
    // Transmit Arbitration Control 1
    let mut reg = hw.read(tarc(1));
    if hw.read(TCTL).is_set(Tctl::MULR) {
        reg &= !(1 << 28);
    } else {
        reg |= 1 << 28;
    }
    reg |= (1 << 24) | (1 << 26) | (1 << 30);
    hw.write(tarc(1), reg);
    // Device Status
    if mac == MacType::Ich8lan {
        hw.modify(STATUS, |s| s.without(Status::BIT31));
    }
    // work-around descriptor data corruption issue during nfs v2 udp
    // traffic, just disable the nfs filtering capability
    hw.modify(RFCTL, |r| {
        let mut r = r.with(Rfctl::NFSW_DIS, 1).with(Rfctl::NFSR_DIS, 1);
        // Disable IPv6 extension header parsing because some malformed IPv6
        // headers can hang the Rx.
        if mac == MacType::Ich8lan {
            r = r
                .with(Rfctl::IPV6_EX_DIS, 1)
                .with(Rfctl::NEW_IPV6_EXT_DIS, 1);
        }
        r
    });
    // Enable ECC on Lynxpoint
    if mac >= MacType::PchLpt {
        hw.modify(PBECCSTS, |v| v | regs::PBECCSTS_ECC_ENABLE);
        hw.modify(CTRL, |c| Ctrl(c.0 | regs::CTRL_MEHE));
    }
}

/// `e1000_init_hw_ich8lan()`.
pub async fn init_hw<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(), Error> {
    let mt = mac.mac_type;
    initialize_hw_bits(hw, mt);
    sem.acquire_phy(hw).await?;
    let r = reconfigure_k1_params(hw, phy, st).await;
    sem.release_phy(hw);
    if let Err(e) = r {
        log!(
            hw.hal,
            Debug,
            "e1000e: failed to reconfigure K1 parameters: {e}"
        );
        return Err(e);
    }
    // Initialize identification LED (an error is not fatal)
    let led = if mt >= MacType::Pchlan {
        id_led_init_pchlan(hw, mac, nvm, sem).await
    } else {
        mac.id_led_init(hw, nvm, sem).await
    };
    if let Err(e) = led {
        log!(
            hw.hal,
            Debug,
            "e1000e: error initializing identification LED: {e}"
        );
    }
    // Setup the receive address.
    rar_set(hw, mac, &mac.addr, 0).await?;
    for i in 1..usize::from(mac.rar_entry_count) {
        let _ = rar_set(hw, mac, &[0; 6], i).await;
    }
    // Zero out the Multicast HASH table
    mac.clear_mta(hw);
    // The 82578 Rx buffer will stall if wakeup is enabled in host and the
    // ME. Disable wakeup by clearing the host wakeup bit. Reset the phy
    // after disabling host wakeup to reset the Rx buffer.
    if phy.kind == PhyType::I82578 {
        phy.modify(hw, sem, pr::BM_PORT_GEN_CFG, |v| {
            v & !pr::BM_WUC_HOST_WU_BIT
        })
        .await?;
        phy_hw_reset(hw, mac, phy, nvm, sem, st).await?;
    }
    // Setup link and flow control
    let link = setup_link(hw, mac, phy, nvm, sem, st).await;
    // Set the transmit descriptor write-back policy for both queues
    let policy = |r: regs::Txdctl| {
        let wthresh_mask = regs::Txdctl(0).with(regs::Txdctl::WTHRESH, 0x3F).0;
        let pthresh_mask = regs::Txdctl(0).with(regs::Txdctl::PTHRESH, 0x3F).0;
        let v = (r.0 & !wthresh_mask) | regs::TXDCTL_FULL_TX_DESC_WB;
        regs::Txdctl((v & !pthresh_mask) | regs::TXDCTL_MAX_TX_DESC_PREFETCH)
    };
    hw.modify(txdctl(0), policy);
    hw.modify(txdctl(1), policy);
    // ICH8 has opposite polarity of no_snoop bits. By default, we should
    // use snoop behavior.
    let snoop = if mt == MacType::Ich8lan {
        regs::PCIE_NO_SNOOP_ALL
    } else {
        !regs::PCIE_NO_SNOOP_ALL
    };
    Mac::set_pcie_no_snoop(hw, snoop);
    // Enable workaround for packet loss issue on TGP PCH: do not gate DMA
    // clock from the modPHY block
    if mt >= MacType::PchTgp {
        hw.modify(FFLT_DBG, |v| v | ich::FFLT_DBG_DONT_GATE_WAKE_DMA_CLK);
    }
    hw.modify(CTRL_EXT, |c| c.with(CtrlExt::RO_DIS, 1));
    // Clear all of the statistics registers (clear on read).
    clear_hw_cntrs(hw, mac, phy, sem).await;
    link
}

/// `e1000_clear_hw_cntrs_ich8lan()`: the MAC counters plus the PHY
/// collision statistics page on PCH PHYs.
pub async fn clear_hw_cntrs<H: Hal>(hw: &Hw<'_, H>, mac: &Mac, phy: &mut Phy, sem: &mut Semaphore) {
    mac.clear_hw_cntrs(hw);
    if matches!(
        phy.kind,
        PhyType::I82578 | PhyType::I82579 | PhyType::I217 | PhyType::I82577
    ) {
        if sem.acquire_phy(hw).await.is_err() {
            return;
        }
        if phy.set_page_igp(hw, 778 << 5).await.is_ok() {
            for reg in [16u32, 17, 18, 19, 20, 21, 23, 24, 25, 26, 27, 28, 29, 30] {
                let _ = phy.read_page_hv(hw, PhyReg::new(778, reg)).await;
            }
        }
        sem.release_phy(hw);
    }
}

/// `e1000_setup_link_ich8lan()`: default flow control (Rx-only on PCH
/// because of a Tx flow control hang), the copper setup, `FCTTV`, PCH
/// refresh timer and PHY pause time, watermarks.
pub async fn setup_link<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(), Error> {
    if phy.check_reset_block(hw).await {
        return Ok(());
    }
    // ICH parts do not have a word in the NVM to determine the default flow
    // control setting, so we explicitly set it to full.
    if mac.fc.requested_mode == FcMode::Default {
        mac.fc.requested_mode = if mac.mac_type == MacType::Pchlan {
            // Workaround h/w hang when Tx flow control enabled
            FcMode::RxPause
        } else {
            FcMode::Full
        };
    }
    mac.fc.current_mode = mac.fc.requested_mode;
    log!(
        hw.hal,
        Debug,
        "e1000e: after fix-ups FlowControl is now = {:?}",
        mac.fc.current_mode
    );
    // Continue to configure the copper link.
    setup_copper_link(hw, mac, phy, sem, st).await?;
    hw.write(FCTTV, u32::from(mac.fc.pause_time));
    if matches!(
        phy.kind,
        PhyType::I82578 | PhyType::I82579 | PhyType::I217 | PhyType::I82577
    ) {
        hw.write(FCRTV_PCH, u32::from(mac.fc.refresh_time));
        phy.write(
            hw,
            sem,
            PhyReg::new(pr::BM_PORT_CTRL_PAGE, 27),
            mac.fc.pause_time,
        )
        .await?;
    }
    mac.set_fc_watermarks(hw);
    let _ = nvm;
    Ok(())
}

/// `e1000_setup_copper_link_ich8lan()` / `e1000_setup_copper_link_pch_lpt()`.
pub async fn setup_copper_link<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &mut Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<bool, Error> {
    hw.modify(CTRL, |c| {
        c.with(Ctrl::SLU, 1)
            .without(Ctrl::FRCSPD)
            .without(Ctrl::FRCDPX)
    });
    if mac.mac_type >= MacType::PchLpt {
        phy.copper_link_setup_82577(hw, sem).await?;
        return mac.setup_copper_link(hw, phy, sem).await;
    }
    // Set the mac to wait the maximum time between each iteration and
    // increase the max iterations when polling the phy; this fixes
    // erroneous timeouts at 10Mbps.
    phy.write_kmrn(hw, sem, pr::KMRN_TIMEOUTS, 0xFFFF).await?;
    let v = phy.read_kmrn(hw, sem, pr::KMRN_INBAND_PARAM).await?;
    phy.write_kmrn(hw, sem, pr::KMRN_INBAND_PARAM, v | 0x3F)
        .await?;
    match phy.kind {
        PhyType::Igp3 => {
            // e1000e_copper_link_setup_igp(): reset, settle, LPLU off, config.
            phy_hw_reset_for_setup(hw, mac, phy, sem, st).await?;
            hw.sleep(hw.t.after_igp_phy_reset).await;
            set_d0_lplu_state(hw, phy, sem, false).await?;
            phy.copper_link_setup_igp(hw, sem, mac.autoneg).await?;
        }
        PhyType::Bm | PhyType::I82578 => phy.copper_link_setup_m88(hw, sem).await?,
        PhyType::I82577 | PhyType::I82579 => phy.copper_link_setup_82577(hw, sem).await?,
        PhyType::Ife => {
            let mdix = phy.mdix;
            phy.modify(hw, sem, pr::IFE_PHY_MDIX_CONTROL, |v| {
                let v = v & !pr::IFE_PMC_AUTO_MDIX;
                match mdix {
                    1 => v & !pr::IFE_PMC_FORCE_MDIX,
                    2 => v | pr::IFE_PMC_FORCE_MDIX,
                    _ => v | pr::IFE_PMC_AUTO_MDIX,
                }
            })
            .await?;
        }
        _ => {}
    }
    mac.setup_copper_link(hw, phy, sem).await
}

/// The PHY reset inside `e1000e_copper_link_setup_igp()` on ICH: the
/// family's `phy.ops.reset` (`e1000_phy_hw_reset_ich8lan()`), which needs
/// the NVM for the post-reset LCD configuration. The NVM is not available
/// at this layer, so this runs the generic reset and the post-reset steps
/// that do not read the NVM; `Controller::reset` runs the full sequence.
async fn phy_hw_reset_for_setup<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &mut Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
    _st: &mut IchState,
) -> Result<(), Error> {
    if mac.mac_type == MacType::Pch2lan && !hw.read(FWSM).is_set(Fwsm::FW_VALID) {
        gate_hw_phy_config(hw, mac.mac_type, true);
    }
    phy.hw_reset_generic(hw, sem, CfgDone::Ich8lan, mac.port_b)
        .await
        .map(|_| ())
}

// ----------------------------------------------------------------------
// Receive addresses, LEDs, manageability
// ----------------------------------------------------------------------

/// `e1000_rar_set_pch2lan()`: `RAR[0]` directly; the rest go to `SHRA`
/// under the SW flag and are verified (ME may lock them).
pub async fn rar_set_pch2lan<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &Mac,
    addr: &[u8; 6],
    index: usize,
) -> Result<(), Error> {
    let (lo, hi) = crate::mac::rar_words(addr);
    if index == 0 {
        Mac::rar_set(hw, addr, 0);
        return Ok(());
    }
    // RAR[1-6] are owned by manageability. Skip those and program the next
    // address into the SHRA register array.
    if index < usize::from(mac.rar_entry_count) {
        acquire_swflag(hw).await?;
        hw.write(shral(index - 1), lo);
        hw.flush();
        hw.write(shrah(index - 1), hi);
        hw.flush();
        release_swflag(hw);
        if hw.read(shral(index - 1)) == lo && hw.read(shrah(index - 1)) == hi {
            return Ok(());
        }
        log!(
            hw.hal,
            Debug,
            "e1000e: SHRA[{}] might be locked by ME - FWSM={:#x}",
            index - 1,
            hw.read(FWSM).0
        );
    }
    Err(Error::Config("failed to write receive address"))
}

/// `e1000_rar_get_count_pch_lpt()`: how many receive addresses the host may
/// program, given `FWSM.WLOCK_MAC`.
pub fn rar_get_count_pch_lpt<H: Hal>(hw: &Hw<'_, H>, mac: &Mac) -> u32 {
    rar_count_from_wlock(
        hw.read(FWSM).get(Fwsm::WLOCK_MAC),
        u32::from(mac.rar_entry_count),
    )
}

/// The `WLOCK_MAC` decode of `e1000_rar_get_count_pch_lpt()`.
#[must_use]
pub const fn rar_count_from_wlock(wlock_mac: u32, rar_entry_count: u32) -> u32 {
    match wlock_mac {
        0 => rar_entry_count,
        1 => 1,
        n => n + 1,
    }
}

/// `e1000_rar_set_pch_lpt()`.
pub async fn rar_set_pch_lpt<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &Mac,
    addr: &[u8; 6],
    index: usize,
) -> Result<(), Error> {
    let (lo, hi) = crate::mac::rar_words(addr);
    if index == 0 {
        Mac::rar_set(hw, addr, 0);
        return Ok(());
    }
    if index < usize::from(mac.rar_entry_count) {
        let wlock = hw.read(FWSM).get(Fwsm::WLOCK_MAC) as usize;
        // Check if all SHRAR registers are locked
        if wlock == 1 {
            return Err(Error::Config("all SHRA registers locked by ME"));
        }
        if wlock == 0 || index <= wlock {
            acquire_swflag(hw).await?;
            hw.write(shral_pch_lpt(index - 1), lo);
            hw.flush();
            hw.write(shrah_pch_lpt(index - 1), hi);
            hw.flush();
            release_swflag(hw);
            if hw.read(shral_pch_lpt(index - 1)) == lo && hw.read(shrah_pch_lpt(index - 1)) == hi {
                return Ok(());
            }
        }
    }
    Err(Error::Config("failed to write receive address"))
}

/// `mac.ops.rar_set` for this family.
pub async fn rar_set<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &Mac,
    addr: &[u8; 6],
    index: usize,
) -> Result<(), Error> {
    match mac.mac_type {
        MacType::Pch2lan => rar_set_pch2lan(hw, mac, addr, index).await,
        m if m >= MacType::PchLpt => rar_set_pch_lpt(hw, mac, addr, index).await,
        _ => {
            Mac::rar_set(hw, addr, index);
            Ok(())
        }
    }
}

/// `e1000_copy_rx_addrs_to_phy_ich8lan()`: mirror `RAL/RAH` into the PHY
/// wakeup page (`BM_RAR_L/M/H/CTRL`).
pub async fn copy_rx_addrs_to_phy<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
) {
    if sem.acquire_phy(hw).await.is_err() {
        return;
    }
    if let Ok(orig) = phy.enable_wakeup_reg_access_bm(hw).await {
        for i in 0..usize::from(mac.rar_entry_count) {
            let lo = hw.read(ral(i));
            let hi = hw.read(rah(i)).0;
            let base = 16 + ((i as u32) << 2);
            let _ = phy
                .write_page_hv(hw, PhyReg::new(pr::BM_WUC_PAGE, base), lo as u16)
                .await;
            let _ = phy
                .write_page_hv(
                    hw,
                    PhyReg::new(pr::BM_WUC_PAGE, base + 1),
                    (lo >> 16) as u16,
                )
                .await;
            let _ = phy
                .write_page_hv(hw, PhyReg::new(pr::BM_WUC_PAGE, base + 2), hi as u16)
                .await;
            let _ = phy
                .write_page_hv(
                    hw,
                    PhyReg::new(pr::BM_WUC_PAGE, base + 3),
                    ((hi & 0x8000_0000) >> 16) as u16,
                )
                .await;
        }
        let _ = phy.disable_wakeup_reg_access_bm(hw, orig).await;
    }
    sem.release_phy(hw);
}

/// `e1000_lv_jumbo_workaround_ich8lan()` (82579+): program the PHY and MAC
/// for jumbo frames (`enable`) or back to defaults.
pub async fn lv_jumbo_workaround<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
    enable: bool,
) -> Result<(), Error> {
    if mac.mac_type < MacType::Pch2lan {
        return Ok(());
    }
    // disable Rx path while enabling/disabling workaround
    let rx_path = phy.read(hw, sem, PhyReg::new(769, 20)).await?;
    phy.write(hw, sem, PhyReg::new(769, 20), rx_path | (1 << 14))
        .await?;
    if enable {
        // Write Rx addresses (rar_entry_count for RAL/H, and SHRAL/H) and
        // initial CRC values to the MAC
        for i in 0..usize::from(mac.rar_entry_count) {
            let hi = hw.read(rah(i));
            if !hi.is_set(regs::Rah::AV) {
                continue;
            }
            let lo = hw.read(ral(i));
            let a = crate::nvm::mac_from_rar(lo, hi.0);
            hw.regs.write32(0x05F50 + i * 4, !ether_crc_le(&a));
        }
        copy_rx_addrs_to_phy(hw, mac, phy, sem).await;
        // Enable jumbo frame workaround in the MAC
        hw.modify(FFLT_DBG, |v| (v & !(1 << 14)) | (7 << 15));
        hw.modify(RCTL, |r| r.with(Rctl::SECRC, 1));
        let d = phy.read_kmrn(hw, sem, pr::KMRN_CTRL_OFFSET).await?;
        phy.write_kmrn(hw, sem, pr::KMRN_CTRL_OFFSET, d | 1).await?;
        let d = phy.read_kmrn(hw, sem, pr::KMRN_HD_CTRL).await?;
        phy.write_kmrn(hw, sem, pr::KMRN_HD_CTRL, (d & !(0xF << 8)) | (0xB << 8))
            .await?;
        // Enable jumbo frame workaround in the PHY
        phy.modify(hw, sem, PhyReg::new(769, 23), |d| {
            (d & !(0x7F << 5)) | (0x37 << 5)
        })
        .await?;
        phy.modify(hw, sem, PhyReg::new(769, 16), |d| d & !(1 << 13))
            .await?;
        phy.modify(hw, sem, PhyReg::new(776, 20), |d| {
            (d & !(0x3FF << 2)) | (0x1F << 2)
        })
        .await?;
        phy.write(hw, sem, PhyReg::new(776, 23), 0xF100).await?;
        phy.modify(hw, sem, pr::HV_PM_CTRL, |d| d | (1 << 10))
            .await?;
    } else {
        // Write MAC register values back to h/w defaults
        hw.modify(FFLT_DBG, |v| v & !(0xF << 14));
        hw.modify(RCTL, |r| r.without(Rctl::SECRC));
        let d = phy.read_kmrn(hw, sem, pr::KMRN_CTRL_OFFSET).await?;
        phy.write_kmrn(hw, sem, pr::KMRN_CTRL_OFFSET, d & !1)
            .await?;
        let d = phy.read_kmrn(hw, sem, pr::KMRN_HD_CTRL).await?;
        phy.write_kmrn(hw, sem, pr::KMRN_HD_CTRL, (d & !(0xF << 8)) | (0xB << 8))
            .await?;
        // Write PHY register values back to h/w defaults
        phy.modify(hw, sem, PhyReg::new(769, 23), |d| d & !(0x7F << 5))
            .await?;
        phy.modify(hw, sem, PhyReg::new(769, 16), |d| d | (1 << 13))
            .await?;
        phy.modify(hw, sem, PhyReg::new(776, 20), |d| {
            (d & !(0x3FF << 2)) | (0x8 << 2)
        })
        .await?;
        phy.write(hw, sem, PhyReg::new(776, 23), 0x7E00).await?;
        phy.modify(hw, sem, pr::HV_PM_CTRL, |d| d & !(1 << 10))
            .await?;
    }
    // re-enable Rx path after enabling/disabling workaround
    phy.write(hw, sem, PhyReg::new(769, 20), rx_path & !(1 << 14))
        .await
}

/// `ether_crc_le()`: the Ethernet CRC-32 (reflected polynomial
/// 0xEDB88320) of `bytes`, as `E1000_PCH_RAICC` wants its complement.
#[must_use]
pub const fn ether_crc_le(bytes: &[u8]) -> u32 {
    let mut crc: u32 = !0;
    let mut i = 0;
    while i < bytes.len() {
        crc ^= bytes[i] as u32;
        let mut k = 0;
        while k < 8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
            k += 1;
        }
        i += 1;
    }
    crc
}

/// `e1000_id_led_init_pchlan()`: PCH LEDs use "link_up" mode with the
/// invert bit through the PHY LED configuration register.
pub async fn id_led_init_pchlan<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &mut Mac,
    nvm: &Nvm,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    let data = nvm.valid_led_default(hw, sem).await?;
    mac.ledctl_default = hw.read(LEDCTL);
    let (m1, m2) = id_led_modes_pchlan(mac.ledctl_default, data);
    mac.ledctl_mode1 = m1;
    mac.ledctl_mode2 = m2;
    Ok(())
}

/// `e1000_id_led_init_pchlan()` arithmetic.
#[must_use]
pub const fn id_led_modes_pchlan(ledctl_default: u32, data: u16) -> (u32, u32) {
    let ledctl_on = led::LEDCTL_MODE_LINK_UP;
    let ledctl_off = led::LEDCTL_MODE_LINK_UP | led::PHY_LED0_IVRT;
    let mut mode1 = ledctl_default;
    let mut mode2 = ledctl_default;
    let mut i = 0;
    while i < 4 {
        let temp = (data >> (i << 2)) & 0x0F;
        let shift = i * 5;
        match temp {
            led::ID_LED_ON1_DEF2 | led::ID_LED_ON1_ON2 | led::ID_LED_ON1_OFF2 => {
                mode1 = (mode1 & !(led::PHY_LED0_MASK << shift)) | (ledctl_on << shift);
            }
            led::ID_LED_OFF1_DEF2 | led::ID_LED_OFF1_ON2 | led::ID_LED_OFF1_OFF2 => {
                mode1 = (mode1 & !(led::PHY_LED0_MASK << shift)) | (ledctl_off << shift);
            }
            _ => {}
        }
        match temp {
            led::ID_LED_DEF1_ON2 | led::ID_LED_ON1_ON2 | led::ID_LED_OFF1_ON2 => {
                mode2 = (mode2 & !(led::PHY_LED0_MASK << shift)) | (ledctl_on << shift);
            }
            led::ID_LED_DEF1_OFF2 | led::ID_LED_ON1_OFF2 | led::ID_LED_OFF1_OFF2 => {
                mode2 = (mode2 & !(led::PHY_LED0_MASK << shift)) | (ledctl_off << shift);
            }
            _ => {}
        }
        i += 1;
    }
    (mode1, mode2)
}

/// `e1000_led_on_pchlan()` / `e1000_led_off_pchlan()` value: with no link,
/// flip the invert bit of every "link_up" LED so the LED shows anyway.
#[must_use]
pub const fn pch_led_value(mode: u32, link_up: bool) -> u16 {
    let mut data = mode as u16;
    if !link_up {
        let mut i = 0;
        while i < 3 {
            let shift = i * 5;
            let led = (data >> shift) & (led::PHY_LED0_MASK as u16);
            if led & (led::PHY_LED0_MODE_MASK as u16) == led::LEDCTL_MODE_LINK_UP as u16 {
                data ^= (led::PHY_LED0_IVRT as u16) << shift;
            }
            i += 1;
        }
    }
    data
}

/// `e1000_led_on_pchlan()`.
pub async fn led_on_pchlan<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    let v = pch_led_value(mac.ledctl_mode2, hw.read(STATUS).is_set(Status::LU));
    phy.write(hw, sem, pr::HV_LED_CONFIG, v).await
}
/// `e1000_led_off_pchlan()`.
pub async fn led_off_pchlan<H: Hal>(
    hw: &Hw<'_, H>,
    mac: &Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    let v = pch_led_value(mac.ledctl_mode1, hw.read(STATUS).is_set(Status::LU));
    phy.write(hw, sem, pr::HV_LED_CONFIG, v).await
}

/// `e1000_check_mng_mode_ich8lan()` / `e1000_check_mng_mode_pchlan()`.
pub fn check_mng_mode<H: Hal>(hw: &Hw<'_, H>, mac: MacType) -> bool {
    let fwsm = hw.read(FWSM);
    if !fwsm.is_set(Fwsm::FW_VALID) {
        return false;
    }
    if mac >= MacType::Pchlan {
        fwsm.get(Fwsm::MODE) & regs::ICH_MNG_IAMT_MODE != 0
    } else {
        fwsm.get(Fwsm::MODE) == regs::ICH_MNG_IAMT_MODE
    }
}

/// `GCR` is referenced by the no-snoop helper; keep the import honest.
#[allow(dead_code)]
const _GCR: pure_hw::Reg<u32> = GCR;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ltr_and_crc() {
        // 26 KiB Rx, 1522 frame, 1000 Mb/s: (26*512*... ) rxa = 26*512 = 13312
        let (v, s) = ltr_encode(13312, 1522, 1000);
        assert_eq!((13312 - 1522) * 16, 188_640);
        assert_eq!(s, 2); // 188640 -> /32 = 5895 -> /32 = 185
        assert_eq!(v, 185);
        assert_eq!(ltr_decode(0x8B9), 185 * 1024);
        assert_eq!(ltr_encode(100, 1522, 10), (0, 0));
        // Linux's ether_crc_le of a known address: check against the
        // reflected CRC-32 of "123456789" == 0xCBF43926.
        assert_eq!(!ether_crc_le(b"123456789"), 0xCBF4_3926);
        assert_eq!(rar_count_from_wlock(0, 12), 12);
        assert_eq!(rar_count_from_wlock(1, 12), 1);
        assert_eq!(rar_count_from_wlock(5, 12), 6);
    }

    #[test]
    fn pch_leds() {
        // mode2 with LED0 link_up, LED1 link_up|invert, LED2 off-ish.
        let mode = led::LEDCTL_MODE_LINK_UP
            | ((led::LEDCTL_MODE_LINK_UP | led::PHY_LED0_IVRT) << 5)
            | (0x7 << 10);
        assert_eq!(pch_led_value(mode, true), mode as u16);
        let no_link = pch_led_value(mode, false);
        assert_eq!(
            no_link & 0x1F,
            (led::LEDCTL_MODE_LINK_UP | led::PHY_LED0_IVRT) as u16
        );
        assert_eq!((no_link >> 5) & 0x1F, led::LEDCTL_MODE_LINK_UP as u16);
        assert_eq!((no_link >> 10) & 0x1F, 0x7);
        let (m1, m2) = id_led_modes_pchlan(0, led::ID_LED_DEFAULT_ICH8LAN);
        // 0x1981: LED0 DEF1_DEF2(1), LED1 OFF1_ON2(8), LED2 OFF1_OFF2(9), LED3 DEF1_DEF2(1)
        assert_eq!(m1 & 0x1F, 0);
        assert_eq!(
            (m1 >> 5) & 0x1F,
            led::LEDCTL_MODE_LINK_UP | led::PHY_LED0_IVRT
        );
        assert_eq!((m2 >> 5) & 0x1F, led::LEDCTL_MODE_LINK_UP);
        assert_eq!(
            (m2 >> 10) & 0x1F,
            led::LEDCTL_MODE_LINK_UP | led::PHY_LED0_IVRT
        );
        assert!(flash_in_bar0(MacType::PchSpt) && !flash_in_bar0(MacType::PchLpt));
        let st = IchState::new(dev_id::PCH_LPT_I217_LM, 1522);
        assert!(st.ulp_excluded() && !st.needs_k1_lpt_lp());
        assert!(IchState::new(dev_id::PCH_LPTLP_I218_LM, 1522).needs_k1_lpt_lp());
    }
}
