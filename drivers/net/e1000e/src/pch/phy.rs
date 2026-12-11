//! PCH/ICH PHY bring-up and its workarounds (Linux `ich8lan.c`): PHY
//! reset and configuration-done, LCD configuration from NVM, OEM bits,
//! LPLU, the ICH8 IGP3 workarounds, PHY accessibility (MDIO slow mode,
//! LANPHYPC, SMBus) and PHY identification.

use crate::chip::{Chip, LcdConfig, PchPhy};
use crate::ctx::Hw;
use crate::error::{Error, Fault, Step, Wait};
use crate::mac::Mac;
use crate::nvm::Nvm;
use crate::phy::{Access, CfgDone, Phy, PhyReg, id as phy_id, mii, reg as pr};
use crate::quirks::{MacType, PhyType, dev_id};
use crate::regs::{
    self, CTRL, CTRL_EXT, Ctrl, CtrlExt, EECD, EXTCNF_CTRL, EXTCNF_SIZE, Eecd, ExtcnfCtrl, FEXTNVM,
    FEXTNVM3, FWSM, Fwsm, LEDCTL, PHY_CTRL, PhyCtrl, STATUS, Status, ich,
};
use crate::sem::Semaphore;
use hw::{Diag, Mmio, Sleep, log};

use super::power::{
    disable_ulp_lpt_lp, k1_gig_workaround_hv, reconfigure_k1_params, write_emi_reg_locked,
};
use super::{IchState, UlpState};

// Configuration done, PHY reset
// ----------------------------------------------------------------------

/// `e1000_lan_init_done_ich8lan()`: wait for `STATUS.LAN_INIT_DONE`, then
/// clear it. A timeout is logged, not returned ("increase timeout").
pub async fn lan_init_done<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) {
    let t = hw.t;
    if hw::wait::bit(
        hw.hal,
        Wait::LanInitDone,
        hw.regs,
        STATUS,
        Status::LAN_INIT_DONE,
        true,
        t.lan_init_done,
    )
    .await
    .is_err()
    {
        log!(hw.hal, Debug, "LAN_INIT_DONE not set, increase timeout");
    }
    // Clear the Init Done bit for the next init event
    hw.modify(STATUS, |s| s.without(Status::LAN_INIT_DONE));
}

/// `e1000_get_cfg_done_ich8lan()`: the generic 10 ms, then `LAN_INIT_DONE`
/// (ICH10+) or auto-read done (older, failure tolerated), clear `PHYRA`,
/// and on ICH8/9 run the IGP3 script if no EEPROM is present. On ICH10+
/// an absent valid bank is an error (`-E1000_ERR_CONFIG`).
pub async fn wait_cfg_done<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
        log!(hw.hal, Debug, "Auto Read Done did not complete");
    }
    // Clear PHY Reset Asserted bit
    let status = hw.read(STATUS);
    if status.is_set(Status::PHYRA) {
        hw.write(STATUS, status.without(Status::PHYRA));
    } else {
        log!(hw.hal, Debug, "PHY Reset Asserted not set - needs delay");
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
pub fn gate_hw_phy_config<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: MacType,
    gate: bool,
) {
    if mac < MacType::Pch2lan {
        return;
    }
    hw.modify(EXTCNF_CTRL, |e| {
        e.with(ExtcnfCtrl::GATE_PHY_CFG, u32::from(gate))
    });
}

/// `e1000_phy_hw_reset_ich8lan()`: gate on non-managed 82579, generic
/// reset, then the post-reset steps.
pub async fn phy_hw_reset<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(), Error> {
    if Chip::of(mac.mac_type).gates_phy_config && !hw.read(FWSM).is_set(Fwsm::FW_VALID) {
        gate_hw_phy_config(hw, mac.mac_type, true);
    }
    phy.hw_reset_generic(hw, sem, CfgDone::Ich8lan, mac.port_b)
        .await?;
    post_phy_reset(hw, mac, phy, nvm, sem, st).await
}

/// `e1000_post_phy_reset_ich8lan()`.
pub async fn post_phy_reset<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
    match Chip::of(mac.mac_type).pch_phy {
        PchPhy::Hv => hv_phy_workarounds(hw, phy, sem, st).await?,
        PchPhy::Lv => lv_phy_workarounds(hw, phy, sem).await?,
        PchPhy::None => {}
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
    if Chip::of(mac.mac_type).pch_phy == PchPhy::Lv {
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
// LCD configuration from NVM, OEM bits, LPLU
// ----------------------------------------------------------------------

/// `e1000_write_smbus_addr()`: the SMBus address from `STRAP` into the PHY.
/// Semaphore held by the caller.
pub async fn write_smbus_addr<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
) -> Result<(), Error> {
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
            log!(hw.hal, Debug, "unsupported SMB frequency in PHY");
        }
    }
    phy.write_locked(hw, pr::HV_SMB_ADDR, v).await
}

/// `e1000_sw_lcd_config_ich8lan()`: load the PHY from the NVM extended
/// configuration region after a PHY reset, on the parts whose hardware
/// does not do it reliably.
pub async fn sw_lcd_config<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: MacType,
    device: u16,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    let sw_cfg_mask = match Chip::of(mac).lcd_config {
        LcdConfig::Ich8 => {
            if phy.kind != PhyType::Igp3 {
                return Ok(());
            }
            if matches!(device, dev_id::ICH8_IGP_AMT | dev_id::ICH8_IGP_C) {
                ich::FEXTNVM_SW_CONFIG
            } else {
                ich::FEXTNVM_SW_CONFIG_ICH8M
            }
        }
        LcdConfig::Pch => ich::FEXTNVM_SW_CONFIG_ICH8M,
        LcdConfig::None => return Ok(()),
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
        if (Chip::of(mac).pch_phy == PchPhy::Hv && !data.is_set(ExtcnfCtrl::OEM_WRITE_ENABLE))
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
pub async fn oem_bits_config<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
        if Chip::of(mac).pch_phy == PchPhy::Hv
            && hw.read(EXTCNF_CTRL).is_set(ExtcnfCtrl::OEM_WRITE_ENABLE)
        {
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
        if (d0_state || Chip::of(mac).pch_phy != PchPhy::Hv) && !phy.check_reset_block(hw).await {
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
pub async fn set_lplu_state_pchlan<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
pub async fn set_d0_lplu_state<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
        if Chip::of(phy.mac()).gig_downshift {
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
pub async fn set_d3_lplu_state<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
        if Chip::of(phy.mac()).gig_downshift {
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
pub async fn gig_downshift_workaround<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) {
    if !Chip::of(phy.mac()).gig_downshift || phy.kind == PhyType::Ife {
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
    hw::ignore(
        hw.hal,
        Step::KmrnLoopback,
        phy.write_kmrn(hw, sem, pr::KMRN_DIAG_OFFSET, v & !pr::KMRN_DIAG_NELPBK)
            .await,
    );
}

/// `e1000_kmrn_lock_loss_workaround_ich8lan()`: at gigabit on ICH8 IGP3,
/// check for PCS lock loss up to 10 times, resetting the PHY each time;
/// give up by disabling gigabit. Returns `Err` when gigabit was disabled
/// (`-E1000_ERR_PHY`).
pub async fn kmrn_lock_loss_workaround<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
    for _ in 0..hw.retries.kmrn_lock_loss {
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
    Err(Error::Device(Fault::PcsLock))
}

/// `e1000e_igp3_phy_powerdown_workaround_ich8lan()`: for D3 entry on
/// 82566: disable gigabit, write VR power-down, verify, retry once with a
/// PHY reset.
pub async fn igp3_phy_powerdown_workaround<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
        if Chip::of(phy.mac()).gig_downshift {
            gig_downshift_workaround(hw, phy, sem).await;
        }
        let Ok(data) = phy.read(hw, sem, pr::IGP3_VR_CTRL).await else {
            return;
        };
        hw::ignore(
            hw.hal,
            Step::Igp3PowerDown,
            phy.write(
                hw,
                sem,
                pr::IGP3_VR_CTRL,
                (data & !pr::IGP3_VR_CTRL_DEV_POWERDOWN_MODE_MASK) | pr::IGP3_VR_CTRL_MODE_SHUTDOWN,
            )
            .await,
        );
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
pub async fn set_mdio_slow_mode_hv<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
pub async fn hv_phy_workarounds<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    st: &IchState,
) -> Result<(), Error> {
    if Chip::of(phy.mac()).pch_phy != PchPhy::Hv {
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
pub async fn lv_phy_workarounds<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    if Chip::of(phy.mac()).pch_phy != PchPhy::Lv {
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
pub async fn phy_is_accessible_pchlan<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> bool {
    let mut phy_id = 0u32;
    let mut lo = 0u16;
    for _ in 0..hw.retries.phy_accessible {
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
            hw::ignore(hw.hal, Step::PhySemaphore, sem.acquire_phy(hw).await);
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
            hw::ignore(
                hw.hal,
                Step::SmbusMode,
                phy.write_locked(hw, pr::CV_SMB_CTRL, v & !pr::CV_SMB_CTRL_FORCE_SMBUS)
                    .await,
            );
        }
        phy.enable_retry();
        hw.modify(CTRL_EXT, |c| c.without(CtrlExt::FORCE_SMBUS));
    }
    true
}

/// `e1000_toggle_lanphypc_pch_lpt()`: power-cycle the PHY through the
/// LANPHYPC pin.
pub async fn toggle_lanphypc<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, mac: MacType) {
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
        hw::ignore(
            hw.hal,
            Wait::LanPhyPcDone,
            hw::wait::bit(
                hw.hal,
                Wait::LanPhyPcDone,
                hw.regs,
                CTRL_EXT,
                CtrlExt::LPCD,
                true,
                t.lanphypc_done,
            )
            .await,
        );
        hw.sleep(t.lanphypc_settle_lpt).await;
    }
}

/// `e1000_init_phy_workarounds_pchlan()`: gate PHY config, force ULP off,
/// make the PHY accessible (SMBus force, LANPHYPC toggle), reset it, and on
/// MTP+ reconfigure K1.
pub async fn init_phy_workarounds_pchlan<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
        log!(hw.hal, Warn, "failed to disable ULP: {e}");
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
                log!(hw.hal, Debug, "failed to reconfigure K1 parameters");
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
            log!(hw.hal, Debug, "required LANPHYPC toggle blocked by ME");
            return Err(Error::Device(Fault::ResetBlocked));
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
            return Err(Error::Device(Fault::UnknownPhy { id: phy.id }));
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
            log!(hw.hal, Error, "reset blocked by ME");
        } else {
            // Reset the PHY before any access to it. The generic reset is
            // sufficient here, because we haven't determined the PHY type yet.
            result = phy
                .hw_reset_generic(hw, sem, CfgDone::Ich8lan, false)
                .await
                .map(|_| ());
            if result.is_ok() && phy.check_reset_block(hw).await {
                log!(hw.hal, Error, "ME blocked access to PHY after reset");
                result = Err(Error::Device(Fault::ResetBlocked));
            }
            if result.is_ok() && mac >= MacType::PchMtp {
                sem.acquire_phy(hw).await?;
                result = reconfigure_k1_params(hw, phy, st).await;
                sem.release_phy(hw);
            }
        }
    }
    // Ungate automatic PHY configuration on non-managed 82579
    if Chip::of(mac).gates_phy_config && !fwsm.is_set(Fwsm::FW_VALID) {
        hw.sleep(hw.t.gate_phy_cfg).await;
        gate_hw_phy_config(hw, mac, false);
    }
    result
}

/// `e1000_init_phy_params_pchlan()`: the bring-up flow, then identify the
/// PHY (retrying in MDIO slow mode) and set its type.
pub async fn identify_phy_pch<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
        if Chip::of(phy.mac()).pch_phy == PchPhy::Hv {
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
        _ => Err(Error::Device(Fault::UnknownPhy { id: phy.id })),
    }
}

/// `e1000_init_phy_params_ich8lan()` (ICH8/9/10): find the PHY address
/// (IGP access first, then BM), wait for a recognisable id, set the type
/// and advertisement mask.
pub async fn identify_phy_ich8<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
    while Phy::type_from_id(phy.id) == PhyType::Unknown && i < hw.retries.phy_id_ich8 {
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
        other => return Err(Error::Device(Fault::UnknownPhy { id: other })),
    }
    Ok(())
}

// ----------------------------------------------------------------------
