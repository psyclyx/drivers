//! PCH power features (Linux `ich8lan.c`): the EMI registers and EEE,
//! Kumeran K1 and its workarounds, and ULP entry and exit.

use crate::chip::{Chip, PchPhy};
use crate::ctx::Hw;
use crate::error::{Error, Fault, Step, Wait};
use crate::phy::{CfgDone, Phy, PhyReg, mii, reg as pr};
use crate::quirks::{MacType, PhyType};
use crate::regs::{
    self, CTRL, CTRL_EXT, Ctrl, CtrlExt, FEXT, FEXTNVM4, FEXTNVM6, FEXTNVM7, FEXTNVM12, FWSM, Fwsm,
    H2ME, STATUS, Status, ich,
};
use crate::sem::Semaphore;
use hw::{Diag, Mmio, Sleep, log};

use super::phy::toggle_lanphypc;
use super::{IchState, UlpState};

// EMI, EEE
// ----------------------------------------------------------------------

/// `e1000_read_emi_reg_locked()`.
pub async fn read_emi_reg_locked<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    addr: u16,
) -> Result<u16, Error> {
    phy.write_locked(hw, pr::I82579_EMI_ADDR, addr).await?;
    phy.read_locked(hw, pr::I82579_EMI_DATA).await
}
/// `e1000_write_emi_reg_locked()`.
pub async fn write_emi_reg_locked<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    addr: u16,
    data: u16,
) -> Result<(), Error> {
    phy.write_locked(hw, pr::I82579_EMI_ADDR, addr).await?;
    phy.write_locked(hw, pr::I82579_EMI_DATA, data).await
}

/// `e1000_set_eee_pchlan()`: enable EEE for the speeds both ends support,
/// unless disabled; clear the LPI-received bits.
pub async fn set_eee_pchlan<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
pub async fn configure_k1<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &Phy,
    k1_enable: bool,
) -> Result<(), Error> {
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
pub async fn k1_gig_workaround_hv<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    link: bool,
    st: &IchState,
) -> Result<(), Error> {
    if Chip::of(phy.mac()).pch_phy != PchPhy::Hv {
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
pub async fn k1_workaround_lv<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    if Chip::of(phy.mac()).pch_phy != PchPhy::Lv {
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
pub async fn k1_workaround_lpt_lp<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
            hw.sleep(hw.t.k1_pll_settle).await;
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
pub async fn reconfigure_k1_params<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
    hw.sleep(hw.t.k1_phypd_settle).await;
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
// ULP
// ----------------------------------------------------------------------

/// `e1000e_force_smbus()`: PHY and MAC to SMBus mode. Semaphore held.
pub async fn force_smbus<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
) -> Result<(), Error> {
    phy.disable_retry();
    let r = phy.read_locked(hw, pr::CV_SMB_CTRL).await;
    let v = match r {
        Ok(v) => v,
        Err(e) => {
            phy.enable_retry();
            return Err(e);
        }
    };
    hw::ignore(
        hw.hal,
        Step::SmbusMode,
        phy.write_locked(hw, pr::CV_SMB_CTRL, v | pr::CV_SMB_CTRL_FORCE_SMBUS)
            .await,
    );
    phy.enable_retry();
    hw.modify(CTRL_EXT, |c| c.with(CtrlExt::FORCE_SMBUS, 1));
    Ok(())
}

/// `e1000_enable_ulp_lpt_lp()`: enter Ultra Low Power (link down, LPT+).
/// With ME present, ask firmware; otherwise do it by software.
pub async fn enable_ulp_lpt_lp<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
        let r = hw::wait::until(
            hw.hal,
            Wait::CableDisconnected,
            t.cable_disconnected,
            || {
                if hw.read(STATUS).is_set(Status::LU) {
                    return Some(Err(()));
                }
                (hw.read(FEXT) & ich::FEXT_PHY_CABLE_DISCONNECTED != 0).then_some(Ok(()))
            },
        )
        .await;
        match r {
            Ok(Err(())) => return Err(Error::Device(Fault::LinkDuringUlp)),
            Ok(Ok(())) => {}
            Err(_) => log!(hw.hal, Debug, "CABLE_DISCONNECTED not set after 5 s"),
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
pub async fn disable_ulp_lpt_lp<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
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
        hw::wait::bit(
            hw.hal,
            Wait::UlpCfgDone,
            hw.regs,
            FWSM,
            Fwsm::ULP_CFG_DONE,
            false,
            t.ulp_cfg_done,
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
        hw::ignore(
            hw.hal,
            Step::SmbusMode,
            phy.write_locked(hw, pr::CV_SMB_CTRL, smb & !pr::CV_SMB_CTRL_FORCE_SMBUS)
                .await,
        );
        phy.enable_retry();
        // Unforce SMBus mode in MAC
        hw.modify(CTRL_EXT, |c| c.without(CtrlExt::FORCE_SMBUS));
        // When ULP mode was previously entered, K1 was disabled by the
        // hardware. Re-Enable K1 in the PHY when exiting ULP.
        let pm = phy.read_locked(hw, pr::HV_PM_CTRL).await?;
        hw::ignore(
            hw.hal,
            Step::UlpExit,
            phy.write_locked(hw, pr::HV_PM_CTRL, pm | pr::HV_PM_CTRL_K1_ENABLE)
                .await,
        );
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
        hw::ignore(
            hw.hal,
            Step::UlpExit,
            phy.write_locked(hw, pr::I218_ULP_CONFIG1, cfg).await,
        );
        // Commit ULP changes by starting auto ULP configuration
        hw::ignore(
            hw.hal,
            Step::UlpExit,
            phy.write_locked(hw, pr::I218_ULP_CONFIG1, cfg | pr::I218_ULP_CONFIG1_START)
                .await,
        );
        // Clear Disable SMBus Release on PERST# in MAC
        hw.modify(FEXTNVM7, |v| v & !ich::FEXTNVM7_DISABLE_SMB_PERST);
        Ok(())
    }
    .await;
    sem.release_phy(hw);
    if r.is_ok() && force {
        // e1000_phy_hw_reset(hw); msleep(50) -- the generic reset suffices
        // here because the PHY type is not known yet in the probe path.
        hw::ignore(
            hw.hal,
            Step::PhyReset,
            phy.hw_reset_generic(hw, sem, CfgDone::Ich8lan, false).await,
        );
        hw.sleep(t.ulp_force_settle).await;
    }
    if r.is_ok() {
        st.ulp_state = UlpState::Off;
    }
    r
}

// ----------------------------------------------------------------------
