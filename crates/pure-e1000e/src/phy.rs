//! The PHY: MDIO register access through `MDIC`, the per-family paging
//! schemes, and the PHY-only parts of link setup (Linux `phy.c`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Phy::mdic_read`] / [`Phy::mdic_write`] | `e1000e_read_phy_reg_mdic()` / `e1000e_write_phy_reg_mdic()` |
//! | [`Phy::read`] / [`Phy::write`] | `phy.ops.read_reg` / `write_reg` (acquire, page, access, release) |
//! | [`Phy::read_locked`] / [`Phy::write_locked`] | `*_locked` variants (semaphore already held) |
//! | [`Phy::set_page_igp`] | `e1000_set_page_igp()` |
//! | [`Phy::access_wakeup_reg_bm`] | `e1000_access_phy_wakeup_reg_bm()` and the enable/disable pair |
//! | [`Phy::read_kmrn`] / [`Phy::write_kmrn`] | `e1000e_read_kmrn_reg()` / `e1000e_write_kmrn_reg()` |
//! | [`Phy::get_id`] | `e1000e_get_phy_id()` |
//! | [`Phy::has_link`] | `e1000e_phy_has_link_generic()` |
//! | [`Phy::hw_reset_generic`] | `e1000e_phy_hw_reset_generic()` |
//! | [`Phy::sw_reset`] | `e1000e_phy_sw_reset()` |
//! | [`Phy::setup_autoneg`] | `e1000_phy_setup_autoneg()` |
//! | [`Phy::copper_link_setup_m88`] / [`copper_link_setup_igp`](Phy::copper_link_setup_igp) / [`copper_link_setup_82577`](Phy::copper_link_setup_82577) | the `e1000e_copper_link_setup_*()` family |
//! | [`Phy::check_downshift`] | `e1000e_check_downshift()` |
//! | [`Phy::check_polarity`] | `e1000_check_polarity_{m88,igp,ife,82577}()` |
//! | [`Phy::get_cable_length`] | `e1000e_get_cable_length_{m88,igp_2}()`, `e1000_get_cable_length_82577()` |
//! | [`Phy::power_up`] / [`Phy::power_down`] | `e1000_power_up_phy_copper()` / `e1000_power_down_phy_copper()` |
//! | [`Phy::init_script_igp3`] | `e1000e_phy_init_script_igp3()` |
//!
//! Register numbers are Linux's packed `offset`: `(page << 5) | reg` for
//! registers 0..32 (`PHY_REG()`), with register bits above 5 moved to bit
//! 21 for the wakeup page (`BM_PHY_REG()`); see [`PhyReg`].

use pure_hw::{Hal, log};

use crate::error::{Error, Invalid, Wait};
use crate::hw::Hw;
use crate::quirks::{MacType, PhyType};
use crate::regs::{
    CTRL, Ctrl, FWSM, Fwsm, KMRNCTRLSTA, Kmrn, MANC, MDIC, MDIC_OP_READ, MDIC_OP_WRITE, Manc, Mdic,
};
use crate::sem::Semaphore;

/// Standard MII registers and bits (`include/uapi/linux/mii.h`).
pub mod mii {
    #![allow(missing_docs)]
    pub const BMCR: u32 = 0x00;
    pub const BMSR: u32 = 0x01;
    pub const PHYSID1: u32 = 0x02;
    pub const PHYSID2: u32 = 0x03;
    pub const ADVERTISE: u32 = 0x04;
    pub const LPA: u32 = 0x05;
    pub const EXPANSION: u32 = 0x06;
    pub const CTRL1000: u32 = 0x09;
    pub const STAT1000: u32 = 0x0a;
    pub const ESTATUS: u32 = 0x0f;

    pub const BMCR_RESET: u16 = 0x8000;
    pub const BMCR_LOOPBACK: u16 = 0x4000;
    pub const BMCR_SPEED100: u16 = 0x2000;
    pub const BMCR_ANENABLE: u16 = 0x1000;
    pub const BMCR_PDOWN: u16 = 0x0800;
    pub const BMCR_ISOLATE: u16 = 0x0400;
    pub const BMCR_ANRESTART: u16 = 0x0200;
    pub const BMCR_FULLDPLX: u16 = 0x0100;
    pub const BMCR_SPEED1000: u16 = 0x0040;

    pub const BMSR_LSTATUS: u16 = 0x0004;
    pub const BMSR_ANEGCOMPLETE: u16 = 0x0020;

    pub const ADVERTISE_10HALF: u16 = 0x0020;
    pub const ADVERTISE_10FULL: u16 = 0x0040;
    pub const ADVERTISE_100HALF: u16 = 0x0080;
    pub const ADVERTISE_100FULL: u16 = 0x0100;
    pub const ADVERTISE_PAUSE_CAP: u16 = 0x0400;
    pub const ADVERTISE_PAUSE_ASYM: u16 = 0x0800;
    pub const LPA_10HALF: u16 = 0x0020;
    pub const LPA_10FULL: u16 = 0x0040;
    pub const LPA_100HALF: u16 = 0x0080;
    pub const LPA_100FULL: u16 = 0x0100;
    pub const LPA_PAUSE_CAP: u16 = 0x0400;
    pub const LPA_PAUSE_ASYM: u16 = 0x0800;
    pub const EXPANSION_NWAY: u16 = 0x0001;

    pub const ADVERTISE_1000FULL: u16 = 0x0200;
    pub const ADVERTISE_1000HALF: u16 = 0x0100;
    pub const CTL1000_AS_MASTER: u16 = 0x0800;
    pub const CTL1000_ENABLE_MASTER: u16 = 0x1000;
    pub const LPA_1000LOCALRXOK: u16 = 0x2000;
    pub const LPA_1000REMRXOK: u16 = 0x1000;
}

/// e1000 `ADVERTISE_*` speed/duplex bits (`defines.h`), the driver's own
/// encoding of what to advertise.
pub mod adv {
    #![allow(missing_docs)]
    pub const ADVERTISE_10_HALF: u16 = 0x0001;
    pub const ADVERTISE_10_FULL: u16 = 0x0002;
    pub const ADVERTISE_100_HALF: u16 = 0x0004;
    pub const ADVERTISE_100_FULL: u16 = 0x0008;
    pub const ADVERTISE_1000_HALF: u16 = 0x0010;
    pub const ADVERTISE_1000_FULL: u16 = 0x0020;
    /// `E1000_ALL_SPEED_DUPLEX`.
    pub const ALL_SPEED_DUPLEX: u16 = ADVERTISE_10_HALF
        | ADVERTISE_10_FULL
        | ADVERTISE_100_HALF
        | ADVERTISE_100_FULL
        | ADVERTISE_1000_FULL;
    /// `E1000_ALL_NOT_GIG`.
    pub const ALL_NOT_GIG: u16 =
        ADVERTISE_10_HALF | ADVERTISE_10_FULL | ADVERTISE_100_HALF | ADVERTISE_100_FULL;
    /// `E1000_ALL_100_SPEED`.
    pub const ALL_100_SPEED: u16 = ADVERTISE_100_HALF | ADVERTISE_100_FULL;
    /// `E1000_ALL_10_SPEED`.
    pub const ALL_10_SPEED: u16 = ADVERTISE_10_HALF | ADVERTISE_10_FULL;
    /// `E1000_ALL_HALF_DUPLEX`.
    pub const ALL_HALF_DUPLEX: u16 = ADVERTISE_10_HALF | ADVERTISE_100_HALF;
    /// `AUTONEG_ADVERTISE_SPEED_DEFAULT`.
    pub const DEFAULT: u16 = ALL_SPEED_DUPLEX;
}

/// PHY ids (`defines.h`).
pub mod id {
    #![allow(missing_docs)]
    pub const M88E1000_E: u32 = 0x0141_0C50;
    pub const M88E1000_I: u32 = 0x0141_0C30;
    pub const M88E1011_I: u32 = 0x0141_0C20;
    pub const IGP01E1000_I: u32 = 0x02A8_0380;
    pub const M88E1111_I: u32 = 0x0141_0CC0;
    pub const GG82563_E: u32 = 0x0141_0CA0;
    pub const IGP03E1000_E: u32 = 0x02A8_0390;
    pub const IFE_E: u32 = 0x02A8_0330;
    pub const IFE_PLUS_E: u32 = 0x02A8_0320;
    pub const IFE_C_E: u32 = 0x02A8_0310;
    pub const BME1000_E: u32 = 0x0141_0CB0;
    pub const BME1000_E_R2: u32 = 0x0141_0CB1;
    pub const I82577_E: u32 = 0x0154_0050;
    pub const I82578_E: u32 = 0x004D_D040;
    pub const I82579_E: u32 = 0x0154_0090;
    pub const I217_E: u32 = 0x0154_00A0;
    /// `PHY_REVISION_MASK`.
    pub const REVISION_MASK: u32 = 0xFFFF_FFF0;
}

/// PHY-specific register numbers (`defines.h`, `phy.h`, `ich8lan.h`).
pub mod reg {
    #![allow(missing_docs)]
    use super::PhyReg;

    pub const M88E1000_PHY_SPEC_CTRL: u32 = 0x10;
    pub const M88E1000_PHY_SPEC_STATUS: u32 = 0x11;
    pub const M88E1000_EXT_PHY_SPEC_CTRL: u32 = 0x14;
    pub const M88E1000_PHY_PAGE_SELECT: u32 = 0x1D;
    pub const M88E1000_PHY_GEN_CONTROL: u32 = 0x1E;
    pub const M88E1000_PSCR_POLARITY_REVERSAL: u16 = 0x0002;
    pub const M88E1000_PSCR_MDI_MANUAL_MODE: u16 = 0x0000;
    pub const M88E1000_PSCR_MDIX_MANUAL_MODE: u16 = 0x0020;
    pub const M88E1000_PSCR_AUTO_X_1000T: u16 = 0x0040;
    pub const M88E1000_PSCR_AUTO_X_MODE: u16 = 0x0060;
    pub const M88E1000_PSCR_ASSERT_CRS_ON_TX: u16 = 0x0800;
    pub const M88E1000_PSSR_REV_POLARITY: u16 = 0x0002;
    pub const M88E1000_PSSR_DOWNSHIFT: u16 = 0x0020;
    pub const M88E1000_PSSR_MDIX: u16 = 0x0040;
    pub const M88E1000_PSSR_CABLE_LENGTH: u16 = 0x0380;
    pub const M88E1000_PSSR_CABLE_LENGTH_SHIFT: u16 = 7;
    pub const M88E1000_PSSR_SPEED: u16 = 0xC000;
    pub const M88E1000_PSSR_1000MBS: u16 = 0x8000;
    pub const M88E1000_EPSCR_MASTER_DOWNSHIFT_MASK: u16 = 0x0C00;
    pub const M88E1000_EPSCR_MASTER_DOWNSHIFT_1X: u16 = 0x0000;
    pub const M88E1000_EPSCR_SLAVE_DOWNSHIFT_MASK: u16 = 0x0300;
    pub const M88E1000_EPSCR_SLAVE_DOWNSHIFT_1X: u16 = 0x0100;
    pub const M88E1000_EPSCR_TX_CLK_25: u16 = 0x0070;
    pub const M88EC018_EPSCR_DOWNSHIFT_COUNTER_MASK: u16 = 0x0E00;
    pub const M88EC018_EPSCR_DOWNSHIFT_COUNTER_5X: u16 = 0x0800;
    pub const I82578_EPSCR_DOWNSHIFT_ENABLE: u16 = 0x0020;
    pub const I82578_EPSCR_DOWNSHIFT_COUNTER_MASK: u16 = 0x001C;
    pub const BME1000_PSCR_ENABLE_DOWNSHIFT: u16 = 0x0800;

    pub const IGP01E1000_PHY_PORT_CONFIG: u32 = 0x10;
    pub const IGP01E1000_PHY_PORT_STATUS: u32 = 0x11;
    pub const IGP01E1000_PHY_PORT_CTRL: u32 = 0x12;
    pub const IGP01E1000_PHY_LINK_HEALTH: u32 = 0x13;
    pub const IGP02E1000_PHY_POWER_MGMT: u32 = 0x19;
    pub const IGP01E1000_PHY_PAGE_SELECT: u32 = 0x1F;
    pub const IGP01E1000_PHY_PCS_INIT_REG: u32 = 0x00B4;
    pub const IGP01E1000_PHY_POLARITY_MASK: u16 = 0x0078;
    pub const IGP01E1000_PSCR_AUTO_MDIX: u16 = 0x1000;
    pub const IGP01E1000_PSCR_FORCE_MDI_MDIX: u16 = 0x2000;
    pub const IGP01E1000_PSCFR_SMART_SPEED: u16 = 0x0080;
    pub const IGP02E1000_PM_SPD: u16 = 0x0001;
    pub const IGP02E1000_PM_D0_LPLU: u16 = 0x0002;
    pub const IGP02E1000_PM_D3_LPLU: u16 = 0x0004;
    pub const IGP01E1000_PLHR_SS_DOWNGRADE: u16 = 0x8000;
    pub const IGP01E1000_PSSR_POLARITY_REVERSED: u16 = 0x0002;
    pub const IGP01E1000_PSSR_MDIX: u16 = 0x0800;
    pub const IGP01E1000_PSSR_SPEED_MASK: u16 = 0xC000;
    pub const IGP01E1000_PSSR_SPEED_1000MBPS: u16 = 0xC000;
    pub const IGP02E1000_PHY_AGC_A: u32 = 0x11B1;
    pub const IGP02E1000_PHY_AGC_B: u32 = 0x12B1;
    pub const IGP02E1000_PHY_AGC_C: u32 = 0x14B1;
    pub const IGP02E1000_PHY_AGC_D: u32 = 0x18B1;
    pub const IGP02E1000_AGC_LENGTH_SHIFT: u16 = 9;
    pub const IGP02E1000_AGC_LENGTH_MASK: u16 = 0x7F;
    pub const IGP02E1000_AGC_RANGE: u16 = 15;

    pub const BM_PHY_PAGE_SELECT: u32 = 22;
    pub const BM_PORT_CTRL_PAGE: u16 = 769;
    pub const BM_WUC_PAGE: u16 = 800;
    pub const BM_WUC_ADDRESS_OPCODE: u32 = 0x11;
    pub const BM_WUC_DATA_OPCODE: u32 = 0x12;
    pub const BM_WUC_ENABLE_REG: u32 = 17;
    pub const BM_WUC_ENABLE_BIT: u16 = 1 << 2;
    pub const BM_WUC_HOST_WU_BIT: u16 = 1 << 4;
    pub const BM_WUC_ME_WU_BIT: u16 = 1 << 5;
    pub const BM_PORT_GEN_CFG: PhyReg = PhyReg::new(BM_PORT_CTRL_PAGE, 17);
    pub const BM_CS_STATUS: u32 = 17;
    pub const BM_CS_STATUS_LINK_UP: u16 = 0x0400;
    pub const BM_CS_STATUS_RESOLVED: u16 = 0x0800;
    pub const BM_CS_STATUS_SPEED_MASK: u16 = 0xC000;
    pub const BM_CS_STATUS_SPEED_1000: u16 = 0x8000;

    pub const HV_INTC_FC_PAGE_START: u16 = 768;
    pub const I82578_ADDR_REG: u32 = 29;
    pub const I82577_ADDR_REG: u32 = 16;
    pub const I82577_CFG_REG: u32 = 22;
    pub const I82577_CFG_ASSERT_CRS_ON_TX: u16 = 1 << 15;
    pub const I82577_CFG_ENABLE_DOWNSHIFT: u16 = 3 << 10;
    pub const I82577_PHY_CTRL_2: u32 = 18;
    pub const I82577_PHY_STATUS_2: u32 = 26;
    pub const I82577_PHY_DIAG_STATUS: u32 = 31;
    pub const I82577_PHY_STATUS2_REV_POLARITY: u16 = 0x0400;
    pub const I82577_PHY_STATUS2_MDIX: u16 = 0x0800;
    pub const I82577_PHY_STATUS2_SPEED_MASK: u16 = 0x0300;
    pub const I82577_PHY_STATUS2_SPEED_1000MBPS: u16 = 0x0200;
    pub const I82577_PHY_CTRL2_MANUAL_MDIX: u16 = 0x0200;
    pub const I82577_PHY_CTRL2_AUTO_MDI_MDIX: u16 = 0x0400;
    pub const I82577_PHY_CTRL2_MDIX_CFG_MASK: u16 = 0x0600;
    pub const I82577_DSTATUS_CABLE_LENGTH: u16 = 0x03FC;
    pub const I82577_DSTATUS_CABLE_LENGTH_SHIFT: u16 = 2;
    pub const HV_M_STATUS: PhyReg = PhyReg(26);
    pub const HV_M_STATUS_AUTONEG_COMPLETE: u16 = 0x1000;
    pub const HV_M_STATUS_SPEED_MASK: u16 = 0x0300;
    pub const HV_M_STATUS_SPEED_1000: u16 = 0x0200;
    pub const HV_M_STATUS_SPEED_100: u16 = 0x0100;
    pub const HV_M_STATUS_LINK_UP: u16 = 0x0040;
    pub const HV_LED_CONFIG: PhyReg = PhyReg::new(768, 30);
    pub const HV_MUX_DATA_CTRL: PhyReg = PhyReg::new(776, 16);
    pub const HV_MUX_DATA_CTRL_GEN_TO_MAC: u16 = 0x0400;
    pub const HV_MUX_DATA_CTRL_FORCE_SPEED: u16 = 0x0004;
    pub const HV_SMB_ADDR: PhyReg = PhyReg::new(768, 26);
    pub const HV_SMB_ADDR_MASK: u16 = 0x007F;
    pub const HV_SMB_ADDR_PEC_EN: u16 = 0x0200;
    pub const HV_SMB_ADDR_VALID: u16 = 0x0080;
    pub const HV_SMB_ADDR_FREQ_MASK: u16 = 0x1100;
    pub const HV_SMB_ADDR_FREQ_LOW_SHIFT: u16 = 8;
    pub const HV_SMB_ADDR_FREQ_HIGH_SHIFT: u16 = 12;
    pub const HV_OEM_BITS: PhyReg = PhyReg::new(768, 25);
    pub const HV_OEM_BITS_LPLU: u16 = 0x0004;
    pub const HV_OEM_BITS_GBE_DIS: u16 = 0x0040;
    pub const HV_OEM_BITS_RESTART_AN: u16 = 0x0400;
    pub const HV_KMRN_MODE_CTRL: PhyReg = PhyReg::new(769, 16);
    pub const HV_KMRN_MDIO_SLOW: u16 = 0x0400;
    pub const HV_KMRN_FIFO_CTRLSTA: PhyReg = PhyReg::new(770, 16);
    pub const HV_KMRN_FIFO_CTRLSTA_PREAMBLE_MASK: u16 = 0x7000;
    pub const HV_KMRN_FIFO_CTRLSTA_PREAMBLE_SHIFT: u16 = 12;
    pub const HV_PM_CTRL: PhyReg = PhyReg::new(770, 17);
    pub const HV_PM_CTRL_K1_CLK_REQ: u16 = 0x200;
    pub const HV_PM_CTRL_K1_ENABLE: u16 = 0x4000;
    pub const I217_PLL_CLOCK_GATE_REG: PhyReg = PhyReg::new(772, 28);
    pub const I217_PLL_CLOCK_GATE_MASK: u16 = 0x07FF;
    pub const I217_INBAND_CTRL: PhyReg = PhyReg::new(770, 18);
    pub const I217_INBAND_CTRL_LINK_STAT_TX_TIMEOUT_MASK: u16 = 0x3F00;
    pub const I217_INBAND_CTRL_LINK_STAT_TX_TIMEOUT_SHIFT: u16 = 8;
    pub const I217_PHY_TIMEOUTS_REG: PhyReg = PhyReg::new(770, 21);
    pub const I217_PHY_TIMEOUTS_K1_EXIT_TO_MASK: u16 = 0x0FC0;
    pub const I82579_LPI_CTRL: PhyReg = PhyReg::new(772, 20);
    pub const I82579_LPI_CTRL_100_ENABLE: u16 = 0x2000;
    pub const I82579_LPI_CTRL_1000_ENABLE: u16 = 0x4000;
    pub const I82579_LPI_CTRL_ENABLE_MASK: u16 = 0x6000;
    pub const I82579_EMI_ADDR: u32 = 0x10;
    pub const I82579_EMI_DATA: u32 = 0x11;
    pub const I82579_LPI_UPDATE_TIMER: u16 = 0x4805;
    pub const I82579_MSE_THRESHOLD: u16 = 0x084F;
    pub const I82577_MSE_THRESHOLD: u16 = 0x0887;
    pub const I82579_MSE_LINK_DOWN: u16 = 0x2411;
    pub const I82579_RX_CONFIG: u16 = 0x3412;
    pub const I82579_LPI_PLL_SHUT: u16 = 0x4412;
    pub const I82579_EEE_PCS_STATUS: u16 = 0x182E;
    pub const I82579_EEE_ADVERTISEMENT: u16 = 0x040E;
    pub const I82579_EEE_LP_ABILITY: u16 = 0x040F;
    pub const I82579_EEE_100_SUPPORTED: u16 = 1 << 1;
    pub const I82579_EEE_1000_SUPPORTED: u16 = 1 << 2;
    pub const I82579_LPI_100_PLL_SHUT: u16 = 1 << 2;
    pub const I217_EEE_PCS_STATUS: u16 = 0x9401;
    pub const I217_EEE_ADVERTISEMENT: u16 = 0x8001;
    pub const I217_EEE_LP_ABILITY: u16 = 0x8002;
    pub const I217_RX_CONFIG: u16 = 0xB20C;
    pub const CV_SMB_CTRL: PhyReg = PhyReg::new(769, 23);
    pub const CV_SMB_CTRL_FORCE_SMBUS: u16 = 0x0001;
    pub const I218_ULP_CONFIG1: PhyReg = PhyReg::new(779, 16);
    pub const I218_ULP_CONFIG1_START: u16 = 0x0001;
    pub const I218_ULP_CONFIG1_IND: u16 = 0x0004;
    pub const I218_ULP_CONFIG1_STICKY_ULP: u16 = 0x0010;
    pub const I218_ULP_CONFIG1_INBAND_EXIT: u16 = 0x0020;
    pub const I218_ULP_CONFIG1_WOL_HOST: u16 = 0x0040;
    pub const I218_ULP_CONFIG1_RESET_TO_SMBUS: u16 = 0x0100;
    pub const I218_ULP_CONFIG1_EN_ULP_LANPHYPC: u16 = 0x0400;
    pub const I218_ULP_CONFIG1_DIS_CLR_STICKY_ON_PERST: u16 = 0x0800;
    pub const I218_ULP_CONFIG1_DISABLE_SMB_PERST: u16 = 0x1000;
    pub const IGP3_KMRN_DIAG: PhyReg = PhyReg::new(770, 19);
    pub const IGP3_KMRN_DIAG_PCS_LOCK_LOSS: u16 = 0x0002;
    pub const IGP3_VR_CTRL: PhyReg = PhyReg::new(776, 18);
    pub const IGP3_VR_CTRL_DEV_POWERDOWN_MODE_MASK: u16 = 0x0300;
    pub const IGP3_VR_CTRL_MODE_SHUTDOWN: u16 = 0x0200;
    pub const IFE_PHY_EXTENDED_STATUS_CONTROL: u32 = 0x10;
    pub const IFE_PHY_SPECIAL_CONTROL: u32 = 0x11;
    pub const IFE_PHY_MDIX_CONTROL: u32 = 0x1C;
    pub const IFE_PESC_POLARITY_REVERSED: u16 = 0x0100;
    pub const IFE_PSC_AUTO_POLARITY_DISABLE: u16 = 0x0010;
    pub const IFE_PSC_FORCE_POLARITY: u16 = 0x0020;
    pub const IFE_PMC_MDIX_STATUS: u16 = 0x0020;
    pub const IFE_PMC_FORCE_MDIX: u16 = 0x0040;
    pub const IFE_PMC_AUTO_MDIX: u16 = 0x0080;
    /// 82574 PHY hang check (`82571.h`).
    pub const E1000_BASE1000T_STATUS: u32 = 10;
    pub const E1000_IDLE_ERROR_COUNT_MASK: u16 = 0xFF;
    pub const E1000_RECEIVE_ERROR_COUNTER: u32 = 21;
    pub const E1000_RECEIVE_ERROR_MAX: u16 = 0xFFFF;
    /// Kumeran register offsets (`phy.h`, `80003es2lan.h`).
    pub const KMRN_CTRL_OFFSET: u32 = 0x1;
    pub const KMRN_DIAG_OFFSET: u32 = 0x3;
    pub const KMRN_TIMEOUTS: u32 = 0x4;
    pub const KMRN_K1_CONFIG: u32 = 0x7;
    pub const KMRN_INBAND_PARAM: u32 = 0x9;
    pub const KMRN_HD_CTRL: u32 = 0x10;
    pub const KMRN_K1_ENABLE: u16 = 0x0002;
    pub const KMRN_DIAG_NELPBK: u16 = 0x1000;
    /// `E1000_CABLE_LENGTH_UNDEFINED`.
    pub const CABLE_LENGTH_UNDEFINED: u16 = 0xFF;
    /// `MAX_PHY_REG_ADDRESS`.
    pub const MAX_PHY_REG_ADDRESS: u32 = 0x1F;
    /// `MAX_PHY_MULTI_PAGE_REG`: registers above this need a page select.
    pub const MAX_PHY_MULTI_PAGE_REG: u32 = 0xF;
    /// `E1000_MAX_PHY_ADDR`.
    pub const MAX_PHY_ADDR: u8 = 8;
}

/// A PHY register in Linux's packed form: `(page << 5) | reg` with register
/// bits above 5 at bit 21 (`PHY_REG()`, `BM_PHY_REG()`, `IGP_PAGE_SHIFT`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PhyReg(pub u32);

impl PhyReg {
    /// `PHY_REG(page, reg)` / `BM_PHY_REG(page, reg)`.
    #[must_use]
    pub const fn new(page: u16, reg: u32) -> Self {
        Self((reg & 0x1F) | ((page as u32) << 5) | ((reg & !0x1F) << 16))
    }
    /// `BM_PHY_REG_PAGE(offset)`.
    #[inline]
    #[must_use]
    pub const fn page(self) -> u16 {
        ((self.0 >> 5) & 0xFFFF) as u16
    }
    /// `BM_PHY_REG_NUM(offset)`: the register number including bits
    /// above 5 (wakeup page registers go to 255).
    #[inline]
    #[must_use]
    pub const fn num(self) -> u16 {
        ((self.0 & 0x1F) | ((self.0 >> 16) & !0x1F)) as u16
    }
    /// `MAX_PHY_REG_ADDRESS & offset`: the 5-bit register the MDIC can
    /// address.
    #[inline]
    #[must_use]
    pub const fn mdic_reg(self) -> u8 {
        (self.0 & 0x1F) as u8
    }
}

impl From<u32> for PhyReg {
    fn from(v: u32) -> Self {
        Self(v)
    }
}

/// How registers beyond page 0 are reached, per Linux `phy.ops.read_reg`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Access {
    /// `e1000e_read_phy_reg_m88()`: no paging, the 5-bit register only.
    M88,
    /// `e1000e_read_phy_reg_igp()`: page select through register 31 for
    /// registers above 15; PHY address 1.
    Igp,
    /// `e1000e_read_phy_reg_bm()`: page 800 through the wakeup protocol,
    /// otherwise the PHY address depends on the page (1 for pages >= 768,
    /// else 2) and page select is register 31 (shifted page) or 22.
    Bm,
    /// `e1000e_read_phy_reg_bm2()` (82574/82583): address 1, page select
    /// register 22 with the unshifted page; page 800 via the wakeup protocol.
    Bm2,
    /// `e1000_read_phy_reg_hv()` (PCH+): pages 1..767 are vendor "debug"
    /// registers reached through an address/data port on PHY address 2;
    /// page 800 via wakeup; pages >= 768 on address 1 with shifted select.
    Hv,
}

/// How Linux decides whether firmware blocks PHY reset
/// (`phy.ops.check_reset_block`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResetBlock {
    /// `e1000e_check_reset_block_generic()`: `MANC.BLK_PHY_RST_ON_IDE`.
    Manc,
    /// `e1000_check_reset_block_ich8lan()`: `FWSM.RSPCIPHY` must be set,
    /// polled 30 times.
    FwsmRspciphy,
}

/// How to wait for the MAC to finish configuring the PHY after a reset
/// (`phy.ops.get_cfg_done`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CfgDone {
    /// `e1000e_get_cfg_done_generic()`: `mdelay(10)`.
    Delay,
    /// `e1000_get_cfg_done_82571()`: `EEMNGCTL` config-done bit for the
    /// port.
    Eemngctl,
    /// `e1000_get_cfg_done_ich8lan()`: LAN init done or auto-read done,
    /// clear `PHYRA`, IGP3 script if no EEPROM.
    Ich8lan,
}

/// `enum e1000_ms_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MasterSlave {
    /// Leave the hardware default.
    #[default]
    HwDefault,
    /// Force master.
    ForceMaster,
    /// Force slave.
    ForceSlave,
    /// Auto.
    Auto,
}

/// `enum e1000_smart_speed`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SmartSpeed {
    /// Leave as is.
    #[default]
    Default,
    /// On.
    On,
    /// Off.
    Off,
}

/// `enum e1000_rev_polarity`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Polarity {
    /// Normal.
    #[default]
    Normal,
    /// Reversed.
    Reversed,
    /// Not read yet / not applicable.
    Undefined,
}

/// `enum e1000_1000t_rx_status`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RxStatus1000T {
    /// Receiver not OK.
    NotOk,
    /// Receiver OK.
    Ok,
    /// Not at gigabit.
    #[default]
    Undefined,
}

/// `struct e1000_phy_info`, minus the function pointers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Phy {
    /// PHY type.
    pub kind: PhyType,
    /// `MII_PHYSID1 << 16 | (MII_PHYSID2 & PHY_REVISION_MASK)`.
    pub id: u32,
    /// `MII_PHYSID2 & ~PHY_REVISION_MASK`.
    pub revision: u32,
    /// MDIO address; paging helpers change it, as Linux does.
    pub addr: u8,
    mac: MacType,
    access: Access,
    reset_block: ResetBlock,
    /// What the PHY may advertise (`autoneg_mask`).
    pub autoneg_mask: u16,
    /// What it will advertise (`autoneg_advertised`); 0 means "everything
    /// in the mask".
    pub autoneg_advertised: u16,
    /// MDI/MDI-X option: 0 auto, 1 MDI, 2 MDI-X, 3 auto for 1000BASE-T only.
    pub mdix: u8,
    /// Smart speed option.
    pub smart_speed: SmartSpeed,
    /// Disable automatic polarity correction.
    pub disable_polarity_correction: bool,
    /// Master/slave request.
    pub ms_type: MasterSlave,
    /// Master/slave setting read from the PHY (`original_ms_type`).
    pub original_ms_type: MasterSlave,
    /// MDIC retries after a failed transaction (`retry_count`, 2 on MTP/PTP).
    pub retry_count: u32,
    retry_enabled: bool,
    /// Did SmartSpeed downgrade the link (`speed_downgraded`)?
    pub speed_downgraded: bool,
    /// Cable polarity last read.
    pub cable_polarity: Polarity,
    /// Automatic polarity correction is on (`polarity_correction`).
    pub polarity_correction: bool,
    /// Link is MDI-X.
    pub is_mdix: bool,
    /// Cable length estimate in metres, or `CABLE_LENGTH_UNDEFINED`.
    pub cable_length: u16,
    /// Lower bound of the cable length estimate.
    pub min_cable_length: u16,
    /// Upper bound of the cable length estimate.
    pub max_cable_length: u16,
    /// Local receiver status at gigabit.
    pub local_rx: RxStatus1000T,
    /// Remote receiver status at gigabit.
    pub remote_rx: RxStatus1000T,
}

impl Phy {
    /// The PHY parameters Linux's `init_phy_params_*` set before probing
    /// the id: address 1, the default advertisement mask, the family's
    /// access and reset-block schemes.
    #[must_use]
    pub const fn new(mac: MacType) -> Self {
        let (kind, access, reset_block) = match mac {
            MacType::I82571 | MacType::I82572 => (PhyType::Igp2, Access::Igp, ResetBlock::Manc),
            MacType::I82573 => (PhyType::M88, Access::M88, ResetBlock::Manc),
            MacType::I82574 | MacType::I82583 => (PhyType::Bm, Access::Bm2, ResetBlock::Manc),
            MacType::I80003es2lan => (PhyType::Gg82563, Access::Igp, ResetBlock::Manc),
            MacType::Ich8lan | MacType::Ich9lan | MacType::Ich10lan => {
                (PhyType::Unknown, Access::Igp, ResetBlock::FwsmRspciphy)
            }
            _ => (PhyType::Unknown, Access::Hv, ResetBlock::FwsmRspciphy),
        };
        Self {
            kind,
            id: 0,
            revision: 0,
            addr: 1,
            mac,
            access,
            reset_block,
            autoneg_mask: adv::DEFAULT,
            autoneg_advertised: 0,
            mdix: 0,
            smart_speed: SmartSpeed::Default,
            disable_polarity_correction: false,
            ms_type: MasterSlave::HwDefault,
            original_ms_type: MasterSlave::HwDefault,
            retry_count: if matches!(mac, MacType::PchMtp | MacType::PchPtp) {
                2
            } else {
                0
            },
            retry_enabled: matches!(mac, MacType::PchMtp | MacType::PchPtp),
            speed_downgraded: false,
            cable_polarity: Polarity::Undefined,
            polarity_correction: false,
            is_mdix: false,
            cable_length: reg::CABLE_LENGTH_UNDEFINED,
            min_cable_length: 0,
            max_cable_length: 0,
            local_rx: RxStatus1000T::Undefined,
            remote_rx: RxStatus1000T::Undefined,
        }
    }

    /// The access scheme in use.
    #[must_use]
    pub const fn access(&self) -> Access {
        self.access
    }
    /// Change the access scheme (ICH8 falls back from IGP to BM when the
    /// PHY address cannot be determined; `e1000_init_phy_params_ich8lan()`).
    pub fn set_access(&mut self, a: Access) {
        self.access = a;
    }
    /// The MAC this PHY hangs off.
    #[must_use]
    pub const fn mac(&self) -> MacType {
        self.mac
    }
    /// `e1000e_disable_phy_retry()`.
    pub fn disable_retry(&mut self) {
        self.retry_enabled = false;
    }
    /// `e1000e_enable_phy_retry()`.
    pub fn enable_retry(&mut self) {
        self.retry_enabled = true;
    }

    /// `e1000e_get_phy_type_from_id()`.
    #[must_use]
    pub const fn type_from_id(phy_id: u32) -> PhyType {
        match phy_id {
            id::M88E1000_I | id::M88E1000_E | id::M88E1111_I | id::M88E1011_I => PhyType::M88,
            id::IGP01E1000_I => PhyType::Igp2,
            id::GG82563_E => PhyType::Gg82563,
            id::IGP03E1000_E => PhyType::Igp3,
            id::IFE_E | id::IFE_PLUS_E | id::IFE_C_E => PhyType::Ife,
            id::BME1000_E | id::BME1000_E_R2 => PhyType::Bm,
            id::I82578_E => PhyType::I82578,
            id::I82577_E => PhyType::I82577,
            id::I82579_E => PhyType::I82579,
            id::I217_E => PhyType::I217,
            _ => PhyType::Unknown,
        }
    }

    // ------------------------------------------------------------------
    // MDIC
    // ------------------------------------------------------------------

    /// One MDI transaction with the `READY` poll and the three checks Linux
    /// makes (`READY` set, `ERROR` clear, returned register == requested),
    /// retried `retry_count` times when retries are enabled.
    async fn mdic<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        reg: u8,
        write: Option<u16>,
    ) -> Result<u16, Error> {
        let t = hw.t;
        let retry_max = if self.retry_enabled {
            self.retry_count
        } else {
            0
        };
        let mut attempt = 0;
        loop {
            let mut cmd = Mdic(0)
                .with(Mdic::REG, u32::from(reg))
                .with(Mdic::PHY, u32::from(self.addr));
            cmd = match write {
                Some(v) => cmd
                    .with(Mdic::OP, MDIC_OP_WRITE)
                    .with(Mdic::DATA, u32::from(v)),
                None => cmd.with(Mdic::OP, MDIC_OP_READ),
            };
            hw.write(MDIC, cmd);
            // Poll the ready bit to see if the MDI transaction completed.
            let ready = hw
                .wait_bit(
                    Wait::MdicReady,
                    MDIC,
                    Mdic::READY,
                    true,
                    t.mdic_ready,
                    t.mdic_poll,
                )
                .await;
            // "Allow some time after each MDIC transaction to avoid reading
            // duplicate data in the next MDIC transaction."
            if self.mac == MacType::Pch2lan {
                hw.sleep(t.mdic_pch2lan_gap).await;
            }
            let outcome = match ready {
                Err(e) => Err(e),
                Ok(m) if m.is_set(Mdic::ERROR) => Err(Error::MdicError { reg }),
                Ok(m) if m.get(Mdic::REG) != u32::from(reg) => Err(Error::MdicOffsetMismatch {
                    requested: reg,
                    returned: m.get(Mdic::REG) as u8,
                }),
                Ok(m) => Ok(m.get(Mdic::DATA) as u16),
            };
            match outcome {
                Ok(v) => return Ok(v),
                Err(e) if attempt == retry_max => return Err(e),
                Err(_) => {
                    // "Perform retry on PHY transaction..."
                    attempt += 1;
                    hw.sleep(t.mdic_retry_delay).await;
                }
            }
        }
    }

    /// `e1000e_read_phy_reg_mdic()`: read register `reg` (0..32) at the
    /// current PHY address. No semaphore, no paging.
    pub async fn mdic_read<H: Hal>(&self, hw: &Hw<'_, H>, reg: u32) -> Result<u16, Error> {
        if reg > reg::MAX_PHY_REG_ADDRESS {
            return Err(Invalid::PhyRegister(reg).into());
        }
        self.mdic(hw, reg as u8, None).await
    }

    /// `e1000e_write_phy_reg_mdic()`.
    pub async fn mdic_write<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        reg: u32,
        data: u16,
    ) -> Result<(), Error> {
        if reg > reg::MAX_PHY_REG_ADDRESS {
            return Err(Invalid::PhyRegister(reg).into());
        }
        self.mdic(hw, reg as u8, Some(data)).await.map(|_| ())
    }

    /// `e1000_set_page_igp()`: select `page` (already shifted left by 5)
    /// through register 31 on PHY address 1.
    pub async fn set_page_igp<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        page_shifted: u16,
    ) -> Result<(), Error> {
        self.addr = 1;
        self.mdic_write(hw, reg::IGP01E1000_PHY_PAGE_SELECT, page_shifted)
            .await
    }

    // ------------------------------------------------------------------
    // Paged access, semaphore held by the caller
    // ------------------------------------------------------------------

    /// Read with the semaphore already held (`*_locked`).
    pub async fn read_locked<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        offset: impl Into<PhyReg>,
    ) -> Result<u16, Error> {
        let offset = offset.into();
        match self.access {
            Access::M88 => self.mdic_read(hw, u32::from(offset.mdic_reg())).await,
            Access::Igp => self.igp_locked(hw, offset, None).await,
            Access::Bm => self.bm_locked(hw, offset, None).await,
            Access::Bm2 => self.bm2_locked(hw, offset, None).await,
            Access::Hv => self.hv_locked(hw, offset, None, false).await,
        }
    }

    /// Write with the semaphore already held.
    pub async fn write_locked<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        offset: impl Into<PhyReg>,
        data: u16,
    ) -> Result<(), Error> {
        let offset = offset.into();
        match self.access {
            Access::M88 => {
                self.mdic_write(hw, u32::from(offset.mdic_reg()), data)
                    .await
            }
            Access::Igp => self.igp_locked(hw, offset, Some(data)).await.map(|_| ()),
            Access::Bm => self.bm_locked(hw, offset, Some(data)).await.map(|_| ()),
            Access::Bm2 => self.bm2_locked(hw, offset, Some(data)).await.map(|_| ()),
            Access::Hv => self
                .hv_locked(hw, offset, Some(data), false)
                .await
                .map(|_| ()),
        }
    }

    /// HV read with the semaphore held *and* the page already set
    /// (`e1000_read_phy_reg_page_hv()`).
    pub async fn read_page_hv<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        offset: PhyReg,
    ) -> Result<u16, Error> {
        self.hv_locked(hw, offset, None, true).await
    }
    /// HV write with the semaphore held and the page already set
    /// (`e1000_write_phy_reg_page_hv()`).
    pub async fn write_page_hv<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        offset: PhyReg,
        data: u16,
    ) -> Result<(), Error> {
        self.hv_locked(hw, offset, Some(data), true)
            .await
            .map(|_| ())
    }

    /// `__e1000e_read_phy_reg_igp()` / `__e1000e_write_phy_reg_igp()`.
    async fn igp_locked<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        offset: PhyReg,
        write: Option<u16>,
    ) -> Result<u16, Error> {
        if offset.0 > reg::MAX_PHY_MULTI_PAGE_REG {
            self.mdic_write(hw, reg::IGP01E1000_PHY_PAGE_SELECT, offset.0 as u16)
                .await?;
        }
        let r = u32::from(offset.mdic_reg());
        match write {
            Some(v) => self.mdic_write(hw, r, v).await.map(|()| v),
            None => self.mdic_read(hw, r).await,
        }
    }

    /// `e1000_get_phy_addr_for_bm_page()`.
    #[must_use]
    pub const fn bm_page_addr(page: u16, reg: u32) -> u8 {
        if page >= 768 || (page == 0 && reg == 25) || reg == 31 {
            1
        } else {
            2
        }
    }

    /// `e1000e_read_phy_reg_bm()` / `e1000e_write_phy_reg_bm()`.
    async fn bm_locked<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        offset: PhyReg,
        write: Option<u16>,
    ) -> Result<u16, Error> {
        let page = offset.page();
        if page == reg::BM_WUC_PAGE {
            return self.access_wakeup_reg_bm(hw, offset, write, false).await;
        }
        self.addr = Self::bm_page_addr(page, offset.0);
        if offset.0 > reg::MAX_PHY_MULTI_PAGE_REG {
            // Page select is register 31 for phy address 1 and 22 for phy
            // address 2 and 3. Page select is shifted only for phy address 1.
            let (select, shift) = if self.addr == 1 {
                (reg::IGP01E1000_PHY_PAGE_SELECT, 5)
            } else {
                (reg::BM_PHY_PAGE_SELECT, 0)
            };
            self.mdic_write(hw, select, page << shift).await?;
        }
        let r = u32::from(offset.mdic_reg());
        match write {
            Some(v) => self.mdic_write(hw, r, v).await.map(|()| v),
            None => self.mdic_read(hw, r).await,
        }
    }

    /// `e1000e_read_phy_reg_bm2()` / `e1000e_write_phy_reg_bm2()`.
    async fn bm2_locked<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        offset: PhyReg,
        write: Option<u16>,
    ) -> Result<u16, Error> {
        let page = offset.page();
        if page == reg::BM_WUC_PAGE {
            return self.access_wakeup_reg_bm(hw, offset, write, false).await;
        }
        self.addr = 1;
        if offset.0 > reg::MAX_PHY_MULTI_PAGE_REG {
            self.mdic_write(hw, reg::BM_PHY_PAGE_SELECT, page).await?;
        }
        let r = u32::from(offset.mdic_reg());
        match write {
            Some(v) => self.mdic_write(hw, r, v).await.map(|()| v),
            None => self.mdic_read(hw, r).await,
        }
    }

    /// `e1000_get_phy_addr_for_hv_page()`.
    #[must_use]
    pub const fn hv_page_addr(page: u16) -> u8 {
        if page >= reg::HV_INTC_FC_PAGE_START {
            1
        } else {
            2
        }
    }

    /// `__e1000_read_phy_reg_hv()` / `__e1000_write_phy_reg_hv()`.
    async fn hv_locked<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        offset: PhyReg,
        write: Option<u16>,
        page_set: bool,
    ) -> Result<u16, Error> {
        let mut page = offset.page();
        let r = offset.num();
        let phy_addr = Self::hv_page_addr(page);
        self.addr = phy_addr;
        if page == reg::BM_WUC_PAGE {
            return self.access_wakeup_reg_bm(hw, offset, write, page_set).await;
        }
        if page > 0 && page < reg::HV_INTC_FC_PAGE_START {
            return self.access_debug_regs_hv(hw, offset, write).await;
        }
        if !page_set {
            if page == reg::HV_INTC_FC_PAGE_START {
                page = 0;
            }
            // Workaround MDIO accesses being disabled after entering IEEE
            // Power Down (when bit 11 of the PHY Control register is set)
            if let Some(v) = write
                && self.kind == PhyType::I82578
                && self.revision >= 1
                && self.addr == 2
                && r.trailing_zeros() >= 5
                && v & (1 << 11) != 0
            {
                self.access_debug_regs_hv(hw, PhyReg((1 << 6) | 0x3), Some(0x7EFF))
                    .await?;
            }
            if u32::from(r) > reg::MAX_PHY_MULTI_PAGE_REG {
                self.set_page_igp(hw, page << 5).await?;
                self.addr = phy_addr;
            }
        }
        let rr = u32::from(r) & reg::MAX_PHY_REG_ADDRESS;
        match write {
            Some(v) => self.mdic_write(hw, rr, v).await.map(|()| v),
            None => self.mdic_read(hw, rr).await,
        }
    }

    /// `e1000_access_phy_debug_regs_hv()`: vendor-specific high registers
    /// through an address port and a data port on PHY address 2.
    async fn access_debug_regs_hv<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        offset: PhyReg,
        write: Option<u16>,
    ) -> Result<u16, Error> {
        let addr_reg = if self.kind == PhyType::I82578 {
            reg::I82578_ADDR_REG
        } else {
            reg::I82577_ADDR_REG
        };
        let data_reg = addr_reg + 1;
        self.addr = 2;
        // masking with 0x3F to remove the page from offset
        self.mdic_write(hw, addr_reg, (offset.0 & 0x3F) as u16)
            .await?;
        match write {
            Some(v) => self.mdic_write(hw, data_reg, v).await.map(|()| v),
            None => self.mdic_read(hw, data_reg).await,
        }
    }

    /// `e1000_enable_phy_wakeup_reg_access_bm()`: select page 769, set
    /// 769.17.2 (and clear ME/host wakeup), select page 800. Returns the
    /// original 769.17 to restore.
    pub async fn enable_wakeup_reg_access_bm<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
    ) -> Result<u16, Error> {
        self.addr = 1;
        self.set_page_igp(hw, reg::BM_PORT_CTRL_PAGE << 5).await?;
        let orig = self.mdic_read(hw, reg::BM_WUC_ENABLE_REG).await?;
        // Enable both PHY wakeup mode and Wakeup register page writes.
        // Prevent a power state change by disabling ME and Host PHY wakeup.
        let temp =
            (orig | reg::BM_WUC_ENABLE_BIT) & !(reg::BM_WUC_ME_WU_BIT | reg::BM_WUC_HOST_WU_BIT);
        self.mdic_write(hw, reg::BM_WUC_ENABLE_REG, temp).await?;
        self.set_page_igp(hw, reg::BM_WUC_PAGE << 5).await?;
        Ok(orig)
    }

    /// `e1000_disable_phy_wakeup_reg_access_bm()`: restore 769.17.
    pub async fn disable_wakeup_reg_access_bm<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        orig: u16,
    ) -> Result<(), Error> {
        self.set_page_igp(hw, reg::BM_PORT_CTRL_PAGE << 5).await?;
        self.mdic_write(hw, reg::BM_WUC_ENABLE_REG, orig).await
    }

    /// `e1000_access_phy_wakeup_reg_bm()`: the five-step wakeup register
    /// protocol (enable, address opcode 0x11, data opcode 0x12, disable).
    /// With `page_set` the caller has already enabled access.
    pub async fn access_wakeup_reg_bm<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        offset: PhyReg,
        write: Option<u16>,
        page_set: bool,
    ) -> Result<u16, Error> {
        let r = offset.num();
        // Gig must be disabled for MDIO accesses to Host Wakeup reg page
        // (Linux only logs this; the model exercises it).
        let orig = if page_set {
            0
        } else {
            self.enable_wakeup_reg_access_bm(hw).await?
        };
        // Write the Wakeup register page offset value using opcode 0x11
        self.mdic_write(hw, reg::BM_WUC_ADDRESS_OPCODE, r).await?;
        let v = match write {
            Some(v) => {
                self.mdic_write(hw, reg::BM_WUC_DATA_OPCODE, v).await?;
                v
            }
            None => self.mdic_read(hw, reg::BM_WUC_DATA_OPCODE).await?,
        };
        if !page_set {
            self.disable_wakeup_reg_access_bm(hw, orig).await?;
        }
        Ok(v)
    }

    // ------------------------------------------------------------------
    // Paged access with the semaphore
    // ------------------------------------------------------------------

    /// `e1e_rphy()`: acquire the PHY semaphore, read, release.
    pub async fn read<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        offset: impl Into<PhyReg>,
    ) -> Result<u16, Error> {
        sem.acquire_phy(hw).await?;
        let r = self.read_locked(hw, offset).await;
        sem.release_phy(hw);
        r
    }

    /// `e1e_wphy()`: acquire, write, release.
    pub async fn write<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        offset: impl Into<PhyReg>,
        data: u16,
    ) -> Result<(), Error> {
        sem.acquire_phy(hw).await?;
        let r = self.write_locked(hw, offset, data).await;
        sem.release_phy(hw);
        r
    }

    /// Read-modify-write under one acquire.
    pub async fn modify<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        offset: impl Into<PhyReg>,
        f: impl FnOnce(u16) -> u16,
    ) -> Result<(), Error> {
        let offset = offset.into();
        sem.acquire_phy(hw).await?;
        let r = async {
            let v = self.read_locked(hw, offset).await?;
            self.write_locked(hw, offset, f(v)).await
        }
        .await;
        sem.release_phy(hw);
        r
    }

    // ------------------------------------------------------------------
    // Kumeran
    // ------------------------------------------------------------------

    /// `__e1000_read_kmrn_reg(locked = true)`.
    pub async fn read_kmrn_locked<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        offset: u32,
    ) -> Result<u16, Error> {
        hw.write(
            KMRNCTRLSTA,
            Kmrn(0).with(Kmrn::OFFSET, offset).with(Kmrn::REN, 1),
        );
        hw.flush();
        hw.sleep(hw.t.kmrn_access).await;
        Ok(hw.read(KMRNCTRLSTA).get(Kmrn::DATA) as u16)
    }
    /// `__e1000_write_kmrn_reg(locked = true)`.
    pub async fn write_kmrn_locked<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        offset: u32,
        data: u16,
    ) -> Result<(), Error> {
        hw.write(
            KMRNCTRLSTA,
            Kmrn(0)
                .with(Kmrn::OFFSET, offset)
                .with(Kmrn::DATA, u32::from(data)),
        );
        hw.flush();
        hw.sleep(hw.t.kmrn_access).await;
        Ok(())
    }
    /// `e1000e_read_kmrn_reg()`.
    pub async fn read_kmrn<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        offset: u32,
    ) -> Result<u16, Error> {
        sem.acquire_phy(hw).await?;
        let r = self.read_kmrn_locked(hw, offset).await;
        sem.release_phy(hw);
        r
    }
    /// `e1000e_write_kmrn_reg()`.
    pub async fn write_kmrn<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        offset: u32,
        data: u16,
    ) -> Result<(), Error> {
        sem.acquire_phy(hw).await?;
        let r = self.write_kmrn_locked(hw, offset, data).await;
        sem.release_phy(hw);
        r
    }

    // ------------------------------------------------------------------
    // Identification, link, reset
    // ------------------------------------------------------------------

    /// `e1000e_get_phy_id()`: read `PHYSID1`/`PHYSID2` (twice if the first
    /// result is 0 or all ones), record `id` and `revision`.
    pub async fn get_id<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<u32, Error> {
        for _ in 0..2 {
            let hi = self.read(hw, sem, mii::PHYSID1).await?;
            hw.sleep(hw.t.phy_id_gap).await;
            let lo = self.read(hw, sem, mii::PHYSID2).await?;
            self.id = (u32::from(hi) << 16) | (u32::from(lo) & id::REVISION_MASK);
            self.revision = u32::from(lo) & !id::REVISION_MASK;
            if self.id != 0 && self.id != id::REVISION_MASK {
                break;
            }
        }
        Ok(self.id)
    }

    /// `e1000e_get_phy_id()` with the semaphore already held
    /// (`e1000_phy_is_accessible_pchlan()` uses the locked reads).
    pub async fn get_id_locked<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<u32, Error> {
        let hi = self.read_locked(hw, mii::PHYSID1).await?;
        let lo = self.read_locked(hw, mii::PHYSID2).await?;
        self.id = (u32::from(hi) << 16) | (u32::from(lo) & id::REVISION_MASK);
        self.revision = u32::from(lo) & !id::REVISION_MASK;
        Ok(self.id)
    }

    /// `e1000e_determine_phy_address()`: try every MDIO address until the
    /// id decodes to a known type.
    pub async fn determine_address<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        for addr in 0..reg::MAX_PHY_ADDR {
            self.addr = addr;
            for _ in 0..10 {
                let _ = self.get_id(hw, sem).await;
                if Self::type_from_id(self.id) != PhyType::Unknown {
                    return Ok(());
                }
                hw.sleep(hw.t.phy_addr_probe_gap).await;
            }
        }
        Err(Error::UnknownPhy { id: self.id })
    }

    /// `e1000e_phy_has_link_generic()`: poll `BMSR.LSTATUS` up to
    /// `iterations` times, `interval` apart, reading twice each time
    /// because the link bit is sticky. Returns whether link was seen; a
    /// read failure on the first read is retried after one interval.
    pub async fn has_link<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        iterations: u32,
        interval: core::time::Duration,
    ) -> Result<bool, Error> {
        for _ in 0..iterations {
            if self.read(hw, sem, mii::BMSR).await.is_err() {
                // "another entity may have ownership of the resources, wait
                // and try again"
                hw.sleep(interval).await;
            }
            let status = self.read(hw, sem, mii::BMSR).await?;
            if status & mii::BMSR_LSTATUS != 0 {
                return Ok(true);
            }
            hw.sleep(interval).await;
        }
        Ok(false)
    }

    /// `phy.ops.check_reset_block`: is firmware blocking PHY reset?
    pub async fn check_reset_block<H: Hal>(&self, hw: &Hw<'_, H>) -> bool {
        match self.reset_block {
            ResetBlock::Manc => hw.read(MANC).is_set(Manc::BLK_PHY_RST_ON_IDE),
            ResetBlock::FwsmRspciphy => {
                let t = hw.t;
                hw.wait_bit(
                    Wait::ResetBlock,
                    FWSM,
                    Fwsm::RSPCIPHY,
                    true,
                    t.reset_block,
                    t.reset_block_poll,
                )
                .await
                .is_err()
            }
        }
    }

    /// `e1000e_phy_hw_reset_generic()`: unless blocked, pulse `CTRL.PHY_RST`
    /// under the semaphore, then wait for configuration per `cfg_done`.
    /// Returns `Ok(false)` if the reset was blocked (Linux returns 0 too).
    pub async fn hw_reset_generic<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        cfg_done: CfgDone,
        port_b: bool,
    ) -> Result<bool, Error> {
        if self.check_reset_block(hw).await {
            return Ok(false);
        }
        sem.acquire_phy(hw).await?;
        let ctrl = hw.read(CTRL);
        hw.write(CTRL, ctrl.with(Ctrl::PHY_RST, 1));
        hw.flush();
        hw.sleep(hw.t.phy_reset_assert).await;
        hw.write(CTRL, ctrl);
        hw.flush();
        hw.sleep(hw.t.phy_reset_settle).await;
        sem.release_phy(hw);
        self.get_cfg_done(hw, sem, cfg_done, port_b).await?;
        Ok(true)
    }

    /// `phy.ops.get_cfg_done`.
    pub async fn get_cfg_done<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        cfg_done: CfgDone,
        port_b: bool,
    ) -> Result<(), Error> {
        match cfg_done {
            CfgDone::Delay => {
                hw.sleep(hw.t.phy_cfg_done_generic).await;
                Ok(())
            }
            CfgDone::Eemngctl => crate::i82571::get_cfg_done_82571(hw, port_b).await,
            CfgDone::Ich8lan => crate::ich8lan::get_cfg_done_ich8lan(hw, self, sem).await,
        }
    }

    /// `e1000e_phy_sw_reset()`: set `BMCR.RESET`.
    pub async fn sw_reset<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        self.modify(hw, sem, mii::BMCR, |c| c | mii::BMCR_RESET)
            .await?;
        hw.sleep(core::time::Duration::from_micros(1)).await;
        Ok(())
    }

    /// `e1000e_phy_reset_dsp()`.
    pub async fn reset_dsp<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        self.write(hw, sem, reg::M88E1000_PHY_GEN_CONTROL, 0xC1)
            .await?;
        self.write(hw, sem, reg::M88E1000_PHY_GEN_CONTROL, 0).await
    }

    /// `e1000_power_up_phy_copper()`: clear `BMCR.PDOWN`.
    pub async fn power_up<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        self.modify(hw, sem, mii::BMCR, |c| c & !mii::BMCR_PDOWN)
            .await
    }
    /// `e1000_power_down_phy_copper()`: set `BMCR.PDOWN`.
    pub async fn power_down<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        self.modify(hw, sem, mii::BMCR, |c| c | mii::BMCR_PDOWN)
            .await?;
        hw.sleep(hw.t.power_down_settle).await;
        Ok(())
    }

    // ------------------------------------------------------------------
    // Link configuration (PHY side)
    // ------------------------------------------------------------------

    /// `e1000_set_master_slave_mode()`.
    pub async fn set_master_slave_mode<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        let mut v = self.read(hw, sem, mii::CTRL1000).await?;
        self.original_ms_type = if v & mii::CTL1000_ENABLE_MASTER != 0 {
            if v & mii::CTL1000_AS_MASTER != 0 {
                MasterSlave::ForceMaster
            } else {
                MasterSlave::ForceSlave
            }
        } else {
            MasterSlave::Auto
        };
        match self.ms_type {
            MasterSlave::ForceMaster => v |= mii::CTL1000_ENABLE_MASTER | mii::CTL1000_AS_MASTER,
            MasterSlave::ForceSlave => {
                v |= mii::CTL1000_ENABLE_MASTER;
                v &= !mii::CTL1000_AS_MASTER;
            }
            MasterSlave::Auto => v &= !mii::CTL1000_ENABLE_MASTER,
            MasterSlave::HwDefault => {}
        }
        self.write(hw, sem, mii::CTRL1000, v).await
    }

    /// `e1000e_copper_link_setup_m88()`: CRS on Tx, MDI/MDI-X, polarity,
    /// BM downshift, TX_CLK for old M88 revisions, the two magic register
    /// writes for BM R2, then commit.
    pub async fn copper_link_setup_m88<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        let mut pscr = self.read(hw, sem, reg::M88E1000_PHY_SPEC_CTRL).await?;
        // For BM PHY this bit is downshift enable
        if self.kind != PhyType::Bm {
            pscr |= reg::M88E1000_PSCR_ASSERT_CRS_ON_TX;
        }
        pscr &= !reg::M88E1000_PSCR_AUTO_X_MODE;
        pscr |= match self.mdix {
            1 => reg::M88E1000_PSCR_MDI_MANUAL_MODE,
            2 => reg::M88E1000_PSCR_MDIX_MANUAL_MODE,
            3 => reg::M88E1000_PSCR_AUTO_X_1000T,
            _ => reg::M88E1000_PSCR_AUTO_X_MODE,
        };
        pscr &= !reg::M88E1000_PSCR_POLARITY_REVERSAL;
        if self.disable_polarity_correction {
            pscr |= reg::M88E1000_PSCR_POLARITY_REVERSAL;
        }
        if self.kind == PhyType::Bm {
            // For 82574/82583, first disable then enable downshift
            if self.id == id::BME1000_E_R2 {
                pscr &= !reg::BME1000_PSCR_ENABLE_DOWNSHIFT;
                self.write(hw, sem, reg::M88E1000_PHY_SPEC_CTRL, pscr)
                    .await?;
                self.sw_reset(hw, sem).await?;
            }
            pscr |= reg::BME1000_PSCR_ENABLE_DOWNSHIFT;
        }
        self.write(hw, sem, reg::M88E1000_PHY_SPEC_CTRL, pscr)
            .await?;

        if self.kind == PhyType::M88 && self.revision < 4 && self.id != id::BME1000_E_R2 {
            // Force TX_CLK in the Extended PHY Specific Control Register to 25MHz clock.
            let mut epscr = self.read(hw, sem, reg::M88E1000_EXT_PHY_SPEC_CTRL).await?;
            epscr |= reg::M88E1000_EPSCR_TX_CLK_25;
            if self.revision == 2 && self.id == id::M88E1111_I {
                // 82573L PHY - set the downshift counter to 5x.
                epscr &= !reg::M88EC018_EPSCR_DOWNSHIFT_COUNTER_MASK;
                epscr |= reg::M88EC018_EPSCR_DOWNSHIFT_COUNTER_5X;
            } else {
                epscr &= !(reg::M88E1000_EPSCR_MASTER_DOWNSHIFT_MASK
                    | reg::M88E1000_EPSCR_SLAVE_DOWNSHIFT_MASK);
                epscr |= reg::M88E1000_EPSCR_MASTER_DOWNSHIFT_1X
                    | reg::M88E1000_EPSCR_SLAVE_DOWNSHIFT_1X;
            }
            self.write(hw, sem, reg::M88E1000_EXT_PHY_SPEC_CTRL, epscr)
                .await?;
        }
        if self.kind == PhyType::Bm && self.id == id::BME1000_E_R2 {
            // Set PHY page 0, register 29 to 0x0003; register 30 to 0x0000
            self.write(hw, sem, 29u32, 0x0003).await?;
            self.write(hw, sem, 30u32, 0x0000).await?;
        }
        // Commit the changes (phy.ops.commit = e1000e_phy_sw_reset for
        // M88/BM/82577-class; NULL for IGP).
        if self.has_commit() {
            self.sw_reset(hw, sem).await?;
        }
        if self.kind == PhyType::I82578 {
            // 82578 PHY - set the downshift count to 1x.
            self.modify(hw, sem, reg::M88E1000_EXT_PHY_SPEC_CTRL, |v| {
                (v | reg::I82578_EPSCR_DOWNSHIFT_ENABLE) & !reg::I82578_EPSCR_DOWNSHIFT_COUNTER_MASK
            })
            .await?;
        }
        Ok(())
    }

    /// Does this PHY have a `commit` op (`e1000e_phy_sw_reset`)? Per the
    /// Linux ops tables: M88 (`e82_phy_ops_m88`), BM (`e82_phy_ops_bm`,
    /// and ICH8 BM in `e1000_init_phy_params_ich8lan()`), 82577/82579/I217
    /// (`e1000_init_phy_params_pchlan()`); IGP, IFE and 82578 have none.
    #[must_use]
    pub const fn has_commit(&self) -> bool {
        matches!(
            self.kind,
            PhyType::M88 | PhyType::Bm | PhyType::I82577 | PhyType::I82579 | PhyType::I217
        )
    }

    /// `e1000e_copper_link_setup_igp()` minus the PHY reset and LPLU steps
    /// that need the MAC: MDI/MDI-X and master/slave. The caller
    /// ([`crate::mac::Mac::setup_copper_link`]) does the reset, the 100 ms
    /// settle and `set_d0_lplu_state(false)` first.
    pub async fn copper_link_setup_igp<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        autoneg: bool,
    ) -> Result<(), Error> {
        let mut data = self.read(hw, sem, reg::IGP01E1000_PHY_PORT_CTRL).await?;
        data &= !reg::IGP01E1000_PSCR_AUTO_MDIX;
        match self.mdix {
            1 => data &= !reg::IGP01E1000_PSCR_FORCE_MDI_MDIX,
            2 => data |= reg::IGP01E1000_PSCR_FORCE_MDI_MDIX,
            _ => data |= reg::IGP01E1000_PSCR_AUTO_MDIX,
        }
        self.write(hw, sem, reg::IGP01E1000_PHY_PORT_CTRL, data)
            .await?;
        if autoneg {
            // when autonegotiation advertisement is only 1000Mbps then we
            // should disable SmartSpeed and enable Auto MasterSlave
            // resolution as hardware default.
            if self.autoneg_advertised == adv::ADVERTISE_1000_FULL {
                self.modify(hw, sem, reg::IGP01E1000_PHY_PORT_CONFIG, |v| {
                    v & !reg::IGP01E1000_PSCFR_SMART_SPEED
                })
                .await?;
                self.modify(hw, sem, mii::CTRL1000, |v| v & !mii::CTL1000_ENABLE_MASTER)
                    .await?;
            }
            self.set_master_slave_mode(hw, sem).await?;
        }
        Ok(())
    }

    /// `e1000_copper_link_setup_82577()`: CRS on Tx, downshift, MDI/MDI-X,
    /// master/slave.
    pub async fn copper_link_setup_82577<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        self.modify(hw, sem, reg::I82577_CFG_REG, |v| {
            v | reg::I82577_CFG_ASSERT_CRS_ON_TX | reg::I82577_CFG_ENABLE_DOWNSHIFT
        })
        .await?;
        let mdix = self.mdix;
        self.modify(hw, sem, reg::I82577_PHY_CTRL_2, |v| {
            let v = v & !reg::I82577_PHY_CTRL2_MDIX_CFG_MASK;
            match mdix {
                1 => v,
                2 => v | reg::I82577_PHY_CTRL2_MANUAL_MDIX,
                _ => v | reg::I82577_PHY_CTRL2_AUTO_MDI_MDIX,
            }
        })
        .await?;
        self.set_master_slave_mode(hw, sem).await
    }

    /// `e1000_phy_setup_autoneg()`: program `ADVERTISE` and `CTRL1000` from
    /// `autoneg_advertised` and the flow control mode. Returns the
    /// advertisement word written (for tests and the flow control resolver).
    pub async fn setup_autoneg<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        fc: crate::mac::FcMode,
    ) -> Result<u16, Error> {
        self.autoneg_advertised &= self.autoneg_mask;
        let mut mii_adv = self.read(hw, sem, mii::ADVERTISE).await?;
        let mut ctrl1000 = if self.autoneg_mask & adv::ADVERTISE_1000_FULL != 0 {
            self.read(hw, sem, mii::CTRL1000).await?
        } else {
            0
        };
        mii_adv &= !(mii::ADVERTISE_100FULL
            | mii::ADVERTISE_100HALF
            | mii::ADVERTISE_10FULL
            | mii::ADVERTISE_10HALF);
        ctrl1000 &= !(mii::ADVERTISE_1000HALF | mii::ADVERTISE_1000FULL);
        mii_adv |= advertisement_to_mii(self.autoneg_advertised);
        if self.autoneg_advertised & adv::ADVERTISE_1000_FULL != 0 {
            ctrl1000 |= mii::ADVERTISE_1000FULL;
        }
        mii_adv = apply_fc_to_advertisement(mii_adv, fc)?;
        self.write(hw, sem, mii::ADVERTISE, mii_adv).await?;
        if self.autoneg_mask & adv::ADVERTISE_1000_FULL != 0 {
            self.write(hw, sem, mii::CTRL1000, ctrl1000).await?;
        }
        Ok(mii_adv)
    }

    /// `e1000_copper_link_autoneg()`: bound the advertisement, program it,
    /// restart autoneg; optionally wait for completion
    /// (`autoneg_wait_to_complete`, off in Linux).
    pub async fn copper_link_autoneg<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
        fc: crate::mac::FcMode,
        wait_to_complete: bool,
    ) -> Result<(), Error> {
        self.autoneg_advertised &= self.autoneg_mask;
        if self.autoneg_advertised == 0 {
            self.autoneg_advertised = self.autoneg_mask;
        }
        log!(
            hw.hal,
            Debug,
            "e1000e: reconfiguring auto-neg advertisement {:#x}",
            self.autoneg_advertised
        );
        self.setup_autoneg(hw, sem, fc).await?;
        // Restart auto-negotiation by setting the Auto Neg Enable bit and
        // the Auto Neg Restart bit in the PHY control register.
        self.modify(hw, sem, mii::BMCR, |c| {
            c | mii::BMCR_ANENABLE | mii::BMCR_ANRESTART
        })
        .await?;
        if wait_to_complete {
            self.wait_autoneg(hw, sem).await?;
        }
        Ok(())
    }

    /// `e1000_wait_autoneg()`: poll `BMSR.ANEGCOMPLETE` (double read) up to
    /// `PHY_AUTO_NEG_LIMIT` times. Expiry is not an error ("doesn't
    /// guarantee auto-negotiation has completed").
    pub async fn wait_autoneg<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<bool, Error> {
        let t = hw.t;
        let deadline = hw.hal.now() + t.autoneg_complete;
        loop {
            let _ = self.read(hw, sem, mii::BMSR).await?;
            let s = self.read(hw, sem, mii::BMSR).await?;
            if s & mii::BMSR_ANEGCOMPLETE != 0 {
                return Ok(true);
            }
            if hw.hal.now() >= deadline {
                return Ok(false);
            }
            hw.sleep(t.autoneg_poll).await;
        }
    }

    /// `e1000e_check_downshift()`: record whether SmartSpeed downgraded
    /// the link, for PHYs that report it.
    pub async fn check_downshift<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        let (offset, mask) = match self.kind {
            PhyType::M88 | PhyType::Gg82563 | PhyType::Bm | PhyType::I82578 => {
                (reg::M88E1000_PHY_SPEC_STATUS, reg::M88E1000_PSSR_DOWNSHIFT)
            }
            PhyType::Igp2 | PhyType::Igp3 => (
                reg::IGP01E1000_PHY_LINK_HEALTH,
                reg::IGP01E1000_PLHR_SS_DOWNGRADE,
            ),
            _ => {
                self.speed_downgraded = false;
                return Ok(());
            }
        };
        let v = self.read(hw, sem, offset).await?;
        self.speed_downgraded = v & mask != 0;
        Ok(())
    }

    /// `e1000_check_polarity_{m88,igp,ife,82577}()`.
    pub async fn check_polarity<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<Polarity, Error> {
        let (offset, mask) = match self.kind {
            PhyType::M88 | PhyType::Bm | PhyType::I82578 | PhyType::Gg82563 => (
                reg::M88E1000_PHY_SPEC_STATUS,
                reg::M88E1000_PSSR_REV_POLARITY,
            ),
            PhyType::Igp2 | PhyType::Igp3 => {
                // Polarity is determined based on the speed of our connection.
                let s = self.read(hw, sem, reg::IGP01E1000_PHY_PORT_STATUS).await?;
                if s & reg::IGP01E1000_PSSR_SPEED_MASK == reg::IGP01E1000_PSSR_SPEED_1000MBPS {
                    (
                        reg::IGP01E1000_PHY_PCS_INIT_REG,
                        reg::IGP01E1000_PHY_POLARITY_MASK,
                    )
                } else {
                    (
                        reg::IGP01E1000_PHY_PORT_STATUS,
                        reg::IGP01E1000_PSSR_POLARITY_REVERSED,
                    )
                }
            }
            PhyType::Ife => {
                if self.polarity_correction {
                    (
                        reg::IFE_PHY_EXTENDED_STATUS_CONTROL,
                        reg::IFE_PESC_POLARITY_REVERSED,
                    )
                } else {
                    (reg::IFE_PHY_SPECIAL_CONTROL, reg::IFE_PSC_FORCE_POLARITY)
                }
            }
            PhyType::I82577 | PhyType::I82579 | PhyType::I217 => (
                reg::I82577_PHY_STATUS_2,
                reg::I82577_PHY_STATUS2_REV_POLARITY,
            ),
            _ => {
                self.cable_polarity = Polarity::Undefined;
                return Ok(Polarity::Undefined);
            }
        };
        let v = self.read(hw, sem, offset).await?;
        self.cable_polarity = if v & mask != 0 {
            Polarity::Reversed
        } else {
            Polarity::Normal
        };
        Ok(self.cable_polarity)
    }

    /// `e1000e_get_cable_length_m88()`, `e1000e_get_cable_length_igp_2()`,
    /// `e1000_get_cable_length_82577()`. Records `cable_length` and the
    /// bounds; returns the estimate in metres.
    pub async fn get_cable_length<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<u16, Error> {
        match self.kind {
            PhyType::M88 | PhyType::Bm | PhyType::I82578 | PhyType::Gg82563 => {
                let v = self.read(hw, sem, reg::M88E1000_PHY_SPEC_STATUS).await?;
                let index = ((v & reg::M88E1000_PSSR_CABLE_LENGTH)
                    >> reg::M88E1000_PSSR_CABLE_LENGTH_SHIFT) as usize;
                let (min, max) =
                    m88_cable_length(index).ok_or(Error::Config("M88 cable length index"))?;
                self.min_cable_length = min;
                self.max_cable_length = max;
                self.cable_length = u16::midpoint(min, max);
            }
            PhyType::Igp2 | PhyType::Igp3 => {
                let mut agc = [0u16; 4];
                for (i, r) in [
                    reg::IGP02E1000_PHY_AGC_A,
                    reg::IGP02E1000_PHY_AGC_B,
                    reg::IGP02E1000_PHY_AGC_C,
                    reg::IGP02E1000_PHY_AGC_D,
                ]
                .into_iter()
                .enumerate()
                {
                    agc[i] = self.read(hw, sem, r).await?;
                }
                let (min, max) = igp2_cable_length(agc).ok_or(Error::Config("IGP2 AGC index"))?;
                self.min_cable_length = min;
                self.max_cable_length = max;
                self.cable_length = u16::midpoint(min, max);
            }
            PhyType::I82577 | PhyType::I82579 | PhyType::I217 => {
                let v = self.read(hw, sem, reg::I82577_PHY_DIAG_STATUS).await?;
                let len = (v & reg::I82577_DSTATUS_CABLE_LENGTH)
                    >> reg::I82577_DSTATUS_CABLE_LENGTH_SHIFT;
                if len == reg::CABLE_LENGTH_UNDEFINED {
                    return Err(Error::Config("82577 cable length undefined"));
                }
                self.cable_length = len;
            }
            _ => return Err(Error::Unsupported("cable length for this PHY")),
        }
        Ok(self.cable_length)
    }

    /// `e1000e_phy_init_script_igp3()`: the register script for an IGP3
    /// without an EEPROM.
    pub async fn init_script_igp3<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        for (r, v) in IGP3_INIT_SCRIPT {
            // Linux ignores the return values here.
            let _ = self.write(hw, sem, *r, *v).await;
        }
        Ok(())
    }
}

/// `e1000e_phy_init_script_igp3()` as data.
pub const IGP3_INIT_SCRIPT: &[(u32, u16)] = &[
    (0x2F5B, 0x9018),
    (0x2F52, 0x0000),
    (0x2FB1, 0x8B24),
    (0x2FB2, 0xF8F0),
    (0x2010, 0x10B0),
    (0x2011, 0x0000),
    (0x20DD, 0x249A),
    (0x20DE, 0x00D3),
    (0x28B4, 0x04CE),
    (0x2F70, 0x29E4),
    (0x0000, 0x0140),
    (0x1F30, 0x1606),
    (0x1F31, 0xB814),
    (0x1F35, 0x002A),
    (0x1F3E, 0x0067),
    (0x1F54, 0x0065),
    (0x1F55, 0x002A),
    (0x1F56, 0x002A),
    (0x1F72, 0x3FB0),
    (0x1F76, 0xC0FF),
    (0x1F77, 0x1DEC),
    (0x1F78, 0xF9EF),
    (0x1F79, 0x0210),
    (0x1895, 0x0003),
    (0x1796, 0x0008),
    (0x1798, 0xD008),
    (0x1898, 0xD918),
    (0x187A, 0x0800),
    (0x0019, 0x008D),
    (0x001B, 0x2080),
    (0x0014, 0x0045),
    (0x0000, 0x1340),
];

/// e1000 `ADVERTISE_*` bits to MII `ADVERTISE` register bits
/// (`e1000_phy_setup_autoneg()`'s "Do we want to advertise ..." chain).
#[must_use]
pub const fn advertisement_to_mii(advertised: u16) -> u16 {
    let mut v = 0;
    if advertised & adv::ADVERTISE_10_HALF != 0 {
        v |= mii::ADVERTISE_10HALF;
    }
    if advertised & adv::ADVERTISE_10_FULL != 0 {
        v |= mii::ADVERTISE_10FULL;
    }
    if advertised & adv::ADVERTISE_100_HALF != 0 {
        v |= mii::ADVERTISE_100HALF;
    }
    if advertised & adv::ADVERTISE_100_FULL != 0 {
        v |= mii::ADVERTISE_100FULL;
    }
    // 1000 Mb Half Duplex is never advertised ("request denied!").
    v
}

/// The pause bits of `MII_ADVERTISE` for a flow control mode
/// (`e1000_phy_setup_autoneg()`'s `switch (hw->fc.current_mode)`).
pub fn apply_fc_to_advertisement(mii_adv: u16, fc: crate::mac::FcMode) -> Result<u16, Error> {
    use crate::mac::FcMode;
    Ok(match fc {
        FcMode::None => mii_adv & !(mii::ADVERTISE_PAUSE_ASYM | mii::ADVERTISE_PAUSE_CAP),
        // "there really isn't a way to advertise that we are capable of Rx
        // Pause ONLY": advertise both and turn Tx off after link up.
        FcMode::RxPause | FcMode::Full => {
            mii_adv | mii::ADVERTISE_PAUSE_ASYM | mii::ADVERTISE_PAUSE_CAP
        }
        FcMode::TxPause => (mii_adv | mii::ADVERTISE_PAUSE_ASYM) & !mii::ADVERTISE_PAUSE_CAP,
        FcMode::Default => return Err(Error::Config("flow control param set incorrectly")),
    })
}

/// `e1000_m88_cable_length_table`: `(min, max)` metres for a `PSSR` cable
/// length index, or `None` for index 5+ (undefined).
#[must_use]
pub const fn m88_cable_length(index: usize) -> Option<(u16, u16)> {
    const TABLE: [u16; 7] = [0, 50, 80, 110, 140, 140, reg::CABLE_LENGTH_UNDEFINED];
    if index >= TABLE.len() - 1 {
        return None;
    }
    Some((TABLE[index], TABLE[index + 1]))
}

/// `e1000_igp_2_cable_length_table`.
pub const IGP2_CABLE_LENGTH_TABLE: [u16; 113] = [
    0, 0, 0, 0, 0, 0, 0, 0, 3, 5, 8, 11, 13, 16, 18, 21, 0, 0, 0, 3, 6, 10, 13, 16, 19, 23, 26, 29,
    32, 35, 38, 41, 6, 10, 14, 18, 22, 26, 30, 33, 37, 41, 44, 48, 51, 54, 58, 61, 21, 26, 31, 35,
    40, 44, 49, 53, 57, 61, 65, 68, 72, 75, 79, 82, 40, 45, 51, 56, 61, 66, 70, 75, 79, 83, 87, 91,
    94, 98, 101, 104, 60, 66, 72, 77, 82, 87, 92, 96, 100, 104, 108, 111, 114, 117, 119, 121, 83,
    89, 95, 100, 105, 109, 113, 116, 119, 122, 124, 104, 109, 114, 118, 121, 124,
];

/// `e1000e_get_cable_length_igp_2()` arithmetic: average the four AGC
/// channel readings with the min and max dropped, ±`AGC_RANGE`.
#[must_use]
pub fn igp2_cable_length(agc: [u16; 4]) -> Option<(u16, u16)> {
    let n = IGP2_CABLE_LENGTH_TABLE.len();
    let mut total: u32 = 0;
    let mut min_idx = n - 1;
    let mut max_idx = 0;
    for v in agc {
        let idx =
            ((v >> reg::IGP02E1000_AGC_LENGTH_SHIFT) & reg::IGP02E1000_AGC_LENGTH_MASK) as usize;
        if idx >= n || idx == 0 {
            return None;
        }
        if IGP2_CABLE_LENGTH_TABLE[min_idx] > IGP2_CABLE_LENGTH_TABLE[idx] {
            min_idx = idx;
        }
        if IGP2_CABLE_LENGTH_TABLE[max_idx] < IGP2_CABLE_LENGTH_TABLE[idx] {
            max_idx = idx;
        }
        total += u32::from(IGP2_CABLE_LENGTH_TABLE[idx]);
    }
    total -=
        u32::from(IGP2_CABLE_LENGTH_TABLE[min_idx]) + u32::from(IGP2_CABLE_LENGTH_TABLE[max_idx]);
    let avg = (total / 2) as u16;
    let min = avg.saturating_sub(reg::IGP02E1000_AGC_RANGE);
    let max = avg + reg::IGP02E1000_AGC_RANGE;
    Some((min, max))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn phy_reg_packing_matches_linux_macros() {
        // PHY_REG(769, 17) = (769 << 5) | 17
        let r = PhyReg::new(769, 17);
        assert_eq!(r.0, 0x6031);
        assert_eq!(r.page(), 769);
        assert_eq!(r.num(), 17);
        assert_eq!(r.mdic_reg(), 17);
        // BM_RAR_L(0) = BM_PHY_REG(800, 16); BM_MTA(0) = BM_PHY_REG(800, 128)
        let mta = PhyReg::new(800, 128);
        assert_eq!(mta.page(), 800);
        assert_eq!(mta.num(), 128);
        assert_eq!(mta.mdic_reg(), 0);
        assert_eq!(mta.0, (800 << 5) | (128 << 16));
        let p = PhyReg::new(800, 19 + (3 << 2));
        assert_eq!(p.num(), 31);
        assert_eq!(Phy::bm_page_addr(800, 0), 1);
        assert_eq!(Phy::bm_page_addr(0, 25), 1);
        assert_eq!(Phy::bm_page_addr(0, 16), 2);
        assert_eq!(Phy::bm_page_addr(5, 31), 1);
        assert_eq!(Phy::hv_page_addr(768), 1);
        assert_eq!(Phy::hv_page_addr(767), 2);
    }

    #[test]
    fn type_from_id() {
        assert_eq!(Phy::type_from_id(id::BME1000_E_R2), PhyType::Bm);
        assert_eq!(Phy::type_from_id(id::IGP01E1000_I), PhyType::Igp2);
        assert_eq!(Phy::type_from_id(id::I217_E), PhyType::I217);
        assert_eq!(Phy::type_from_id(0), PhyType::Unknown);
        let p = Phy::new(MacType::I82574);
        assert_eq!((p.kind, p.access(), p.addr), (PhyType::Bm, Access::Bm2, 1));
        let p = Phy::new(MacType::PchLpt);
        assert_eq!(p.access(), Access::Hv);
        assert!(Phy::new(MacType::PchMtp).retry_enabled);
    }

    #[test]
    fn advertisement_and_fc_bits() {
        assert_eq!(advertisement_to_mii(adv::ALL_SPEED_DUPLEX), 0x01E0);
        assert_eq!(advertisement_to_mii(adv::ADVERTISE_1000_FULL), 0);
        assert_eq!(
            apply_fc_to_advertisement(0x01E0, crate::mac::FcMode::Full).unwrap(),
            0x01E0 | 0x0C00
        );
        assert_eq!(
            apply_fc_to_advertisement(0x0DE0, crate::mac::FcMode::None).unwrap(),
            0x01E0
        );
        assert_eq!(
            apply_fc_to_advertisement(0x0DE0, crate::mac::FcMode::TxPause).unwrap(),
            0x09E0
        );
        assert!(apply_fc_to_advertisement(0, crate::mac::FcMode::Default).is_err());
    }

    #[test]
    fn cable_length_tables() {
        assert_eq!(m88_cable_length(0), Some((0, 50)));
        assert_eq!(m88_cable_length(4), Some((140, 140)));
        // index 5 is "> 140 m": Linux reports 140..UNDEFINED; only 6+ is an error.
        assert_eq!(m88_cable_length(5), Some((140, 255)));
        assert_eq!(m88_cable_length(6), None);
        // All four channels at index 40 (value 37): avg of the middle two = 37.
        let v = 40u16 << 9;
        assert_eq!(igp2_cable_length([v; 4]), Some((22, 52)));
        assert_eq!(igp2_cable_length([0; 4]), None);
        assert_eq!(IGP2_CABLE_LENGTH_TABLE.len(), 113);
    }
}
