//! Power-on and power-off sequences, as [`Op`] tables.
//!
//! * RTL8852A: Linux's own table form, `rtw8852a_pwron[]` /
//!   `rtw8852a_pwroff[]` (`struct rtw89_pwr_cfg`), with the SDIO and USB
//!   rows dropped (this is the PCIe driver) and the cut masks kept as
//!   [`Cond::Cv`] rows.
//! * RTL8852B: `rtw8852b_pwr_on_func()` / `rtw8852b_pwr_off_func()`
//!   (with `rtw8852b_pwr_sps_ana()` and `rtw8852b_pwr_sps_dig_off()`).
//! * RTL8851B: `rtw8851b_pwr_on_func()` / `rtw8851b_pwr_off_func()`.
//!
//! RTL8852C and RTL8922A have no rows yet (their functions are longer and
//! touch the BE register block); their [`ChipInfo`](crate::chip::ChipInfo)
//! says so and [`Controller::power_on`](crate::ctrl::Controller::power_on)
//! returns `Unsupported::Sequence` for them.
//!
//! The PCIe-only branches (`if (rtwdev->hci.type == RTW89_HCI_TYPE_PCIE)`)
//! are unconditional here; USB/SDIO branches are dropped.

#![allow(clippy::wildcard_imports)] // the register bit names are a table

use crate::prog::{Cond, Op};
use crate::regs::{
    AFE_LDO_CTRL, CMAC_FUNC_EN, DMAC_FUNC_EN, EECS_EESK_FUNC_SEL,
    GPIO0_16_EECS_EESK_LED1_PULL_LOW_EN, PMC_DBG_CTRL2, SPS_ANA_ON_CTRL2, SPS_DIG_OFF_CTRL0,
    SPS_DIG_ON_CTRL0, SPSANA_ON_CTRL1, SPSLDO_ON_CTRL1, SYS_ADIE_PAD_PWR_CTRL, SYS_FUNC_EN,
    SYS_ISO_CTRL, SYS_PW_CTRL, SYS_SDIO_CTRL, SYS_SWR_CTRL1, WLAN_XTAL_SI_CONFIG, WLLPS_CTRL,
    WLRF_CTRL, bits::*,
};

const fn o(r: hw::mmio::Reg<u32>) -> u32 {
    r.offset as u32
}

/// `PWR_CV_MSK_A`.
const CV_A: u8 = 1 << 0;
/// `PWR_CV_MSK_B`.
const CV_B: u8 = 1 << 1;
/// `CHIP_CAV`.
pub const CHIP_CAV: u8 = 0;
/// `CHIP_CBV`.
pub const CHIP_CBV: u8 = 1;

/// `XTAL_SI_*` registers and bits (`mac.h`): the crystal serial-interface space.
#[allow(missing_docs)]
pub mod xtal {
    pub const ANAPAR_WL: u8 = 0x90;
    pub const SRAM_CTRL: u8 = 0xa1;
    pub const XTAL_XMD_2: u8 = 0x24;
    pub const XTAL_XMD_4: u8 = 0x26;
    pub const XTAL_DRV: u8 = 0x15;
    pub const WL_RFC_S0: u8 = 0x80;
    pub const WL_RFC_S1: u8 = 0x81;
    pub const SRAM2RFC: u8 = 1 << 7;
    pub const GND_SHDN_WL: u8 = 1 << 6;
    pub const SHDN_WL: u8 = 1 << 5;
    pub const RFC2RF: u8 = 1 << 4;
    pub const OFF_EI: u8 = 1 << 3;
    pub const OFF_WEI: u8 = 1 << 2;
    pub const PON_EI: u8 = 1 << 1;
    pub const PON_WEI: u8 = 1 << 0;
    pub const SRAM_DIS: u8 = 1 << 1;
    pub const LDO_LPS: u8 = 0x7 << 4;
    pub const LPS_CAP: u8 = 0xf;
    pub const DRV_LATCH: u8 = 1 << 4;
    pub const RF00: u8 = 1 << 0;
    pub const RF10: u8 = 1 << 0;
}
use xtal as x;

const fn si(offset: u8, val: u8, mask: u8) -> Op {
    Op::XtalSi { offset, val, mask }
}

const fn w8(addr: u32, msk: u8, val: u8) -> Op {
    Op::W8 { addr, msk, val }
}

/// `rtw8852a_pwron[]` (PCIe rows).
pub const RTL8852A_ON: &[Op] = &[
    Op::If(Cond::Cv(CV_B), &[w8(0x00c6, 1 << 6, 1 << 6)]),
    w8(0x0005, (1 << 4) | (1 << 3), 0),
    w8(0x0005, 1 << 7, 0),
    w8(0x0005, 1 << 2, 0),
    Op::Poll8 {
        addr: 0x0006,
        msk: 1 << 1,
        val: 1 << 1,
    },
    w8(0x0006, 1 << 0, 1 << 0),
    w8(0x0005, 1 << 0, 1 << 0),
    Op::Poll8 {
        addr: 0x0005,
        msk: 1 << 0,
        val: 0,
    },
    w8(0x0088, 1 << 0, 1 << 0),
    w8(0x0088, 1 << 0, 0),
    w8(0x0088, 1 << 0, 1 << 0),
    w8(0x0088, 1 << 0, 0),
    w8(0x0088, 1 << 0, 1 << 0),
    w8(0x0083, 1 << 6, 0),
    w8(0x0080, 1 << 5, 1 << 5),
    w8(0x0024, 0x1f, 0),
    w8(0x02a0, 1 << 1, 1 << 1),
    w8(0x02a2, (1 << 7) | (1 << 6) | (1 << 5), 0),
    w8(0x0071, 1 << 4, 0),
    Op::If(
        Cond::Cv(CV_A),
        &[
            w8(0x0010, 1 << 2, 1 << 2),
            w8(0x02a0, (1 << 7) | (1 << 6), 0),
        ],
    ),
];

/// `rtw8852a_pwroff[]` (PCIe rows).
pub const RTL8852A_OFF: &[Op] = &[
    w8(0x02f0, 0xff, 0),
    w8(0x02f1, 0xff, 0),
    w8(0x0006, 1 << 0, 1 << 0),
    w8(0x0002, (1 << 1) | (1 << 0), 0),
    w8(0x0082, (1 << 1) | (1 << 0), 0),
    w8(0x0005, 1 << 1, 1 << 1),
    Op::Poll8 {
        addr: 0x0005,
        msk: 1 << 1,
        val: 0,
    },
    w8(0x0091, 1 << 0, 0),
    w8(0x0092, 1 << 4, 1 << 4),
    w8(0x0005, 1 << 2, 1 << 2),
];

/// The `R_AX_DMAC_FUNC_EN` bits every AX power-on function sets last.
pub const DMAC_FUNC_ALL: u32 = B_AX_MAC_FUNC_EN
    | B_AX_DMAC_FUNC_EN
    | B_AX_MPDU_PROC_EN
    | B_AX_WD_RLS_EN
    | B_AX_DLE_WDE_EN
    | B_AX_TXPKT_CTRL_EN
    | B_AX_STA_SCH_EN
    | B_AX_DLE_PLE_EN
    | B_AX_PKT_BUF_EN
    | B_AX_DMAC_TBL_EN
    | B_AX_PKT_IN_EN
    | B_AX_DLE_CPUIO_EN
    | B_AX_DISPATCHER_EN
    | B_AX_BBRPT_EN
    | B_AX_MAC_SEC_EN
    | B_AX_DMACREG_GCKEN;

/// The `R_AX_CMAC_FUNC_EN` bits every AX power-on function sets last.
pub const CMAC_FUNC_ALL: u32 = B_AX_CMAC_EN
    | B_AX_CMAC_TXEN
    | B_AX_CMAC_RXEN
    | B_AX_FORCE_CMACREG_GCKEN
    | B_AX_PHYINTF_EN
    | B_AX_CMAC_DMA_EN
    | B_AX_PTCLTOP_EN
    | B_AX_SCHEDULER_EN
    | B_AX_TMAC_EN
    | B_AX_RMAC_EN;

/// The power-state-machine start every 885xB function shares.
macro_rules! pwr_on_head {
    () => {
        [
            Op::Clr32(o(SYS_PW_CTRL), B_AX_AFSM_WLSUS_EN | B_AX_AFSM_PCIE_SUS_EN),
            Op::Set32(o(SYS_PW_CTRL), B_AX_DIS_WLBT_PDNSUSEN_SOPC),
            Op::Set32(o(WLLPS_CTRL), B_AX_DIS_WLBT_LPSEN_LOPC),
            Op::Clr32(o(SYS_PW_CTRL), B_AX_APDM_HPDN),
            Op::Clr32(o(SYS_PW_CTRL), B_AX_APFM_SWLPS),
            Op::Poll32 {
                addr: o(SYS_PW_CTRL),
                mask: B_AX_RDY_SYSPWR,
                set: true,
            },
        ]
    };
}

const PLATFORM_ENABLE_8: u32 = 0x0088;

/// `rtw8852b_pwr_on_func()`.
pub const RTL8852B_ON: &[Op] = &{
    const HEAD: [Op; 6] = pwr_on_head!();
    [
        // linux: rtw8852b_pwr_sps_ana()
        Op::W16(SPS_ANA_ON_CTRL2.offset as u32, RTL8852B_DEFAULT_SPS_ANA),
        HEAD[0],
        HEAD[1],
        HEAD[2],
        HEAD[3],
        HEAD[4],
        HEAD[5],
        Op::Set32(o(AFE_LDO_CTRL), B_AX_AON_OFF_PC_EN),
        Op::Poll32 {
            addr: o(AFE_LDO_CTRL),
            mask: B_AX_AON_OFF_PC_EN,
            set: true,
        },
        // linux: rtw8852b_pwr_sps_dig_off()
        Op::If(
            Cond::Rfe(5),
            &[
                Op::Mask32(o(SPS_DIG_OFF_CTRL0), B_AX_C1_L1_MASK, 0x1),
                Op::Mask32(o(SPS_DIG_OFF_CTRL0), B_AX_C2_L1_MASK, 0x1),
                Op::Mask32(o(SPS_DIG_OFF_CTRL0), B_AX_C3_L1_MASK, 0x2),
                Op::Mask32(o(SPS_DIG_OFF_CTRL0), B_AX_R1_L1_MASK, 0x1),
            ],
        ),
        Op::If(
            Cond::NotRfe(5),
            &[
                Op::Mask32(o(SPS_DIG_OFF_CTRL0), B_AX_C1_L1_MASK, 0x1),
                Op::Mask32(o(SPS_DIG_OFF_CTRL0), B_AX_C3_L1_MASK, 0x3),
            ],
        ),
        Op::Set32(o(SYS_PW_CTRL), B_AX_EN_WLON),
        Op::Set32(o(SYS_PW_CTRL), B_AX_APFN_ONMAC),
        Op::Poll32 {
            addr: o(SYS_PW_CTRL),
            mask: B_AX_APFN_ONMAC,
            set: false,
        },
        Op::Set8(PLATFORM_ENABLE_8, B_AX_PLATFORM_EN as u8),
        Op::Clr8(PLATFORM_ENABLE_8, B_AX_PLATFORM_EN as u8),
        Op::Set8(PLATFORM_ENABLE_8, B_AX_PLATFORM_EN as u8),
        Op::Clr8(PLATFORM_ENABLE_8, B_AX_PLATFORM_EN as u8),
        Op::Set8(PLATFORM_ENABLE_8, B_AX_PLATFORM_EN as u8),
        Op::Clr32(o(SYS_SDIO_CTRL), B_AX_PCIE_CALIB_EN_V1),
        Op::Set32(o(SYS_ADIE_PAD_PWR_CTRL), B_AX_SYM_PADPDN_WL_PTA_1P3),
        si(x::ANAPAR_WL, x::GND_SHDN_WL, x::GND_SHDN_WL),
        Op::Set32(o(SYS_ADIE_PAD_PWR_CTRL), B_AX_SYM_PADPDN_WL_RFC_1P3),
        si(x::ANAPAR_WL, x::SHDN_WL, x::SHDN_WL),
        si(x::ANAPAR_WL, x::OFF_WEI, x::OFF_WEI),
        si(x::ANAPAR_WL, x::OFF_EI, x::OFF_EI),
        si(x::ANAPAR_WL, 0, x::RFC2RF),
        si(x::ANAPAR_WL, x::PON_WEI, x::PON_WEI),
        si(x::ANAPAR_WL, x::PON_EI, x::PON_EI),
        si(x::ANAPAR_WL, 0, x::SRAM2RFC),
        si(x::SRAM_CTRL, 0, x::SRAM_DIS),
        si(x::XTAL_XMD_2, 0, x::LDO_LPS),
        si(x::XTAL_XMD_4, 0, x::LPS_CAP),
        Op::Set32(o(PMC_DBG_CTRL2), B_AX_SYSON_DIS_PMCR_AX_WRMSK),
        Op::Set32(o(SYS_ISO_CTRL), B_AX_ISO_EB2CORE),
        Op::Clr32(o(SYS_ISO_CTRL), B_AX_PWC_EV2EF_B15),
        Op::Delay(1000),
        Op::Clr32(o(SYS_ISO_CTRL), B_AX_PWC_EV2EF_B14),
        Op::Clr32(o(PMC_DBG_CTRL2), B_AX_SYSON_DIS_PMCR_AX_WRMSK),
        Op::If(
            Cond::PowerK,
            &[
                Op::Mask32(o(SPS_DIG_ON_CTRL0), B_AX_VOL_L1_MASK, 0x9),
                Op::Mask32(o(SPS_DIG_ON_CTRL0), B_AX_VREFPFM_L_MASK, 0xa),
            ],
        ),
        Op::If(
            Cond::PowerKCv(CHIP_CBV),
            &[
                Op::Set32(o(PMC_DBG_CTRL2), B_AX_SYSON_DIS_PMCR_AX_WRMSK),
                Op::Mask16(
                    crate::regs::HCI_LDO_CTRL.offset as u32,
                    B_AX_R_AX_VADJ_MASK,
                    0xa,
                ),
                Op::Clr32(o(PMC_DBG_CTRL2), B_AX_SYSON_DIS_PMCR_AX_WRMSK),
            ],
        ),
        Op::Set32(o(DMAC_FUNC_EN), DMAC_FUNC_ALL),
        Op::Set32(o(CMAC_FUNC_EN), CMAC_FUNC_ALL),
        Op::Mask32(
            o(EECS_EESK_FUNC_SEL),
            B_AX_PINMUX_EESK_FUNC_SEL_MASK,
            PINMUX_EESK_FUNC_SEL_BT_LOG,
        ),
    ]
};

/// `rtw8852b_pwr_off_func()`.
pub const RTL8852B_OFF: &[Op] = &[
    Op::W16(SPS_ANA_ON_CTRL2.offset as u32, RTL8852B_DEFAULT_SPS_ANA),
    si(x::ANAPAR_WL, x::RFC2RF, x::RFC2RF),
    si(x::ANAPAR_WL, 0, x::OFF_EI),
    si(x::ANAPAR_WL, 0, x::OFF_WEI),
    si(x::WL_RFC_S0, 0, x::RF00),
    si(x::WL_RFC_S1, 0, x::RF10),
    si(x::ANAPAR_WL, x::SRAM2RFC, x::SRAM2RFC),
    si(x::ANAPAR_WL, 0, x::PON_EI),
    si(x::ANAPAR_WL, 0, x::PON_WEI),
    Op::Set32(o(SYS_PW_CTRL), B_AX_EN_WLON),
    Op::Clr32(o(WLRF_CTRL), B_AX_AFC_AFEDIG),
    Op::Clr8(
        SYS_FUNC_EN.offset as u32,
        B_AX_FEN_BB_GLB_RSTN | B_AX_FEN_BBRSTB,
    ),
    Op::Clr32(o(SYS_ADIE_PAD_PWR_CTRL), B_AX_SYM_PADPDN_WL_RFC_1P3),
    si(x::ANAPAR_WL, 0, x::SHDN_WL),
    Op::Clr32(o(SYS_ADIE_PAD_PWR_CTRL), B_AX_SYM_PADPDN_WL_PTA_1P3),
    si(x::ANAPAR_WL, 0, x::GND_SHDN_WL),
    Op::Set32(o(SYS_PW_CTRL), B_AX_APFM_OFFMAC),
    Op::Poll32 {
        addr: o(SYS_PW_CTRL),
        mask: B_AX_APFM_OFFMAC,
        set: false,
    },
    Op::W32(o(WLLPS_CTRL), SW_LPS_OPTION),
    Op::Set32(o(SYS_SWR_CTRL1), B_AX_SYM_CTRL_SPS_PWMFREQ),
    Op::Mask32(o(SPS_DIG_ON_CTRL0), B_AX_REG_ZCDC_H_MASK, 0x3),
    Op::Set32(o(SYS_PW_CTRL), B_AX_APFM_SWLPS),
];

/// `rtw8851b_pwr_on_func()`. The e-fuse cut-version refinement on a CAV
/// part (`rtw89_read_efuse_ver()`) is not done: the cut is `R_AX_SYS_CFG1`'s.
pub const RTL8851B_ON: &[Op] = &{
    const HEAD: [Op; 6] = pwr_on_head!();
    [
        HEAD[0],
        HEAD[1],
        HEAD[2],
        HEAD[3],
        HEAD[4],
        HEAD[5],
        Op::Set32(o(SYS_PW_CTRL), B_AX_EN_WLON),
        Op::Set32(o(SYS_PW_CTRL), B_AX_APFN_ONMAC),
        Op::Poll32 {
            addr: o(SYS_PW_CTRL),
            mask: B_AX_APFN_ONMAC,
            set: false,
        },
        Op::Set8(PLATFORM_ENABLE_8, B_AX_PLATFORM_EN as u8),
        Op::Clr8(PLATFORM_ENABLE_8, B_AX_PLATFORM_EN as u8),
        Op::Set8(PLATFORM_ENABLE_8, B_AX_PLATFORM_EN as u8),
        Op::Clr8(PLATFORM_ENABLE_8, B_AX_PLATFORM_EN as u8),
        Op::Set8(PLATFORM_ENABLE_8, B_AX_PLATFORM_EN as u8),
        Op::Clr32(o(SYS_SDIO_CTRL), B_AX_PCIE_CALIB_EN_V1),
        si(x::ANAPAR_WL, x::OFF_WEI, x::OFF_WEI),
        si(x::ANAPAR_WL, x::OFF_EI, x::OFF_EI),
        si(x::ANAPAR_WL, 0, x::RFC2RF),
        si(x::ANAPAR_WL, x::PON_WEI, x::PON_WEI),
        si(x::ANAPAR_WL, x::PON_EI, x::PON_EI),
        si(x::ANAPAR_WL, 0, x::SRAM2RFC),
        si(x::SRAM_CTRL, 0, x::SRAM_DIS),
        si(x::XTAL_XMD_2, 0, x::LDO_LPS),
        si(x::XTAL_XMD_4, 0, x::LPS_CAP),
        si(x::XTAL_DRV, 0, x::DRV_LATCH),
        Op::Set32(o(PMC_DBG_CTRL2), B_AX_SYSON_DIS_PMCR_AX_WRMSK),
        Op::Set32(o(SYS_ISO_CTRL), B_AX_ISO_EB2CORE),
        Op::Clr32(o(SYS_ISO_CTRL), B_AX_PWC_EV2EF_B15),
        Op::Delay(1000),
        Op::Clr32(o(SYS_ISO_CTRL), B_AX_PWC_EV2EF_B14),
        Op::Clr32(o(PMC_DBG_CTRL2), B_AX_SYSON_DIS_PMCR_AX_WRMSK),
        Op::Set32(
            o(GPIO0_16_EECS_EESK_LED1_PULL_LOW_EN),
            B_AX_GPIO10_PULL_LOW_EN | B_AX_GPIO16_PULL_LOW_EN_V1,
        ),
        Op::Clr32(o(WLAN_XTAL_SI_CONFIG), B_AX_XTAL_SI_ADDR_NOT_CHK),
        Op::If(
            Cond::NotCv(CHIP_CAV),
            &[
                Op::Set32(o(SPSLDO_ON_CTRL1), B_AX_FPWMDELAY),
                Op::Set32(o(SPSANA_ON_CTRL1), B_AX_FPWMDELAY),
            ],
        ),
        Op::Set32(o(DMAC_FUNC_EN), DMAC_FUNC_ALL),
        Op::Set32(o(CMAC_FUNC_EN), CMAC_FUNC_ALL),
        Op::Mask32(
            o(EECS_EESK_FUNC_SEL),
            B_AX_PINMUX_EESK_FUNC_SEL_MASK,
            PINMUX_EESK_FUNC_SEL_BT_LOG,
        ),
    ]
};

/// `rtw8851b_pwr_off_func()` (with `rtw8851b_patch_swr_pfm2pwm()` on a CAV part).
pub const RTL8851B_OFF: &[Op] = &[
    si(x::ANAPAR_WL, x::RFC2RF, x::RFC2RF),
    si(x::ANAPAR_WL, 0, x::OFF_EI),
    si(x::ANAPAR_WL, 0, x::OFF_WEI),
    si(x::WL_RFC_S0, 0, x::RF00),
    si(x::ANAPAR_WL, x::SRAM2RFC, x::SRAM2RFC),
    si(x::ANAPAR_WL, 0, x::PON_EI),
    si(x::ANAPAR_WL, 0, x::PON_WEI),
    Op::Set32(o(WLAN_XTAL_SI_CONFIG), B_AX_XTAL_SI_ADDR_NOT_CHK),
    Op::Set32(o(SYS_PW_CTRL), B_AX_EN_WLON),
    Op::Clr32(o(WLRF_CTRL), B_AX_AFC_AFEDIG),
    Op::Clr8(
        SYS_FUNC_EN.offset as u32,
        B_AX_FEN_BB_GLB_RSTN | B_AX_FEN_BBRSTB,
    ),
    Op::Set32(o(SYS_PW_CTRL), B_AX_APFM_OFFMAC),
    Op::Poll32 {
        addr: o(SYS_PW_CTRL),
        mask: B_AX_APFM_OFFMAC,
        set: false,
    },
    Op::W32(o(WLLPS_CTRL), SW_LPS_OPTION),
    Op::If(
        Cond::Cv(1 << CHIP_CAV),
        &[
            Op::Set32(o(SYS_PW_CTRL), B_AX_SOP_PWMM_DSWR),
            Op::Set32(o(SYS_PW_CTRL), B_AX_SOP_ASWRM),
            Op::Set32(o(WLLPS_CTRL), B_AX_LPSOP_DSWRM),
            Op::Set32(o(WLLPS_CTRL), B_AX_LPSOP_ASWRM),
        ],
    ),
    Op::If(
        Cond::NotCv(CHIP_CAV),
        &[
            Op::Set32(o(SPSLDO_ON_CTRL1), B_AX_FPWMDELAY),
            Op::Set32(o(SPSANA_ON_CTRL1), B_AX_FPWMDELAY),
        ],
    ),
    Op::Set32(o(SYS_PW_CTRL), B_AX_APFM_SWLPS),
];

#[cfg(test)]
mod tests {
    use super::*;
    use crate::prog::contiguous;

    fn polls(ops: &[Op], f: &mut impl FnMut(u32)) {
        for op in ops {
            match *op {
                Op::Poll32 { mask, .. } => f(mask),
                Op::Poll8 { msk, .. } => f(u32::from(msk)),
                Op::If(_, inner) => {
                    for op in inner {
                        assert!(!matches!(op, Op::If(..)), "nested If");
                    }
                    polls(inner, f);
                }
                _ => {}
            }
        }
    }

    /// The interpreter waits on a field: every polled mask must be one run of bits.
    #[test]
    fn every_poll_is_a_field() {
        for t in [
            RTL8852A_ON,
            RTL8852A_OFF,
            RTL8852B_ON,
            RTL8852B_OFF,
            RTL8851B_ON,
            RTL8851B_OFF,
        ] {
            polls(t, &mut |m| assert!(contiguous(m), "poll mask {m:#x}"));
        }
    }
}
