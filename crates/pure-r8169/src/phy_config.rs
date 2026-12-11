//! `r8169_phy_config.c`: every `*_hw_phy_config()` as a `const` table of
//! [`PhyOp`]s keyed on [`MacVersion`], and the one interpreter that runs
//! them ([`run`]). The tables are transcribed row for row from Linux; the
//! few sequences with data-dependent branches
//! (`rtl8168d_1_common()`, the e-fuse check of `rtl8168d_{1,2}`,
//! `rtl8168g_1`'s two reads, `rtl8168h_2`'s ADC bias and `rlen`) are
//! [`PhyOp::Custom`] steps implemented next to the tables.
//!
//! Firmware (`r8169_apply_firmware()`) is applied where Linux applies it,
//! from the blob the caller parsed with [`Firmware::parse`]; without a blob
//! the step is skipped, as Linux skips it when `request_firmware()` failed.

use pure_hw::{Hal, log};

use crate::access::{efuse_read, mac_ocp_read, mac_ocp_write};
use crate::error::Error;
use crate::fw::{self, Firmware};
use crate::hw::Hw;
use crate::phy::{Phy, PhyFw, mii};
use crate::quirks::MacVersion;

/// One step of a PHY configuration sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyOp {
    /// `phy_write(reg, val)`.
    W(u8, u16),
    /// `phy_write_paged(page, reg, val)`.
    WP(u16, u8, u16),
    /// `phy_modify_paged(page, reg, mask, set)`.
    MP(u16, u8, u16, u16),
    /// `phy_modify(reg, mask, set)`.
    M(u8, u16, u16),
    /// `phy_set_bits(reg, bits)`.
    Set(u8, u16),
    /// `phy_clear_bits(reg, bits)`.
    Clr(u8, u16),
    /// `r8168d_modify_extpage(extpage, reg, mask, val)`.
    ExtPage(u16, u8, u16, u16),
    /// `r8168d_phy_param(parm, mask, val)`.
    D(u16, u16, u16),
    /// `r8168g_phy_param(parm, mask, val)`.
    G(u16, u16, u16),
    /// `rtl8125_phy_param(parm, mask, val)`.
    P25(u16, u16, u16),
    /// `rtl_writephy_batch()`: a `struct phy_reg` table.
    Batch(&'static [(u8, u16)]),
    /// `phy_write(reg, val)` `n` times.
    Repeat(u8, u16, u8),
    /// `phy_write_mmd(devad, reg, val)`.
    MmdW(u8, u16, u16),
    /// `r8169_apply_firmware()`.
    Fw,
    /// `rtl8168d_apply_firmware_cond(val)`.
    FwCond(u16),
    /// `msleep(ms)`.
    DelayMs(u32),
    /// A data-dependent sequence.
    Custom(Custom),
    /// A shared sub-table.
    Sub(&'static [PhyOp]),
}

/// The data-dependent sequences.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Custom {
    /// `rtl8168d_{1,2}_hw_phy_config()`: `if (rtl8168d_efuse_read(tp, 0x01)
    /// == 0xb1) rtl8168d_1_common() else { phy_write_paged(2, 5, x);
    /// r8168d_phy_param(0x8330, 0xffff, x) }`.
    D1Efuse(u16),
    /// `rtl8168d_1_common()`.
    D1Common,
    /// `rtl8168g_1_hw_phy_config()`'s two conditional modifies on page `0xa46`.
    G1Cond,
    /// `rtl8168h_2_hw_phy_config()`: ADC bias `ioffset` and the `rlen` TX LPF level.
    H2Ioffset,
}

use PhyOp::{
    Batch, Clr, Custom as Cu, D, DelayMs, ExtPage, Fw, FwCond, G, M, MP, MmdW, P25, Repeat, Set,
    Sub, W, WP,
};

const BIT0: u16 = 1 << 0;
const BIT1: u16 = 1 << 1;
const BIT2: u16 = 1 << 2;
const BIT3: u16 = 1 << 3;
const BIT4: u16 = 1 << 4;
const BIT6: u16 = 1 << 6;
const BIT7: u16 = 1 << 7;
const BIT8: u16 = 1 << 8;
const BIT10: u16 = 1 << 10;
const BIT11: u16 = 1 << 11;
const BIT12: u16 = 1 << 12;
const BIT13: u16 = 1 << 13;
const BIT14: u16 = 1 << 14;
const BIT15: u16 = 1 << 15;

/// `LINK_SPEED_10M_PLL_OFF`.
pub const LINK_SPEED_10M_PLL_OFF: u16 = BIT0;
/// `ALDPS_PLL_OFF`.
pub const ALDPS_PLL_OFF: u16 = BIT1;

// ---------------------------------------------------------------------------
// Shared helpers
// ---------------------------------------------------------------------------

/// `rtl8168f_config_eee_phy()`.
pub const F_CONFIG_EEE: &[PhyOp] = &[ExtPage(0x0020, 0x15, 0, BIT8), D(0x8b85, 0, BIT13)];
/// `rtl8168g_config_eee_phy()`.
pub const G_CONFIG_EEE: &[PhyOp] = &[MP(0x0a43, 0x11, 0, BIT4)];
/// `rtl8168h_config_eee_phy()`.
pub const H_CONFIG_EEE: &[PhyOp] = &[
    Sub(G_CONFIG_EEE),
    MP(0xa4a, 0x11, 0x0000, 0x0200),
    MP(0xa42, 0x14, 0x0000, 0x0080),
];
/// `rtl8125_common_config_eee_phy()`.
pub const R8125_COMMON_CONFIG_EEE: &[PhyOp] = &[
    MP(0xa6d, 0x14, 0x0010, 0x0000),
    MP(0xa42, 0x14, 0x0080, 0x0000),
    MP(0xa4a, 0x11, 0x0200, 0x0000),
];
/// `rtl8125_config_eee_phy()`.
pub const R8125_CONFIG_EEE: &[PhyOp] = &[Sub(G_CONFIG_EEE), Sub(R8125_COMMON_CONFIG_EEE)];
/// `rtl8168g_disable_aldps()`.
pub const G_DISABLE_ALDPS: PhyOp = MP(0x0a43, 0x10, BIT2, 0);
/// `rtl8168g_enable_gphy_10m()`.
pub const G_ENABLE_GPHY_10M: PhyOp = MP(0x0a44, 0x11, 0, BIT11);
/// `rtl8168g_phy_adjust_10m_aldps()`.
pub const G_ADJUST_10M_ALDPS: &[PhyOp] = &[
    MP(0x0bcc, 0x14, BIT8, 0),
    MP(0x0a44, 0x11, 0, BIT7 | BIT6),
    G(0x8084, 0x6000, 0x0000),
    MP(0x0a43, 0x10, 0x0000, 0x1003),
];
/// `rtl8125_legacy_force_mode()`.
pub const R8125_LEGACY_FORCE_MODE: PhyOp = MP(0xa5b, 0x12, BIT15, 0);

// ---------------------------------------------------------------------------
// PCI devices
// ---------------------------------------------------------------------------

/// `rtl8169s_hw_phy_config()`.
pub const RTL8169S: &[PhyOp] = &[Batch(&[
    (0x1f, 0x0001),
    (0x06, 0x006e),
    (0x08, 0x0708),
    (0x15, 0x4000),
    (0x18, 0x65c7),
    (0x1f, 0x0001),
    (0x03, 0x00a1),
    (0x02, 0x0008),
    (0x01, 0x0120),
    (0x00, 0x1000),
    (0x04, 0x0800),
    (0x04, 0x0000),
    (0x03, 0xff41),
    (0x02, 0xdf60),
    (0x01, 0x0140),
    (0x00, 0x0077),
    (0x04, 0x7800),
    (0x04, 0x7000),
    (0x03, 0x802f),
    (0x02, 0x4f02),
    (0x01, 0x0409),
    (0x00, 0xf0f9),
    (0x04, 0x9800),
    (0x04, 0x9000),
    (0x03, 0xdf01),
    (0x02, 0xdf20),
    (0x01, 0xff95),
    (0x00, 0xba00),
    (0x04, 0xa800),
    (0x04, 0xa000),
    (0x03, 0xff41),
    (0x02, 0xdf20),
    (0x01, 0x0140),
    (0x00, 0x00bb),
    (0x04, 0xb800),
    (0x04, 0xb000),
    (0x03, 0xdf41),
    (0x02, 0xdc60),
    (0x01, 0x6340),
    (0x00, 0x007d),
    (0x04, 0xd800),
    (0x04, 0xd000),
    (0x03, 0xdf01),
    (0x02, 0xdf20),
    (0x01, 0x100a),
    (0x00, 0xa0ff),
    (0x04, 0xf800),
    (0x04, 0xf000),
    (0x1f, 0x0000),
    (0x0b, 0x0000),
    (0x00, 0x9200),
])];

/// `rtl8169sb_hw_phy_config()`.
pub const RTL8169SB: &[PhyOp] = &[WP(0x0002, 0x01, 0x90d0)];

/// `rtl8169scd_hw_phy_config()`.
pub const RTL8169SCD: &[PhyOp] = &[Batch(&[
    (0x1f, 0x0001),
    (0x04, 0x0000),
    (0x03, 0x00a1),
    (0x02, 0x0008),
    (0x01, 0x0120),
    (0x00, 0x1000),
    (0x04, 0x0800),
    (0x04, 0x9000),
    (0x03, 0x802f),
    (0x02, 0x4f02),
    (0x01, 0x0409),
    (0x00, 0xf099),
    (0x04, 0x9800),
    (0x04, 0xa000),
    (0x03, 0xdf01),
    (0x02, 0xdf20),
    (0x01, 0xff95),
    (0x00, 0xba00),
    (0x04, 0xa800),
    (0x04, 0xf000),
    (0x03, 0xdf01),
    (0x02, 0xdf20),
    (0x01, 0x101a),
    (0x00, 0xa0ff),
    (0x04, 0xf800),
    (0x04, 0x0000),
    (0x1f, 0x0000),
    (0x1f, 0x0001),
    (0x10, 0xf41b),
    (0x14, 0xfb54),
    (0x18, 0xf5c7),
    (0x1f, 0x0000),
    (0x1f, 0x0001),
    (0x17, 0x0cc0),
    (0x1f, 0x0000),
])];

/// `rtl8169sce_hw_phy_config()`.
pub const RTL8169SCE: &[PhyOp] = &[Batch(&[
    (0x1f, 0x0001),
    (0x04, 0x0000),
    (0x03, 0x00a1),
    (0x02, 0x0008),
    (0x01, 0x0120),
    (0x00, 0x1000),
    (0x04, 0x0800),
    (0x04, 0x9000),
    (0x03, 0x802f),
    (0x02, 0x4f02),
    (0x01, 0x0409),
    (0x00, 0xf099),
    (0x04, 0x9800),
    (0x04, 0xa000),
    (0x03, 0xdf01),
    (0x02, 0xdf20),
    (0x01, 0xff95),
    (0x00, 0xba00),
    (0x04, 0xa800),
    (0x04, 0xf000),
    (0x03, 0xdf01),
    (0x02, 0xdf20),
    (0x01, 0x101a),
    (0x00, 0xa0ff),
    (0x04, 0xf800),
    (0x04, 0x0000),
    (0x1f, 0x0000),
    (0x1f, 0x0001),
    (0x0b, 0x8480),
    (0x1f, 0x0000),
    (0x1f, 0x0001),
    (0x18, 0x67c7),
    (0x04, 0x2000),
    (0x03, 0x002f),
    (0x02, 0x4360),
    (0x01, 0x0109),
    (0x00, 0x3022),
    (0x04, 0x2800),
    (0x1f, 0x0000),
    (0x1f, 0x0001),
    (0x17, 0x0cc0),
    (0x1f, 0x0000),
])];

// ---------------------------------------------------------------------------
// PCI-E devices
// ---------------------------------------------------------------------------

/// `rtl8168bef_hw_phy_config()`.
pub const RTL8168BEF: &[PhyOp] = &[WP(0x0001, 0x10, 0xf41b)];
/// `rtl8168cp_1_hw_phy_config()`.
pub const RTL8168CP_1: &[PhyOp] = &[W(0x1d, 0x0f00), WP(0x0002, 0x0c, 0x1ec8)];
/// `rtl8168cp_2_hw_phy_config()`.
pub const RTL8168CP_2: &[PhyOp] = &[
    Set(0x14, 1 << 5),
    Set(0x0d, 1 << 5),
    WP(0x0001, 0x1d, 0x3d98),
];
/// `rtl8168c_1_hw_phy_config()`.
pub const RTL8168C_1: &[PhyOp] = &[
    Batch(&[
        (0x1f, 0x0001),
        (0x12, 0x2300),
        (0x1f, 0x0002),
        (0x00, 0x88d4),
        (0x01, 0x82b1),
        (0x03, 0x7002),
        (0x08, 0x9e30),
        (0x09, 0x01f0),
        (0x0a, 0x5500),
        (0x0c, 0x00c8),
        (0x1f, 0x0003),
        (0x12, 0xc096),
        (0x16, 0x000a),
        (0x1f, 0x0000),
        (0x1f, 0x0000),
        (0x09, 0x2000),
        (0x09, 0x0000),
    ]),
    Set(0x14, 1 << 5),
    Set(0x0d, 1 << 5),
];
/// `rtl8168c_2_hw_phy_config()`.
pub const RTL8168C_2: &[PhyOp] = &[
    Batch(&[
        (0x1f, 0x0001),
        (0x12, 0x2300),
        (0x03, 0x802f),
        (0x02, 0x4f02),
        (0x01, 0x0409),
        (0x00, 0xf099),
        (0x04, 0x9800),
        (0x04, 0x9000),
        (0x1d, 0x3d98),
        (0x1f, 0x0002),
        (0x0c, 0x7eb8),
        (0x06, 0x0761),
        (0x1f, 0x0003),
        (0x16, 0x0f0a),
        (0x1f, 0x0000),
    ]),
    Set(0x16, BIT0),
    Set(0x14, 1 << 5),
    Set(0x0d, 1 << 5),
];
/// `rtl8168c_3_hw_phy_config()`.
pub const RTL8168C_3: &[PhyOp] = &[
    Batch(&[
        (0x1f, 0x0001),
        (0x12, 0x2300),
        (0x1d, 0x3d98),
        (0x1f, 0x0002),
        (0x0c, 0x7eb8),
        (0x06, 0x5461),
        (0x1f, 0x0003),
        (0x16, 0x0f0a),
        (0x1f, 0x0000),
    ]),
    Set(0x16, BIT0),
    Set(0x14, 1 << 5),
    Set(0x0d, 1 << 5),
];

/// `rtl8168d_1_phy_reg_init_0`.
pub const RTL8168D_1_INIT_0: &[(u8, u16)] = &[
    // Channel Estimation
    (0x1f, 0x0001),
    (0x06, 0x4064),
    (0x07, 0x2863),
    (0x08, 0x059c),
    (0x09, 0x26b4),
    (0x0a, 0x6a19),
    (0x0b, 0xdcc8),
    (0x10, 0xf06d),
    (0x14, 0x7f68),
    (0x18, 0x7fd9),
    (0x1c, 0xf0ff),
    (0x1d, 0x3d9c),
    (0x1f, 0x0003),
    (0x12, 0xf49f),
    (0x13, 0x070b),
    (0x1a, 0x05ad),
    (0x14, 0x94c0),
    // Tx Error Issue: Enhance line driver power
    (0x1f, 0x0002),
    (0x06, 0x5561),
    (0x1f, 0x0005),
    (0x05, 0x8332),
    (0x06, 0x5561),
    // Can not link to 1Gbps with bad cable: SNR threshold 21.07dB -> 19.04dB
    (0x1f, 0x0001),
    (0x17, 0x0cc0),
    (0x1f, 0x0000),
    (0x0d, 0xf880),
];

/// `rtl8168d_1_hw_phy_config()`.
pub const RTL8168D_1: &[PhyOp] = &[
    Batch(RTL8168D_1_INIT_0),
    // Rx Error Issue: Fine Tune Switching regulator parameter
    W(0x1f, 0x0002),
    M(0x0b, 0x00ef, 0x0010),
    M(0x0c, 0x5d00, 0xa200),
    Cu(Custom::D1Efuse(0x6662)),
    // RSET couple improve
    W(0x1f, 0x0002),
    Set(0x0d, 0x0300),
    Set(0x0f, 0x0010),
    // Fine tune PLL performance
    W(0x1f, 0x0002),
    M(0x02, 0x0600, 0x0100),
    Clr(0x03, 0xe000),
    W(0x1f, 0x0000),
    FwCond(0xbf00),
];

/// `rtl8168d_2_hw_phy_config()`.
pub const RTL8168D_2: &[PhyOp] = &[
    Batch(RTL8168D_1_INIT_0),
    Cu(Custom::D1Efuse(0x2642)),
    // Fine tune PLL performance
    W(0x1f, 0x0002),
    M(0x02, 0x0600, 0x0100),
    Clr(0x03, 0xe000),
    W(0x1f, 0x0000),
    // Switching regulator Slew rate
    MP(0x0002, 0x0f, 0x0000, 0x0017),
    FwCond(0xb300),
];

/// `rtl8168d_4_hw_phy_config()`.
pub const RTL8168D_4: &[PhyOp] = &[
    WP(0x0001, 0x17, 0x0cc0),
    ExtPage(0x002d, 0x18, 0xffff, 0x0040),
    Set(0x0d, 1 << 5),
];

/// `rtl8168e_1_hw_phy_config()`.
pub const RTL8168E_1: &[PhyOp] = &[
    Fw,
    // Enable Delay cap
    D(0x8b80, 0xffff, 0xc896),
    // Channel estimation fine tune
    Batch(&[
        (0x1f, 0x0001),
        (0x0b, 0x6c20),
        (0x07, 0x2872),
        (0x1c, 0xefff),
        (0x1f, 0x0003),
        (0x14, 0x6420),
        (0x1f, 0x0000),
    ]),
    // Update PFM & 10M TX idle timer
    ExtPage(0x002f, 0x15, 0xffff, 0x1919),
    ExtPage(0x00ac, 0x18, 0xffff, 0x0006),
    // DCO enable for 10M IDLE Power
    ExtPage(0x0023, 0x17, 0x0000, 0x0006),
    // For impedance matching
    MP(0x0002, 0x08, 0x7f00, 0x8000),
    // PHY auto speed down
    ExtPage(0x002d, 0x18, 0x0000, 0x0050),
    Set(0x14, BIT15),
    D(0x8b86, 0x0000, 0x0001),
    D(0x8b85, 0x2000, 0x0000),
    ExtPage(0x0020, 0x15, 0x1100, 0x0000),
    WP(0x0006, 0x00, 0x5a00),
    MmdW(mii::MDIO_MMD_AN, mii::MDIO_AN_EEE_ADV, 0x0000),
];

/// `rtl8168e_2_hw_phy_config()`.
pub const RTL8168E_2: &[PhyOp] = &[
    Fw,
    // Enable Delay cap
    ExtPage(0x00ac, 0x18, 0xffff, 0x0006),
    // Channel estimation fine tune
    WP(0x0003, 0x09, 0xa20f),
    // Green Setting
    D(0x8b5b, 0xffff, 0x9222),
    D(0x8b6d, 0xffff, 0x8000),
    D(0x8b76, 0xffff, 0x8000),
    // For 4-corner performance improve
    W(0x1f, 0x0005),
    W(0x05, 0x8b80),
    Set(0x17, 0x0006),
    W(0x1f, 0x0000),
    // PHY auto speed down
    ExtPage(0x002d, 0x18, 0x0000, 0x0010),
    Set(0x14, BIT15),
    // improve 10M EEE waveform
    D(0x8b86, 0x0000, 0x0001),
    // Improve 2-pair detection performance
    D(0x8b85, 0x0000, 0x4000),
    Sub(F_CONFIG_EEE),
    // Green feature
    W(0x1f, 0x0003),
    Set(0x19, BIT0),
    Set(0x10, BIT10),
    W(0x1f, 0x0000),
    MP(0x0005, 0x01, 0, BIT8),
];

/// `rtl8168f_hw_phy_config()` (the common part).
pub const RTL8168F_COMMON: &[PhyOp] = &[
    // For 4-corner performance improve
    D(0x8b80, 0x0000, 0x0006),
    // PHY auto speed down
    ExtPage(0x002d, 0x18, 0x0000, 0x0010),
    Set(0x14, BIT15),
    // Improve 10M EEE waveform
    D(0x8b86, 0x0000, 0x0001),
    Sub(F_CONFIG_EEE),
];

/// `rtl8168f_1_hw_phy_config()`.
pub const RTL8168F_1: &[PhyOp] = &[
    Fw,
    // Channel estimation fine tune
    WP(0x0003, 0x09, 0xa20f),
    // Modify green table for giga & fnet
    D(0x8b55, 0xffff, 0x0000),
    D(0x8b5e, 0xffff, 0x0000),
    D(0x8b67, 0xffff, 0x0000),
    D(0x8b70, 0xffff, 0x0000),
    ExtPage(0x0078, 0x17, 0xffff, 0x0000),
    ExtPage(0x0078, 0x19, 0xffff, 0x00fb),
    // Modify green table for 10M
    D(0x8b79, 0xffff, 0xaa00),
    // Disable hiimpedance detection (RTCT)
    WP(0x0003, 0x01, 0x328a),
    Sub(RTL8168F_COMMON),
    // Improve 2-pair detection performance
    D(0x8b85, 0x0000, 0x4000),
];

/// `rtl8168f_2_hw_phy_config()`.
pub const RTL8168F_2: &[PhyOp] = &[Fw, Sub(RTL8168F_COMMON)];

/// `rtl8411_hw_phy_config()`.
pub const RTL8411: &[PhyOp] = &[
    Fw,
    Sub(RTL8168F_COMMON),
    // Improve 2-pair detection performance
    D(0x8b85, 0x0000, 0x4000),
    // Channel estimation fine tune
    WP(0x0003, 0x09, 0xa20f),
    // Modify green table for giga & fnet
    D(0x8b55, 0xffff, 0x0000),
    D(0x8b5e, 0xffff, 0x0000),
    D(0x8b67, 0xffff, 0x0000),
    D(0x8b70, 0xffff, 0x0000),
    ExtPage(0x0078, 0x17, 0xffff, 0x0000),
    ExtPage(0x0078, 0x19, 0xffff, 0x00aa),
    // Modify green table for 10M
    D(0x8b79, 0xffff, 0xaa00),
    // Disable hiimpedance detection (RTCT)
    WP(0x0003, 0x01, 0x328a),
    // Modify green table for giga
    D(0x8b54, 0x0800, 0x0000),
    D(0x8b5d, 0x0800, 0x0000),
    D(0x8a7c, 0x0100, 0x0000),
    D(0x8a7f, 0x0000, 0x0100),
    D(0x8a82, 0x0100, 0x0000),
    D(0x8a85, 0x0100, 0x0000),
    D(0x8a88, 0x0100, 0x0000),
    // uc same-seed solution
    D(0x8b85, 0x0000, 0x8000),
    // Green feature
    W(0x1f, 0x0003),
    Clr(0x19, BIT0),
    Clr(0x10, BIT10),
    W(0x1f, 0x0000),
];

/// `rtl8168g_1_hw_phy_config()`.
pub const RTL8168G_1: &[PhyOp] = &[
    Fw,
    Cu(Custom::G1Cond),
    // Enable PHY auto speed down
    MP(0x0a44, 0x11, 0, BIT3 | BIT2),
    Sub(G_ADJUST_10M_ALDPS),
    // EEE auto-fallback function
    MP(0x0a4b, 0x11, 0, BIT2),
    // Enable UC LPF tune function
    G(0x8012, 0x0000, 0x8000),
    MP(0x0c42, 0x11, BIT13, BIT14),
    // Improve SWR Efficiency
    W(0x1f, 0x0bcd),
    W(0x14, 0x5065),
    W(0x14, 0xd065),
    W(0x1f, 0x0bc8),
    W(0x11, 0x5655),
    W(0x1f, 0x0bcd),
    W(0x14, 0x1065),
    W(0x14, 0x9065),
    W(0x14, 0x1065),
    W(0x1f, 0x0000),
    G_DISABLE_ALDPS,
    Sub(G_CONFIG_EEE),
];

/// `rtl8168g_2_hw_phy_config()`.
pub const RTL8168G_2: &[PhyOp] = &[Fw, Sub(G_CONFIG_EEE)];

/// `rtl8168h_2_hw_phy_config()`.
pub const RTL8168H_2: &[PhyOp] = &[
    Fw,
    // CHIN EST parameter update
    G(0x808a, 0x003f, 0x000a),
    // enable R-tune & PGA-retune function
    G(0x0811, 0x0000, 0x0800),
    MP(0x0a42, 0x16, 0x0000, 0x0002),
    G_ENABLE_GPHY_10M,
    Cu(Custom::H2Ioffset),
    // disable phy pfm mode
    MP(0x0a44, 0x11, BIT7, 0),
    // disable 10m pll off
    MP(0x0a43, 0x10, BIT0, 0),
    G_DISABLE_ALDPS,
    Sub(G_CONFIG_EEE),
];

/// `rtl8168ep_2_hw_phy_config()`.
pub const RTL8168EP_2: &[PhyOp] = &[
    Sub(G_ADJUST_10M_ALDPS),
    // Enable UC LPF tune function
    G(0x8012, 0x0000, 0x8000),
    // Set rg_sel_sdm_rate
    MP(0x0c42, 0x11, BIT13, BIT14),
    // Channel estimation parameters
    G(0x80f3, 0xff00, 0x8b00),
    G(0x80f0, 0xff00, 0x3a00),
    G(0x80ef, 0xff00, 0x0500),
    G(0x80f6, 0xff00, 0x6e00),
    G(0x80ec, 0xff00, 0x6800),
    G(0x80ed, 0xff00, 0x7c00),
    G(0x80f2, 0xff00, 0xf400),
    G(0x80f4, 0xff00, 0x8500),
    G(0x8110, 0xff00, 0xa800),
    G(0x810f, 0xff00, 0x1d00),
    G(0x8111, 0xff00, 0xf500),
    G(0x8113, 0xff00, 0x6100),
    G(0x8115, 0xff00, 0x9200),
    G(0x810e, 0xff00, 0x0400),
    G(0x810c, 0xff00, 0x7c00),
    G(0x810b, 0xff00, 0x5a00),
    G(0x80d1, 0xff00, 0xff00),
    G(0x80cd, 0xff00, 0x9e00),
    G(0x80d3, 0xff00, 0x0e00),
    G(0x80d5, 0xff00, 0xca00),
    G(0x80d7, 0xff00, 0x8400),
    // Force PWM-mode
    W(0x1f, 0x0bcd),
    W(0x14, 0x5065),
    W(0x14, 0xd065),
    W(0x1f, 0x0bc8),
    W(0x12, 0x00ed),
    W(0x1f, 0x0bcd),
    W(0x14, 0x1065),
    W(0x14, 0x9065),
    W(0x14, 0x1065),
    W(0x1f, 0x0000),
    G_DISABLE_ALDPS,
    Sub(G_CONFIG_EEE),
];

/// `rtl8117_hw_phy_config()`.
pub const RTL8117: &[PhyOp] = &[
    // CHN EST parameters adjust - fnet
    G(0x808e, 0xff00, 0x4800),
    G(0x8090, 0xff00, 0xcc00),
    G(0x8092, 0xff00, 0xb000),
    G(0x8088, 0xff00, 0x6000),
    G(0x808b, 0x3f00, 0x0b00),
    G(0x808d, 0x1f00, 0x0600),
    G(0x808c, 0xff00, 0xb000),
    G(0x80a0, 0xff00, 0x2800),
    G(0x80a2, 0xff00, 0x5000),
    G(0x809b, 0xf800, 0xb000),
    G(0x809a, 0xff00, 0x4b00),
    G(0x809d, 0x3f00, 0x0800),
    G(0x80a1, 0xff00, 0x7000),
    G(0x809f, 0x1f00, 0x0300),
    G(0x809e, 0xff00, 0x8800),
    G(0x80b2, 0xff00, 0x2200),
    G(0x80ad, 0xf800, 0x9800),
    G(0x80af, 0x3f00, 0x0800),
    G(0x80b3, 0xff00, 0x6f00),
    G(0x80b1, 0x1f00, 0x0300),
    G(0x80b0, 0xff00, 0x9300),
    G(0x8011, 0x0000, 0x0800),
    G_ENABLE_GPHY_10M,
    G(0x8016, 0x0000, 0x0400),
    G_DISABLE_ALDPS,
    Sub(H_CONFIG_EEE),
];

/// `rtl8102e_hw_phy_config()`.
pub const RTL8102E: &[PhyOp] = &[
    Set(0x11, BIT12),
    Set(0x19, BIT13),
    Set(0x10, BIT15),
    Batch(&[
        (0x1f, 0x0003),
        (0x08, 0x441d),
        (0x01, 0x9100),
        (0x1f, 0x0000),
    ]),
];

/// `rtl8401_hw_phy_config()`.
pub const RTL8401: &[PhyOp] = &[Set(0x11, BIT12), MP(0x0002, 0x0f, 0x0000, 0x0003)];

/// `rtl8105e_hw_phy_config()`.
pub const RTL8105E: &[PhyOp] = &[
    // Disable ALDPS before ram code
    W(0x18, 0x0310),
    DelayMs(100),
    Fw,
    WP(0x0005, 0x1a, 0x0000),
    WP(0x0004, 0x1c, 0x0000),
    WP(0x0001, 0x15, 0x7701),
];

/// `rtl8402_hw_phy_config()`.
pub const RTL8402: &[PhyOp] = &[
    // Disable ALDPS before setting firmware
    W(0x18, 0x0310),
    DelayMs(20),
    Fw,
    // EEE setting
    W(0x1f, 0x0004),
    W(0x10, 0x401f),
    W(0x19, 0x7030),
    W(0x1f, 0x0000),
];

/// `rtl8106e_hw_phy_config()`.
pub const RTL8106E: &[PhyOp] = &[
    // Disable ALDPS before ram code
    W(0x18, 0x0310),
    DelayMs(100),
    Fw,
    Batch(&[
        (0x1f, 0x0004),
        (0x10, 0xc07f),
        (0x19, 0x7030),
        (0x1f, 0x0000),
    ]),
];

/// `rtl8125a_2_hw_phy_config()`.
pub const RTL8125A_2: &[PhyOp] = &[
    MP(0xad4, 0x17, 0x0000, 0x0010),
    MP(0xad1, 0x13, 0x03ff, 0x03ff),
    MP(0xad3, 0x11, 0x003f, 0x0006),
    MP(0xac0, 0x14, 0x1100, 0x0000),
    MP(0xacc, 0x10, 0x0003, 0x0002),
    MP(0xad4, 0x10, 0x00e7, 0x0044),
    MP(0xac1, 0x12, 0x0080, 0x0000),
    MP(0xac8, 0x10, 0x0300, 0x0000),
    MP(0xac5, 0x17, 0x0007, 0x0002),
    WP(0xad4, 0x16, 0x00a8),
    WP(0xac5, 0x16, 0x01ff),
    MP(0xac8, 0x15, 0x00f0, 0x0030),
    P25(0x80a2, 0xffff, 0x0153),
    P25(0x809c, 0xffff, 0x0153),
    W(0x1f, 0x0a43),
    W(0x13, 0x81b3),
    W(0x14, 0x0043),
    W(0x14, 0x00a7),
    W(0x14, 0x00d6),
    W(0x14, 0x00ec),
    W(0x14, 0x00f6),
    W(0x14, 0x00fb),
    W(0x14, 0x00fd),
    W(0x14, 0x00ff),
    W(0x14, 0x00bb),
    W(0x14, 0x0058),
    W(0x14, 0x0029),
    W(0x14, 0x0013),
    W(0x14, 0x0009),
    W(0x14, 0x0004),
    W(0x14, 0x0002),
    Repeat(0x14, 0x0000, 25),
    W(0x1f, 0x0000),
    G(0x8257, 0xffff, 0x020f),
    G(0x80ea, 0xffff, 0x7843),
    Fw,
    MP(0xd06, 0x14, 0x0000, 0x2000),
    G(0x81a2, 0x0000, 0x0100),
    MP(0xb54, 0x16, 0xff00, 0xdb00),
    MP(0xa45, 0x12, 0x0001, 0x0000),
    MP(0xa5d, 0x12, 0x0000, 0x0020),
    MP(0xad4, 0x17, 0x0010, 0x0000),
    MP(0xa86, 0x15, 0x0001, 0x0000),
    G_ENABLE_GPHY_10M,
    G_DISABLE_ALDPS,
    Sub(R8125_CONFIG_EEE),
];

/// `rtl8125b_hw_phy_config()`.
pub const RTL8125B: &[PhyOp] = &[
    Fw,
    G_ENABLE_GPHY_10M,
    MP(0xac4, 0x13, 0x00f0, 0x0090),
    MP(0xad3, 0x10, 0x0003, 0x0001),
    P25(0x80f5, 0xffff, 0x760e),
    P25(0x8107, 0xffff, 0x360e),
    P25(0x8551, 0xff00, 0x0800),
    MP(0xbf0, 0x10, 0xe000, 0xa000),
    MP(0xbf4, 0x13, 0x0f00, 0x0300),
    G(0x8044, 0xffff, 0x2417),
    G(0x804a, 0xffff, 0x2417),
    G(0x8050, 0xffff, 0x2417),
    G(0x8056, 0xffff, 0x2417),
    G(0x805c, 0xffff, 0x2417),
    G(0x8062, 0xffff, 0x2417),
    G(0x8068, 0xffff, 0x2417),
    G(0x806e, 0xffff, 0x2417),
    G(0x8074, 0xffff, 0x2417),
    G(0x807a, 0xffff, 0x2417),
    MP(0xa4c, 0x15, 0x0000, 0x0040),
    MP(0xbf8, 0x12, 0xe000, 0xa000),
    R8125_LEGACY_FORCE_MODE,
    G_DISABLE_ALDPS,
    Sub(R8125_CONFIG_EEE),
];

/// `rtl8125d_hw_phy_config()`.
pub const RTL8125D: &[PhyOp] = &[
    Fw,
    G_ENABLE_GPHY_10M,
    R8125_LEGACY_FORCE_MODE,
    G_DISABLE_ALDPS,
    Sub(R8125_CONFIG_EEE),
];

/// `rtl8125cp_hw_phy_config()`.
pub const RTL8125CP: &[PhyOp] = &[
    Fw,
    G_ENABLE_GPHY_10M,
    MP(0xad0, 0x17, 0x007f, 0x000b),
    MP(0xad7, 0x14, 0x0000, BIT4),
    P25(0x807f, 0xff00, 0x5300),
    G(0x81b8, 0xffff, 0x00b4),
    G(0x81ba, 0xffff, 0x00e4),
    G(0x81c5, 0xffff, 0x0104),
    G(0x81d0, 0xffff, 0x054d),
    MP(0x0a43, 0x10, 0x0000, LINK_SPEED_10M_PLL_OFF | ALDPS_PLL_OFF),
    MP(0x0a44, 0x11, 0x0000, BIT7),
    R8125_LEGACY_FORCE_MODE,
    G_DISABLE_ALDPS,
    Sub(R8125_CONFIG_EEE),
];

/// `rtl8125bp_hw_phy_config()`.
pub const RTL8125BP: &[PhyOp] = &[
    Fw,
    G_ENABLE_GPHY_10M,
    G(0x8010, 0x0800, 0x0000),
    P25(0x8088, 0xff00, 0x9000),
    P25(0x808f, 0xff00, 0x9000),
    G(0x8174, 0x2000, 0x1800),
    R8125_LEGACY_FORCE_MODE,
    G_DISABLE_ALDPS,
    Sub(R8125_CONFIG_EEE),
];

/// `rtl8126a_hw_phy_config()`.
pub const RTL8126A: &[PhyOp] = &[
    Fw,
    G_ENABLE_GPHY_10M,
    R8125_LEGACY_FORCE_MODE,
    G_DISABLE_ALDPS,
    Sub(R8125_COMMON_CONFIG_EEE),
];

/// `rtl8127a_1_hw_phy_config()`.
pub const RTL8127A_1: &[PhyOp] = &[
    Fw,
    G_ENABLE_GPHY_10M,
    G(0x8415, 0xff00, 0x9300),
    G(0x81a3, 0xff00, 0x0f00),
    G(0x81ae, 0xff00, 0x0f00),
    G(0x81b9, 0xff00, 0xb900),
    P25(0x83b0, 0x0e00, 0x0000),
    P25(0x83c5, 0x0e00, 0x0000),
    P25(0x83da, 0x0e00, 0x0000),
    P25(0x83ef, 0x0e00, 0x0000),
    MP(0x0bf3, 0x14, 0x01f0, 0x0160),
    MP(0x0bf3, 0x15, 0x001f, 0x0014),
    MP(0x0bf2, 0x14, 0x6000, 0x0000),
    MP(0x0bf2, 0x16, 0xc000, 0x0000),
    MP(0x0bf2, 0x14, 0x1fff, 0x0187),
    MP(0x0bf2, 0x15, 0x003f, 0x0003),
    G(0x8173, 0xffff, 0x8620),
    G(0x8175, 0xffff, 0x8671),
    G(0x817c, 0x0000, 0x2000),
    G(0x8187, 0x0000, 0x2000),
    G(0x8192, 0x0000, 0x2000),
    G(0x819d, 0x0000, 0x2000),
    G(0x81a8, 0x2000, 0x0000),
    G(0x81b3, 0x2000, 0x0000),
    G(0x81be, 0x0000, 0x2000),
    G(0x817d, 0xff00, 0xa600),
    G(0x8188, 0xff00, 0xa600),
    G(0x8193, 0xff00, 0xa600),
    G(0x819e, 0xff00, 0xa600),
    G(0x81a9, 0xff00, 0x1400),
    G(0x81b4, 0xff00, 0x1400),
    G(0x81bf, 0xff00, 0xa600),
    MP(0x0aea, 0x15, 0x0028, 0x0000),
    P25(0x84f0, 0xffff, 0x201c),
    P25(0x84f2, 0xffff, 0x3117),
    WP(0x0aec, 0x13, 0x0000),
    WP(0x0ae2, 0x10, 0xffff),
    WP(0x0aec, 0x17, 0xffff),
    WP(0x0aed, 0x11, 0xffff),
    WP(0x0aec, 0x14, 0x0000),
    MP(0x0aed, 0x10, 0x0001, 0x0000),
    WP(0x0adb, 0x14, 0x0150),
    P25(0x8197, 0xff00, 0x5000),
    P25(0x8231, 0xff00, 0x5000),
    P25(0x82cb, 0xff00, 0x5000),
    P25(0x82cd, 0xff00, 0x5700),
    P25(0x8233, 0xff00, 0x5700),
    P25(0x8199, 0xff00, 0x5700),
    P25(0x815a, 0xffff, 0x0150),
    P25(0x81f4, 0xffff, 0x0150),
    P25(0x828e, 0xffff, 0x0150),
    P25(0x81b1, 0xffff, 0x0000),
    P25(0x824b, 0xffff, 0x0000),
    P25(0x82e5, 0xffff, 0x0000),
    P25(0x84f7, 0xff00, 0x2800),
    MP(0x0aec, 0x11, 0x0000, 0x1000),
    P25(0x81b3, 0xff00, 0xad00),
    P25(0x824d, 0xff00, 0xad00),
    P25(0x82e7, 0xff00, 0xad00),
    MP(0x0ae4, 0x17, 0x000f, 0x0001),
    P25(0x82ce, 0xf000, 0x4000),
    P25(0x84ac, 0xffff, 0x0000),
    P25(0x84ae, 0xffff, 0x0000),
    P25(0x84b0, 0xffff, 0xf818),
    P25(0x84b2, 0xff00, 0x6000),
    P25(0x8ffc, 0xffff, 0x6008),
    P25(0x8ffe, 0xffff, 0xf450),
    P25(0x8015, 0x0000, 0x0200),
    P25(0x8016, 0x0800, 0x0000),
    P25(0x8fe6, 0xff00, 0x0800),
    P25(0x8fe4, 0xffff, 0x2114),
    P25(0x8647, 0xffff, 0xa7b1),
    P25(0x8649, 0xffff, 0xbbca),
    P25(0x864b, 0xff00, 0xdc00),
    P25(0x8154, 0xc000, 0x4000),
    P25(0x8158, 0xc000, 0x0000),
    P25(0x826c, 0xffff, 0xffff),
    P25(0x826e, 0xffff, 0xffff),
    P25(0x8872, 0xff00, 0x0e00),
    G(0x8012, 0x0000, 0x0800),
    G(0x8012, 0x0000, 0x4000),
    MP(0x0b57, 0x13, 0x0000, 0x0001),
    G(0x834a, 0xff00, 0x0700),
    P25(0x8217, 0x3f00, 0x2a00),
    G(0x81b1, 0xff00, 0x0b00),
    P25(0x8fed, 0xff00, 0x4e00),
    P25(0x88ac, 0xff00, 0x2300),
    MP(0x0bf0, 0x16, 0x0000, 0x3800),
    P25(0x88de, 0xff00, 0x0000),
    P25(0x80b4, 0xffff, 0x5195),
    G(0x8370, 0xffff, 0x8671),
    G(0x8372, 0xffff, 0x86c8),
    G(0x8401, 0xffff, 0x86c8),
    G(0x8403, 0xffff, 0x86da),
    G(0x8406, 0x1800, 0x1000),
    G(0x8408, 0x1800, 0x1000),
    G(0x840a, 0x1800, 0x1000),
    G(0x840c, 0x1800, 0x1000),
    G(0x840e, 0x1800, 0x1000),
    G(0x8410, 0x1800, 0x1000),
    G(0x8412, 0x1800, 0x1000),
    G(0x8414, 0x1800, 0x1000),
    G(0x8416, 0x1800, 0x1000),
    G(0x82bd, 0xffff, 0x1f40),
    MP(0x0bfb, 0x12, 0x07ff, 0x0328),
    WP(0x0bfb, 0x13, 0x3e14),
    G(0x81c4, 0xffff, 0x003b),
    G(0x81c6, 0xffff, 0x0086),
    G(0x81c8, 0xffff, 0x00b7),
    G(0x81ca, 0xffff, 0x00db),
    G(0x81cc, 0xffff, 0x00fe),
    G(0x81ce, 0xffff, 0x00fe),
    G(0x81d0, 0xffff, 0x00fe),
    G(0x81d2, 0xffff, 0x00fe),
    G(0x81d4, 0xffff, 0x00c3),
    G(0x81d6, 0xffff, 0x0078),
    G(0x81d8, 0xffff, 0x0047),
    G(0x81da, 0xffff, 0x0023),
    P25(0x88d7, 0xffff, 0x01a0),
    P25(0x88d9, 0xffff, 0x01a0),
    P25(0x8ffa, 0xffff, 0x002a),
    P25(0x8fee, 0xffff, 0xffdf),
    P25(0x8ff0, 0xffff, 0xffff),
    P25(0x8ff2, 0xffff, 0x0a4a),
    P25(0x8ff4, 0xffff, 0xaa5a),
    P25(0x8ff6, 0xffff, 0x0a4a),
    P25(0x8ff8, 0xffff, 0xaa5a),
    P25(0x88d5, 0xff00, 0x0200),
    G(0x84bb, 0xff00, 0x0a00),
    G(0x84c0, 0xff00, 0x1600),
    MP(0x0a43, 0x10, 0x0000, 0x0003),
    R8125_LEGACY_FORCE_MODE,
    G_DISABLE_ALDPS,
    Sub(R8125_COMMON_CONFIG_EEE),
];

/// `r8169_hw_phy_config()`'s `phy_configs[]`: the table for `ver`, empty
/// where Linux has `NULL` (`VER_10`, `VER_31`).
#[must_use]
pub const fn table(ver: MacVersion) -> &'static [PhyOp] {
    use MacVersion as V;
    match ver {
        V::V02 | V::V03 => RTL8169S,
        V::V04 => RTL8169SB,
        V::V05 => RTL8169SCD,
        V::V06 => RTL8169SCE,
        V::V07 | V::V08 | V::V09 => RTL8102E,
        V::V10 | V::V31 => &[],
        V::V14 => RTL8401,
        V::V17 => RTL8168BEF,
        V::V18 => RTL8168CP_1,
        V::V19 => RTL8168C_1,
        V::V20 => RTL8168C_2,
        V::V21 | V::V22 => RTL8168C_3,
        V::V23 | V::V24 => RTL8168CP_2,
        V::V25 => RTL8168D_1,
        V::V26 => RTL8168D_2,
        V::V28 => RTL8168D_4,
        V::V29 | V::V30 => RTL8105E,
        V::V32 | V::V33 => RTL8168E_1,
        V::V34 => RTL8168E_2,
        V::V35 => RTL8168F_1,
        V::V36 => RTL8168F_2,
        V::V37 => RTL8402,
        V::V38 => RTL8411,
        V::V39 => RTL8106E,
        V::V40 => RTL8168G_1,
        V::V42 | V::V43 | V::V44 => RTL8168G_2,
        V::V46 | V::V48 => RTL8168H_2,
        V::V51 => RTL8168EP_2,
        V::V52 => RTL8117,
        V::V61 => RTL8125A_2,
        V::V63 => RTL8125B,
        V::V64 => RTL8125D,
        V::V65 => RTL8125CP,
        V::V66 => RTL8125BP,
        V::V70 => RTL8126A,
        V::V80 => RTL8127A_1,
    }
}

/// `r8169_apply_firmware()`: run the blob, reset `ocp_base` ("At least one
/// firmware doesn't reset tp->ocp_base"), wait out a PHY soft reset the
/// blob may have started. Nothing without a blob.
pub async fn apply_firmware<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    fw: Option<&Firmware<'_>>,
) -> Result<(), Error> {
    let Some(fw) = fw else {
        return Ok(());
    };
    {
        let mut a = PhyFw { phy, hw };
        fw::run(fw, &mut a).await?;
    }
    phy.reset_ocp_base();
    phy.wait_reset_done(hw).await
}

/// `rtl8168h_2_get_adc_bias_ioffset()`.
pub fn rtl8168h_2_get_adc_bias_ioffset<H: Hal>(hw: &Hw<'_, H>) -> Result<u16, Error> {
    mac_ocp_write(hw, 0xdd02, 0x807d)?;
    let data1 = mac_ocp_read(hw, 0xdd02)?;
    let data2 = mac_ocp_read(hw, 0xdd00)?;
    let mut ioffset = (data2 >> 1) & 0x7ff8;
    ioffset |= data2 & 0x0007;
    if data1 & BIT7 != 0 {
        ioffset |= BIT15;
    }
    Ok(ioffset)
}

/// The `rlen` word `rtl8168h_2_hw_phy_config()` derives from the low nibble
/// of page `0xbcd` register `0x16`: `rlen = max(data - 3, 0)` replicated in
/// all four nibbles.
#[inline]
#[must_use]
pub const fn rlen_word(data: u16) -> u16 {
    let data = data & 0x000f;
    let rlen = data.saturating_sub(3);
    rlen | (rlen << 4) | (rlen << 8) | (rlen << 12)
}

/// `r8169_hw_phy_config(tp, phydev, ver)`: run `ops` (normally
/// [`table`]`(ver)`) over `phy`.
pub async fn run<H: Hal>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    fw: Option<&Firmware<'_>>,
    ops: &[PhyOp],
) -> Result<(), Error> {
    // Sub-tables nest at most two deep (table -> Sub -> Sub); walk them
    // with an explicit stack rather than recursion.
    let mut stack: [(&[PhyOp], usize); 4] = [(ops, 0), (&[], 0), (&[], 0), (&[], 0)];
    let mut depth = 0usize;
    loop {
        let (cur, i) = stack[depth];
        if i >= cur.len() {
            if depth == 0 {
                return Ok(());
            }
            depth -= 1;
            continue;
        }
        stack[depth].1 = i + 1;
        match cur[i] {
            Sub(t) => {
                depth += 1;
                stack[depth] = (t, 0);
            }
            W(reg, val) => phy.write(hw, reg, val).await?,
            WP(page, reg, val) => phy.write_paged(hw, page, reg, val).await?,
            MP(page, reg, mask, set) => phy.modify_paged(hw, page, reg, mask, set).await?,
            M(reg, mask, set) => phy.modify(hw, reg, mask, set).await?,
            Set(reg, bits) => phy.set_bits(hw, reg, bits).await?,
            Clr(reg, bits) => phy.clear_bits(hw, reg, bits).await?,
            ExtPage(ext, reg, mask, val) => {
                phy.r8168d_modify_extpage(hw, ext, reg, mask, val).await?;
            }
            D(parm, mask, val) => phy.r8168d_phy_param(hw, parm, mask, val).await?,
            G(parm, mask, val) => phy.r8168g_phy_param(hw, parm, mask, val).await?,
            P25(parm, mask, val) => phy.rtl8125_phy_param(hw, parm, mask, val).await?,
            Batch(regs) => {
                for &(reg, val) in regs {
                    phy.write(hw, reg, val).await?;
                }
            }
            Repeat(reg, val, n) => {
                for _ in 0..n {
                    phy.write(hw, reg, val).await?;
                }
            }
            MmdW(devad, reg, val) => phy.write_mmd(hw, devad, reg, val).await?,
            Fw => apply_firmware(hw, phy, fw).await?,
            FwCond(want) => {
                // rtl8168d_apply_firmware_cond()
                phy.write(hw, 0x1f, 0x0005).await?;
                phy.write(hw, 0x05, 0x001b).await?;
                let got = phy.read(hw, 0x06).await?;
                phy.write(hw, 0x1f, 0x0000).await?;
                if got == want {
                    apply_firmware(hw, phy, fw).await?;
                } else {
                    log!(
                        hw.hal,
                        Warn,
                        "r8169: chipset not ready for firmware ({got:#06x} != {want:#06x})"
                    );
                }
            }
            DelayMs(ms) => {
                hw.sleep(core::time::Duration::from_millis(u64::from(ms)))
                    .await;
            }
            Cu(Custom::D1Efuse(x)) => {
                if efuse_read(hw, 0x01).await? == 0xb1 {
                    rtl8168d_1_common(hw, phy).await?;
                } else {
                    phy.write_paged(hw, 0x0002, 0x05, x).await?;
                    phy.r8168d_phy_param(hw, 0x8330, 0xffff, x).await?;
                }
            }
            Cu(Custom::D1Common) => rtl8168d_1_common(hw, phy).await?,
            Cu(Custom::G1Cond) => {
                let ret = phy.read_paged(hw, 0x0a46, 0x10).await?;
                if ret & BIT8 != 0 {
                    phy.modify_paged(hw, 0x0bcc, 0x12, BIT15, 0).await?;
                } else {
                    phy.modify_paged(hw, 0x0bcc, 0x12, 0, BIT15).await?;
                }
                let ret = phy.read_paged(hw, 0x0a46, 0x13).await?;
                if ret & BIT8 != 0 {
                    phy.modify_paged(hw, 0x0c41, 0x15, 0, BIT1).await?;
                } else {
                    phy.modify_paged(hw, 0x0c41, 0x15, BIT1, 0).await?;
                }
            }
            Cu(Custom::H2Ioffset) => {
                let ioffset = rtl8168h_2_get_adc_bias_ioffset(hw)?;
                if ioffset != 0xffff {
                    phy.write_paged(hw, 0x0bcf, 0x16, ioffset).await?;
                }
                // Modify rlen (TX LPF corner frequency) level
                let data = phy.read_paged(hw, 0x0bcd, 0x16).await?;
                phy.write_paged(hw, 0x0bcd, 0x17, rlen_word(data)).await?;
            }
        }
    }
}

/// `rtl8168d_1_common()`.
async fn rtl8168d_1_common<H: Hal>(hw: &Hw<'_, H>, phy: &mut Phy) -> Result<(), Error> {
    phy.write_paged(hw, 0x0002, 0x05, 0x669a).await?;
    phy.r8168d_phy_param(hw, 0x8330, 0xffff, 0x669a).await?;
    phy.write(hw, 0x1f, 0x0002).await?;
    let val = phy.read(hw, 0x0d).await?;
    if val & 0x00ff != 0x006c {
        let val = val & 0xff00;
        for set in [
            0x0065u16, 0x0066, 0x0067, 0x0068, 0x0069, 0x006a, 0x006b, 0x006c,
        ] {
            phy.write(hw, 0x0d, val | set).await?;
        }
    }
    Ok(())
}

/// Count the leaf operations of a table (sub-tables expanded), for tests.
#[must_use]
pub fn leaf_count(ops: &[PhyOp]) -> usize {
    ops.iter()
        .map(|op| match op {
            Sub(t) => leaf_count(t),
            _ => 1,
        })
        .sum()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tables_are_complete() {
        // Every version has a table (possibly empty, as Linux has NULL).
        for v in MacVersion::ALL {
            let t = table(*v);
            let empty = matches!(v, MacVersion::V10 | MacVersion::V31);
            assert_eq!(t.is_empty(), empty, "{v:?}");
        }
        // A few row counts against the Linux source.
        assert_eq!(leaf_count(RTL8169S), 1);
        assert_eq!(
            match RTL8169S[0] {
                Batch(b) => b.len(),
                _ => 0,
            },
            51
        );
        assert_eq!(leaf_count(RTL8168H_2), 10);
        assert_eq!(leaf_count(RTL8125B), 27);
        assert_eq!(leaf_count(RTL8168E_2), 21);
        assert_eq!(leaf_count(RTL8127A_1), 136);
        assert_eq!(RTL8168D_1_INIT_0.len(), 26);
        assert_eq!(rlen_word(0x5), 0x2222);
        assert_eq!(rlen_word(0x3), 0);
        assert_eq!(rlen_word(0xff), 0xcccc);
    }
}
