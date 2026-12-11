//! The per-version `rtl_hw_start_*()` register programs of `r8169_main.c`
//! (`rtl_hw_config()`'s `hw_configs[]`) as `const` tables of [`MacOp`]s,
//! the `ephy_info` tables they apply, and the helpers they are built from
//! (`rtl_set_fifo_size()`, `rtl8168g_set_pause_thresholds()`,
//! `rtl_set_def_aspm_entry_latency()`, `rtl_disable_clock_request()`,
//! `rtl_pcie_state_l2l3_disable()`, `rtl_reset_packet_filter()`,
//! `rtl_disable_rxdvgate()`, `rtl8168ep_stop_cmac()`, ...), plus the
//! ASPM/LTR policy (`rtl_hw_aspm_clkreq_enable()`, `rtl_enable_ltr()`,
//! `rtl_enable_exit_l1()`) and the FIFO-empty waits.
//!
//! One interpreter, [`run`], executes a table; [`program`] maps a
//! [`MacVersion`] to its table. Everything a table needs that is not a
//! register (the PCI configuration space for `CLKREQ`, the firmware blob
//! for RTL8117, the vector count) comes in a [`Ctx`].

use pure_hw::{Hal, PciConfig};

use crate::access::{
    self, EphyInfo, ephy, ephy_init, ephy_read, ephy_write, eri_clear_bits, eri_set_bits, eri_w0w1,
    eri_write, mac_ocp_modify, mac_ocp_read, mac_ocp_write,
};
use crate::error::{Error, Wait};
use crate::fw::Firmware;
use crate::hw::Hw;
use crate::pcie;
use crate::phy::Phy;
use crate::phy_config::apply_firmware;
use crate::quirks::MacVersion;
use crate::regs::{
    self, CHIP_CMD, COMBO_LTR_EXTEND, COMBO_LTR_EXTEND_EN, CONFIG1, CONFIG2, CONFIG3, CONFIG5,
    ChipCmd, DBG_REG, DLLPR, Dllpr, FUNC_EVENT, IBCR0, IBCR2, IBISR0, INT_CFG0_8125, INTR_MITIGATE,
    IntCfg0, MAX_TX_PACKET_SIZE, MCU, MISC, MISC_1, Mcu, Misc, Misc1, Q_NUM_CTRL_8125, REG_382,
    REG_1880, RSS_CTRL_8125, RTL_DESC_TYPE_CTRL, RTL_DESC_TYPE_RSS, TX_CONFIG, config1, config2,
    config3, config5, eri_mask, func_event, txcfg,
};

/// One step of a `rtl_hw_start_*()` program.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MacOp {
    /// `RTL_W8(reg, v)`.
    W8(u8, u8),
    /// `RTL_W16(reg, v)`.
    W16(u16, u16),
    /// `RTL_W32(reg, v)`.
    W32(u16, u32),
    /// `RTL_W8(reg, (RTL_R8(reg) & ~clear) | set)`.
    Mod8(u8, u8, u8),
    /// `RTL_W16(reg, (RTL_R16(reg) & ~clear) | set)`.
    Mod16(u16, u16, u16),
    /// `RTL_W32(reg, (RTL_R32(reg) & ~clear) | set)`.
    Mod32(u16, u32, u32),
    /// `rtl_ephy_init(table)`.
    Ephy(&'static [EphyInfo]),
    /// `rtl_ephy_write(reg, val)`.
    EphyW(u8, u16),
    /// `rtl_ephy_write(reg, rtl_ephy_read(reg) | bits)`.
    EphySet(u8, u16),
    /// `rtl_eri_write(addr, mask, val)` with the 4-bit mask.
    Eri(u16, u32, u32),
    /// `rtl_eri_set_bits(addr, bits)`.
    EriSet(u16, u32),
    /// `rtl_eri_clear_bits(addr, bits)`.
    EriClr(u16, u32),
    /// `rtl_w0w1_eri(addr, p, m)`.
    EriW0W1(u16, u32, u32),
    /// `r8168_mac_ocp_write(reg, val)`.
    MacOcp(u16, u16),
    /// `r8168_mac_ocp_modify(reg, mask, set)`.
    MacOcpMod(u16, u16, u16),
    /// A run of `__r8168_mac_ocp_write(base + 2 * i, data[i])` (`rtl8411b_fix_phy_down()`).
    MacOcpBatch(u16, &'static [u16]),
    /// `rtl_set_fifo_size(rx_stat, tx_stat, rx_dyn, tx_dyn)`.
    FifoSize(u16, u16, u16, u16),
    /// `rtl8168g_set_pause_thresholds(low, high)`.
    PauseThresholds(u8, u8),
    /// `rtl_set_def_aspm_entry_latency()` ("L0 7us, L1 16us").
    DefAspmLatency,
    /// `rtl_set_aspm_entry_latency(val)`.
    AspmLatency(u8),
    /// `rtl_disable_clock_request()`.
    DisableClkReq,
    /// `rtl_enable_clock_request()`.
    EnableClkReq,
    /// `rtl_pcie_state_l2l3_disable()`.
    L2L3Disable,
    /// `rtl_reset_packet_filter()`.
    ResetPacketFilter,
    /// `rtl_disable_rxdvgate()`.
    DisableRxdvGate,
    /// `rtl8168ep_stop_cmac()`.
    StopCmac,
    /// `mdelay(ms)`.
    DelayMs(u32),
    /// `udelay(us)`.
    DelayUs(u32),
    /// `rtl_loop_wait_low(&rtl_mac_ocp_e00e_cond, 1000, 10)`.
    WaitMacOcpE00eLow,
    /// `r8169_apply_firmware()` (RTL8117: "firmware is for MAC only").
    ApplyFirmware,
    /// The `rg_saw_cnt` step of `rtl_hw_start_8168h_1()`/`8117()`.
    SwCnt1ms,
    /// `rtl_disable_zrxdc_timeout()`.
    DisableZrxdcTimeout,
    /// `rtl8169_hw_enable_vec_mapping()` when `irq_nvecs > 1`.
    EnableVecMapping,
    /// The RSS descriptor-type and queue-count setup when `num_rx_rings > 1`.
    RssDescType,
    /// `rtl8102e_1`'s LED fixup: clear `LEDS0` if both LED bits are set.
    Rtl8102eLeds,
    /// A shared sub-program.
    Sub(&'static [MacOp]),
    /// Run the sub-program only on these versions.
    OnVersions(&'static [MacVersion], &'static [MacOp]),
}

use MacOp::{
    ApplyFirmware, AspmLatency, DefAspmLatency, DelayMs, DelayUs, DisableClkReq, DisableRxdvGate,
    DisableZrxdcTimeout, EnableClkReq, EnableVecMapping, Ephy, EphySet, EphyW, Eri, EriClr, EriSet,
    EriW0W1, FifoSize, L2L3Disable, MacOcp, MacOcpBatch, MacOcpMod, Mod8, Mod16, Mod32, OnVersions,
    PauseThresholds, ResetPacketFilter, RssDescType, Rtl8102eLeds, StopCmac, Sub, SwCnt1ms, W8,
    W16, W32, WaitMacOcpE00eLow,
};
use MacVersion as V;

const fn bit(n: u32) -> u32 {
    1 << n
}

// ---------------------------------------------------------------------------
// ephy_info tables
// ---------------------------------------------------------------------------

/// `e_info_8168cp`.
pub const E_INFO_8168CP: &[EphyInfo] = &[
    ephy(0x01, 0, 0x0001),
    ephy(0x02, 0x0800, 0x1000),
    ephy(0x03, 0, 0x0042),
    ephy(0x06, 0x0080, 0x0000),
    ephy(0x07, 0, 0x2000),
];
/// `e_info_8168c_1`.
pub const E_INFO_8168C_1: &[EphyInfo] = &[
    ephy(0x02, 0x0800, 0x1000),
    ephy(0x03, 0, 0x0002),
    ephy(0x06, 0x0080, 0x0000),
];
/// `e_info_8168c_2`.
pub const E_INFO_8168C_2: &[EphyInfo] = &[ephy(0x01, 0, 0x0001), ephy(0x03, 0x0400, 0x0020)];
/// `e_info_8168d_4`.
pub const E_INFO_8168D_4: &[EphyInfo] = &[
    ephy(0x0b, 0x0000, 0x0048),
    ephy(0x19, 0x0020, 0x0050),
    ephy(0x0c, 0x0100, 0x0020),
    ephy(0x10, 0x0004, 0x0000),
];
/// `e_info_8168e_1`.
pub const E_INFO_8168E_1: &[EphyInfo] = &[
    ephy(0x00, 0x0200, 0x0100),
    ephy(0x00, 0x0000, 0x0004),
    ephy(0x06, 0x0002, 0x0001),
    ephy(0x06, 0x0000, 0x0030),
    ephy(0x07, 0x0000, 0x2000),
    ephy(0x00, 0x0000, 0x0020),
    ephy(0x03, 0x5800, 0x2000),
    ephy(0x03, 0x0000, 0x0001),
    ephy(0x01, 0x0800, 0x1000),
    ephy(0x07, 0x0000, 0x4000),
    ephy(0x1e, 0x0000, 0x2000),
    ephy(0x19, 0xffff, 0xfe6c),
    ephy(0x0a, 0x0000, 0x0040),
];
/// `e_info_8168e_2`.
pub const E_INFO_8168E_2: &[EphyInfo] = &[
    ephy(0x09, 0x0000, 0x0080),
    ephy(0x19, 0x0000, 0x0224),
    ephy(0x00, 0x0000, 0x0004),
    ephy(0x0c, 0x3df0, 0x0200),
];
/// `e_info_8168f_1` (in `rtl_hw_start_8168f_1()`).
pub const E_INFO_8168F_1: &[EphyInfo] = &[
    ephy(0x06, 0x00c0, 0x0020),
    ephy(0x08, 0x0001, 0x0002),
    ephy(0x09, 0x0000, 0x0080),
    ephy(0x19, 0x0000, 0x0224),
    ephy(0x00, 0x0000, 0x0008),
    ephy(0x0c, 0x3df0, 0x0200),
];
/// `e_info_8168f_1` (the variant in `rtl_hw_start_8411()`).
pub const E_INFO_8411: &[EphyInfo] = &[
    ephy(0x06, 0x00c0, 0x0020),
    ephy(0x0f, 0xffff, 0x5200),
    ephy(0x19, 0x0000, 0x0224),
    ephy(0x00, 0x0000, 0x0008),
    ephy(0x0c, 0x3df0, 0x0200),
];
/// `e_info_8168g_1`.
pub const E_INFO_8168G_1: &[EphyInfo] = &[
    ephy(0x00, 0x0008, 0x0000),
    ephy(0x0c, 0x3ff0, 0x0820),
    ephy(0x1e, 0x0000, 0x0001),
    ephy(0x19, 0x8000, 0x0000),
];
/// `e_info_8168g_2`.
pub const E_INFO_8168G_2: &[EphyInfo] = &[
    ephy(0x00, 0x0008, 0x0000),
    ephy(0x0c, 0x3ff0, 0x0820),
    ephy(0x19, 0xffff, 0x7c00),
    ephy(0x1e, 0xffff, 0x20eb),
    ephy(0x0d, 0xffff, 0x1666),
    ephy(0x00, 0xffff, 0x10a3),
    ephy(0x06, 0xffff, 0xf050),
    ephy(0x04, 0x0000, 0x0010),
    ephy(0x1d, 0x4000, 0x0000),
];
/// `e_info_8411_2`.
pub const E_INFO_8411_2: &[EphyInfo] = &[
    ephy(0x00, 0x0008, 0x0000),
    ephy(0x0c, 0x37d0, 0x0820),
    ephy(0x1e, 0x0000, 0x0001),
    ephy(0x19, 0x8021, 0x0000),
    ephy(0x1e, 0x0000, 0x2000),
    ephy(0x0d, 0x0100, 0x0200),
    ephy(0x00, 0x0000, 0x0080),
    ephy(0x06, 0x0000, 0x0010),
    ephy(0x04, 0x0000, 0x0010),
    ephy(0x1d, 0x0000, 0x4000),
];
/// `e_info_8168h_1`.
pub const E_INFO_8168H_1: &[EphyInfo] = &[
    ephy(0x1e, 0x0800, 0x0001),
    ephy(0x1d, 0x0000, 0x0800),
    ephy(0x05, 0xffff, 0x2089),
    ephy(0x06, 0xffff, 0x5881),
    ephy(0x04, 0xffff, 0x854a),
    ephy(0x01, 0xffff, 0x068b),
];
/// `e_info_8168ep_3`.
pub const E_INFO_8168EP_3: &[EphyInfo] = &[
    ephy(0x00, 0x0000, 0x0080),
    ephy(0x0d, 0x0100, 0x0200),
    ephy(0x19, 0x8021, 0x0000),
    ephy(0x1e, 0x0000, 0x2000),
];
/// `e_info_8117`.
pub const E_INFO_8117: &[EphyInfo] = &[ephy(0x19, 0x0040, 0x1100), ephy(0x59, 0x0040, 0x1100)];
/// `e_info_8102e_1`.
pub const E_INFO_8102E_1: &[EphyInfo] = &[
    ephy(0x01, 0, 0x6e65),
    ephy(0x02, 0, 0x091f),
    ephy(0x03, 0, 0xc2f9),
    ephy(0x06, 0, 0xafb5),
    ephy(0x07, 0, 0x0e00),
    ephy(0x19, 0, 0xec80),
    ephy(0x01, 0, 0x2e65),
    ephy(0x01, 0, 0x6e65),
];
/// `e_info_8401`.
pub const E_INFO_8401: &[EphyInfo] = &[
    ephy(0x01, 0xffff, 0x6fe5),
    ephy(0x03, 0xffff, 0x0599),
    ephy(0x06, 0xffff, 0xaf25),
    ephy(0x07, 0xffff, 0x8e68),
];
/// `e_info_8105e_1`.
pub const E_INFO_8105E_1: &[EphyInfo] = &[
    ephy(0x07, 0, 0x4000),
    ephy(0x19, 0, 0x0200),
    ephy(0x19, 0, 0x0020),
    ephy(0x1e, 0, 0x2000),
    ephy(0x03, 0, 0x0001),
    ephy(0x19, 0, 0x0100),
    ephy(0x19, 0, 0x0004),
    ephy(0x0a, 0, 0x0020),
];
/// `e_info_8402`.
pub const E_INFO_8402: &[EphyInfo] = &[ephy(0x19, 0xffff, 0xff64), ephy(0x1e, 0, 0x4000)];
/// `e_info_8125a_2`.
pub const E_INFO_8125A_2: &[EphyInfo] = &[
    ephy(0x04, 0xffff, 0xd000),
    ephy(0x0a, 0xffff, 0x8653),
    ephy(0x23, 0xffff, 0xab66),
    ephy(0x20, 0xffff, 0x9455),
    ephy(0x21, 0xffff, 0x99ff),
    ephy(0x29, 0xffff, 0xfe04),
    ephy(0x44, 0xffff, 0xd000),
    ephy(0x4a, 0xffff, 0x8653),
    ephy(0x63, 0xffff, 0xab66),
    ephy(0x60, 0xffff, 0x9455),
    ephy(0x61, 0xffff, 0x99ff),
    ephy(0x69, 0xffff, 0xfe04),
];
/// `e_info_8125b`.
pub const E_INFO_8125B: &[EphyInfo] = &[
    ephy(0x0b, 0xffff, 0xa908),
    ephy(0x1e, 0xffff, 0x20eb),
    ephy(0x4b, 0xffff, 0xa908),
    ephy(0x5e, 0xffff, 0x20eb),
    ephy(0x22, 0x0030, 0x0020),
    ephy(0x62, 0x0030, 0x0020),
];

/// `rtl8411b_fix_phy_down()`'s `fix_data`, written to MAC OCP `0xf800..`.
pub const RTL8411B_FIX_DATA: &[u16] = &[
    0xe008, 0xe00a, 0xe00c, 0xe00e, 0xe027, 0xe04f, 0xe05e, 0xe065, 0xc602, 0xbe00, 0x0000, 0xc502,
    0xbd00, 0x074c, 0xc302, 0xbb00, 0x080a, 0x6420, 0x48c2, 0x8c20, 0xc516, 0x64a4, 0x49c0, 0xf009,
    0x74a2, 0x8ca5, 0x74a0, 0xc50e, 0x9ca2, 0x1c11, 0x9ca0, 0xe006, 0x74f8, 0x48c4, 0x8cf8, 0xc404,
    0xbc00, 0xc403, 0xbc00, 0x0bf2, 0x0c0a, 0xe434, 0xd3c0, 0x49d9, 0xf01f, 0xc526, 0x64a5, 0x1400,
    0xf007, 0x0c01, 0x8ca5, 0x1c15, 0xc51b, 0x9ca0, 0xe013, 0xc519, 0x74a0, 0x48c4, 0x8ca0, 0xc516,
    0x74a4, 0x48c8, 0x48ca, 0x9ca4, 0xc512, 0x1b00, 0x9ba0, 0x1b1c, 0x483f, 0x9ba2, 0x1b04, 0xc508,
    0x9ba0, 0xc505, 0xbd00, 0xc502, 0xbd00, 0x0300, 0x051e, 0xe434, 0xe018, 0xe092, 0xde20, 0xd3c0,
    0xc50f, 0x76a4, 0x49e3, 0xf007, 0x49c0, 0xf103, 0xc607, 0xbe00, 0xc606, 0xbe00, 0xc602, 0xbe00,
    0x0c4c, 0x0c28, 0x0c2c, 0xdc00, 0xc707, 0x1d00, 0x8de2, 0x48c1, 0xc502, 0xbd00, 0x00aa, 0xe0c0,
    0xc502, 0xbd00, 0x0132,
];

// ---------------------------------------------------------------------------
// Register-offset constants the tables use as u8/u16
// ---------------------------------------------------------------------------

const R_CONFIG1: u8 = CONFIG1.offset as u8;
const R_CONFIG3: u8 = CONFIG3.offset as u8;
const R_CONFIG5: u8 = CONFIG5.offset as u8;
const R_DBG: u8 = DBG_REG.offset as u8;
const R_MCU: u8 = MCU.offset as u8;
const R_DLLPR: u8 = DLLPR.offset as u8;
const R_MISC_1: u8 = MISC_1.offset as u8;
const R_MISC: u16 = MISC.offset as u16;
const R_FUNC_EVENT: u16 = FUNC_EVENT.offset as u16;
const PFM_EN: u8 = 1 << 6;
const TX_10M_PS_EN: u8 = 1 << 7;
const PFM_D3COLD_EN: u8 = 1 << 6;
const NOW_IS_OOB: u8 = 1 << 7;
const EN_NDP: u8 = 1 << 3;
const EN_OOB_RESET: u8 = 1 << 2;
const FIX_NAK_1: u8 = 1 << 4;
const FIX_NAK_2: u8 = 1 << 3;
const TXPLA_RST: u32 = 1 << 29;
const PWM_EN: u32 = 1 << 22;
const DISABLE_LAN_EN: u32 = 1 << 23;
const EARLY_TALLY_EN: u32 = 1 << 16;

// ---------------------------------------------------------------------------
// Shared sub-programs
// ---------------------------------------------------------------------------

/// `__rtl_hw_start_8168cp()`.
pub const HW_START_8168CP_COMMON: &[MacOp] = &[
    Mod8(R_CONFIG1, 0, config1::SPEED_DOWN),
    Mod8(R_CONFIG3, config3::BEACON_EN, 0),
    DisableClkReq,
];

/// `rtl_hw_start_8168f()`.
pub const HW_START_8168F_COMMON: &[MacOp] = &[
    DefAspmLatency,
    Eri(0xc0, eri_mask::M0011, 0x0000),
    Eri(0xb8, eri_mask::M1111, 0x0000),
    FifoSize(0x10, 0x10, 0x02, 0x06),
    ResetPacketFilter,
    EriSet(0x1b0, bit(4)),
    EriSet(0x1d0, bit(4) | bit(1)),
    Eri(0xcc, eri_mask::M1111, 0x0000_0050),
    Eri(0xd0, eri_mask::M1111, 0x0000_0060),
    DisableClkReq,
    Mod8(R_MCU, NOW_IS_OOB, 0),
    Mod8(R_DLLPR, 0, PFM_EN),
    Mod32(R_MISC, 0, PWM_EN),
    Mod8(R_CONFIG5, config5::SPI_EN, 0),
];

/// `rtl_hw_start_8168g()`.
pub const HW_START_8168G_COMMON: &[MacOp] = &[
    FifoSize(0x08, 0x10, 0x02, 0x06),
    PauseThresholds(0x38, 0x48),
    DefAspmLatency,
    ResetPacketFilter,
    Eri(0x2f8, eri_mask::M0011, 0x1d8f),
    DisableRxdvGate,
    Eri(0xc0, eri_mask::M0011, 0x0000),
    Eri(0xb8, eri_mask::M0011, 0x0000),
    EriW0W1(0x2fc, 0x01, 0x06),
    EriClr(0x1b0, bit(12)),
    L2L3Disable,
];

/// `rtl_hw_start_8168ep()`.
pub const HW_START_8168EP_COMMON: &[MacOp] = &[
    StopCmac,
    FifoSize(0x08, 0x10, 0x02, 0x06),
    PauseThresholds(0x2f, 0x5f),
    DefAspmLatency,
    ResetPacketFilter,
    Eri(0x5f0, eri_mask::M0011, 0x4f87),
    DisableRxdvGate,
    Eri(0xc0, eri_mask::M0011, 0x0000),
    Eri(0xb8, eri_mask::M0011, 0x0000),
    EriW0W1(0x2fc, 0x01, 0x06),
    Mod8(R_DLLPR, TX_10M_PS_EN, 0),
    L2L3Disable,
];

const V_8125_E614_300: &[MacVersion] = &[V::V61, V::V64, V::V65, V::V66];
const V_8125_NOT_63: &[MacVersion] = &[V::V61, V::V64, V::V65, V::V66, V::V70, V::V80];
const V_8125_NOT_70_80: &[MacVersion] = &[V::V61, V::V63, V::V64, V::V65, V::V66];
const V_70_80: &[MacVersion] = &[V::V70, V::V80];

/// `rtl_hw_start_8125_common()`.
pub const HW_START_8125_COMMON: &[MacOp] = &[
    L2L3Disable,
    W16(REG_382.offset as u16, 0x221b),
    W32(RSS_CTRL_8125.offset as u16, 0),
    W16(Q_NUM_CTRL_8125.offset as u16, 0),
    EnableVecMapping,
    // disable UPS
    MacOcpMod(0xd40a, 0x0010, 0x0000),
    Mod8(R_CONFIG1, 0x10, 0),
    MacOcp(0xc140, 0xffff),
    MacOcp(0xc142, 0xffff),
    MacOcpMod(0xd3e2, 0x0fff, 0x03a9),
    MacOcpMod(0xd3e4, 0x00ff, 0x0000),
    MacOcpMod(0xe860, 0x0000, 0x0080),
    // disable new tx descriptor format
    MacOcpMod(0xeb58, 0x0001, 0x0000),
    OnVersions(V_70_80, &[Mod8(0xd8, 0x02, 0)]),
    // enable rx descriptor type v4 and set queue num for rss
    RssDescType,
    OnVersions(&[V::V80], &[MacOcpMod(0xe614, 0x0f00, 0x0f00)]),
    OnVersions(&[V::V70], &[MacOcpMod(0xe614, 0x0700, 0x0400)]),
    OnVersions(&[V::V63], &[MacOcpMod(0xe614, 0x0700, 0x0200)]),
    OnVersions(V_8125_E614_300, &[MacOcpMod(0xe614, 0x0700, 0x0300)]),
    OnVersions(&[V::V63], &[MacOcpMod(0xe63e, 0x0c30, 0x0000)]),
    OnVersions(V_8125_NOT_63, &[MacOcpMod(0xe63e, 0x0c30, 0x0020)]),
    MacOcpMod(0xc0b4, 0x0000, 0x000c),
    MacOcpMod(0xeb6a, 0x00ff, 0x0033),
    MacOcpMod(0xeb50, 0x03e0, 0x0040),
    MacOcpMod(0xe056, 0x00f0, 0x0000),
    MacOcpMod(0xe040, 0x1000, 0x0000),
    MacOcpMod(0xea1c, 0x0003, 0x0001),
    OnVersions(V_70_80, &[MacOcpMod(0xea1c, 0x0300, 0x0000)]),
    OnVersions(V_8125_NOT_70_80, &[MacOcpMod(0xea1c, 0x0004, 0x0000)]),
    MacOcpMod(0xe0c0, 0x4f0f, 0x4403),
    MacOcpMod(0xe052, 0x0080, 0x0068),
    MacOcpMod(0xd430, 0x0fff, 0x047f),
    MacOcpMod(0xea1c, 0x0004, 0x0000),
    MacOcpMod(0xeb54, 0x0000, 0x0001),
    DelayUs(1),
    MacOcpMod(0xeb54, 0x0001, 0x0000),
    Mod16(REG_1880.offset as u16, 0x0030, 0),
    MacOcp(0xe098, 0xc302),
    WaitMacOcpE00eLow,
    DisableRxdvGate,
];

// ---------------------------------------------------------------------------
// Per-version programs
// ---------------------------------------------------------------------------

/// `rtl_hw_start_8168b()`.
pub const HW_START_8168B: &[MacOp] = &[Mod8(R_CONFIG3, config3::BEACON_EN, 0)];
/// `rtl_hw_start_8168cp_1()`.
pub const HW_START_8168CP_1: &[MacOp] = &[
    DefAspmLatency,
    Ephy(E_INFO_8168CP),
    Sub(HW_START_8168CP_COMMON),
];
/// `rtl_hw_start_8168cp_2()`.
pub const HW_START_8168CP_2: &[MacOp] = &[DefAspmLatency, Mod8(R_CONFIG3, config3::BEACON_EN, 0)];
/// `rtl_hw_start_8168cp_3()`.
pub const HW_START_8168CP_3: &[MacOp] = &[
    DefAspmLatency,
    Mod8(R_CONFIG3, config3::BEACON_EN, 0),
    // Magic.
    W8(R_DBG, 0x20),
];
/// `rtl_hw_start_8168c_1()`.
pub const HW_START_8168C_1: &[MacOp] = &[
    DefAspmLatency,
    W8(R_DBG, 0x06 | FIX_NAK_1 | FIX_NAK_2),
    Ephy(E_INFO_8168C_1),
    Sub(HW_START_8168CP_COMMON),
];
/// `rtl_hw_start_8168c_2()`.
pub const HW_START_8168C_2: &[MacOp] = &[
    DefAspmLatency,
    Ephy(E_INFO_8168C_2),
    Sub(HW_START_8168CP_COMMON),
];
/// `rtl_hw_start_8168c_4()`.
pub const HW_START_8168C_4: &[MacOp] = &[DefAspmLatency, Sub(HW_START_8168CP_COMMON)];
/// `rtl_hw_start_8168d()`.
pub const HW_START_8168D: &[MacOp] = &[DefAspmLatency, DisableClkReq];
/// `rtl_hw_start_8168d_4()`.
pub const HW_START_8168D_4: &[MacOp] = &[DefAspmLatency, Ephy(E_INFO_8168D_4), EnableClkReq];
/// `rtl_hw_start_8168e_1()`.
pub const HW_START_8168E_1: &[MacOp] = &[
    DefAspmLatency,
    Ephy(E_INFO_8168E_1),
    DisableClkReq,
    // Reset tx FIFO pointer
    Mod32(R_MISC, 0, TXPLA_RST),
    Mod32(R_MISC, TXPLA_RST, 0),
    Mod8(R_CONFIG5, config5::SPI_EN, 0),
];
/// `rtl_hw_start_8168e_2()`.
pub const HW_START_8168E_2: &[MacOp] = &[
    DefAspmLatency,
    Ephy(E_INFO_8168E_2),
    Eri(0xc0, eri_mask::M0011, 0x0000),
    Eri(0xb8, eri_mask::M1111, 0x0000),
    FifoSize(0x10, 0x10, 0x02, 0x06),
    EriSet(0x1d0, bit(1)),
    ResetPacketFilter,
    EriSet(0x1b0, bit(4)),
    Eri(0xcc, eri_mask::M1111, 0x0000_0050),
    Eri(0xd0, eri_mask::M1111, 0x07ff_0060),
    DisableClkReq,
    Mod8(R_MCU, NOW_IS_OOB, 0),
    Mod8(R_DLLPR, 0, PFM_EN),
    Mod32(R_MISC, 0, PWM_EN),
    Mod8(R_CONFIG5, config5::SPI_EN, 0),
];
/// `rtl_hw_start_8168f_1()`.
pub const HW_START_8168F_1: &[MacOp] = &[Sub(HW_START_8168F_COMMON), Ephy(E_INFO_8168F_1)];
/// `rtl_hw_start_8411()`.
pub const HW_START_8411: &[MacOp] = &[Sub(HW_START_8168F_COMMON), L2L3Disable, Ephy(E_INFO_8411)];
/// `rtl_hw_start_8168g_1()`.
pub const HW_START_8168G_1: &[MacOp] = &[Sub(HW_START_8168G_COMMON), Ephy(E_INFO_8168G_1)];
/// `rtl_hw_start_8168g_2()`.
pub const HW_START_8168G_2: &[MacOp] = &[Sub(HW_START_8168G_COMMON), Ephy(E_INFO_8168G_2)];
/// `rtl_hw_start_8411_2()`.
pub const HW_START_8411_2: &[MacOp] = &[
    Sub(HW_START_8168G_COMMON),
    Ephy(E_INFO_8411_2),
    // The following Realtek-provided magic fixes an issue with the RX unit
    // getting confused after the PHY having been powered-down.
    MacOcp(0xfc28, 0x0000),
    MacOcp(0xfc2a, 0x0000),
    MacOcp(0xfc2c, 0x0000),
    MacOcp(0xfc2e, 0x0000),
    MacOcp(0xfc30, 0x0000),
    MacOcp(0xfc32, 0x0000),
    MacOcp(0xfc34, 0x0000),
    MacOcp(0xfc36, 0x0000),
    DelayMs(3),
    MacOcp(0xfc26, 0x0000),
    MacOcpBatch(0xf800, RTL8411B_FIX_DATA),
    MacOcp(0xfc26, 0x8000),
    MacOcp(0xfc2a, 0x0743),
    MacOcp(0xfc2c, 0x0801),
    MacOcp(0xfc2e, 0x0be9),
    MacOcp(0xfc30, 0x02fd),
    MacOcp(0xfc32, 0x0c25),
    MacOcp(0xfc34, 0x00a9),
    MacOcp(0xfc36, 0x012d),
];
/// `rtl_hw_start_8168h_1()`.
pub const HW_START_8168H_1: &[MacOp] = &[
    Ephy(E_INFO_8168H_1),
    FifoSize(0x08, 0x10, 0x02, 0x06),
    PauseThresholds(0x38, 0x48),
    DefAspmLatency,
    ResetPacketFilter,
    EriSet(0xdc, 0x001c),
    Eri(0x5f0, eri_mask::M0011, 0x4f87),
    DisableRxdvGate,
    Eri(0xc0, eri_mask::M0011, 0x0000),
    Eri(0xb8, eri_mask::M0011, 0x0000),
    Mod8(R_DLLPR, PFM_EN, 0),
    Mod8(R_MISC_1, PFM_D3COLD_EN, 0),
    Mod8(R_DLLPR, TX_10M_PS_EN, 0),
    EriClr(0x1b0, bit(12)),
    L2L3Disable,
    SwCnt1ms,
    MacOcpMod(0xe056, 0x00f0, 0x0000),
    MacOcpMod(0xe052, 0x6000, 0x8008),
    MacOcpMod(0xe0d6, 0x01ff, 0x017f),
    MacOcpMod(0xd420, 0x0fff, 0x047f),
    MacOcp(0xe63e, 0x0001),
    MacOcp(0xe63e, 0x0000),
    MacOcp(0xc094, 0x0000),
    MacOcp(0xc09e, 0x0000),
];
/// `rtl_hw_start_8168ep_3()`.
pub const HW_START_8168EP_3: &[MacOp] = &[
    Ephy(E_INFO_8168EP_3),
    Sub(HW_START_8168EP_COMMON),
    Mod8(R_DLLPR, PFM_EN, 0),
    Mod8(R_MISC_1, PFM_D3COLD_EN, 0),
    MacOcpMod(0xd3e2, 0x0fff, 0x0271),
    MacOcpMod(0xd3e4, 0x00ff, 0x0000),
    MacOcpMod(0xe860, 0x0000, 0x0080),
];
/// `rtl_hw_start_8117()`.
pub const HW_START_8117: &[MacOp] = &[
    StopCmac,
    Ephy(E_INFO_8117),
    FifoSize(0x08, 0x10, 0x02, 0x06),
    PauseThresholds(0x2f, 0x5f),
    DefAspmLatency,
    ResetPacketFilter,
    EriSet(0xd4, 0x0010),
    Eri(0x5f0, eri_mask::M0011, 0x4f87),
    DisableRxdvGate,
    Eri(0xc0, eri_mask::M0011, 0x0000),
    Eri(0xb8, eri_mask::M0011, 0x0000),
    Mod8(R_DLLPR, PFM_EN, 0),
    Mod8(R_MISC_1, PFM_D3COLD_EN, 0),
    Mod8(R_DLLPR, TX_10M_PS_EN, 0),
    EriClr(0x1b0, bit(12)),
    L2L3Disable,
    SwCnt1ms,
    MacOcpMod(0xe056, 0x00f0, 0x0000),
    MacOcp(0xea80, 0x0003),
    MacOcpMod(0xe052, 0x0000, 0x0009),
    MacOcpMod(0xd420, 0x0fff, 0x047f),
    MacOcp(0xe63e, 0x0001),
    MacOcp(0xe63e, 0x0000),
    MacOcp(0xc094, 0x0000),
    MacOcp(0xc09e, 0x0000),
    // firmware is for MAC only
    ApplyFirmware,
];
/// `rtl_hw_start_8102e_1()`.
pub const HW_START_8102E_1: &[MacOp] = &[
    DefAspmLatency,
    W8(R_DBG, FIX_NAK_1),
    W8(
        R_CONFIG1,
        config1::LEDS1
            | config1::LEDS0
            | config1::SPEED_DOWN
            | config1::MEMMAP
            | config1::IOMAP
            | config1::VPD
            | config1::PM_ENABLE,
    ),
    Mod8(R_CONFIG3, config3::BEACON_EN, 0),
    Rtl8102eLeds,
    Ephy(E_INFO_8102E_1),
];
/// `rtl_hw_start_8102e_2()`.
pub const HW_START_8102E_2: &[MacOp] = &[
    DefAspmLatency,
    W8(
        R_CONFIG1,
        config1::MEMMAP | config1::IOMAP | config1::VPD | config1::PM_ENABLE,
    ),
    Mod8(R_CONFIG3, config3::BEACON_EN, 0),
];
/// `rtl_hw_start_8102e_3()`.
pub const HW_START_8102E_3: &[MacOp] = &[Sub(HW_START_8102E_2), EphyW(0x03, 0xc2f9)];
/// `rtl_hw_start_8401()`.
pub const HW_START_8401: &[MacOp] = &[Ephy(E_INFO_8401), Mod8(R_CONFIG3, config3::BEACON_EN, 0)];
/// `rtl_hw_start_8105e_1()`.
pub const HW_START_8105E_1: &[MacOp] = &[
    // Force LAN exit from ASPM if Rx/Tx are not idle
    Mod32(R_FUNC_EVENT, 0, func_event::FORCE_ASPM_EXIT),
    // Disable Early Tally Counter
    Mod32(R_FUNC_EVENT, func_event::EARLY_TALLY, 0),
    Mod8(R_MCU, 0, EN_NDP | EN_OOB_RESET),
    Mod8(R_DLLPR, 0, PFM_EN),
    Ephy(E_INFO_8105E_1),
    L2L3Disable,
];
/// `rtl_hw_start_8105e_2()`.
pub const HW_START_8105E_2: &[MacOp] = &[Sub(HW_START_8105E_1), EphySet(0x1e, 0x8000)];
/// `rtl_hw_start_8402()`.
pub const HW_START_8402: &[MacOp] = &[
    DefAspmLatency,
    // Force LAN exit from ASPM if Rx/Tx are not idle
    Mod32(R_FUNC_EVENT, 0, func_event::FORCE_ASPM_EXIT),
    Mod8(R_MCU, NOW_IS_OOB, 0),
    Ephy(E_INFO_8402),
    FifoSize(0x00, 0x00, 0x02, 0x06),
    ResetPacketFilter,
    Eri(0xc0, eri_mask::M0011, 0x0000),
    Eri(0xb8, eri_mask::M0011, 0x0000),
    EriW0W1(0x0d4, 0x0e00, 0xff00),
    // disable EEE
    Eri(0x1b0, eri_mask::M0011, 0x0000),
    L2L3Disable,
];
/// `rtl_hw_start_8106()`.
pub const HW_START_8106: &[MacOp] = &[
    // Force LAN exit from ASPM if Rx/Tx are not idle
    Mod32(R_FUNC_EVENT, 0, func_event::FORCE_ASPM_EXIT),
    Mod32(R_MISC, EARLY_TALLY_EN, DISABLE_LAN_EN),
    Mod8(R_MCU, 0, EN_NDP | EN_OOB_RESET),
    Mod8(R_DLLPR, PFM_EN, 0),
    // L0 7us, L1 32us - needed to avoid issues with link-up detection
    AspmLatency(0x2f),
    Eri(0x1d0, eri_mask::M0011, 0x0000),
    // disable EEE
    Eri(0x1b0, eri_mask::M0011, 0x0000),
    L2L3Disable,
];
/// `rtl_hw_start_8125a_2()`.
pub const HW_START_8125A_2: &[MacOp] = &[
    DefAspmLatency,
    Ephy(E_INFO_8125A_2),
    Sub(HW_START_8125_COMMON),
];
/// `rtl_hw_start_8125b()`.
pub const HW_START_8125B: &[MacOp] = &[
    DefAspmLatency,
    Ephy(E_INFO_8125B),
    Sub(HW_START_8125_COMMON),
];
/// `rtl_hw_start_8125d()`.
pub const HW_START_8125D: &[MacOp] = &[DefAspmLatency, Sub(HW_START_8125_COMMON)];
/// `rtl_hw_start_8126a()`.
pub const HW_START_8126A: &[MacOp] = &[
    DisableZrxdcTimeout,
    DefAspmLatency,
    Sub(HW_START_8125_COMMON),
];
/// `rtl_hw_start_8127a()`.
pub const HW_START_8127A: &[MacOp] = &[DefAspmLatency, Sub(HW_START_8125_COMMON)];

/// `rtl_hw_config()`'s `hw_configs[]`: the program for `ver`, empty where
/// Linux has `NULL` (`VER_02`..`06`, `VER_10`).
#[must_use]
pub const fn program(ver: MacVersion) -> &'static [MacOp] {
    match ver {
        V::V02 | V::V03 | V::V04 | V::V05 | V::V06 | V::V10 => &[],
        V::V07 => HW_START_8102E_1,
        V::V08 => HW_START_8102E_3,
        V::V09 => HW_START_8102E_2,
        V::V14 => HW_START_8401,
        V::V17 => HW_START_8168B,
        V::V18 => HW_START_8168CP_1,
        V::V19 => HW_START_8168C_1,
        V::V20 | V::V21 => HW_START_8168C_2,
        V::V22 => HW_START_8168C_4,
        V::V23 => HW_START_8168CP_2,
        V::V24 => HW_START_8168CP_3,
        V::V25 | V::V26 | V::V31 => HW_START_8168D,
        V::V28 => HW_START_8168D_4,
        V::V29 => HW_START_8105E_1,
        V::V30 => HW_START_8105E_2,
        V::V32 | V::V33 => HW_START_8168E_1,
        V::V34 => HW_START_8168E_2,
        V::V35 | V::V36 => HW_START_8168F_1,
        V::V37 => HW_START_8402,
        V::V38 => HW_START_8411,
        V::V39 => HW_START_8106,
        V::V40 => HW_START_8168G_1,
        V::V42 | V::V43 => HW_START_8168G_2,
        V::V44 => HW_START_8411_2,
        V::V46 | V::V48 => HW_START_8168H_1,
        V::V51 => HW_START_8168EP_3,
        V::V52 => HW_START_8117,
        V::V61 => HW_START_8125A_2,
        V::V63 => HW_START_8125B,
        V::V64 | V::V65 | V::V66 => HW_START_8125D,
        V::V70 => HW_START_8126A,
        V::V80 => HW_START_8127A,
    }
}

/// What a program needs besides registers.
pub struct Ctx<'a, C: PciConfig + ?Sized> {
    /// The chip.
    pub ver: MacVersion,
    /// The function's configuration space.
    pub pci: &'a C,
    /// The PCI function number (`PCI_FUNC(devfn)`, for CSI).
    pub func: u8,
    /// `tp->irq_nvecs`.
    pub irq_nvecs: u32,
    /// `tp->num_rx_rings`.
    pub num_rx_rings: u32,
    /// Extended configuration space is reachable through `pci`
    /// (`pdev->cfg_size > 0x70f`); otherwise the CSI window is used.
    pub ext_cfg_space: bool,
    /// The firmware blob, for `ApplyFirmware`.
    pub fw: Option<&'a Firmware<'a>>,
}

// ---------------------------------------------------------------------------
// Helpers (also used by the controller)
// ---------------------------------------------------------------------------

/// `rtl_set_fifo_size()`: "Usage of dynamic vs. static FIFO is controlled
/// by bit TXCFG_AUTO_FIFO. Exact meaning of FIFO values isn't known."
pub async fn set_fifo_size<H: Hal>(
    hw: &Hw<'_, H>,
    ver: MacVersion,
    rx_stat: u16,
    tx_stat: u16,
    rx_dyn: u16,
    tx_dyn: u16,
) -> Result<(), Error> {
    eri_write(
        hw,
        ver,
        0xc8,
        eri_mask::M1111,
        (u32::from(rx_stat) << 16) | u32::from(rx_dyn),
    )
    .await?;
    eri_write(
        hw,
        ver,
        0xe8,
        eri_mask::M1111,
        (u32::from(tx_stat) << 16) | u32::from(tx_dyn),
    )
    .await
}

/// `rtl8168g_set_pause_thresholds()`: "FIFO thresholds for pause flow control".
pub async fn set_pause_thresholds<H: Hal>(
    hw: &Hw<'_, H>,
    ver: MacVersion,
    low: u8,
    high: u8,
) -> Result<(), Error> {
    eri_write(hw, ver, 0xcc, eri_mask::M0001, u32::from(low)).await?;
    eri_write(hw, ver, 0xd0, eri_mask::M0001, u32::from(high)).await
}

/// `rtl_reset_packet_filter()`: clear then set bit 0 of ERI `0xdc`.
pub async fn reset_packet_filter<H: Hal>(hw: &Hw<'_, H>, ver: MacVersion) -> Result<(), Error> {
    eri_clear_bits(hw, ver, 0xdc, bit(0)).await?;
    eri_set_bits(hw, ver, 0xdc, bit(0)).await
}

/// `rtl_disable_rxdvgate()`.
#[inline]
pub fn disable_rxdvgate<H: Hal>(hw: &Hw<'_, H>) {
    hw.modify(MISC, |m| m.without(Misc::RXDV_GATED_EN));
}

/// `rtl_enable_rxdvgate()`: set the gate, `fsleep(2000)`, wait for the FIFOs.
pub async fn enable_rxdvgate<H: Hal>(hw: &Hw<'_, H>, ver: MacVersion) -> Result<(), Error> {
    hw.modify(MISC, |m| m.with(Misc::RXDV_GATED_EN, 1));
    hw.sleep(hw.t.rxdv_gate_settle).await;
    wait_txrx_fifo_empty(hw, ver).await
}

/// `rtl_wait_txrx_fifo_empty()`.
pub async fn wait_txrx_fifo_empty<H: Hal>(hw: &Hw<'_, H>, ver: MacVersion) -> Result<(), Error> {
    let t = hw.t;
    match ver {
        v if v.in_range(V::V40, V::V52) => {
            hw.wait_bit(
                Wait::TxcfgEmpty,
                TX_CONFIG,
                pure_hw::Field::bit(11),
                true,
                t.txcfg_empty,
                t.fifo_empty_poll,
            )
            .await?;
            wait_rxtx_empty(hw).await
        }
        V::V61 => wait_rxtx_empty(hw).await,
        v if v >= V::V63 => {
            hw.modify(CHIP_CMD, |c| c.with(ChipCmd::STOP_REQ, 1));
            wait_rxtx_empty(hw).await?;
            // IntrMitigate has new functionality on RTL8125
            hw.wait(Wait::RxtxEmpty2, t.rxtx_empty_2, t.fifo_empty_poll, || {
                let v = hw.read(INTR_MITIGATE);
                if v == u16::MAX {
                    return Some(Err(Error::ControllerGone));
                }
                (v & 0x0103 == 0x0103).then_some(Ok(()))
            })
            .await?
        }
        _ => Ok(()),
    }
}

/// `rtl_rxtx_empty_cond`: `MCU & RXTX_EMPTY == RXTX_EMPTY`.
async fn wait_rxtx_empty<H: Hal>(hw: &Hw<'_, H>) -> Result<(), Error> {
    hw.wait(
        Wait::RxtxEmpty,
        hw.t.rxtx_empty,
        hw.t.fifo_empty_poll,
        || {
            let v = hw.read(MCU);
            if v.0 == u8::MAX {
                return Some(Err(Error::ControllerGone));
            }
            (v.0 & Mcu::RXTX_EMPTY == Mcu::RXTX_EMPTY).then_some(Ok(()))
        },
    )
    .await?
}

/// `rtl_pcie_state_l2l3_disable()`: "work around an issue when PCI reset
/// occurs during L2/L3 state".
#[inline]
pub fn pcie_state_l2l3_disable<H: Hal>(hw: &Hw<'_, H>) {
    hw.modify(CONFIG3, |v| v & !config3::RDY_TO_L23);
}

/// `rtl8168ep_stop_cmac()`.
pub async fn stop_cmac<H: Hal>(hw: &Hw<'_, H>) -> Result<(), Error> {
    hw.modify(IBCR2, |v| v & !0x01);
    hw.wait_bit(
        Wait::OcpTx,
        IBISR0,
        pure_hw::Field::bit(5),
        true,
        hw.t.ocp_tx,
        hw.t.ocp_tx_poll,
    )
    .await?;
    hw.modify(IBISR0, |v| v | 0x20);
    hw.modify(IBCR0, |v| v & !0x01);
    Ok(())
}

/// `rtl_set_aspm_entry_latency(val)`: "bit 0..2: L0: 0 = 1us .. 7 = 7us;
/// bit 3..5: L1: 0 = 1us .. 7 = 64us". ECAM byte `0x070f` when extended
/// configuration space is reachable, else CSI `0x070c` top byte.
pub async fn set_aspm_entry_latency<H: Hal, C: PciConfig + ?Sized>(
    hw: &Hw<'_, H>,
    ctx: &Ctx<'_, C>,
    val: u8,
) -> Result<(), Error> {
    if ctx.ext_cfg_space {
        ctx.pci.write8(pcie::ASPM_ENTRY_LATENCY_OFFSET, val);
        return Ok(());
    }
    access::csi_mod(
        hw,
        ctx.func,
        pcie::ASPM_ENTRY_LATENCY_CSI,
        0xff00_0000,
        u32::from(val) << 24,
    )
    .await
}

/// `rtl_set_def_aspm_entry_latency()`: "L0 7us, L1 16us".
pub async fn set_def_aspm_entry_latency<H: Hal, C: PciConfig + ?Sized>(
    hw: &Hw<'_, H>,
    ctx: &Ctx<'_, C>,
) -> Result<(), Error> {
    set_aspm_entry_latency(hw, ctx, 0x27).await
}

/// `rtl_disable_zrxdc_timeout()` (RTL8126A).
pub async fn disable_zrxdc_timeout<H: Hal, C: PciConfig + ?Sized>(
    hw: &Hw<'_, H>,
    ctx: &Ctx<'_, C>,
) -> Result<(), Error> {
    if ctx.ext_cfg_space {
        let v = ctx.pci.read8(pcie::RTL_GEN3_RELATED_OFF);
        ctx.pci.write8(
            pcie::RTL_GEN3_RELATED_OFF,
            v & !pcie::RTL_GEN3_ZRXDC_NONCOMPL,
        );
        return Ok(());
    }
    access::csi_mod(
        hw,
        ctx.func,
        pcie::RTL_GEN3_RELATED_OFF,
        u32::from(pcie::RTL_GEN3_ZRXDC_NONCOMPL),
        0,
    )
    .await
}

/// `rtl_enable_exit_l1()`: "Bits control which events trigger ASPM L1 exit".
pub async fn enable_exit_l1<H: Hal>(hw: &Hw<'_, H>, ver: MacVersion) -> Result<(), Error> {
    match ver {
        v if v.in_range(V::V34, V::V36) => eri_set_bits(hw, ver, 0xd4, 0x1f00).await,
        v if v.in_range(V::V37, V::V38) => eri_set_bits(hw, ver, 0xd4, 0x0c00).await,
        v if v >= V::V40 => Ok(mac_ocp_modify(hw, 0xc0ac, 0, 0x1f80)?),
        _ => Ok(()),
    }
}

/// `rtl_disable_exit_l1()`.
pub async fn disable_exit_l1<H: Hal>(hw: &Hw<'_, H>, ver: MacVersion) -> Result<(), Error> {
    match ver {
        v if v.in_range(V::V34, V::V38) => eri_clear_bits(hw, ver, 0xd4, 0x1f00).await,
        v if v >= V::V40 => Ok(mac_ocp_modify(hw, 0xc0ac, 0x1f80, 0)?),
        _ => Ok(()),
    }
}

/// `rtl_enable_ltr()`: the LTR snoop/ALDPS tables per version, then "chip
/// can trigger LTR".
pub fn enable_ltr<H: Hal>(hw: &Hw<'_, H>, ver: MacVersion) -> Result<(), Error> {
    let w = |r: u16, v: u16| mac_ocp_write(hw, u32::from(r), v);
    let m = |r: u16, mask: u16, set: u16| mac_ocp_modify(hw, u32::from(r), mask, set);
    match ver {
        V::V80 => {
            w(0xcdd0, 0x9003)?;
            m(regs::LTR_SNOOP, 0x0000, regs::LTR_SNOOP_EN)?;
            m(regs::ALDPS_LTR, 0x0000, regs::ALDPS_LTR_EN)?;
            for (r, v) in [
                (0xcdd2, 0x8c09),
                (0xcdd8, 0x9003),
                (0xcdd4, 0x9003),
                (0xcdda, 0x9003),
                (0xcdd6, 0x9003),
                (0xcddc, 0x9003),
                (0xcde8, 0x887a),
                (0xcdea, 0x9003),
                (0xcdec, 0x8c09),
                (0xcdee, 0x9003),
                (0xcdf0, 0x8a62),
                (0xcdf2, 0x9003),
                (0xcdf4, 0x883e),
                (0xcdf6, 0x9003),
                (0xcdf8, 0x8849),
                (0xcdfa, 0x9003),
            ] {
                w(r, v)?;
            }
            m(regs::LTR_OBFF_LOCK, 0x0000, regs::LINK_SPEED_CHANGE_EN)?;
        }
        V::V70 => {
            w(0xcdd0, 0x9003)?;
            m(regs::LTR_SNOOP, 0x0000, regs::LTR_SNOOP_EN)?;
            m(regs::ALDPS_LTR, 0x0000, regs::ALDPS_LTR_EN)?;
            for (r, v) in [
                (0xcdd2, 0x8c09),
                (0xcdd8, 0x9003),
                (0xcdd4, 0x9003),
                (0xcdda, 0x9003),
                (0xcdd6, 0x9003),
                (0xcddc, 0x9003),
                (0xcde8, 0x887a),
                (0xcdea, 0x9003),
                (0xcdec, 0x8c09),
                (0xcdee, 0x9003),
                (0xcdf0, 0x8a62),
                (0xcdf2, 0x9003),
                (0xcdf4, 0x883e),
                (0xcdf6, 0x9003),
            ] {
                w(r, v)?;
            }
            m(regs::LTR_OBFF_LOCK, 0x0000, regs::LINK_SPEED_CHANGE_EN)?;
        }
        v if v.in_range(V::V61, V::V66) => {
            w(0xcdd0, 0x9003)?;
            m(regs::LTR_SNOOP, 0x0000, regs::LTR_SNOOP_EN)?;
            m(regs::ALDPS_LTR, 0x0000, regs::ALDPS_LTR_EN)?;
            for (r, v) in [
                (0xcdd2, 0x889c),
                (0xcdd8, 0x9003),
                (0xcdd4, 0x8c30),
                (0xcdda, 0x9003),
                (0xcdd6, 0x9003),
                (0xcddc, 0x9003),
                (0xcde8, 0x883e),
                (0xcdea, 0x9003),
                (0xcdec, 0x889c),
                (0xcdee, 0x9003),
                (0xcdf0, 0x8c09),
                (0xcdf2, 0x9003),
            ] {
                w(r, v)?;
            }
            m(regs::LTR_OBFF_LOCK, 0x0000, regs::LINK_SPEED_CHANGE_EN)?;
        }
        V::V52 => {
            w(0xcdd0, 0x9003)?;
            m(regs::LTR_SNOOP, 0x0000, regs::LTR_SNOOP_EN)?;
            w(0xe02c, 0x1880)?;
            w(0xe02e, 0x4880)?;
            m(regs::ALDPS_LTR, 0x0000, regs::ALDPS_LTR_EN)?;
            for (r, v) in [
                (0xcdd8, 0x9003),
                (0xcdda, 0x9003),
                (0xcddc, 0x9003),
                (0xcdd2, 0x883c),
                (0xcdd4, 0x8c12),
                (0xcdd6, 0x9003),
                (0xe0a6, 0x9003),
                (0xe0a8, 0x9003),
            ] {
                w(r, v)?;
            }
            m(regs::LTR_OBFF_LOCK, 0x0000, regs::LINK_SPEED_CHANGE_EN)?;
        }
        v if v.in_range(V::V46, V::V48) || v == V::V51 => {
            if v != V::V51 {
                m(regs::ALDPS_LTR, 0x0000, regs::ALDPS_LTR_EN)?;
                hw.modify(COMBO_LTR_EXTEND, |b| b | COMBO_LTR_EXTEND_EN);
            }
            m(regs::LTR_SNOOP, 0x0000, regs::LTR_SNOOP_EN)?;
            w(0xe02c, 0x1880)?;
            w(0xe02e, 0x4880)?;
            for (r, v) in [
                (0xcdd8, 0x9003),
                (0xcdda, 0x9003),
                (0xcddc, 0x9003),
                (0xcdd2, 0x883c),
                (0xcdd4, 0x8c12),
                (0xcdd6, 0x9003),
            ] {
                w(r, v)?;
            }
        }
        _ => return Ok(()),
    }
    // chip can trigger LTR
    m(regs::LTR_OBFF_LOCK, 0x0003, regs::LTR_OBFF_LOCK_EN)?;
    m(regs::SEND_LTR_MSG, 0x0000, regs::LTR_MSG_EN)?;
    Ok(())
}

/// `rtl_hw_aspm_clkreq_enable(enable)`. `aspm_manageable` is
/// `tp->aspm_manageable` ("Don't enable ASPM in the chip if OS can't
/// control ASPM").
pub fn hw_aspm_clkreq_enable<H: Hal>(
    hw: &Hw<'_, H>,
    ver: MacVersion,
    aspm_manageable: bool,
    enable: bool,
) -> Result<(), Error> {
    if ver < V::V32 {
        return Ok(());
    }
    let l12_versions = |v: MacVersion| v.in_range(V::V46, V::V48) || v == V::V52 || v >= V::V61;
    if enable && aspm_manageable {
        // On these chip versions ASPM can even harm bus communication of
        // other PCI devices.
        if matches!(ver, V::V42 | V::V43) {
            return Ok(());
        }
        hw.mod_reg8(CONFIG5, 0, config5::ASPM_EN);
        match ver {
            V::V70 | V::V80 => hw.modify(INT_CFG0_8125, |v| v.with(IntCfg0::CLKREQEN, 1)),
            _ => hw.mod_reg8(CONFIG2, 0, config2::CLK_REQ_EN),
        }
        enable_ltr(hw, ver)?;
        if l12_versions(ver) {
            // reset ephy tx/rx disable timer
            mac_ocp_modify(hw, 0xe094, 0xff00, 0)?;
            // chip can trigger L1.2
            mac_ocp_modify(hw, 0xe092, 0x00ff, 1 << 2)?;
        }
    } else {
        if l12_versions(ver) {
            mac_ocp_modify(hw, 0xe092, 0x00ff, 0)?;
        }
        match ver {
            V::V70 | V::V80 => hw.modify(INT_CFG0_8125, |v| v.without(IntCfg0::CLKREQEN)),
            _ => hw.mod_reg8(CONFIG2, config2::CLK_REQ_EN, 0),
        }
        hw.mod_reg8(CONFIG5, config5::ASPM_EN, 0);
    }
    Ok(())
}

/// `rtl8125_set_rx_q_num()`.
pub fn rtl8125_set_rx_q_num<H: Hal>(hw: &Hw<'_, H>, num_rx_rings: u32) {
    let rx_q_num = num_rx_rings.max(1).ilog2() as u16;
    hw.modify(Q_NUM_CTRL_8125, |q| (q & !0x001c) | (rx_q_num << 2));
}

/// `sw_cnt_1ms_ini` from `rg_saw_cnt`: `(16000000 / rg_saw_cnt) & 0x0fff`.
#[inline]
#[must_use]
pub const fn sw_cnt_1ms_ini(rg_saw_cnt: u16) -> Option<u16> {
    if rg_saw_cnt == 0 {
        return None;
    }
    Some(((16_000_000 / rg_saw_cnt as u32) & 0x0fff) as u16)
}

/// Execute `ops` (normally [`program`]`(ctx.ver)`).
#[allow(clippy::many_single_char_names)] // Linux's argument names
pub async fn run<H: Hal, C: PciConfig + ?Sized>(
    hw: &Hw<'_, H>,
    phy: &mut Phy,
    ctx: &Ctx<'_, C>,
    ops: &[MacOp],
) -> Result<(), Error> {
    let ver = ctx.ver;
    // Sub-programs nest at most two deep; walk with an explicit stack.
    let mut stack: [(&[MacOp], usize); 4] = [(ops, 0), (&[], 0), (&[], 0), (&[], 0)];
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
            OnVersions(vs, t) => {
                if vs.contains(&ver) {
                    depth += 1;
                    stack[depth] = (t, 0);
                }
            }
            W8(r, v) => hw.write(pure_hw::Reg::<u8>::new(usize::from(r)), v),
            W16(r, v) => hw.write(pure_hw::Reg::<u16>::new(usize::from(r)), v),
            W32(r, v) => hw.write(pure_hw::Reg::<u32>::new(usize::from(r)), v),
            Mod8(r, clear, set) => hw.mod_reg8(pure_hw::Reg::<u8>::new(usize::from(r)), clear, set),
            Mod16(r, clear, set) => {
                hw.modify(pure_hw::Reg::<u16>::new(usize::from(r)), |v| {
                    (v & !clear) | set
                });
            }
            Mod32(r, clear, set) => {
                hw.modify(pure_hw::Reg::<u32>::new(usize::from(r)), |v| {
                    (v & !clear) | set
                });
            }
            Ephy(t) => ephy_init(hw, t).await?,
            EphyW(r, v) => ephy_write(hw, r, v).await?,
            EphySet(r, bits) => {
                let v = ephy_read(hw, r).await?;
                ephy_write(hw, r, v | bits).await?;
            }
            Eri(addr, mask, val) => eri_write(hw, ver, addr, mask, val).await?,
            EriSet(addr, bits) => eri_set_bits(hw, ver, addr, bits).await?,
            EriClr(addr, bits) => eri_clear_bits(hw, ver, addr, bits).await?,
            EriW0W1(addr, p, m) => eri_w0w1(hw, ver, addr, p, m).await?,
            MacOcp(r, v) => mac_ocp_write(hw, u32::from(r), v)?,
            MacOcpMod(r, mask, set) => mac_ocp_modify(hw, u32::from(r), mask, set)?,
            MacOcpBatch(base, data) => {
                for (k, d) in data.iter().enumerate() {
                    mac_ocp_write(hw, u32::from(base) + 2 * k as u32, *d)?;
                }
            }
            FifoSize(a, b, c, d) => set_fifo_size(hw, ver, a, b, c, d).await?,
            PauseThresholds(lo, hi) => set_pause_thresholds(hw, ver, lo, hi).await?,
            DefAspmLatency => set_def_aspm_entry_latency(hw, ctx).await?,
            AspmLatency(v) => set_aspm_entry_latency(hw, ctx, v).await?,
            DisableClkReq => {
                pcie::disable_clock_request(ctx.pci);
            }
            EnableClkReq => {
                pcie::enable_clock_request(ctx.pci);
            }
            L2L3Disable => pcie_state_l2l3_disable(hw),
            ResetPacketFilter => reset_packet_filter(hw, ver).await?,
            DisableRxdvGate => disable_rxdvgate(hw),
            StopCmac => stop_cmac(hw).await?,
            DelayMs(ms) => {
                hw.sleep(core::time::Duration::from_millis(u64::from(ms)))
                    .await;
            }
            DelayUs(us) => {
                hw.sleep(core::time::Duration::from_micros(u64::from(us)))
                    .await;
            }
            WaitMacOcpE00eLow => {
                hw.wait(
                    Wait::MacOcpE00e,
                    hw.t.mac_ocp_e00e,
                    hw.t.mac_ocp_e00e_poll,
                    || match mac_ocp_read(hw, 0xe00e) {
                        Ok(v) if v == u16::MAX => Some(Err(Error::ControllerGone)),
                        Ok(v) => (v & (1 << 13) == 0).then_some(Ok(())),
                        Err(e) => Some(Err(Error::Invalid(e))),
                    },
                )
                .await??;
            }
            ApplyFirmware => apply_firmware(hw, phy, ctx.fw).await?,
            SwCnt1ms => {
                let rg_saw_cnt = phy.read_paged(hw, 0x0c42, 0x13).await? & 0x3fff;
                if let Some(ini) = sw_cnt_1ms_ini(rg_saw_cnt) {
                    mac_ocp_modify(hw, 0xd412, 0x0fff, ini)?;
                }
            }
            DisableZrxdcTimeout => disable_zrxdc_timeout(hw, ctx).await?,
            EnableVecMapping => {
                if ctx.irq_nvecs > 1 {
                    hw.modify(INT_CFG0_8125, |v| v.with(IntCfg0::ENABLE, 1));
                }
            }
            RssDescType => {
                if ctx.num_rx_rings > 1 {
                    rtl8125_set_rx_q_num(hw, ctx.num_rx_rings);
                    hw.modify(RTL_DESC_TYPE_CTRL, |v| v | RTL_DESC_TYPE_RSS);
                }
            }
            Rtl8102eLeds => {
                let cfg1 = hw.read(CONFIG1);
                if cfg1 & config1::LEDS0 != 0 && cfg1 & config1::LEDS1 != 0 {
                    hw.write(CONFIG1, cfg1 & !config1::LEDS0);
                }
            }
        }
    }
}

/// `rtl_hw_start_8168()`'s `MaxTxPacketSize`: `EarlySize` on 8168evl and
/// later, `TxPacketMax` before.
#[inline]
#[must_use]
pub const fn max_tx_packet_size(ver: MacVersion) -> u8 {
    if ver.is_8168evl_up() {
        regs::EARLY_SIZE
    } else {
        regs::TX_PACKET_MAX
    }
}

/// `rtl_init_rxcfg()`: the `RxConfig` value per version.
#[must_use]
pub const fn init_rxcfg(ver: MacVersion) -> u32 {
    use regs::rxcfg::{
        RX_DMA_BURST, RX_EARLY_OFF, RX_FETCH_DFLT_8125, RX_FIFO_THRESH, RX_MULTI_EN,
        RX_PAUSE_SLOT_ON, RX128_INT_EN,
    };
    match ver {
        v if v.in_range(V::V02, V::V06) || v.in_range(V::V10, V::V17) => {
            RX_FIFO_THRESH | RX_DMA_BURST
        }
        v if v.in_range(V::V18, V::V24) || v.in_range(V::V34, V::V36) || matches!(v, V::V38) => {
            RX128_INT_EN | RX_MULTI_EN | RX_DMA_BURST
        }
        v if v.in_range(V::V40, V::V52) => RX128_INT_EN | RX_MULTI_EN | RX_DMA_BURST | RX_EARLY_OFF,
        V::V61 => RX_FETCH_DFLT_8125 | RX_DMA_BURST,
        v if v as u8 >= V::V63 as u8 => RX_FETCH_DFLT_8125 | RX_DMA_BURST | RX_PAUSE_SLOT_ON,
        _ => RX128_INT_EN | RX_DMA_BURST,
    }
}

/// `rtl_set_tx_config_registers()`'s value: `TX_DMA_BURST << TxDMAShift |
/// InterFrameGap << TxInterFrameGapShift`, plus `TXCFG_AUTO_FIFO` on 8168evl+.
#[must_use]
pub const fn tx_config_value(ver: MacVersion) -> u32 {
    let mut v = (txcfg::TX_DMA_BURST << txcfg::DMA_SHIFT)
        | (txcfg::INTER_FRAME_GAP << txcfg::INTER_FRAME_GAP_SHIFT);
    if ver.is_8168evl_up() {
        v |= txcfg::AUTO_FIFO;
    }
    v
}

#[allow(dead_code)]
const _USES: () = {
    let _ = MAX_TX_PACKET_SIZE;
    let _ = Dllpr::PFM_EN;
    let _ = Misc1::PFM_D3COLD_EN;
};

/// Count the leaf operations of a program (sub-programs expanded, version
/// branches counted once), for tests.
#[must_use]
pub fn leaf_count(ops: &[MacOp]) -> usize {
    ops.iter()
        .map(|op| match op {
            Sub(t) | OnVersions(_, t) => leaf_count(t),
            _ => 1,
        })
        .sum()
}

#[cfg(test)]
#[allow(clippy::decimal_bitwise_operands, clippy::needless_range_loop)]
mod tests {
    use super::*;

    #[test]
    fn tables_follow_linux() {
        for v in MacVersion::ALL {
            let empty = matches!(v, V::V02 | V::V03 | V::V04 | V::V05 | V::V06 | V::V10);
            assert_eq!(program(*v).is_empty(), empty, "{v:?}");
        }
        assert_eq!(RTL8411B_FIX_DATA.len(), 111);
        assert_eq!(E_INFO_8168E_1.len(), 13);
        assert_eq!(leaf_count(HW_START_8168H_1), 24);
        assert_eq!(leaf_count(HW_START_8168F_COMMON), 14);
        assert_eq!(init_rxcfg(V::V46), 0xc000 | 0x700 | 0x800);
        assert_eq!(init_rxcfg(V::V63), (8 << 27) | 0x700 | 0x800);
        assert_eq!(init_rxcfg(V::V05), 0xe000 | 0x700);
        assert_eq!(init_rxcfg(V::V25), 0x8000 | 0x700);
        assert_eq!(tx_config_value(V::V46), 0x0300_0780);
        assert_eq!(tx_config_value(V::V25), 0x0300_0700);
        assert_eq!(max_tx_packet_size(V::V34), 0x27);
        assert_eq!(max_tx_packet_size(V::V25), 0x3f);
        assert_eq!(sw_cnt_1ms_ini(0), None);
        assert_eq!(sw_cnt_1ms_ini(16000), Some(1000));
        assert_eq!(sw_cnt_1ms_ini(1), Some((16_000_000u32 & 0x0fff) as u16));
    }
}
