//! Vendor extension to the host mapping and QUniPro attributes.
//! linux: `drivers/scsi/ufs/ufs-qcom.h` and `unipro.h`.

hw::regs! {
    /// QCOM vendor registers in the UFSHCI window.
    pub map QCOM {
        /// Core-clock cycles per microsecond (UTP and AH8).
        REG_UFS_SYS1CLK_1US: u32 = 0xc0, unordered;
        /// QUniPro selection, PHY reset and device reference clock.
        REG_UFS_CFG1: u32 = 0xdc, unordered;
        /// Internal clock gating.
        REG_UFS_CFG2: u32 = 0xe0, unordered;
        /// Controller revision, distinct from UFSHCI VER.
        REG_UFS_HW_VERSION: u32 = 0xe4, unordered;
        /// GCC clock-request outputs during auto-hibernation.
        UFS_AH8_CFG: u32 = 0xfc, unordered;
    }
}

/// Select the QUniPro implementation.
pub const QUNIPRO_SEL: u32 = 1;
/// Active-high M-PHY reset.
pub const PHY_SOFT_RESET: u32 = 2;
/// Output the reference clock to the device (host v2 and later).
pub const DEV_REF_CLK_EN: u32 = 1 << 26;
/// Enable clock gating of all UTP blocks.
pub const REG_UFS_CFG2_CGC_EN_ALL: u32 = 0xff;
/// SYS, ICE, UniPro and AUX clock requests.
pub const UFS_HW_CLK_CTRL_EN: u32 = 0x3c;

/// Transmitter state (M-PHY TX selector 0).
pub const MPHY_TX_FSM_STATE: u16 = 0x41;
/// TX FSM Hibern8 state.
pub const TX_FSM_HIBERN8: u32 = 1;
/// Vendor PA configuration.
pub const PA_VS_CONFIG_REG1: u16 = 0x9000;
/// PA clock gating.
pub const PA_VS_CLK_CFG_REG: u16 = 0x9004;
/// Link configuration handshake.
pub const PA_VS_CONFIG_REG2: u16 = 0x9005;
/// UniPro cycles per 40 ns on v4.
pub const PA_VS_CORE_CLK_40NS_CYCLES: u16 = 0x9007;
/// Data link clock gating.
pub const DL_VS_CLK_CFG: u16 = 0xa00b;
/// UniPro clock divider, cycles per microsecond and clock gating.
pub const DME_VS_CORE_CLK_CTRL: u16 = 0xd002;
/// Clock divider enable.
pub const CORE_CLK_DIV_EN: u32 = 1 << 8;
/// Enable DME clock gating.
pub const DME_HW_CGC_EN: u32 = 1 << 9;
