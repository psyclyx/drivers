//! The two PHY registers the port itself uses. Every other PHY register
//! belongs to the board's sequence.
//! linux: `infiniti-24831.dts` `qcom,phy-status-offset`,
//! `qcom,phy-status-bit` and `qcom,phy-power-down-offset`.

hw::regs! {
    /// PCIe PHY control and status.
    pub map PHY {
        /// Calibration status.
        STATUS: Status = 0x414, unordered;
        /// Power and reference clock driver.
        POWER_DOWN: u32 = 0x440, unordered;
    }
}
hw::bitfield! {
    /// Calibration status.
    pub struct Status(u32) {
        /// Set while the PHY is not ready.
        BUSY: [7],
    }
}
/// `MSM_PCIE_PHY_SW_PWRDN | MSM_PCIE_PHY_REFCLK_DRV_DSBL`, both active low.
pub const POWER_UP: u32 = 3;
