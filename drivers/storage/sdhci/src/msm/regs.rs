//! Offsets from the SDHCI mapping, Linux `sdhci_msm_v5_offset` in
//! `drivers/mmc/host/sdhci-msm.c`. The power block uses a separate line.

hw::regs! {
    /// SDCC vendor area for hosts with the integrated MCI block.
    pub map MSM {
        /// Delay-locked loop, phase, CDR, output and reset.
        DLL_CONFIG: u32 = 0x200, unordered;
        /// DLL lock indications.
        DLL_STATUS: u32 = 0x208, unordered;
        /// Master clock source, input override and pad voltage.
        VENDOR_SPEC: u32 = 0x20c, unordered;
        /// Standard capabilities override.
        VENDOR_CAPABILITIES0: u32 = 0x21c, unordered;
        /// HS400 command input strobe.
        DDR_200_CFG: u32 = 0x224, unordered;
        /// Latched BUS_ON/OFF and IO_LOW/HIGH requests.
        PWRCTL_STATUS: u32 = 0x240, unordered;
        /// Power interrupt enable.
        PWRCTL_MASK: u32 = 0x244, unordered;
        /// W1C for PWRCTL_STATUS.
        PWRCTL_CLEAR: u32 = 0x248, unordered;
        /// Acknowledge or fail supply changes.
        PWRCTL_CTL: u32 = 0x24c, unordered;
        /// FIFO selection and DLL power save.
        VENDOR_SPEC3: u32 = 0x250, unordered;
        /// DLL clock, frequency feedback and DDR calibration.
        DLL_CONFIG_2: u32 = 0x254, unordered;
        /// FIFO clock toggle and 7 nm process settings.
        DLL_CONFIG_3: u32 = 0x258, unordered;
        /// DDR configuration at the revised offset.
        DDR_CONFIG: u32 = 0x25c, unordered;
        /// Feedback clock source. linux: `VENDOR_SPEC_FUNC4`.
        VENDOR_SPEC4: u32 = 0x260, unordered;
        /// Core revision, independent of HOST_VERSION.
        MCI_VERSION: u32 = 0x318, unordered;
        /// 7 nm process DLL controls.
        DLL_USR_CTL: u32 = 0x388, unordered;
    }
}

/// Card supply off.
pub const BUS_OFF: u32 = 1;
/// Card supply on.
pub const BUS_ON: u32 = 1 << 1;
/// Low-voltage signalling.
pub const IO_LOW: u32 = 1 << 2;
/// High-voltage signalling.
pub const IO_HIGH: u32 = 1 << 3;
/// All four power interrupt sources.
pub const POWER: u32 = BUS_OFF | BUS_ON | IO_LOW | IO_HIGH;
/// Successful BUS_ON or BUS_OFF.
pub const BUS_SUCCESS: u32 = 1;
/// Failed BUS_ON or BUS_OFF.
pub const BUS_FAIL: u32 = 1 << 1;
/// Successful IO_LOW or IO_HIGH.
pub const IO_SUCCESS: u32 = 1 << 2;
/// Failed IO_LOW or IO_HIGH.
pub const IO_FAIL: u32 = 1 << 3;

/// Master clock source selector.
pub const MCLK_SEL: u32 = 3 << 8;
/// HC input mode override.
pub const SELECT_IN: u32 = 7 << 19;
/// Enable the HC input mode override.
pub const SELECT_IN_EN: u32 = 1 << 18;
/// Enable voltage control at the pads.
pub const PAD_SWITCH_EN: u32 = 1 << 15;
/// Select the low-voltage pad level.
pub const PAD_LOW: u32 = 1 << 16;
/// Allow idle clock gating.
pub const CLK_PWRSAVE: u32 = 1 << 1;
/// Allow DLL power saving.
pub const PWRSAVE_DLL: u32 = 1 << 3;
/// Alternate FIFO selection.
pub const FIFO_ALT_EN: u32 = 1 << 10;

/// Sample with the clock fed back from outside the SoC.
/// linux: `EXTERN_FB_CLK`.
pub const EXTERNAL_FEEDBACK: u32 = 1 << 24;

/// DLL reset.
pub const DLL_RST: u32 = 1 << 30;
/// DLL power down.
pub const DLL_PDN: u32 = 1 << 29;
/// Enable the DLL.
pub const DLL_EN: u32 = 1 << 16;
/// Clock/data recovery from incoming data.
pub const CDR_EN: u32 = 1 << 17;
/// Output recovered clock.
pub const CK_OUT_EN: u32 = 1 << 18;
/// Use the phase programmed by software.
pub const CDR_EXT_EN: u32 = 1 << 19;
/// Gray-coded tap.
pub const CDR_SELEXT: u32 = 15 << 20;
/// Track command and data in HS400.
pub const CMD_DAT_TRACK_SEL: u32 = 1;
/// Run the DDR loop.
pub const DDR_CAL_EN: u32 = 1;
/// Measure eight cycles instead of four.
pub const FLL_CYCLE_CNT: u32 = 1 << 18;
/// Hold the DLL clock during reset.
pub const DLL_CLOCK_DISABLE: u32 = 1 << 21;
/// Main DLL locked.
pub const DLL_LOCK: u32 = 1 << 7;
/// DDR DLL locked.
pub const DDR_DLL_LOCK: u32 = 1 << 11;
/// Clock command responses from the return strobe.
pub const CMDIN_RCLK_EN: u32 = 1 << 1;
/// Restart the FIFO write clock.
pub const RCLK_TOGGLE: u32 = 1 << 2;
