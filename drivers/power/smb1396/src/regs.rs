//! SMB1396 divide-by-two register pages from smb1398-charger.c.
/// Revision page.
pub const REVID: u8 = 0x01;
/// Silicon revision.
pub const REVID_REVISION4: u8 = 3;
/// Converter page.
pub const PERPH0: u8 = 0x26;
/// Secondary IRQ and protection page.
pub const PERPH1: u8 = 0x27;
/// Attached supplies.
pub const INPUT_STATUS: u8 = 0x09;
/// USB input.
pub const INPUT_USB_IN: u8 = 2;
/// Wireless input.
pub const INPUT_WLS_IN: u8 = 1;
/// Real-time line values on either page.
pub const INT_RT_STS: u8 = 0x10;
/// USB overvoltage.
pub const USB_IN_OVLO_STS: u8 = 0x80;
/// Wireless overvoltage.
pub const WLS_IN_OVLO_STS: u8 = 0x40;
/// USB undervoltage.
pub const USB_IN_UVLO_STS: u8 = 0x20;
/// Wireless undervoltage.
pub const WLS_IN_UVLO_STS: u8 = 0x10;
/// Reverse current.
pub const DIV2_IREV_LATCH_STS: u8 = 8;
/// Output undervoltage.
pub const VOL_UV_LATCH_STS: u8 = 4;
/// Thermal shutdown.
pub const TEMP_SHUTDOWN_STS: u8 = 2;
/// Flying capacitor fault.
pub const CFLY_HARD_FAULT_LATCH_STS: u8 = 1;
/// High window.
pub const DIV2_WIN_OV_STS: u8 = 0x80;
/// Low window.
pub const DIV2_WIN_UV_STS: u8 = 0x40;
/// Current limit.
pub const DIV2_ILIM_STS: u8 = 0x20;
/// Flying capacitor startup complete.
pub const DIV2_CFLY_SS_DONE_STS: u8 = 2;
/// Converter state.
pub const MODE_STATUS: u8 = 0x41;
/// External enable.
pub const SMB_EN: u8 = 0x80;
/// Pre-enable.
pub const PRE_EN_DCDC: u8 = 0x40;
/// Secondary enabled.
pub const DIV2_EN_SLAVE: u8 = 0x20;
/// Low-current mode.
pub const LCM_EN: u8 = 0x10;
/// Divide-by-two converter enabled.
pub const DIV2_EN: u8 = 8;
/// Buck converter enabled.
pub const BUCK_EN: u8 = 4;
/// Flying capacitor ready.
pub const CFLY_SS_DONE: u8 = 2;
/// DC/DC enabled.
pub const DCDC_EN: u8 = 1;
/// Window conditions.
pub const SWITCHER_OFF_WIN_STATUS: u8 = 0x42;
/// Input faults.
pub const SWITCHER_OFF_VIN_STATUS: u8 = 0x43;
/// USB overvoltage.
pub const USB_IN_OVLO: u8 = 8;
/// USB undervoltage.
pub const USB_IN_UVLO: u8 = 2;
/// Latched faults.
pub const SWITCHER_OFF_FAULT: u8 = 0x44;
/// Reverse current latch.
pub const DIV2_IREV_LATCH: u8 = 4;
/// Thermal shutdown latch.
pub const TEMP_SHDWN: u8 = 2;
/// Buck mode.
pub const BUCK_CC_CV_STATE: u8 = 0x45;
/// Input current limiter.
pub const INPUT_CURRENT_REGULATION: u8 = 0x46;
/// Current limiting.
pub const DIV2_IN_ILIM: u8 = 1;
/// Input suspend.
pub const MISC_USB_WLS_SUSPEND: u8 = 0x30;
/// USB suspend.
pub const USB_SUSPEND: u8 = 1;
/// Wireless suspend.
pub const WLS_SUSPEND: u8 = 2;
/// Software switches.
pub const MISC_SL_SWITCH_EN: u8 = 0x31;
/// Permit the secondary.
pub const EN_SLAVE: u8 = 2;
/// Permit switching.
pub const EN_SWITCHER: u8 = 1;
/// Converter path.
pub const MISC_DIV2_3LVL_CTRL: u8 = 0x32;
/// Select divide-by-two.
pub const EN_DIV2_CP: u8 = 4;
/// Converter ownership.
pub const MISC_CFG0: u8 = 0x34;
/// Software control.
pub const SW_EN_SWITCHER_BIT: u8 = 8;
/// Reverse protection disable.
pub const CFG_DIS_FPF_IREV_BIT: u8 = 2;
/// Operating mode.
pub const MISC_CFG1: u8 = 0x35;
/// Combo operation.
pub const OP_MODE_COMBO: u8 = 2;
/// TEMP pin function.
pub const MISC_CFG2: u8 = 0x36;
/// Alternate temperature function.
pub const CFG_TEMP_PIN_ITEMP: u8 = 2;
/// Secondary clock source and window.
pub const NOLOCK_SPARE: u8 = 0x37;
/// Independent secondary oscillator.
pub const EN_SLAVE_OWN_FREQ_BIT: u8 = 0x20;
/// Low window threshold select.
pub const DIV2_WIN_UV_SEL_BIT: u8 = 0x10;
/// Synchronization phase.
pub const PERPH0_DIV2_SLAVE: u8 = 0x52;
/// Quarter-cycle offset.
pub const CFG_DIV2_SYNC_CLK_PHASE_90: u8 = 1;
/// Current comparators.
pub const DIV2_CURRENT: u8 = 0x55;
/// Current-limit detection.
pub const DIV2_EN_ILIM_DET: u8 = 4;
/// Voltage window.
pub const DIV2_PROTECTION: u8 = 0x56;
/// Overvoltage threshold.
pub const DIV2_WIN_OV_SEL_MASK: u8 = 3;
/// High window setting.
pub const WIN_OV_500_MV: u8 = 3;
/// Input current limit.
pub const IIN_SS_DAC_TARGET: u8 = 0x69;
/// Input limit DAC in 50 mA units.
pub const IIN_SS_DAC_VALUE_MASK: u8 = 0x7f;
/// Current comparator reference.
pub const PERPH0_DIV2_REF_CFG: u8 = 0x71;
/// Reverse threshold.
pub const CFG_IREV_REF_BIT: u8 = 4;
/// Switching window detection.
pub const PERPH0_CFG_SDCDC: u8 = 0x7a;
/// Enable low window detection.
pub const EN_WIN_UV_BIT: u8 = 0x80;
/// Input overvoltage control.
pub const PERPH0_SOVP_CFG0: u8 = 0x80;
/// Pulse on disconnect.
pub const CFG_OVP_IGNORE_UVLO: u8 = 0x20;
/// Supply thresholds.
pub const PERPH0_SSUPPLY_CFG0: u8 = 0x82;
/// High voltage OVP selection.
pub const EN_HV_OV_OPTION2_BIT: u8 = 0x80;
/// Medium voltage OVP selection.
pub const EN_MV_OV_OPTION2_BIT: u8 = 0x20;
/// TEMP mux.
pub const SSUPLY_TEMP_CTRL: u8 = 0x83;
/// Output selection.
pub const SEL_OUT_TEMP_MAX_MASK: u8 = 0xe0;
/// Disconnect output.
pub const SEL_OUT_HIGHZ: u8 = 0;
/// Temperature signal.
pub const SEL_OUT_VTEMP: u8 = 0x20;
/// Current feedback.
pub const SEL_OUT_IIN_FB: u8 = 0x80;
/// Overvoltage threshold on page one.
pub const PERPH1_LOCK_SPARE: u8 = 0xc3;
/// Supply overvoltage field.
pub const CFG_LOCK_SPARE1_MASK: u8 = 0xc0;
/// 14 V option.
pub const OVP_14V: u8 = 0x40;
