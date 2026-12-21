//! linux: drivers/thermal/qcom/bcl_pmic5.c.
/// Monitor enable.
pub const BCL_MONITOR_EN: u8 = 0x46;
/// Live battery limiting levels.
pub const BCL_IRQ_STATUS: u8 = 0x08;
/// Current threshold.
pub const BCL_IBAT_HIGH: u8 = 0x4b;
/// Severe current threshold.
pub const BCL_IBAT_TOO_HIGH: u8 = 0x4c;
/// Current ADC code.
pub const BCL_IBAT_READ: u8 = 0x86;
/// Battery ADC code.
pub const BCL_VBAT_READ: u8 = 0x76;
/// ADC low threshold.
pub const BCL_VBAT_ADC_LOW: u8 = 0x48;
/// Comparator low threshold.
pub const BCL_VBAT_COMP_LOW: u8 = 0x49;
/// Comparator severe low threshold.
pub const BCL_VBAT_COMP_TLOW: u8 = 0x4a;
/// Battery voltage conversion enable.
pub const BCL_VBAT_CONV_REQ: u8 = 0x72;
/// Level zero.
pub const BCL_IRQ_L0: u8 = 1;
/// Level one.
pub const BCL_IRQ_L1: u8 = 2;
/// Level two.
pub const BCL_IRQ_L2: u8 = 4;
/// No new voltage conversion.
pub const BCL_VBAT_NO_READING: u8 = 127;
/// Monitor enable bit.
pub const MONITOR: u8 = 0x80;
