//! LN8411 A1/B0 register addresses from ln8411_A1.h.
/// Silicon ID.
pub const DEVICE_ID: u8 = 0x00;
/// Battery overvoltage.
pub const VBAT_OVP: u8 = 0x01;
/// Battery overcurrent.
pub const IBAT_OCP: u8 = 0x02;
/// Wired overvoltage.
pub const VUSB_OVP: u8 = 0x03;
/// Wireless overvoltage.
pub const VWPC_OVP: u8 = 0x04;
/// Bus overcurrent.
pub const IBUS_OCP: u8 = 0x05;
/// Bus undercurrent.
pub const IBUS_UCP: u8 = 0x06;
/// Midpoint high protection.
pub const PMID2OUT_OVP: u8 = 0x07;
/// Midpoint low protection.
pub const PMID2OUT_UVP: u8 = 0x08;
/// Converter, gates and pulldowns.
pub const CTRL1: u8 = 0x0a;
/// Switching frequency.
pub const CTRL2: u8 = 0x0b;
/// Watchdog.
pub const CTRL3: u8 = 0x0c;
/// Conversion ratio and TS pin.
pub const CTRL4: u8 = 0x0d;
/// Gate status.
pub const CTRL5: u8 = 0x0e;
/// Connection states.
pub const INT_STAT: u8 = 0x0f;
/// Connection events.
pub const INT_FLAG: u8 = 0x10;
/// Connection masks.
pub const INT_MASK: u8 = 0x11;
/// Fault events.
pub const FLT_FLAG: u8 = 0x12;
/// Fault masks.
pub const FLT_MASK: u8 = 0x13;
/// ADC control.
pub const ADC_CTRL: u8 = 0x14;
/// Channel disable mask.
pub const ADC_FN_DISABLE1: u8 = 0x15;
/// First byte of sample array.
pub const IBUS_ADC1: u8 = 0x16;
/// Comparator events.
pub const COMP_FLAG0: u8 = 0x2a;
/// Alarm level.
pub const COMP_STAT1: u8 = 0x2b;
/// Mode and conversion events.
pub const COMP_FLAG1: u8 = 0x2c;
/// ADC averaging.
pub const ADC_CTRL2: u8 = 0x2d;
/// Device mode.
pub const CFG_1: u8 = 0x31;
/// Interrupt latching.
pub const INT_MASK_2: u8 = 0x32;
/// Unlock key.
pub const LION_CTRL: u8 = 0x40;
/// Current sense direction.
pub const REG_49: u8 = 0x49;
/// Software reset.
pub const TEST_MODE_CTRL: u8 = 0x56;
/// Sense range.
pub const CFG_10: u8 = 0x5a;
/// Silicon revision.
pub const BC_STS_C: u8 = 0x62;
/// Alarm configuration.
pub const ALARM_CTRL: u8 = 0x74;
/// ADC freeze and latch control.
pub const ADC_CFG_2: u8 = 0x76;
/// Switching dither.
pub const SC_DITHER_CTRL: u8 = 0x78;
/// Midpoint comparator.
pub const LION_COMP_CTRL_1: u8 = 0x79;
/// Input comparator.
pub const LION_COMP_CTRL_2: u8 = 0x7a;
/// Input FET comparator.
pub const LION_COMP_CTRL_4: u8 = 0x7c;
/// FET driver.
pub const OVPGATE_CTRL_0: u8 = 0x89;
/// A1 sense trim.
pub const A1_WORKAROUND: u8 = 0x93;
/// Switching state.
pub const SYS_STS: u8 = 0x98;
/// Temperature and current direction.
pub const SAFETY_STS: u8 = 0x99;
/// Bus and timer.
pub const FAULT1_STS: u8 = 0x9a;
/// Input and output voltages.
pub const FAULT2_STS: u8 = 0x9b;
/// Battery and converter.
pub const FAULT3_STS: u8 = 0x9c;
/// Enable pump.
pub const CP_EN: u8 = 0x80;
/// Enable QB.
pub const QB_EN: u8 = 0x40;
/// Freeze ADC updates.
pub const PAUSE_ADC: u8 = 0x20;
/// Connect USB.
pub const OVPGATE_EN: u8 = 8;
/// Connect wireless path.
pub const WPCGATE_EN: u8 = 16;
/// Software override key.
pub const OVERRIDE: u8 = 0xaa;
/// Reset key.
pub const RESET: u8 = 0xc6;
/// Conversion complete.
pub const ADC_DONE: u8 = 4;
