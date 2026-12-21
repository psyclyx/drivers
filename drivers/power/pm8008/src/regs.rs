//! QPNP page offsets from qcom_pm8008-regulator.c and qpnp-revid.h.
/// PMIC subtype.
pub const PM8008_SUBTYPE: u8 = 0x2c;
/// PMIC revision peripheral.
pub const REVID_PAGE: u8 = 0x01;
/// Chip control peripheral.
pub const MISC_PAGE: u8 = 0x09;
/// First of the consecutive LDO pages.
pub const LDO_PAGE: u8 = 0x40;
/// Shared chip enable.
pub const MISC_CHIP_ENABLE: u8 = 0x50;
/// Master enable.
pub const CHIP_ENABLE_BIT: u8 = 0x01;
/// Shutdown sources.
pub const MISC_SHUTDOWN_CTRL: u8 = 0x59;
/// Let software handle the LDO overcurrent interrupt.
pub const IGNORE_LDO_OCP_SHUTDOWN: u8 = 0x08;
/// LDO enable register.
pub const LDO_ENABLE: u8 = 0x46;
/// Output enable.
pub const ENABLE_BIT: u8 = 0x80;
/// Output status.
pub const LDO_STATUS1: u8 = 0x08;
/// Overcurrent indication.
pub const VREG_OCP_BIT: u8 = 0x20;
/// Output in regulation.
pub const VREG_READY_BIT: u8 = 0x80;
/// Mode status.
pub const MODE_STATE_MASK: u8 = 0x03;
/// Normal mode.
pub const MODE_STATE_NPM: u8 = 0x03;
/// Low power.
pub const MODE_STATE_LPM: u8 = 0x02;
/// Bypass.
pub const MODE_STATE_BYPASS: u8 = 0x00;
/// Voltage in mV, low byte first.
pub const LDO_VSET_LB: u8 = 0x40;
/// Primary mode request.
pub const LDO_MODE_CTL1: u8 = 0x45;
/// Primary mode field.
pub const MODE_PRIMARY_MASK: u8 = 7;
/// Normal mode request.
pub const LDO_MODE_NPM: u8 = 7;
/// Low power request.
pub const LDO_MODE_LPM: u8 = 4;
/// Overcurrent control.
pub const LDO_OCP_CTL1: u8 = 0x88;
/// Pulse high to clear.
pub const VREG_OCP_STATUS_CLR: u8 = 2;
/// OCP broadcast.
pub const LDO_OCP_BROADCAST_EN_BIT: u8 = 4;
/// Slew rate.
pub const LDO_STEPPER_CTL: u8 = 0x3b;
/// Clock divider exponent.
pub const STEP_RATE_MASK: u8 = 3;
/// Pull-down control.
pub const LDO_PD_CTL: u8 = 0xa0;
/// Strong pull-down.
pub const STRONG_PD_EN_BIT: u8 = 0x80;
