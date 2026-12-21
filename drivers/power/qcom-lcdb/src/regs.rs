//! PM6150L offsets and fields. linux: qpnp-lcdb-regulator.c.
/// Minor revision.
pub const LCDB_REVISION3: u8 = 0x02;
/// Major revision.
pub const LCDB_REVISION4: u8 = 0x03;
/// Start of status block.
pub const LCDB_STS1: u8 = 0x08;
/// Live interrupts.
pub const INT_RT_STATUS: u8 = 0x10;
/// Bias in regulation.
pub const VREG_OK_RT_STS_BIT: u8 = 1;
/// Short circuit.
pub const SC_ERROR_RT_STS_BIT: u8 = 2;
/// LDO ready in STS3.
pub const LDO_VREG_OK_BIT: u8 = 0x80;
/// NCP ready in STS4.
pub const NCP_VREG_OK_BIT: u8 = 0x80;
/// Auto wake on and off periods.
pub const LCDB_AUTO_TOUCH_WAKE_CTL: u8 = 0x40;
/// Boost voltage selector.
pub const LCDB_BST_OUTPUT_VOLTAGE: u8 = 0x41;
/// Boost DAC field.
pub const BST_OUTPUT_VOLTAGE_MASK: u8 = 0x3f;
/// Power sequence.
pub const LCDB_CONFIG_SEL: u8 = 0x43;
/// Power-on configuration.
pub const PWRUP_CONFIG_SEL_MASK: u8 = 7;
/// Enable sequencer.
pub const LCDB_MODULE_RDY: u8 = 0x45;
/// Module ready.
pub const MODULE_RDY_BIT: u8 = 0x80;
/// Module control.
pub const LCDB_ENABLE_CTL1: u8 = 0x46;
/// Enable both bias outputs.
pub const MODULE_EN_BIT: u8 = 0x80;
/// Arm external enable.
pub const HWEN_RDY_BIT: u8 = 0x40;
/// Boost pull-down.
pub const LCDB_BST_PD_CTL: u8 = 0x47;
/// Boost current limit.
pub const LCDB_BST_ILIM_CTL: u8 = 0x4b;
/// Pulse skipping.
pub const LCDB_PS_CTL: u8 = 0x50;
/// Boost status debounce.
pub const LCDB_BST_VREG_OK_CTL: u8 = 0x55;
/// Boost soft start.
pub const LCDB_BST_SS_CTL: u8 = 0x5b;
/// Power delays.
pub const LCDB_PWRUP_PWRDN_CTL: u8 = 0x66;
/// Power-up field.
pub const PWRUP_DELAY_MASK: u8 = 0x0c;
/// Power-down field.
pub const PWRDN_DELAY_MASK: u8 = 3;
/// LDO voltage selector.
pub const LCDB_LDO_OUTPUT_VOLTAGE: u8 = 0x71;
/// Bias DAC field.
pub const SET_OUTPUT_VOLTAGE_MASK: u8 = 0x1f;
/// LDO status debounce.
pub const LCDB_LDO_VREG_OK_CTL: u8 = 0x75;
/// LDO pull-down.
pub const LCDB_LDO_PD_CTL: u8 = 0x77;
/// Forced discharge.
pub const LCDB_LDO_FORCE_PD_CTL: u8 = 0x79;
/// Force pull-down.
pub const LDO_FORCE_PD_EN_BIT: u8 = 1;
/// Override pull-down.
pub const LDO_FORCE_PD_MODE: u8 = 0x80;
/// LDO operating current limit.
pub const LCDB_LDO_ILIM_CTL1: u8 = 0x7b;
/// LDO startup current limit.
pub const LCDB_LDO_ILIM_CTL2: u8 = 0x7c;
/// LDO soft start.
pub const LCDB_LDO_SOFT_START_CTL: u8 = 0x7f;
/// Charge pump voltage.
pub const LCDB_NCP_OUTPUT_VOLTAGE: u8 = 0x81;
/// Track LDO.
pub const EN_NCP_VOUT_SYMMETRY_BIT: u8 = 0x80;
/// Charge pump status debounce.
pub const LCDB_NCP_VREG_OK_CTL: u8 = 0x85;
/// Charge pump pull-down.
pub const LCDB_NCP_PD_CTL: u8 = 0x87;
/// Charge pump operating current limit.
pub const LCDB_NCP_ILIM_CTL1: u8 = 0x8b;
/// Charge pump startup current limit.
pub const LCDB_NCP_ILIM_CTL2: u8 = 0x8c;
/// Charge pump soft start.
pub const LCDB_NCP_SOFT_START_CTL: u8 = 0x8f;
/// Enable current limiter.
pub const EN_ILIM_BIT: u8 = 0x80;
/// Enable pulse skipping.
pub const EN_PS_BIT: u8 = 0x80;
/// Soft start time selector.
pub const SOFT_START_MASK: u8 = 3;
/// Disable pull-down.
pub const DIS_PULLDOWN_BIT: u8 = 2;
/// Strong pull-down.
pub const PD_STRENGTH_BIT: u8 = 1;
