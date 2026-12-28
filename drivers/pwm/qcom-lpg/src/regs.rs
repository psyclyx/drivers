//! PWM and LPG LUT registers. linux: drivers/pwm/pwm-qti-lpg.c.
/// Peripheral subtype.
pub const REG_PERPH_SUBTYPE: u8 = 0x05;
/// Envelope direction and pauses.
pub const REG_PATTERN_CONFIG: u8 = 0x40;
/// Size and reference.
pub const REG_PWM_SIZE_CLK: u8 = 0x41;
/// Divider and exponent.
pub const REG_PWM_FREQ_PREDIV_CLK: u8 = 0x42;
/// Glitch removal control.
pub const REG_PWM_TYPE_CONFIG: u8 = 0x43;
/// Duty low.
pub const REG_PWM_VALUE_LSB: u8 = 0x44;
/// Duty high.
pub const REG_PWM_VALUE_MSB: u8 = 0x45;
/// Output gating.
pub const REG_ENABLE_CONTROL: u8 = 0x46;
/// Latch shadow duty register.
pub const REG_PWM_SYNC: u8 = 0x47;
/// Ramp duration low.
pub const REG_RAMP_STEP_DURATION_LSB: u8 = 0x50;
/// Ramp duration high.
pub const REG_RAMP_STEP_DURATION_MSB: u8 = 0x51;
/// High-index pause.
pub const REG_PAUSE_HI_MULTIPLIER: u8 = 0x52;
/// Low-index pause.
pub const REG_PAUSE_LO_MULTIPLIER: u8 = 0x54;
/// Last LUT entry.
pub const REG_HI_INDEX: u8 = 0x56;
/// First LUT entry.
pub const REG_LO_INDEX: u8 = 0x57;
/// Pause at start.
pub const PATTERN_EN_PAUSE_LO: u8 = 1;
/// Pause at end.
pub const PATTERN_EN_PAUSE_HI: u8 = 2;
/// Alternate direction.
pub const PATTERN_RAMP_TOGGLE: u8 = 4;
/// Restart after the last entry.
pub const PATTERN_REPEAT: u8 = 8;
/// Start at first index.
pub const PATTERN_RAMP_LO_TO_HI: u8 = 0x10;
/// Standalone PWM layout.
pub const SUBTYPE_PWM: u8 = 0x0b;
/// High-resolution layout. linux: leds-qcom-lpg.c, LPG_SUBTYPE_HI_RES_PWM.
pub const SUBTYPE_HI_RES: u8 = 0x0c;
/// Eight to 15-bit duty selector on the high-resolution layout.
pub const PWM_SIZE_HI_RES_MASK: u8 = 0x70;
/// Source selector on the high-resolution layout.
pub const PWM_CLK_HI_RES_MASK: u8 = 7;
/// Duty high bits on the high-resolution layout.
pub const PWM_VALUE_MSB_HI_RES_MASK: u8 = 0x7f;
/// LPG Lite layout.
pub const SUBTYPE_LPG_LITE: u8 = 0x11;
/// Nine-bit duty.
pub const PWM_SIZE_MASK: u8 = 0x10;
/// Nine-bit duty on standalone PWM.
pub const PWM_SIZE_PWM_MASK: u8 = 4;
/// Source selector.
pub const PWM_CLK_FREQ_SEL_MASK: u8 = 3;
/// Clock predivider.
pub const PWM_FREQ_PREDIV_MASK: u8 = 0x60;
/// Divider exponent.
pub const PWM_FREQ_EXPONENT_MASK: u8 = 7;
/// Glitch removal.
pub const PWM_EN_GLITCH_REMOVAL_MASK: u8 = 0x20;
/// Duty high bit.
pub const PWM_VALUE_MSB_MASK: u8 = 1;
/// Output enable.
pub const EN_OUT_BIT: u8 = 0x80;
/// Fixed duty source.
pub const PWM_SRC_SELECT_MASK: u8 = 4;
/// Ramp enable.
pub const EN_RAMP_GEN_MASK: u8 = 2;
/// Commit duty.
pub const PWM_VALUE_SYNC: u8 = 1;
/// LUT index.
pub const HI_LO_IDX_MASK: u8 = 0x3f;
/// First LUT duty.
pub const REG_LUT_1_LSB: u8 = 0x42;
/// Start selected ramps.
pub const REG_LUT_RAMP_CONTROL: u8 = 0xc8;
/// Duty high bit in LUT.
pub const LUT_VALUE_MSB_MASK: u8 = 1;
/// Pattern firmware enable. linux: leds-qcom-lpg.c, SDAM_REG_PBS_SEQ_EN.
pub const SDAM_SEQ_EN: u8 = 0x42;
/// Step duration shared by all channels, in 7.8 ms.
pub const SDAM_STEP: u8 = 0x47;
/// Settings of the first channel.
pub const SDAM_CHANNEL: u8 = 0x48;
/// Distance between two channels.
pub const SDAM_CHANNEL_STRIDE: u8 = 14;
/// Channels with settings.
pub const SDAM_CHANNELS: u8 = 3;
/// Pattern enable, relative to a channel.
pub const SDAM_EN: u8 = 0;
/// Repeat and pauses.
pub const SDAM_CONFIG: u8 = 1;
/// Last entry.
pub const SDAM_END: u8 = 3;
/// First entry.
pub const SDAM_START: u8 = 4;
/// Position kept by the firmware.
pub const SDAM_COUNTER: u8 = 6;
/// Steps spent on the last entry.
pub const SDAM_PAUSE_HI: u8 = 8;
/// Steps spent on the first entry.
pub const SDAM_PAUSE_LO: u8 = 9;
/// Set the software trigger.
pub const SDAM_TRIG_SET: u8 = 0xe5;
/// Clear the software trigger.
pub const SDAM_TRIG_CLR: u8 = 0xe6;
/// First entry in the table SDAM.
pub const SDAM_TABLE: u8 = 0x45;
/// First entry as the firmware counts it, from 0x40.
pub const SDAM_TABLE_INDEX: u8 = 5;
/// Entries in the table SDAM.
pub const SDAM_LUT_COUNT_MAX: u8 = 122;
/// Hardware entries.
pub const LPG_LUT_COUNT_MAX: u8 = 47;
