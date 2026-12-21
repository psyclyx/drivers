//! TRILED registers and PBS sequence. linux: drivers/leds/leds-qti-tri-led.c.
/// Enable per sink.
pub const TRILED_REG_EN_CTL: u8 = 0x46;
/// All enable bits.
pub const TRILED_EN_CTL_MASK: u8 = 0xe0;
/// Enable position for sink zero.
pub const TRILED_EN_CTL_MAX_BIT: u8 = 7;
/// TRI-LED peripheral type.
pub const TRILED_TYPE: u8 = 0x19;
/// Three high-current outputs.
pub const TRILED_SUBTYPE_LED3H0L12: u8 = 2;
/// Two high-current outputs.
pub const TRILED_SUBTYPE_LED2H0L12: u8 = 3;
/// Mixed high and low-current outputs.
pub const TRILED_SUBTYPE_LED1H2L12: u8 = 4;
/// Power request.
pub const PBS_ARG: u8 = 0x42;
/// Clear trigger.
pub const PBS_TRIG_CLR: u8 = 0xe6;
/// Set trigger.
pub const PBS_TRIG_SET: u8 = 0xe5;
/// Force boost supply.
pub const PBS_ENABLE: u8 = 1;
/// Release boost supply.
pub const PBS_DISABLE: u8 = 2;
