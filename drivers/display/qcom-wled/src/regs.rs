//! WLED5 control and sink offsets. linux: qcom-spmi-wled.c.
/// Control revision two.
pub const REV: u8 = 0x01;
/// Controller status.
pub const STATUS: u8 = 0x07;
/// Converter faults.
pub const FAULT: u8 = 0x08;
/// Real-time interrupt status.
pub const RT: u8 = 0x10;
/// Module power.
pub const ENABLE: u8 = 0x46;
/// Boost feedback selection.
pub const FEEDBACK: u8 = 0x48;
/// Switching frequency.
pub const SWITCH: u8 = 0x4c;
/// Overvoltage threshold.
pub const OVP: u8 = 0x4d;
/// Boost current.
pub const ILIM: u8 = 0x4e;
/// Sample and hold.
pub const HOLD: u8 = 0x58;
/// OVP confirmation timer.
pub const OVP_TIMER: u8 = 0x5f;
/// Torch brightness.
pub const PRE_BRIGHT: u8 = 0x61;
/// Torch latch.
pub const PRE_SYNC: u8 = 0x62;
/// Flash brightness.
pub const FLASH_BRIGHT: u8 = 0x63;
/// Flash latch.
pub const FLASH_SYNC: u8 = 0x64;
/// Flash ramp time.
pub const STEP: u8 = 0x65;
/// Flash voltage headroom.
pub const HEADROOM: u8 = 0x69;
/// Sample and hold before revision six.
pub const TEST4: u8 = 0xe5;
/// High-frequency RC oscillator override.
pub const PBUS_SYNC: u8 = 0xef;
/// Enabled current sinks, bits 7 through 4.
pub const SINKS: u8 = 0x46;
/// Current latch.
pub const SYNC: u8 = 0x47;
/// Modulator A enable.
pub const MOD_A: u8 = 0x50;
/// Modulator B enable.
pub const MOD_B: u8 = 0x60;
/// CABC input, plus ten hex for modulator B.
pub const SOURCE: u8 = 0x51;
/// Brightness width.
pub const WIDTH: u8 = 0x52;
/// Brightness, little-endian pair.
pub const BRIGHT: u8 = 0x53;
/// Latch per modulator.
pub const MOD_SYNC: u8 = 0x65;
/// String full-scale current in 2.5 mA steps.
pub const CURRENT: u8 = 0x72;
/// String modulator select.
pub const SELECT: u8 = 0x73;
/// Torch and flash enables.
pub const FLASH_CTL: u8 = 0xb0;
/// Selected flash strings.
pub const FLASH_SINKS: u8 = 0xb1;
/// Flash full-scale current.
pub const FLASH_FSC: u8 = 0xb2;
/// Flash current latch.
pub const FSC_SYNC: u8 = 0xb3;
/// Torch and flash timers.
pub const TIMER: u8 = 0xb5;
/// Flash shutdown latch.
pub const CLEAR: u8 = 0xb6;
