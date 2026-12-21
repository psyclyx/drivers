//! linux: qpnp-power-on.c Gen2 and Gen3 peripheral offsets.
/// PON subtype.
pub const PERPH_SUBTYPE: u8 = 0x05;
/// External reset action.
pub const RESIN_S2_CNTL: u8 = 0x46;
/// Gen3 power-hold reset action.
pub const PS_HOLD_RST_CTL_GEN3: u8 = 0x52;
/// Gen2 watchdog reset enable.
pub const WD_RST_S2_CTL2: u8 = 0x57;
/// Gen2 power-hold reset action.
pub const PS_HOLD_RST_CTL: u8 = 0x5a;
/// Gen2 momentary power loss enable.
pub const SMPL_CTL: u8 = 0x7f;
/// Gen2 power-on triggers.
pub const TRIGGER_EN: u8 = 0x80;
/// Software restart reason.
pub const SOFT_RB_SPARE: u8 = 0x8f;
/// Gen2 power-on sources.
pub const PON_REASON1: u8 = 0xc0;
/// Gen2 warm reset.
pub const WARM_RESET_REASON1: u8 = 0xc2;
/// Gen2 power-off source.
pub const POFF_REASON1: u8 = 0xc5;
/// Gen2 power-off class.
pub const OFF_REASON: u8 = 0xc7;
/// Gen2 fault bitmap low byte.
pub const FAULT_REASON1: u8 = 0xc8;
/// Gen2 stage-three source.
pub const S3_RESET_REASON: u8 = 0xca;
/// Action enabled in second control byte.
pub const RESET_EN: u8 = 0x80;
/// Action mask in first control byte.
pub const POWER_OFF_MASK: u8 = 0x0f;
hw::regs! {
 /// PS_HOLD aperture.
 pub map HOLD{
 /// Deassert after the reason and PMIC fields are visible.
 PS_HOLD:u32=0;
 }
}
hw::regs! {
 /// Retained IMEM word.
 pub map IMEM{
 /// Boot firmware restart code.
 RESTART_REASON:u32=0,unordered;
 }
}
