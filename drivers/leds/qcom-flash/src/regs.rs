//! MVFLASH 3-channel registers. linux: leds-qpnp-flash-v2.c and leds-qcom-flash.c.
/// Flash controller peripheral type.
pub const FLASH_TYPE_VAL: u8 = 0x18;
/// Incompatible four-channel block.
pub const FLASH_SUBTYPE_4CH_VAL: u8 = 0x07;
/// Two fault bits per channel.
pub const REG_LED_STATUS1: u8 = 0x08;
/// Power path and thermal status.
pub const REG_LED_STATUS2: u8 = 0x09;
/// Timer expiration flags.
pub const REG_LED_STATUS3: u8 = 0x0a;
/// Live interrupts.
pub const REG_INT_RT_STS: u8 = 0x10;
/// Source fault.
pub const LED_FAULT: u8 = 0x01;
/// All channels ramped down.
pub const ALL_RAMP_DOWN_DONE: u8 = 0x08;
/// All channels ramped up.
pub const ALL_RAMP_UP_DONE: u8 = 0x10;
/// Battery droop detected.
pub const VPH_DROOP_FAULT_MASK: u8 = 0x10;
/// Overtemperature inputs.
pub const THERMAL_OTST_MASK: u8 = 7;
/// Thermal overload.
pub const BOB_THM_OVERLOAD: u8 = 8;
/// Boost or input current limiting.
pub const OVERCURRENT: u8 = 0xe0;
/// First timer.
pub const REG_SAFETY_TMR: u8 = 0x40;
/// Enable timer.
pub const SAFETY_TMR_ENABLE: u8 = 0x80;
/// Torch mode.
pub const SAFETY_TMR_DISABLED: u8 = 0x13;
/// First current DAC.
pub const REG_TGR_CURRENT: u8 = 0x43;
/// Current code.
pub const CURRENT_MASK: u8 = 0x7f;
/// Module enable.
pub const REG_MOD_CTRL: u8 = 0x46;
/// Converter enable.
pub const MOD_ENABLE: u8 = 0x80;
/// Resolution by source.
pub const REG_IRES: u8 = 0x47;
/// Hardware trigger routing.
pub const REG_STROBE_CFG: u8 = 0x48;
/// First trigger.
pub const REG_STROBE_CTRL: u8 = 0x49;
/// External trigger.
pub const HW_SW_STROBE_SEL_BIT: u8 = 4;
/// Trigger fields.
pub const FLASH_HW_STROBE_MASK: u8 = 7;
/// Channel enables.
pub const EN_LED_CTRL: u8 = 0x4c;
/// All three channels.
pub const SOURCES: u8 = 7;
/// First headroom.
pub const REG_HDRM_PRGM: u8 = 0x4d;
/// Adaptive headroom.
pub const REG_HDRM_AUTO_MODE_CTRL: u8 = 0x50;
/// Startup delay.
pub const REG_WARMUP_DELAY: u8 = 0x51;
/// Short-circuit blanking.
pub const REG_ISC_DELAY: u8 = 0x52;
/// Thermal ramp control.
pub const REG_THERMAL_RMP_DN_RATE: u8 = 0x55;
/// First thermal trip.
pub const REG_THERMAL_THRSH1: u8 = 0x56;
/// Second thermal trip.
pub const REG_THERMAL_THRSH2: u8 = 0x57;
/// Third thermal trip.
pub const REG_THERMAL_THRSH3: u8 = 0x58;
/// Minimum threshold code.
pub const THERMAL_THRSH_MIN: u8 = 3;
/// Derating hysteresis.
pub const REG_THERMAL_HYSTERESIS: u8 = 0x59;
/// Derating debounce.
pub const REG_THERMAL_DEBOUNCE: u8 = 0x5a;
/// DAC ramp.
pub const REG_RGLR_RAMP_RATE: u8 = 0x5b;
/// Input threshold and hysteresis.
pub const REG_VPH_DROOP_THRESHOLD: u8 = 0x61;
/// Input filter.
pub const REG_VPH_DROOP_DEBOUNCE: u8 = 0x62;
/// Mitigation threshold.
pub const REG_ILED_GRT_THRSH: u8 = 0x67;
/// Low clamp on channels one and two.
pub const REG_LED1N2_ICLAMP_LOW: u8 = 0x68;
/// Mid clamp on channels one and two.
pub const REG_LED1N2_ICLAMP_MID: u8 = 0x69;
/// Low clamp on channel three.
pub const REG_LED3_ICLAMP_LOW: u8 = 0x6a;
/// Mid clamp on channel three.
pub const REG_LED3_ICLAMP_MID: u8 = 0x6b;
/// Mitigation policy.
pub const REG_MITIGATION_SEL: u8 = 0x6e;
/// Software mitigation request.
pub const REG_MITIGATION_SW: u8 = 0x6f;
/// Limit manager request.
pub const LMH_MITIGATION_EN_MASK: u8 = 1;
/// Charger request.
pub const CHGR_MITIGATION_EN_MASK: u8 = 0x10;
/// Limit manager level.
pub const REG_LMH_LEVEL: u8 = 0x70;
/// One-shot flags.
pub const REG_MULTI_STROBE_CTRL: u8 = 0x71;
/// Pulse generator strobe.
pub const REG_LPG_INPUT_CTRL: u8 = 0x72;
/// Fault detectors.
pub const REG_CURRENT_DERATE_EN: u8 = 0x76;
