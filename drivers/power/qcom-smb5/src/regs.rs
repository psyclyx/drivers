//! SMB5 page-relative offsets. linux: drivers/power/supply/qcom/smb5-reg.h.
/// Live interrupt lines on any page.
pub const RT_STS: u8 = 0x10;
/// Charger phase.
pub const CHG_STATUS: u8 = 0x06;
/// Battery temperature limit flags.
pub const CHG_TEMP: u8 = 0x0d;
/// Charging enable command.
pub const CHG_ENABLE: u8 = 0x42;
/// Charging pause.
pub const CHG_PAUSE: u8 = 0x43;
/// Recharge selection and inhibit.
pub const CHGR_CFG2: u8 = 0x51;
/// First charger resume delay selector. Linux uses bit 1.
pub const RESUME_1: u8 = 0x52;
/// Second charger resume delay selector. Linux uses bit 6.
pub const RESUME_2: u8 = 0x53;
/// Fast charge current.
pub const FCC: u8 = 0x61;
/// Analog taper current threshold in 50 mA steps.
pub const TCCC_TERM: u8 = 0x63;
/// High and low termination thresholds.
pub const ADC_ITERM: u8 = 0x67;
/// Recharge sample count.
pub const RECHARGE_SAMPLES: u8 = 0x6b;
/// ADC termination sample selection.
pub const ADC_TERM_CFG: u8 = 0x6c;
/// Float voltage.
pub const FLOAT_VOLTAGE: u8 = 0x70;
/// Analog inhibit threshold.
pub const INHIBIT: u8 = 0x72;
/// SOC threshold.
pub const RECHARGE_SOC: u8 = 0x7d;
/// Voltage threshold.
pub const ADC_RECHARGE: u8 = 0x7e;
/// Battery thermal compensation.
pub const JEITA_EN: u8 = 0x90;
/// Hot current reduction.
pub const JEITA_HOT: u8 = 0x92;
/// Cold current reduction.
pub const JEITA_COLD: u8 = 0x93;
/// Soft JEITA trips, big-endian hot then cold.
pub const JEITA_SOFT: u8 = 0x94;
/// Hard JEITA trips, big-endian hot then cold.
pub const JEITA_HARD: u8 = 0x98;
/// Fast charge safety timer.
pub const SAFETY_TIMER: u8 = 0xa2;
/// Analog termination select.
pub const ENG_CHARGING: u8 = 0xc0;
/// DCDC input current limits.
pub const ICL_MAX_STATUS: u8 = 0x06;
/// Dynamic limit result.
pub const AICL_STATUS: u8 = 0x0a;
/// DCDC power path.
pub const POWER_PATH: u8 = 0x0b;
/// Boost command.
pub const OTG: u8 = 0x40;
/// Switching frequency.
pub const FSW_SEL: u8 = 0x50;
/// Boost current limit.
pub const OTG_CURRENT: u8 = 0x52;
/// Boost enable source.
pub const OTG_CFG: u8 = 0x53;
/// DC input limit.
pub const DC_LIMIT: u8 = 0x8c;
/// Battery interface ADC channel enables.
pub const ADC_ENABLE: u8 = 0x82;
/// Bias current resistor selectors for four thermistors.
pub const ADC_PULL: u8 = 0x86;
/// Charger detection status and result.
pub const APSD_STATUS: u8 = 0x07;
/// Hardware QC2 voltage indication, bits 2…0.
pub const QC_CHANGE: u8 = 0x09;
/// USB or DC suspend.
pub const CMD_IL: u8 = 0x40;
/// Restart charger detection.
pub const CMD_APSD: u8 = 0x41;
/// USB input override.
pub const CMD_ICL_OVERRIDE: u8 = 0x42;
/// Manual HVDCP voltage request or single pulse.
pub const CMD_HVDCP: u8 = 0x43;
/// PD voltage allowance.
pub const ADAPTER_ALLOW: u8 = 0x44;
/// Charger detection on CC.
pub const TYPE_C_CFG: u8 = 0x58;
/// QC2 voltage ceiling in bits 7 and 6.
pub const PULSE_MAX: u8 = 0x5b;
/// BC1.2 and HVDCP.
pub const USB_OPTIONS_1: u8 = 0x62;
/// Floating input behavior.
pub const USB_OPTIONS_2: u8 = 0x63;
/// Limit override after detection.
pub const USB_LOAD: u8 = 0x65;
/// USB3 and USB51.
pub const USB_ICL_OPTIONS: u8 = 0x66;
/// USB input current.
pub const USB_LIMIT: u8 = 0x70;
/// Dynamic limit algorithm.
pub const AICL_OPTIONS: u8 = 0x80;
/// Low voltage threshold.
pub const AICL_5V: u8 = 0x81;
/// Continuous mode threshold.
pub const AICL_CONT: u8 = 0x84;
/// DC input missing poller.
pub const DC_LOAD: u8 = 0x65;
/// Sink status.
pub const TYPE_C_SNK: u8 = 0x06;
/// Source status.
pub const TYPE_C_SRC: u8 = 0x08;
/// Attachment and orientation.
pub const TYPE_C_MISC: u8 = 0x0b;
/// Legacy and noncompliant.
pub const LEGACY_CABLE: u8 = 0x0d;
/// Power role and try mode.
pub const TYPE_C_MODE: u8 = 0x44;
/// Software VCONN control.
pub const VCONN: u8 = 0x46;
/// Orientation override.
pub const CCOUT: u8 = 0x48;
/// Sink accessory current detection.
pub const DEBUG_SNK: u8 = 0x4a;
/// Unoriented accessory detection.
pub const DEBUG_SRC: u8 = 0x4c;
/// CC moisture comparators.
pub const CRUDE_SENSOR: u8 = 0x4e;
/// SBU analog current source selection.
pub const SBU_CFG: u8 = 0x6a;
/// Source exit thresholds.
pub const EXIT_STATE: u8 = 0x50;
/// Rp selection.
pub const CURRSRC: u8 = 0x52;
/// First interrupt configuration.
pub const TYPE_C_INT1: u8 = 0x5e;
/// Second interrupt configuration.
pub const TYPE_C_INT2: u8 = 0x60;
/// CC debounce control.
pub const DEBOUNCE: u8 = 0x62;
/// Micro USB mode.
pub const U_USB_CFG: u8 = 0x70;
/// Thermal regulator and sensor flags.
pub const TEMP_RANGE: u8 = 0x06;
/// Watchdog service.
pub const PET: u8 = 0x43;
/// Trigger input current measurement.
pub const AICL_CMD: u8 = 0x44;
/// Watchdog policy.
pub const WD_CFG: u8 = 0x51;
/// Watchdog timing.
pub const WD_TIMING: u8 = 0x53;
/// Periodic input measurement.
pub const AICL_RERUN_TIME: u8 = 0x61;
/// Thermal input selection.
pub const THERMREG_SRC: u8 = 0x70;

/// Die temperature threshold, most significant byte first.
pub const DIE_HIGH: u8 = 0xa0;
/// External charger thermistor threshold.
pub const SMB_HIGH: u8 = 0xbc;
/// SMB_EN software permissions and override.
pub const SMB_EN_CMD: u8 = 0x48;
/// Select CP or STAT output.
pub const SMB_CFG: u8 = 0x90;
/// Select charge pump operation.
pub const SMB_EN_SEL: u8 = 1 << 4;
/// Override output level.
pub const SMB_EN_OVERRIDE_VALUE: u8 = 1 << 4;
/// Override hardware control of SMB_EN.
pub const SMB_EN_OVERRIDE: u8 = 1 << 3;
/// Permit STAT assertion.
pub const EN_STAT_CMD: u8 = 1 << 2;
/// Permit CP assertion.
pub const EN_CP_CMD: u8 = 1;
