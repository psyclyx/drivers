//! TCPCI and Maxim vendor byte offsets. linux: google_tcpci_shim.h.
/// Identification block.
pub const VENDOR_ID: u8 = 0x00;
/// Latched events, W1C.
pub const ALERT: u8 = 0x10;
/// Enabled interrupt causes.
pub const ALERT_MASK: u8 = 0x12;
/// Power change mask.
pub const POWER_STATUS_MASK: u8 = 0x14;
/// Fault mask.
pub const FAULT_STATUS_MASK: u8 = 0x15;
/// VSafe0V mask.
pub const EXTENDED_STATUS_MASK: u8 = 0x16;
/// Fast role swap mask.
pub const ALERT_EXTENDED_MASK: u8 = 0x17;
/// Orientation and BIST.
pub const TCPC_CTRL: u8 = 0x19;
/// CC terminations.
pub const ROLE_CTRL: u8 = 0x1a;
/// VCONN and discharge.
pub const POWER_CTRL: u8 = 0x1c;
/// CC comparators.
pub const CC_STATUS: u8 = 0x1d;
/// Power and initialization status.
pub const POWER_STATUS: u8 = 0x1e;
/// POWER_STATUS comparator above the vSafe5V window.
pub const SRC_HI_VOLT: u8 = 1 << 5;
/// Fault bits.
pub const FAULT_STATUS: u8 = 0x1f;
/// VSafe0V.
pub const EXTENDED_STATUS: u8 = 0x20;
/// Extended causes, W1C.
pub const ALERT_EXTENDED: u8 = 0x21;
/// Power path and toggle commands.
pub const COMMAND: u8 = 0x23;
/// Automatic GoodCRC fields.
pub const MSG_HDR_INFO: u8 = 0x2e;
/// Receive enables.
pub const RX_DETECT: u8 = 0x2f;
/// Hidden receive buffer.
pub const RX_BYTE_CNT: u8 = 0x30;
/// Transmit command.
pub const TRANSMIT: u8 = 0x50;
/// Hidden transmit buffer.
pub const TX_BYTE_CNT: u8 = 0x51;
/// VBUS ADC.
pub const VBUS_VOLTAGE: u8 = 0x70;
/// Sink disconnect threshold.
pub const VBUS_SINK_DISCONNECT_THRESH: u8 = 0x72;
/// High threshold.
pub const VBUS_VOLTAGE_ALARM_HI_CFG: u8 = 0x76;
/// Low threshold.
pub const VBUS_VOLTAGE_ALARM_LO_CFG: u8 = 0x78;
/// Vendor causes.
pub const VENDOR_ALERT: u8 = 0x80;
/// Enabled vendor causes.
pub const VENDOR_ALERT_MASK: u8 = 0x82;
/// Charger detection.
pub const VENDOR_BC_STATUS1: u8 = 0x87;
/// VCONN current.
pub const VENDOR_VCON_CTRL: u8 = 0x8b;
/// BC detector enable.
pub const VENDOR_BC_CTRL1: u8 = 0x8f;
/// Manual D+/D- contact drive.
pub const VENDOR_BC_CTRL2: u8 = 0x90;
/// External boost.
pub const VENDOR_EXTBST_CTRL: u8 = 0x92;
/// D+ and D- switches.
pub const VENDOR_USBSW_CTRL: u8 = 0x93;
/// SBU switches.
pub const VENDOR_SBUSW_CTRL: u8 = 0x94;
/// Any TX completion.
pub const TX: u16 = 0x70;
/// Received message.
pub const RX: u16 = 0x04;
/// Received hard reset.
pub const HARD_RESET: u16 = 0x08;
/// Overrun.
pub const OVERFLOW: u16 = 0x400;
/// Maxim interrupt.
pub const VENDOR: u16 = 0x8000;
/// Extended alert.
pub const EXTENDED: u16 = 0x4000;
/// Fault latched.
pub const FAULT: u16 = 0x200;
/// Both voltage alarms.
pub const ALARMS: u16 = 0x180;
/// Default interrupt mask including faults.
pub const MASK: u16 = 0xee7f;

/// CC comparator outputs.
pub const CC_STATUS2: u8 = 0x85;
/// Flash or SAR sample.
pub const ADC_STATUS: u8 = 0x89;
/// Comparator enable and dry detection.
pub const CC_CTRL1: u8 = 0x8c;
/// Current sources and low power.
pub const CC_CTRL2: u8 = 0x8d;
/// Water detection timing.
pub const CC_CTRL3: u8 = 0x8e;
/// ADC enable and multiplexer.
pub const ADC_CTRL1: u8 = 0x91;
/// MAX77779 SBU controls.
pub const SBU_CTRL1: u8 = 0x96;
