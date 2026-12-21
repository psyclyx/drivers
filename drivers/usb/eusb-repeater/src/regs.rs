//! Byte indices in the single-port eUSB2 repeater.
//! linux: `drivers/phy/samsung/eusb_repeater.h`.
/// UART and repeater mode control.
pub const UART_PORT1: u8 = 0x50;
/// Port configuration.
pub const CONFIG_PORT1: u8 = 0x60;
/// USB transmitter adjustment.
pub const U_TX_ADJUST_PORT1: u8 = 0x70;
/// USB high-speed transmitter pre-emphasis.
pub const U_HS_TX_PRE_EMPHASIS_P1: u8 = 0x71;
/// USB receiver adjustment.
pub const U_RX_ADJUST_PORT1: u8 = 0x72;
/// USB disconnect comparator and squelch thresholds.
pub const U_DISCONNECT_SQUELCH_PORT1: u8 = 0x73;
/// eUSB high-speed transmitter pre-emphasis.
pub const E_HS_TX_PRE_EMPHASIS_P1: u8 = 0x77;
/// eUSB transmitter adjustment.
pub const E_TX_ADJUST_PORT1: u8 = 0x78;
/// eUSB receiver adjustment.
pub const E_RX_ADJUST_PORT1: u8 = 0x79;
/// Revision.
pub const REV_ID: u8 = 0xb0;
/// Global port controls.
pub const I2C_GLOBAL_CONFIG: u8 = 0xb2;
/// Port Disabled mode.
pub const REG_DISABLE_P1: u8 = 1 << 6;
/// Battery charging detector status.
pub const BC_STATUS_1: u8 = 0xb7;
