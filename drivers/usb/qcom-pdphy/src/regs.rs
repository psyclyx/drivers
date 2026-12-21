//! Offsets relative to the QPNP USB_PDPHY peripheral page.
/// GoodCRC header configuration.
pub const MSG_CONFIG: u8 = 0x40;
/// Transmit byte count minus one.
pub const TX_SIZE: u8 = 0x42;
/// Trigger, frame type and retry budget.
pub const TX_CONTROL: u8 = 0x44;
/// PHY enable.
pub const EN_CONTROL: u8 = 0x46;
/// Receive byte count minus one.
pub const RX_SIZE: u8 = 0x48;
/// Received frame type.
pub const RX_STATUS: u8 = 0x4a;
/// Receive buffer ownership.
pub const RX_ACKNOWLEDGE: u8 = 0x4b;
/// Receive enable bits.
pub const FRAME_FILTER: u8 = 0x4c;
/// Built-in self-test.
pub const BIST_MODE: u8 = 0x4e;
/// Two-byte PD header.
pub const TX_BUFFER_HDR: u8 = 0x60;
/// Payload window.
pub const TX_BUFFER_DATA: u8 = 0x62;
/// Received message window.
pub const RX_BUFFER: u8 = 0x80;
