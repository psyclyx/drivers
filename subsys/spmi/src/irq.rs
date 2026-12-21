//! QPNP peripheral interrupt page, shared by PMIC arbiter and I²C transports.
use hw::irq::Trigger;
/// Real-time level.
pub const RT_STS: u8 = 0x10;
/// Edge selection followed by high and low polarities.
pub const SET_TYPE: u8 = 0x11;
/// Clear pending lines.
pub const LATCHED_CLR: u8 = 0x14;
/// Set interrupt enables.
pub const EN_SET: u8 = 0x15;
/// Clear interrupt enables.
pub const EN_CLR: u8 = 0x16;
/// Latched status.
pub const LATCHED_STS: u8 = 0x18;

/// Masked status.
pub const PENDING_STS: u8 = 0x19;
/// Program the selected line's SET_TYPE, POLARITY_HIGH and POLARITY_LOW.
/// linux: qpnpint_irq_set_type.
pub const fn sense(old: [u8; 3], bit: u8, trigger: Trigger) -> [u8; 3] {
    let mask = 1 << (bit & 7);
    let flags = match trigger {
        Trigger::Rising => [1, 1, 0],
        Trigger::Falling => [1, 0, 1],
        Trigger::Both => [1, 1, 1],
        Trigger::High => [0, 1, 0],
        Trigger::Low => [0, 0, 1],
    };
    [
        (old[0] & !mask) | (mask * flags[0]),
        (old[1] & !mask) | (mask * flags[1]),
        (old[2] & !mask) | (mask * flags[2]),
    ]
}
