//! Electrical Type-C observations shared by CC and PD controllers.
/// Active configuration channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Orientation {
    /// CC1 is the active configuration channel.
    Cc1,
    /// CC2 is the active configuration channel.
    Cc2,
}
/// Current advertisement by a source.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Rp {
    /// USB default power. The limit depends on USB state.
    Default,
    /// 1.5 A advertisement.
    A1_5,
    /// 3 A advertisement.
    A3,
}
/// USB Battery Charging 1.2 result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Charger {
    /// Standard downstream port.
    Sdp,
    /// Charging downstream port.
    Cdp,
    /// Dedicated charging port.
    Dcp,
}
