//! The registers as values. Pure; usable without the driver.

pub mod f01;
pub mod f03;
pub mod f11;
pub mod f12;
pub mod gpio;
pub mod map;
pub mod pdt;

pub use gpio::Buttons;

/// Most contacts a pad reports (F11: `F11_MAX_NUM_OF_FINGERS`; F12 pads
/// with more are read up to here).
pub const MAX_CONTACTS: usize = 10;

/// What touches the pad.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Tool {
    /// A finger.
    Finger,
    /// A pen.
    Pen,
    /// Something large and flat, as the pad sees it.
    Palm,
    /// The pad does not know yet.
    Unclassified,
}

/// One thing on the pad (`struct rmi_2d_sensor_abs_object`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Contact {
    /// What it is.
    pub tool: Tool,
    /// From the left.
    pub x: u16,
    /// From the far edge, if [`Config::flip_y`](crate::Config::flip_y) says
    /// that the pad counts from the near one.
    pub y: u16,
    /// How strong its signal is.
    pub z: u8,
    /// How wide it is, in sensor lines.
    pub wx: u8,
    /// How high it is, in sensor lines.
    pub wy: u8,
}

/// Everything on the pad, by the pad's own numbering: one contact keeps its
/// place as long as it stays down.
pub type Touches = [Option<Contact>; MAX_CONTACTS];

/// What the 2D sensor is like (`struct rmi_2d_sensor`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Sensor {
    /// The largest X.
    pub max_x: u16,
    /// The largest Y.
    pub max_y: u16,
    /// Its width in millimetres, 0 if it does not say.
    pub x_mm: u16,
    /// Its height in millimetres, 0 if it does not say.
    pub y_mm: u16,
    /// How many contacts it follows at once.
    pub contacts: u8,
}

pub(crate) const fn le16(lo: u8, hi: u8) -> u16 {
    u16::from_le_bytes([lo, hi])
}

/// Bytes that hold `bits` bits.
#[must_use]
pub const fn bytes_for(bits: u8) -> usize {
    (bits as usize).div_ceil(8)
}
