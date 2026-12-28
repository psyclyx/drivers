//! Gestures of the S3910 firmware on OnePlus phones, with fingerprint
//! presses. The firmware adds two entities to the touch report.
//! linux: oplus hbp/chips/synaptics/s3910/syna_tcm2.c syna_get_gesture.
use crate::{Fault, Result, Setting, dynamic::Field};

/// Contents of the report entities 0xc6 and 0xc7.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Custom {
    /// TOUCH_REPORT_CUSTOM_GESTURE_INFO.
    pub info: [u8; 6],
    /// TOUCH_REPORT_CUSTOM_GESTURE_COORDINATE.
    pub points: [u8; 24],
}

/// Position in the units of [`crate::Info::max`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Point {
    /// Horizontal.
    pub x: u16,
    /// Vertical.
    pub y: u16,
}
impl Point {
    const fn at(b: &[u8], i: usize) -> Self {
        Self {
            x: u16::from_le_bytes([b[i], b[i + 1]]),
            y: u16::from_le_bytes([b[i + 2], b[i + 3]]),
        }
    }
}

/// Side of the screen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Towards larger x, or a V open to the left.
    Right,
    /// Towards smaller x, or a V open to the right.
    Left,
    /// Towards larger y, or a V open to the bottom.
    Down,
    /// Towards smaller y, or a V open to the top.
    Up,
}

/// Drawn figure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shape {
    /// Circle, clockwise if the firmware reports a direction.
    Circle(Option<bool>),
    /// Heart, with the same direction.
    Heart(Option<bool>),
    /// One finger.
    Swipe(Direction),
    /// Two fingers.
    DoubleSwipe(Direction),
    /// Arrow. The direction is the one of [`Direction`] for a V.
    Vee(Direction),
    /// The letter M, S or W.
    Letter(char),
}

/// Reason why the firmware refused a fingerprint press.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// The finger moved into the area.
    MovedIn,
    /// Contact size too small.
    Area(u8),
    /// Another finger outside the area.
    Elsewhere(Point),
    /// The finger was down before the sensor was armed.
    Early,
    /// Unknown code.
    Other(u8),
}

/// Decoded gesture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gesture {
    /// Two taps.
    DoubleTap(Point),
    /// One tap.
    Tap(Point),
    /// Figure with its start, end and four points along the way.
    Shape(Shape, [Point; 6]),
    /// Finger on the fingerprint area. The value is a firmware time.
    Down(Point, u8),
    /// Finger about to cover the fingerprint area.
    Approach(Point, u8),
    /// Finger left the fingerprint area.
    Up(Point, u8),
    /// The press does not count.
    Refused(Refusal),
}
impl Custom {
    /// Interpret the entities by the identifier of the same report.
    /// Unknown identifiers and directions are errors.
    pub fn gesture(&self, id: u8) -> Result<Gesture> {
        let i = &self.info;
        let start = Point::at(&self.points, 0);
        let time = self.points[5];
        let turn = match i[2] {
            0x10 => Some(true),
            0x20 => Some(false),
            _ => None,
        };
        let shape = match id {
            1 => return Ok(Gesture::DoubleTap(Point::at(i, 0))),
            0x10 => return Ok(Gesture::Tap(Point::at(i, 0))),
            0x7f => return Ok(Gesture::Approach(start, time)),
            0x80 => return Ok(Gesture::Down(start, time)),
            0x81 => return Ok(Gesture::Up(start, time)),
            0x84 => {
                return Ok(Gesture::Refused(match i[0] {
                    6 => Refusal::MovedIn,
                    7 => Refusal::Area(i[2]),
                    8 => Refusal::Elsewhere(Point::at(i, 2)),
                    9 => Refusal::Early,
                    n => Refusal::Other(n),
                }));
            }
            2 => match i[4] {
                0x41 => Shape::Swipe(Direction::Right),
                0x42 => Shape::Swipe(Direction::Left),
                0x44 => Shape::Swipe(Direction::Down),
                0x48 => Shape::Swipe(Direction::Up),
                0x81 => Shape::DoubleSwipe(Direction::Left),
                0x82 => Shape::DoubleSwipe(Direction::Right),
                0x84 => Shape::DoubleSwipe(Direction::Down),
                0x88 => Shape::DoubleSwipe(Direction::Up),
                _ => return Err(Fault::Report.into()),
            },
            4 => Shape::Circle(turn),
            5 => Shape::Vee(match i[2] {
                1 => Direction::Down,
                2 => Direction::Up,
                4 => Direction::Right,
                8 => Direction::Left,
                _ => return Err(Fault::Report.into()),
            }),
            7 => Shape::Heart(turn),
            0x6d => Shape::Letter('M'),
            0x73 => Shape::Letter('S'),
            0x77 => Shape::Letter('W'),
            _ => return Err(Fault::Report.into()),
        };
        Ok(Gesture::Shape(
            shape,
            core::array::from_fn(|n| Point::at(&self.points, 4 * n)),
        ))
    }
}

/// Where contacts are computed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Processing {
    /// The host receives sensor frames as report 0x23, [`FRAME`].
    Host = 1,
    /// The firmware reports contacts. This is the state after reset.
    Firmware = 2,
}
/// Report code of a sensor frame for host processing.
pub const FRAME: u8 = 0x23;
impl Processing {
    /// linux: syna_enable_hbp_mode, DC_CONTROL_LBP_HBP.
    #[must_use]
    pub const fn setting(self) -> Setting {
        Setting::Value(Field::Processing, self as u16)
    }
}
/// Wake on two taps, in [`Field::GestureType`].
pub const DOUBLE_TAP: u16 = 1;
/// Wake on one tap, in [`Field::GestureType`].
pub const SINGLE_TAP: u16 = 1 << 13;
/// Fingerprint setting that keeps the upper bits of the present value.
/// linux: syna_dev_set_fingerprint_enable.
#[must_use]
pub const fn fingerprint(present: u16, mode: u8) -> Setting {
    Setting::Value(Field::TouchHold, (present & 0xf0) | (mode & 0x0f) as u16)
}
