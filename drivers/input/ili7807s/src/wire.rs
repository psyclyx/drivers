//! P5.x demo and gesture-info reports.
use crate::{Error, Fault, Result};
use touch::{
    Contact, Frame,
    gesture::{Gesture, Kind, Point},
};

const BAD: Error = Error::Device(Fault::Packet);

/// Device report layout, independent of the display dimensions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Resolution {
    /// Packed twelve-bit X/Y in a 43-byte demo or 170-byte gesture frame.
    Standard,
    /// Two big-endian words per point, with a longer header in demo mode.
    High,
}

impl Resolution {
    /// Number of bytes to clock after the SPI read prefix.
    pub const fn length(self, gesture: bool) -> usize {
        match (self, gesture) {
            (Self::Standard, false) => 43,
            (Self::Standard, true) => 170,
            (Self::High, false) => 72,
            (Self::High, true) => 221,
        }
    }
    const fn stride(self) -> usize {
        match self {
            Self::Standard => 3,
            Self::High => 4,
        }
    }
    pub(crate) fn unpack(self, b: &[u8]) -> Point {
        match self {
            Self::Standard => (
                (u16::from(b[0] & 0xf0) << 4) | u16::from(b[1]),
                (u16::from(b[0] & 15) << 8) | u16::from(b[2]),
            ),
            Self::High => (
                u16::from_be_bytes([b[0], b[1]]),
                u16::from_be_bytes([b[2], b[3]]),
            ),
        }
    }
}

/// Reported coordinate units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Coordinates {
    /// Panel coordinates.
    Pixels,
    /// Scale from 2048 or 8192 units on each axis.
    Raw,
}
impl Coordinates {
    pub(crate) fn point(self, (x, y): Point, resolution: Resolution, size: Point) -> Result<Point> {
        if self == Self::Pixels {
            return Ok((x, y));
        }
        let units = match resolution {
            Resolution::Standard => 2048,
            Resolution::High => 8192,
        };
        if x >= units || y >= units {
            return Err(BAD);
        }
        Ok((
            (u32::from(x) * u32::from(size.0) / u32::from(units)) as u16,
            (u32::from(y) * u32::from(size.1) / u32::from(units)) as u16,
        ))
    }
}

/// Interrupt payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Report {
    /// All ten slots.
    Touch(Frame),
    /// Low-power wake event.
    Gesture(Gesture),
    /// Firmware-reported reason for rejecting a gesture.
    Rejected(u8),
}

/// Convert the P5.x gesture number into a common wake action.
pub const fn kind(code: u8) -> Kind {
    match code {
        0x58 => Kind::DoubleTap,
        0x60 => Kind::SwipeUp,
        0x61 => Kind::SwipeDown,
        0x62 => Kind::SwipeLeft,
        0x63 => Kind::SwipeRight,
        0x64 => Kind::LetterM,
        0x65 => Kind::LetterW,
        0x66 => Kind::LetterC,
        0x67 => Kind::LetterE,
        0x68 => Kind::VeeUp,
        0x69 => Kind::Circle,
        0x6a => Kind::LetterS,
        0x6b => Kind::LetterZ,
        0x6c => Kind::VeeDown,
        0x6d => Kind::VeeLeft,
        0x6e => Kind::VeeRight,
        0x6f => Kind::DoubleSwipe,
        _ => Kind::Unknown,
    }
}

pub(crate) fn wake(
    bytes: &[u8],
    res: Resolution,
    mode: Coordinates,
    size: Point,
) -> Result<Report> {
    // Ten points start at byte 4. Compute circle midpoints in firmware
    // units so scaling to the display rounds only once.
    let width = res.stride();
    let raw = |idx: usize| res.unpack(&bytes[4 + idx * width..]);
    let scale = |p| mode.point(p, res, size);
    let action = kind(bytes[1]);
    let start = scale(raw(0))?;
    let end = if action == Kind::DoubleTap {
        start
    } else {
        scale(raw(1))?
    };
    let mut gesture = Gesture::new(bytes[1], action, start, end);
    let flags = 4 + 10 * width;
    gesture.score = Some(bytes[flags + 2]);
    match action {
        Kind::DoubleTap => (),
        Kind::Circle => {
            let (left, top) = raw(8);
            let (right, bottom) = raw(9);
            let x = left.midpoint(right);
            let y = top.midpoint(bottom);
            gesture.clockwise = Some(bytes[flags] == 1);
            gesture.points = [
                Some(scale((x, top))?),
                Some(scale((left, y))?),
                Some(scale((x, bottom))?),
                Some(scale((right, y))?),
            ];
        }
        _ => {
            for (i, pt) in gesture.points.iter_mut().enumerate() {
                let index = if action == Kind::DoubleSwipe && i < 2 {
                    2 + i
                } else {
                    4 + i
                };
                let j = 4 + index * width;
                if bytes[j..j + width].iter().any(|v| *v != u8::MAX) {
                    *pt = Some(scale(raw(index))?);
                }
            }
        }
    }
    Ok(Report::Gesture(gesture))
}

/// Verify the packet type, length and checksum before decoding any point.
pub fn decode(bytes: &[u8], mode: Coordinates, size: Point) -> Result<Report> {
    if size.0 == 0 || size.1 == 0 {
        return Err(Error::Invalid(crate::Invalid::Size));
    }
    let res = match bytes.len() {
        43 | 170 => Resolution::Standard,
        72 | 221 => Resolution::High,
        _ => return Err(BAD),
    };
    if bytes.iter().copied().fold(0u8, u8::wrapping_add) != 0 {
        return Err(BAD);
    }
    if bytes.len() == res.length(true) {
        return match bytes[0] {
            0xaa => wake(bytes, res, mode, size),
            0xae => Ok(Report::Rejected(bytes[1])),
            _ => Err(BAD),
        };
    }
    let start = match (res, bytes[0]) {
        (Resolution::Standard, 0x5a) => 1,
        (Resolution::High, 0x5b) => 4,
        _ => return Err(BAD),
    };
    let mut frame = Frame::default();
    let width = res.stride();
    for slot in 0..10 {
        let i = start + (width + 1) * usize::from(slot);
        if bytes[i..i + width].iter().all(|v| *v == u8::MAX) {
            continue;
        }
        let (x, y) = mode.point(res.unpack(&bytes[i..]), res, size)?;
        let major = u16::from(bytes[i + width]);
        frame.insert(
            slot,
            Contact {
                x,
                y,
                major,
                minor: major,
                pressure: major,
                ..Contact::default()
            },
        );
    }
    Ok(Report::Touch(frame))
}

/// ICE write command with low, middle and high address bytes.
pub const fn header(address: u32) -> [u8; 5] {
    let [lo, mid, high, _] = address.to_le_bytes();
    [0x82, 0x25, lo, mid, high]
}
