//! Paged XDATA addressing and point records.
use crate::{Error, Fault, Result};
use touch::{
    Contact, Frame,
    gesture::{Gesture, Kind},
};

/// Bytes after the command and dummy byte.
pub const LENGTH: usize = 78;

/// Select the 128-byte page containing the address.
pub const fn page(a: u32) -> [u8; 3] {
    [0xff, (a >> 15) as u8, (a >> 7) as u8]
}

/// The controller sends watchdog reports before it restarts.
pub fn watchdog(b: &[u8; LENGTH]) -> bool {
    b[..6].iter().all(|v| matches!(*v, 0xfd | 0xfe))
}

/// Interrupt payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Report {
    /// Full slot snapshot.
    Touch(Frame),
    /// Low-power gesture with intermediate coordinates.
    Gesture(Gesture),
    /// Firmware handshake. Arm the caller's inactivity timer.
    Esd,
    /// Pending watchdog sequence or a normal contact during gesture mode.
    Retry,
}

fn xy(x: u8, y: u8, low: u8) -> (u16, u16) {
    (
        (u16::from(x) << 4) | u16::from(low >> 4),
        (u16::from(y) << 4) | u16::from(low & 15),
    )
}

pub(crate) fn point(rec: [u8; 6], high: u8) -> Option<(u8, Contact)> {
    let id = rec[0] >> 3;
    if !(1..=10).contains(&id) || !matches!(rec[0] & 7, 1 | 2) {
        return None;
    }
    let (x, y) = xy(rec[1], rec[2], rec[3]);
    let pressure = u16::from_le_bytes([rec[5], high]).clamp(1, 1000);
    let major = u16::from(rec[4]).max(1);
    Some((
        id - 1,
        Contact {
            x,
            y,
            pressure,
            major,
            minor: major,
            ..Contact::default()
        },
    ))
}

/// Validate checksum before decoding. The two high pressure bytes are
/// ordered by record position, independent of the embedded finger ID.
pub fn decode(b: &[u8; LENGTH], gesture: bool) -> Result<Report> {
    if b[..6] == [0x77; 6] {
        return Ok(Report::Esd);
    }
    if watchdog(b) {
        return Ok(Report::Retry);
    }
    if b[..65].iter().copied().fold(0u8, u8::wrapping_add) != 0 {
        return Err(Error::Device(Fault::Checksum));
    }
    if gesture {
        return path(b);
    }
    let mut frame = Frame::default();
    for (i, rec) in b[..60].as_chunks::<6>().0.iter().enumerate() {
        let high = if i < 2 { b[62 + i] } else { 0 };
        if let Some((slot, c)) = point(*rec, high)
            && !frame.insert(slot, c)
        {
            return Err(Error::Device(Fault::Object));
        }
    }
    Ok(Report::Touch(frame))
}

// linux: nvt_get_gesture_info. Report indices here exclude SPI's
// address byte. Non-gesture touch contacts cannot authorize a wake.
pub(crate) fn path(b: &[u8; LENGTH]) -> Result<Report> {
    let raw = b[0] >> 3;
    let code = match (raw, b[1]) {
        (30, 1) => b[2],
        (31, _) => return Err(Fault::Object.into()),
        _ => raw,
    };
    if (1..=10).contains(&code) {
        return Ok(Report::Retry);
    }
    let kind = match code {
        13 => Kind::LetterW,
        14 => Kind::VeeUp,
        15 => Kind::DoubleTap,
        17 => Kind::LetterM,
        18 => Kind::Circle,
        21 => Kind::SwipeUp,
        22 => Kind::SwipeDown,
        23 => Kind::SwipeLeft,
        24 => Kind::SwipeRight,
        31 => Kind::VeeLeft,
        32 => Kind::VeeRight,
        33 => Kind::VeeDown,
        34 => Kind::DoubleSwipe,
        _ => Kind::Unknown,
    };
    let axis = |i: usize| u16::from_le_bytes([b[i], b[i + 1] & 15]);
    let point = |n: usize| (axis(3 + 4 * n), axis(5 + 4 * n));
    let mut g = Gesture::new(code, kind, point(0), point(1));
    let middle = match kind {
        Kind::DoubleTap => {
            g.end = g.start;
            0
        }
        Kind::VeeLeft | Kind::VeeRight | Kind::VeeUp | Kind::VeeDown => {
            g.end = point(2);
            1
        }
        Kind::DoubleSwipe => {
            g.end = point(2);
            g.points[1] = Some(point(3));
            1
        }
        Kind::LetterM | Kind::LetterW => {
            g.end = point(4);
            3
        }
        Kind::Circle => {
            g.end = point(5);
            g.clockwise = Some(b[42] == 0x20);
            4
        }
        _ => 0,
    };
    for (i, d) in g.points.iter_mut().take(middle).enumerate() {
        *d = Some(point(i + 1));
    }
    Ok(Report::Gesture(g))
}
