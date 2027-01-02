//! F11: the 2D sensor of most touchpads (`rmi_f11.c`).

use super::{Contact, MAX_CONTACTS, Tool, Touches, bytes_for};

/// Controls that the driver reads and writes back
/// (`RMI_F11_CTRL_REG_COUNT`).
pub const CONTROLS: usize = 12;
/// Where the largest X is in the controls; the largest Y follows
/// (`F11_CTRL_SENSOR_MAX_X_POS_OFFSET`).
pub const MAX_POSITION: usize = 6;
/// Bytes of one contact (`RMI_F11_ABS_BYTES`).
pub const CONTACT: usize = 5;
/// Bytes of the states and contacts of a pad with the most of them.
pub const MAX_DATA: usize = MAX_CONTACTS.div_ceil(4) + MAX_CONTACTS * CONTACT;

/// Which queries there are, from query 0 and, as they are read, from the
/// queries themselves. [`next`](Self::next) says what to read and
/// [`take`](Self::take) what it said, in the order of
/// `rmi_f11_get_query_parameters`; where a query is depends on those before
/// it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Queries {
    which: u8,
    at: u16,
    step: Step,
    /// What was found.
    pub found: Found,
    shapes: bool,
    jitter: bool,
    info2: bool,
    size: bool,
}

/// What of the queries matters here.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Found {
    /// How many contacts there can be.
    pub contacts: u8,
    /// It reports where they are.
    pub absolute: bool,
    /// It reports how the first one moves.
    pub relative: bool,
    /// The pad's size in tenths of a millimetre, if it says so.
    pub size: Option<[u16; 2]>,
    /// It is transparent: the front of a screen (`RMI_F11_IS_CLEAR`).
    pub clear: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    General,
    Absolute,
    Relative,
    Gestures,
    Query9,
    Shapes,
    Query11,
    Query12,
    Jitter,
    Info2,
    Size,
    Done,
}

impl Queries {
    /// With query 0.
    #[must_use]
    pub const fn new(query0: u8) -> Self {
        Self {
            which: query0,
            at: 1,
            step: Step::General,
            found: Found {
                contacts: 0,
                absolute: false,
                relative: false,
                size: None,
                clear: false,
            },
            shapes: false,
            jitter: false,
            info2: false,
            size: false,
        }
    }
    /// The offset of what is read next, and how much (at most four bytes).
    /// None when everything is known.
    #[must_use]
    pub const fn next(&self) -> Option<(u16, usize)> {
        let n = match self.step {
            Step::General | Step::Size => 4,
            Step::Gestures => 2,
            Step::Done => return None,
            _ => 1,
        };
        Some((self.at, n))
    }
    /// What was there. Short input counts as zeros.
    pub fn take(&mut self, b: &[u8]) {
        let get = |i: usize| b.get(i).copied().unwrap_or(0);
        let Some((_, n)) = self.next() else { return };
        self.at += n as u16;
        match self.step {
            Step::General => {
                // linux: f11_2d_construct_data()
                self.found.contacts = match get(0) & 0x07 {
                    5 => 10,
                    n => n + 1,
                };
                self.found.relative = get(0) & (1 << 3) != 0;
                self.found.absolute = get(0) & (1 << 4) != 0;
                // Until the step for them has been reached.
                self.shapes = get(0) & (1 << 5) != 0;
            }
            Step::Absolute => self.jitter = get(0) & (1 << 7) != 0,
            Step::Gestures => self.shapes = get(1) & (1 << 2) != 0,
            Step::Query12 => {
                self.info2 = get(0) & (1 << 4) != 0;
                self.size = get(0) & (1 << 5) != 0;
            }
            Step::Info2 => self.found.clear = get(0) & (1 << 2) != 0,
            Step::Size => {
                let size = [super::le16(get(0), get(1)), super::le16(get(2), get(3))];
                self.found.size = Some(size);
            }
            _ => {}
        }
        loop {
            self.step = match self.step {
                Step::General => Step::Absolute,
                Step::Absolute => Step::Relative,
                Step::Relative => Step::Gestures,
                Step::Gestures => Step::Query9,
                Step::Query9 => Step::Shapes,
                Step::Shapes => Step::Query11,
                Step::Query11 => Step::Query12,
                Step::Query12 => Step::Jitter,
                Step::Jitter => Step::Info2,
                Step::Info2 => Step::Size,
                Step::Size | Step::Done => Step::Done,
            };
            let there = match self.step {
                Step::Absolute => self.found.absolute,
                Step::Relative => self.found.relative,
                Step::Gestures => core::mem::take(&mut self.shapes),
                Step::Query9 => self.which & (1 << 3) != 0,
                Step::Shapes => self.shapes,
                Step::Query11 => self.which & (1 << 4) != 0,
                Step::Query12 => self.which & (1 << 5) != 0,
                Step::Jitter => self.jitter,
                Step::Info2 => self.info2,
                Step::Size => self.size,
                Step::General | Step::Done => true,
            };
            if there {
                return;
            }
        }
    }
}

impl Found {
    /// Bytes of the states and contacts.
    #[must_use]
    pub fn data_len(&self) -> usize {
        let n = usize::from(self.contacts).min(MAX_CONTACTS);
        bytes_for(n as u8 * 2) + n * CONTACT
    }
}

/// The contacts in `data` (`rmi_f11_finger_handler`). With `flip` Y counts
/// down from it. A state that the pad must not report leaves the contact
/// out.
#[must_use]
pub fn touches(data: &[u8], contacts: u8, flip: Option<u16>) -> Touches {
    let mut out: Touches = [None; MAX_CONTACTS];
    let n = usize::from(contacts).min(MAX_CONTACTS);
    let (states, rest) = data.split_at(bytes_for(n as u8 * 2).min(data.len()));
    for (i, (slot, b)) in out
        .iter_mut()
        .zip(rest.as_chunks::<CONTACT>().0)
        .take(n)
        .enumerate()
    {
        let state = states.get(i / 4).copied().unwrap_or(0) >> (2 * (i % 4)) & 0x03;
        if state != 1 {
            continue;
        }
        let y = u16::from(b[1]) << 4 | u16::from(b[2] >> 4);
        *slot = Some(Contact {
            tool: Tool::Finger,
            x: u16::from(b[0]) << 4 | u16::from(b[2] & 0x0f),
            y: flip.map_or(y, |max| max.saturating_sub(y)),
            z: b[4],
            wx: b[3] & 0x0f,
            wy: b[3] >> 4,
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Reads `all` (from query 1 on) as the queries ask for it.
    fn read(query0: u8, all: &[u8]) -> (Found, u16) {
        let mut q = Queries::new(query0);
        let mut end = 0;
        while let Some((at, n)) = q.next() {
            let from = usize::from(at) - 1;
            q.take(&all[from..from + n]);
            end = at + n as u16;
        }
        (q.found, end)
    }

    #[test]
    fn a_query_is_where_those_before_it_leave_it() {
        // Two contacts, absolute only, nothing optional.
        let (f, end) = read(0, &[0x11, 0, 0, 0, 0]);
        assert_eq!((f.contacts, f.absolute, f.size), (2, true, None));
        assert_eq!(end, 6);
        // Everything.
        let all = [
            0x3d, 0, 0, 0,    // 1 to 4: ten contacts, all kinds of reports
            0x80, // 5: a jitter filter
            0,    // 6
            0xff, 0x04, // 7, 8: touch shapes
            0,    // 9
            3,    // 10
            0,    // 11
            0x30, // 12: information and the size
            0,    // 13
            0x04, // 14: clear
            0xc0, 0x03, 0x08, 0x02, // 15 to 18
        ];
        let (f, end) = read(0x38, &all);
        assert_eq!((f.contacts, f.relative, f.clear), (10, true, true));
        assert_eq!(f.size, Some([960, 520]));
        assert_eq!(end, 19);
        assert_eq!(f.data_len(), MAX_DATA);
    }

    #[test]
    fn a_contact_is_three_nibbles_each_way() {
        let data = [0b0000_1101, 0, 0, 0, 0, 0, 0x12, 0x34, 0x56, 0x21, 90];
        let t = touches(&data, 2, None);
        // The first has the state that is reserved.
        assert_eq!(t[0].map(|c| c.x), Some(0));
        assert_eq!(t[1], None);
        let data = [0b0000_0100, 0, 0, 0, 0, 0, 0x12, 0x34, 0x56, 0x21, 90];
        let c = touches(&data, 2, Some(0x400)).map(|c| c.map(|c| (c.x, c.y, c.z, c.wx, c.wy)));
        assert_eq!(c[0], None);
        assert_eq!(c[1], Some((0x126, 0x400 - 0x345, 90, 1, 2)));
    }
}
