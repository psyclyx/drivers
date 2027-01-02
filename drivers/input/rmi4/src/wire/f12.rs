//! F12: the 2D sensor whose registers describe themselves (`rmi_f12.c`).

use super::{Contact, MAX_CONTACTS, Sensor, Tool, Touches, le16};

/// Most bytes of a presence register (`RMI_REG_DESC_PRESENCE_REGS_MAX`).
pub const MAX_PRESENCE: usize = 3 + 32;
/// Most subpackets of a register (`RMI_REG_DESC_SUBPACKET_BITS`).
const MAX_SUBPACKETS: u16 = 37 * 8;
/// Bytes of one contact (`F12_DATA1_BYTES_PER_OBJ`).
pub const CONTACT: usize = 8;
/// The control register with the sensor's tuning.
pub const TUNING: u8 = 8;
/// Its most bytes.
pub const MAX_TUNING: usize = 15;
/// The query register with the resolution (`RMI_F12_QUERY_RESOLUTION`).
pub const RESOLUTION: u8 = 29;
/// The data register with the contacts.
pub const CONTACTS: u8 = 1;

/// Which registers a descriptor has (`rmi_read_register_desc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Presence {
    map: [u8; 32],
    /// Bytes of the structure that follows.
    pub size: u16,
}

impl Presence {
    /// From the whole presence register. None if it contradicts itself.
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        let (size, from) = match *b {
            [0, lo, hi, ..] => (le16(lo, hi), 3),
            [0, ..] | [] => return None,
            [n, ..] => (u16::from(n), 1),
        };
        let bits = &b[from..];
        let mut map = [0; 32];
        // Linux refuses only a register above the last; longer and empty is
        // fine.
        let (kept, beyond) = bits.split_at(bits.len().min(map.len()));
        if beyond.iter().any(|b| *b != 0) {
            return None;
        }
        map[..kept.len()].copy_from_slice(kept);
        Some(Self { map, size })
    }
    /// With any registers.
    #[cfg(kani)]
    pub(crate) fn any() -> Self {
        Self {
            map: kani::any(),
            size: kani::any(),
        }
    }
    /// Is this register there?
    #[cfg(kani)]
    pub(crate) fn has(&self, register: u8) -> bool {
        self.map[usize::from(register / 8)] & (1 << (register % 8)) != 0
    }
    /// The next register from `from` on.
    pub(crate) fn next(&self, from: u16) -> Option<u8> {
        let at = usize::from(from / 8);
        (at..self.map.len()).find_map(|i| {
            let first = if i == at { from % 8 } else { 0 };
            let bits = self.map[i] & (0xff_u8 << first);
            (bits != 0).then(|| (8 * i) as u8 + bits.trailing_zeros() as u8)
        })
    }
}

/// One register of a descriptor (`struct rmi_register_desc_item`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Item {
    /// Its number.
    pub register: u8,
    /// Where it is after the function's base.
    pub offset: u32,
    /// Its bytes.
    pub size: u32,
    /// Which of its first 32 parts are there.
    pub parts: u32,
    /// How many of its parts are there.
    pub count: u16,
}

impl Item {
    /// Is the part there? For the first 32.
    #[must_use]
    pub const fn has(&self, part: u8) -> bool {
        part < 32 && self.parts & (1 << part) != 0
    }
}

/// Reads the structure after the presence register byte by byte, so that
/// nobody has to hold it. What is broken ends it, as in Linux: the
/// registers before that stay.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Structure {
    presence: Presence,
    item: Option<Item>,
    /// The next byte of the item: below 7 its size, 7 and up its parts.
    at: u16,
}

/// The first byte of the parts.
const PARTS: u16 = 7;

impl Structure {
    /// At its beginning.
    #[must_use]
    pub fn new(presence: Presence) -> Self {
        Self {
            presence,
            item: presence.next(0).map(|register| Item {
                register,
                ..Item::default()
            }),
            at: 0,
        }
    }
    /// One more byte. The register that it ends, if it ends one.
    /// (linux: `rmi_parse_register_desc_item`)
    pub fn push(&mut self, b: u8) -> Option<Item> {
        let item = self.item.as_mut()?;
        if self.at < PARTS {
            // One byte; or 0 and two; or 0, two zeros and four.
            let (shift, last) = match self.at {
                0 => (0, true),
                1 | 2 => (8 * (self.at - 1), self.at == 2),
                n => (8 * (n - 3), n == 6),
            };
            item.size |= u32::from(b) << shift;
            self.at = if last && item.size != 0 {
                PARTS
            } else {
                self.at + 1
            };
            return None;
        }
        let first = (self.at - PARTS) * 7;
        for bit in (0..7).filter(|bit| b & (1 << bit) != 0) {
            let part = first + bit;
            if part >= MAX_SUBPACKETS {
                self.item = None;
                return None;
            }
            item.count += 1;
            if part < 32 {
                item.parts |= 1 << part;
            }
        }
        if b & 0x80 != 0 {
            // No register has so many parts that this is not broken.
            self.at += 1;
            if first >= MAX_SUBPACKETS {
                self.item = None;
            }
            return None;
        }
        let done = *item;
        let after = self.presence.next(u16::from(done.register) + 1);
        self.at = 0;
        self.item = after
            .zip(done.offset.checked_add(done.size))
            .map(|(register, offset)| Item {
                register,
                offset,
                ..Item::default()
            });
        Some(done)
    }
    /// Any state that bytes can lead to, and the ones in between.
    #[cfg(kani)]
    pub(crate) fn any(presence: Presence) -> Self {
        let s = Self {
            presence,
            item: kani::any::<bool>().then(|| Item {
                register: kani::any(),
                offset: kani::any(),
                size: kani::any(),
                parts: kani::any(),
                count: kani::any(),
            }),
            at: kani::any(),
        };
        kani::assume(s.is_sound());
        s
    }
    /// What every byte keeps.
    #[cfg(kani)]
    pub(crate) fn is_sound(&self) -> bool {
        self.item.is_none_or(|i| {
            self.at <= PARTS + MAX_SUBPACKETS / 7 + 1
                && u32::from(i.count) <= 7 * u32::from(self.at.saturating_sub(PARTS))
                && self.presence.has(i.register)
        })
    }
}

/// The sensor from its tuning register (`rmi_f12_read_sensor_tuning`), and
/// with its resolution in units for each millimetre if it has such a query.
#[must_use]
pub fn sensor(item: &Item, b: &[u8; MAX_TUNING], resolution: Option<u8>) -> Sensor {
    let mut at = 0;
    let mut part = |n: u8, len: usize| -> [u8; 4] {
        let mut out = [0; 4];
        if item.has(n) {
            for (i, o) in out.iter_mut().enumerate().take(len) {
                *o = b.get(at + i).copied().unwrap_or(0);
            }
            at += len;
        }
        out
    };
    let max = part(0, 4);
    let pitch = part(1, 4);
    // The border that reports nothing.
    part(2, 4);
    let lines = part(3, 2);
    let [max_x, max_y] = [le16(max[0], max[1]), le16(max[2], max[3])];
    let pitch = [le16(pitch[0], pitch[1]), le16(pitch[2], pitch[3])];
    let by_pitch = |i: usize| ((u32::from(pitch[i]) * u32::from(lines[i])) >> 12) as u16;
    let size = match resolution {
        // linux: a query that says 0 divides by it
        Some(per_mm) => [max_x, max_y].map(|n| n.checked_div(u16::from(per_mm)).unwrap_or(0)),
        None => [by_pitch(0), by_pitch(1)],
    };
    Sensor {
        max_x,
        max_y,
        x_mm: size[0],
        y_mm: size[1],
        contacts: 0,
    }
}

/// The contacts in `data` (`rmi_f12_process_objects`). With `flip` Y counts
/// down from it.
#[must_use]
pub fn touches(data: &[u8], flip: Option<u16>) -> Touches {
    let mut out: Touches = [None; MAX_CONTACTS];
    for (slot, b) in out.iter_mut().zip(data.as_chunks::<CONTACT>().0) {
        let tool = match b[0] {
            1 => Tool::Finger,
            2 => Tool::Pen,
            3 => Tool::Palm,
            4 => Tool::Unclassified,
            _ => continue,
        };
        let y = le16(b[3], b[4]);
        *slot = Some(Contact {
            tool,
            x: le16(b[1], b[2]),
            y: flip.map_or(y, |max| max.saturating_sub(y)),
            z: b[5],
            wx: b[6],
            wy: b[7],
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    fn items(presence: &[u8], structure: &[u8]) -> Vec<Item> {
        let p = Presence::decode(presence).unwrap();
        assert_eq!(usize::from(p.size), structure.len());
        let mut s = Structure::new(p);
        structure.iter().filter_map(|b| s.push(*b)).collect()
    }

    #[test]
    fn a_structure_gives_each_register_its_place() {
        // Registers 1, 8 and 9: 80 bytes with 10 parts, 14 with five,
        // 0x0200 with one.
        let s = [80, 0xff, 0x07, 14, 0x1f, 0, 0, 2, 1];
        let i = items(&[9, 0b10, 0b11], &s);
        assert_eq!(
            i.iter()
                .map(|i| (i.register, i.offset, i.size, i.count))
                .collect::<Vec<_>>(),
            [(1, 0, 80, 10), (8, 80, 14, 5), (9, 94, 0x200, 1)]
        );
        assert!(i[1].has(4) && !i[1].has(5));
        // The size of the structure in two bytes, a register's in four.
        let s = [0, 0, 0, 0, 0, 1, 0, 1];
        let i = items(&[0, 8, 0, 1], &s);
        assert_eq!((i[0].register, i[0].size), (0, 0x1_0000));
        assert_eq!(Presence::decode(&[0, 1]), None);
        assert_eq!(Presence::decode(&[]), None);
    }

    #[test]
    fn the_size_comes_from_the_resolution_or_the_pitch() {
        let item = Item {
            size: 14,
            parts: 0b1011,
            ..Item::default()
        };
        let mut b = [0; MAX_TUNING];
        b[..10].copy_from_slice(&[0x90, 0x07, 0x21, 0x04, 0x00, 0x40, 0x00, 0x40, 24, 13]);
        let s = sensor(&item, &b, None);
        assert_eq!((s.max_x, s.max_y, s.x_mm, s.y_mm), (1936, 1057, 96, 52));
        let s = sensor(&item, &b, Some(20));
        assert_eq!((s.x_mm, s.y_mm), (96, 52));
        assert_eq!(sensor(&item, &b, Some(0)).x_mm, 0);
    }
}
