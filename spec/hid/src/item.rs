//! Report-descriptor items (HID 1.11 §6.2.2.2–3; Linux `hid_fetch_item`):
//! the tokenizer every reader of a report descriptor starts with.
//!
//! A short item is a prefix byte (`bSize` in bits 1:0 → 0, 1, 2 or 4
//! data bytes; `bType` in bits 3:2; `bTag` in bits 7:4) and its data. A
//! long item is `0xFE`, `bDataSize`, `bLongItemTag`, then the data; no
//! long item tags are defined, so readers skip them.

/// An item's type (bits 3:2 of the prefix).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ItemType {
    /// Main items (`Input`, `Output`, `Feature`, `Collection`, `End Collection`).
    Main,
    /// Global items.
    Global,
    /// Local items.
    Local,
    /// Type 3 with a short prefix (reserved).
    Reserved,
    /// A long item (prefix `0xFE`).
    Long,
}

/// Main item tags (§6.2.2.4, `HID_MAIN_ITEM_TAG_*`).
pub mod main {
    /// `Input`.
    pub const INPUT: u8 = 0x8;
    /// `Output`.
    pub const OUTPUT: u8 = 0x9;
    /// `Collection`.
    pub const COLLECTION: u8 = 0xa;
    /// `Feature`.
    pub const FEATURE: u8 = 0xb;
    /// `End Collection`.
    pub const END_COLLECTION: u8 = 0xc;
}

/// Global item tags (§6.2.2.7, `HID_GLOBAL_ITEM_TAG_*`).
pub mod global {
    /// `Usage Page`.
    pub const USAGE_PAGE: u8 = 0x0;
    /// `Logical Minimum`.
    pub const LOGICAL_MINIMUM: u8 = 0x1;
    /// `Logical Maximum`.
    pub const LOGICAL_MAXIMUM: u8 = 0x2;
    /// `Physical Minimum`.
    pub const PHYSICAL_MINIMUM: u8 = 0x3;
    /// `Physical Maximum`.
    pub const PHYSICAL_MAXIMUM: u8 = 0x4;
    /// `Unit Exponent`.
    pub const UNIT_EXPONENT: u8 = 0x5;
    /// `Unit`.
    pub const UNIT: u8 = 0x6;
    /// `Report Size` (bits per field).
    pub const REPORT_SIZE: u8 = 0x7;
    /// `Report ID`.
    pub const REPORT_ID: u8 = 0x8;
    /// `Report Count` (fields).
    pub const REPORT_COUNT: u8 = 0x9;
    /// `Push`.
    pub const PUSH: u8 = 0xa;
    /// `Pop`.
    pub const POP: u8 = 0xb;
}

/// Local item tags (§6.2.2.8, `HID_LOCAL_ITEM_TAG_*`).
pub mod local {
    /// `Usage`.
    pub const USAGE: u8 = 0x0;
    /// `Usage Minimum`.
    pub const USAGE_MINIMUM: u8 = 0x1;
    /// `Usage Maximum`.
    pub const USAGE_MAXIMUM: u8 = 0x2;
    /// `Delimiter`.
    pub const DELIMITER: u8 = 0xa;
}

/// `Collection` types (§6.2.2.6, `HID_COLLECTION_*`).
pub mod collection {
    /// A group of axes.
    pub const PHYSICAL: u8 = 0x00;
    /// A top-level device function (mouse, keyboard, touchpad).
    pub const APPLICATION: u8 = 0x01;
    /// Interrelated data items.
    pub const LOGICAL: u8 = 0x02;
}

/// The prefix of a long item.
pub const LONG_ITEM_PREFIX: u8 = 0xfe;

/// One item.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Item<'a> {
    /// Type.
    pub kind: ItemType,
    /// Tag (4 bits for a short item, `bLongItemTag` for a long one).
    pub tag: u8,
    /// The data bytes (0, 1, 2 or 4 for a short item).
    pub data: &'a [u8],
}

impl Item<'_> {
    /// The data as an unsigned little-endian value (the low 4 bytes;
    /// `item_udata`).
    #[inline]
    #[must_use]
    pub fn value(&self) -> u32 {
        let mut v = 0u32;
        for (i, b) in self.data.iter().take(4).enumerate() {
            v |= u32::from(*b) << (8 * i);
        }
        v
    }

    /// The data as a signed value, sign-extended from its size
    /// (`item_sdata`: logical and physical extents).
    #[inline]
    #[must_use]
    pub fn signed(&self) -> i32 {
        let v = self.value();
        match self.data.len() {
            1 => i32::from((v as u8).cast_signed()),
            2 => i32::from((v as u16).cast_signed()),
            _ => v.cast_signed(),
        }
    }
}

/// The descriptor ended in the middle of an item (at this offset).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Truncated(pub usize);

/// The items of a descriptor in order. Yields `Err` once, for a truncated
/// final item, then ends.
#[derive(Debug, Clone)]
pub struct Items<'a> {
    b: &'a [u8],
    at: usize,
}

impl<'a> Items<'a> {
    /// Tokenize `b`.
    #[must_use]
    pub const fn new(b: &'a [u8]) -> Self {
        Self { b, at: 0 }
    }
}

impl<'a> Iterator for Items<'a> {
    type Item = Result<Item<'a>, Truncated>;

    fn next(&mut self) -> Option<Self::Item> {
        let b = self.b;
        let at = self.at;
        let &prefix = b.get(at)?;
        let (kind, tag, start, len) = if prefix == LONG_ITEM_PREFIX {
            let (Some(&size), Some(&tag)) = (b.get(at + 1), b.get(at + 2)) else {
                self.at = b.len();
                return Some(Err(Truncated(at)));
            };
            (ItemType::Long, tag, at + 3, usize::from(size))
        } else {
            let len = [0usize, 1, 2, 4][usize::from(prefix & 3)];
            let kind = match (prefix >> 2) & 3 {
                0 => ItemType::Main,
                1 => ItemType::Global,
                2 => ItemType::Local,
                _ => ItemType::Reserved,
            };
            (kind, prefix >> 4, at + 1, len)
        };
        let Some(data) = b.get(start..start + len) else {
            self.at = b.len();
            return Some(Err(Truncated(at)));
        };
        self.at = start + len;
        Some(Ok(Item { kind, tag, data }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tokenizer_edges() {
        let mut it = Items::new(&[0x75, 0x08, 0xfe, 0x02, 0x10, 0xaa, 0xbb, 0x27, 1]);
        assert_eq!(it.next().unwrap().unwrap().value(), 8);
        let l = it.next().unwrap().unwrap();
        assert_eq!(
            (l.kind, l.tag, l.data),
            (ItemType::Long, 0x10, &[0xaa, 0xbb][..])
        );
        assert_eq!(it.next(), Some(Err(Truncated(7))));
        assert_eq!(it.next(), None);
    }

    #[test]
    fn signed_extents() {
        // Logical Minimum (-127), Logical Maximum (32767), 4-byte -1.
        let mut it = Items::new(&[0x15, 0x81, 0x26, 0xff, 0x7f, 0x17, 0xff, 0xff, 0xff, 0xff]);
        assert_eq!(it.next().unwrap().unwrap().signed(), -127);
        assert_eq!(it.next().unwrap().unwrap().signed(), 32767);
        assert_eq!(it.next().unwrap().unwrap().signed(), -1);
    }
}
