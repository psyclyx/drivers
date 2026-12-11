//! A small HID report-descriptor reader (HID 1.11 §6.2.2): the item
//! tokenizer and the one question I2C-HID needs answered, how long each
//! report is (Linux `i2c_hid_find_max_report` / `i2c_hid_get_report_length`
//! over what `hid_parse_report` built).
//!
//! This is not `hid-core`'s parser: it tracks only the global items that
//! size reports (`Report Size`, `Report Count`, `Report ID`, `Push`,
//! `Pop`) and the three main items that emit fields (`Input`, `Output`,
//! `Feature`). Usages, collections and logical ranges are tokenized and
//! skipped.

use crate::wire::cmd::ReportType;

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

/// Main item tags.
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

/// Global item tags.
pub mod global {
    /// `Usage Page`.
    pub const USAGE_PAGE: u8 = 0x0;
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
    /// The data as an unsigned little-endian value (the low 4 bytes).
    #[inline]
    #[must_use]
    pub fn value(&self) -> u32 {
        let mut v = 0u32;
        for (i, b) in self.data.iter().take(4).enumerate() {
            v |= u32::from(*b) << (8 * i);
        }
        v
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

/// Distinct (type, id) reports [`ReportSizes`] tracks.
pub const MAX_REPORTS: usize = 32;

/// `Push` nesting [`ReportSizes`] tracks.
pub const MAX_PUSH: usize = 4;

/// One report's size.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Report {
    /// Input, output or feature.
    pub kind: ReportType,
    /// Report id (0 when the descriptor has none).
    pub id: u8,
    /// Total bits of its fields.
    pub bits: u32,
}

impl Report {
    /// Bytes of data (bits rounded up).
    #[inline]
    #[must_use]
    pub const fn data_len(&self) -> u32 {
        self.bits.div_ceil(8)
    }
}

/// Why [`ReportSizes::scan`] gave up.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ScanError {
    /// The descriptor ends mid-item.
    Truncated(usize),
    /// More than [`MAX_REPORTS`] distinct reports.
    TooManyReports,
    /// `Push` deeper than [`MAX_PUSH`], or `Pop` with nothing pushed.
    Stack,
    /// `Report ID` 0, which HID 1.11 reserves (`hid_parser_global`).
    ReportIdZero,
}

#[derive(Debug, Clone, Copy, Default)]
struct Globals {
    size: u32,
    count: u32,
    id: u8,
}

/// Every report a descriptor defines and its size in bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReportSizes {
    reports: [Report; MAX_REPORTS],
    n: usize,
    numbered: bool,
}

impl ReportSizes {
    /// Walk `rdesc` and total the fields of each report.
    pub fn scan(rdesc: &[u8]) -> Result<Self, ScanError> {
        let mut out = Self {
            reports: [Report {
                kind: ReportType::Input,
                id: 0,
                bits: 0,
            }; MAX_REPORTS],
            n: 0,
            numbered: false,
        };
        let mut g = Globals::default();
        let mut stack = [Globals::default(); MAX_PUSH];
        let mut depth = 0usize;
        for item in Items::new(rdesc) {
            let item = item.map_err(|Truncated(at)| ScanError::Truncated(at))?;
            match (item.kind, item.tag) {
                (ItemType::Global, global::REPORT_SIZE) => g.size = item.value(),
                (ItemType::Global, global::REPORT_COUNT) => g.count = item.value(),
                (ItemType::Global, global::REPORT_ID) => {
                    let id = item.value();
                    if id == 0 {
                        return Err(ScanError::ReportIdZero);
                    }
                    g.id = id as u8;
                    out.numbered = true;
                }
                (ItemType::Global, global::PUSH) => {
                    if depth == MAX_PUSH {
                        return Err(ScanError::Stack);
                    }
                    stack[depth] = g;
                    depth += 1;
                }
                (ItemType::Global, global::POP) => {
                    if depth == 0 {
                        return Err(ScanError::Stack);
                    }
                    depth -= 1;
                    g = stack[depth];
                }
                (ItemType::Main, t @ (main::INPUT | main::OUTPUT | main::FEATURE)) => {
                    let kind = match t {
                        main::INPUT => ReportType::Input,
                        main::OUTPUT => ReportType::Output,
                        _ => ReportType::Feature,
                    };
                    out.add(kind, g.id, g.size.saturating_mul(g.count))?;
                }
                _ => {}
            }
        }
        Ok(out)
    }

    fn add(&mut self, kind: ReportType, id: u8, bits: u32) -> Result<(), ScanError> {
        for r in &mut self.reports[..self.n] {
            if r.kind == kind && r.id == id {
                r.bits = r.bits.saturating_add(bits);
                return Ok(());
            }
        }
        if self.n == MAX_REPORTS {
            return Err(ScanError::TooManyReports);
        }
        self.reports[self.n] = Report { kind, id, bits };
        self.n += 1;
        Ok(())
    }

    /// The reports, in order of first appearance.
    #[must_use]
    pub fn reports(&self) -> &[Report] {
        &self.reports[..self.n]
    }

    /// Does the descriptor use report ids (`report_enum->numbered`)?
    #[must_use]
    pub const fn numbered(&self) -> bool {
        self.numbered
    }

    /// The report of `kind` with `id`.
    #[must_use]
    pub fn get(&self, kind: ReportType, id: u8) -> Option<Report> {
        self.reports()
            .iter()
            .copied()
            .find(|r| r.kind == kind && r.id == id)
    }

    /// `i2c_hid_get_report_length`: data bytes, plus one for the id if the
    /// descriptor is numbered, plus the 2-byte length field. (Linux
    /// computes the data bytes as `((size - 1) >> 3) + 1`; for a report of
    /// zero bits that underflows, here it is 0.)
    #[must_use]
    pub const fn wire_len(&self, r: &Report) -> u32 {
        r.data_len() + self.numbered as u32 + 2
    }

    /// The longest [`wire_len`](Self::wire_len) of the reports of `kind`
    /// (`i2c_hid_find_max_report`), 0 if there are none.
    #[must_use]
    pub fn max_wire_len(&self, kind: ReportType) -> u32 {
        self.reports()
            .iter()
            .filter(|r| r.kind == kind)
            .map(|r| self.wire_len(r))
            .max()
            .unwrap_or(0)
    }

    /// `i2c_hid_start`'s buffer size: the longest input, output or feature
    /// report, at least `HID_MIN_BUFFER_SIZE` (64).
    #[must_use]
    pub fn buffer_size(&self) -> u32 {
        let mut m = crate::wire::HID_MIN_BUFFER_SIZE;
        for k in [ReportType::Input, ReportType::Output, ReportType::Feature] {
            m = m.max(self.max_wire_len(k));
        }
        m
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A boot-style mouse with report id 1, a vendor feature report 0x20
    /// and an output report 3.
    pub(crate) const RDESC: &[u8] = &[
        0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x01, 0x09, 0x01, 0xa1, 0x00, 0x05, 0x09, 0x19,
        0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01,
        0x75, 0x05, 0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7f, 0x75,
        0x08, 0x95, 0x02, 0x81, 0x06, 0xc0, 0xc0, 0x06, 0x00, 0xff, 0x09, 0x01, 0xa1, 0x01, 0x85,
        0x20, 0x15, 0x00, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95, 0x04, 0x09, 0x01, 0xb1, 0x02, 0x85,
        0x03, 0x95, 0x01, 0x09, 0x02, 0x91, 0x02, 0xc0,
    ];

    #[test]
    fn sizes_of_a_mouse() {
        let s = ReportSizes::scan(RDESC).unwrap();
        assert!(s.numbered());
        assert_eq!(
            s.get(ReportType::Input, 1),
            Some(Report {
                kind: ReportType::Input,
                id: 1,
                bits: 24
            })
        );
        assert_eq!(s.get(ReportType::Feature, 0x20).unwrap().bits, 32);
        assert_eq!(s.get(ReportType::Output, 3).unwrap().bits, 8);
        assert_eq!(s.max_wire_len(ReportType::Input), 3 + 1 + 2);
        assert_eq!(s.max_wire_len(ReportType::Feature), 4 + 1 + 2);
        assert_eq!(s.buffer_size(), 64);
        assert_eq!(s.reports().len(), 3);
    }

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
        assert_eq!(
            ReportSizes::scan(&[0x85, 0x00]),
            Err(ScanError::ReportIdZero)
        );
        assert_eq!(ReportSizes::scan(&[0xb4]), Err(ScanError::Stack));
        assert_eq!(
            ReportSizes::scan(&[0xa4, 0xa4, 0xa4, 0xa4, 0xa4]),
            Err(ScanError::Stack)
        );
        // Push/Pop restores the size.
        let s = ReportSizes::scan(&[0x75, 0x08, 0x95, 0x01, 0xa4, 0x75, 0x10, 0xb4, 0x81, 0x02])
            .unwrap();
        assert_eq!(s.get(ReportType::Input, 0).unwrap().bits, 8);
        assert!(!s.numbered());
        assert_eq!(s.max_wire_len(ReportType::Input), 3);
    }
}
