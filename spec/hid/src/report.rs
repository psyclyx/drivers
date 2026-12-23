//! Reports and their lengths: what a report descriptor defines, as the
//! one question every transport must answer before it can size a buffer
//! (Linux `hid_report_len` over what `hid_parse_report` built;
//! `i2c_hid_find_max_report`, `usbhid`'s `hid_find_max_report`).
//!
//! This is not `hid-core`'s parser: [`ReportSizes::scan`] tracks only the
//! global items that size reports (`Report Size`, `Report Count`,
//! `Report ID`, `Push`, `Pop`) and the three main items that emit fields
//! (`Input`, `Output`, `Feature`). Usages, collections and logical ranges
//! are tokenized and skipped.

use crate::item::{Item, ItemType, Items, Truncated, global, main};

/// A report's type, as HID 1.11 §7.2.1 numbers it in GET/SET_REPORT's
/// `wValue` high byte (Linux `HID_INPUT_REPORT + 1` ..), the same values
/// I2C-HID carries in its command byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(kani, derive(kani::Arbitrary))]
#[repr(u8)]
pub enum ReportType {
    /// Input report.
    Input = 1,
    /// Output report (keyboard LEDs).
    Output = 2,
    /// Feature report.
    Feature = 3,
}

impl ReportType {
    /// From the 2-bit field; `None` for the reserved value 0.
    #[inline]
    #[must_use]
    pub const fn from_bits(b: u8) -> Option<Self> {
        match b & 3 {
            1 => Some(Self::Input),
            2 => Some(Self::Output),
            3 => Some(Self::Feature),
            _ => None,
        }
    }

    /// The wire value (1, 2 or 3).
    #[inline]
    #[must_use]
    pub const fn bits(self) -> u8 {
        self as u8
    }

    /// The report's main-item tag ([`main::INPUT`], ..).
    #[inline]
    #[must_use]
    pub const fn main_tag(self) -> u8 {
        match self {
            Self::Input => main::INPUT,
            Self::Output => main::OUTPUT,
            Self::Feature => main::FEATURE,
        }
    }
}

/// `HID_MIN_BUFFER_SIZE` (`include/linux/hid.h`): the smallest report
/// buffer a transport allocates, and the one it reads into before the
/// report descriptor is known.
pub const HID_MIN_BUFFER_SIZE: u32 = 64;

/// Distinct (type, id) reports [`ReportSizes`] tracks.
pub const MAX_REPORTS: usize = 32;

/// `Push` nesting [`ReportSizes`] tracks.
pub const MAX_PUSH: usize = 4;

/// One report's size.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(kani, derive(kani::Arbitrary))]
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

impl core::fmt::Display for ScanError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Truncated(at) => write!(f, "report descriptor truncated at byte {at}"),
            Self::TooManyReports => write!(f, "more than {MAX_REPORTS} reports"),
            Self::Stack => f.write_str("unbalanced Push/Pop"),
            Self::ReportIdZero => f.write_str("Report ID 0 is reserved"),
        }
    }
}

#[derive(Debug, Clone, Copy)]
#[cfg_attr(kani, derive(kani::Arbitrary))]
pub(crate) struct Globals {
    pub(crate) size: u32,
    pub(crate) count: u32,
    pub(crate) id: u8,
}

impl Globals {
    const NONE: Self = Self {
        size: 0,
        count: 0,
        id: 0,
    };
}

/// Every report a descriptor defines and its size in bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(kani, derive(kani::Arbitrary))]
pub struct ReportSizes {
    pub(crate) reports: [Report; MAX_REPORTS],
    pub(crate) n: usize,
    pub(crate) numbered: bool,
}

/// A scan between two items: the reports so far and the global state.
#[cfg_attr(kani, derive(kani::Arbitrary))]
pub(crate) struct Scan {
    pub(crate) out: ReportSizes,
    pub(crate) g: Globals,
    pub(crate) stack: [Globals; MAX_PUSH],
    pub(crate) depth: usize,
}

impl Scan {
    const NEW: Self = Self {
        out: ReportSizes {
            reports: [Report {
                kind: ReportType::Input,
                id: 0,
                bits: 0,
            }; MAX_REPORTS],
            n: 0,
            numbered: false,
        },
        g: Globals::NONE,
        stack: [Globals::NONE; MAX_PUSH],
        depth: 0,
    };

    /// Take the next item into account.
    pub(crate) fn item(&mut self, item: Item<'_>) -> Result<(), ScanError> {
        match (item.kind, item.tag) {
            (ItemType::Global, global::REPORT_SIZE) => self.g.size = item.value(),
            (ItemType::Global, global::REPORT_COUNT) => self.g.count = item.value(),
            (ItemType::Global, global::REPORT_ID) => {
                let id = item.value();
                if id == 0 {
                    return Err(ScanError::ReportIdZero);
                }
                self.g.id = id as u8;
                self.out.numbered = true;
            }
            (ItemType::Global, global::PUSH) => {
                if self.depth == MAX_PUSH {
                    return Err(ScanError::Stack);
                }
                self.stack[self.depth] = self.g;
                self.depth += 1;
            }
            (ItemType::Global, global::POP) => {
                if self.depth == 0 {
                    return Err(ScanError::Stack);
                }
                self.depth -= 1;
                self.g = self.stack[self.depth];
            }
            (ItemType::Main, t @ (main::INPUT | main::OUTPUT | main::FEATURE)) => {
                let kind = match t {
                    main::INPUT => ReportType::Input,
                    main::OUTPUT => ReportType::Output,
                    _ => ReportType::Feature,
                };
                self.out
                    .add(kind, self.g.id, self.g.size.saturating_mul(self.g.count))?;
            }
            _ => {}
        }
        Ok(())
    }
}

impl ReportSizes {
    /// Walk `rdesc` and total the fields of each report.
    pub fn scan(rdesc: &[u8]) -> Result<Self, ScanError> {
        let mut s = Scan::NEW;
        for item in Items::new(rdesc) {
            let item = item.map_err(|Truncated(at)| ScanError::Truncated(at))?;
            s.item(item)?;
        }
        Ok(s.out)
    }

    /// Where the report of `kind` with `id` is.
    pub(crate) fn find(&self, kind: ReportType, id: u8) -> Option<usize> {
        self.reports()
            .iter()
            .position(|r| r.kind == kind && r.id == id)
    }

    pub(crate) fn add(&mut self, kind: ReportType, id: u8, bits: u32) -> Result<(), ScanError> {
        self.add_at(self.find(kind, id), Report { kind, id, bits })
    }

    /// Grow the report `at` by `more`, or start one with it.
    pub(crate) fn add_at(&mut self, at: Option<usize>, more: Report) -> Result<(), ScanError> {
        if let Some(at) = at {
            let r = &mut self.reports[at];
            r.bits = r.bits.saturating_add(more.bits);
            return Ok(());
        }
        if self.n == MAX_REPORTS {
            return Err(ScanError::TooManyReports);
        }
        self.reports[self.n] = more;
        self.n += 1;
        Ok(())
    }

    /// The reports, in order of first appearance.
    #[must_use]
    pub fn reports(&self) -> &[Report] {
        &self.reports[..self.n]
    }

    /// Does the descriptor use report ids (`report_enum->numbered`)? Then
    /// every report on the wire starts with its id.
    #[must_use]
    pub const fn numbered(&self) -> bool {
        self.numbered
    }

    /// The report of `kind` with `id`.
    #[must_use]
    pub fn get(&self, kind: ReportType, id: u8) -> Option<Report> {
        self.find(kind, id).map(|at| self.reports[at])
    }

    /// The report's length on the wire before any transport framing: its
    /// data bytes, plus one for the id when the descriptor is numbered
    /// (`hid_report_len`). (Linux computes the data bytes as
    /// `((size - 1) >> 3) + 1`; for a report of zero bits that underflows,
    /// here it is 0.)
    #[must_use]
    pub const fn report_len(&self, r: &Report) -> u32 {
        r.data_len() + self.numbered as u32
    }

    /// The longest [`report_len`](Self::report_len) of the reports of
    /// `kind`, 0 if there are none (`hid_find_max_report`).
    #[must_use]
    pub fn max_report_len(&self, kind: ReportType) -> u32 {
        self.reports()
            .iter()
            .filter(|r| r.kind == kind)
            .map(|r| self.report_len(r))
            .max()
            .unwrap_or(0)
    }

    /// The buffer a transport needs for any report of this device with
    /// `framing` bytes of its own around each (I2C-HID's 2-byte length,
    /// 0 for USB): the longest input, output or feature report plus
    /// `framing`, at least [`HID_MIN_BUFFER_SIZE`].
    #[must_use]
    pub fn buffer_size(&self, framing: u32) -> u32 {
        let mut m = HID_MIN_BUFFER_SIZE;
        for k in [ReportType::Input, ReportType::Output, ReportType::Feature] {
            let l = self.max_report_len(k);
            if l != 0 {
                m = m.max(l.saturating_add(framing));
            }
        }
        m
    }
}

#[cfg(test)]
pub(crate) mod tests {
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
        assert_eq!(s.max_report_len(ReportType::Input), 3 + 1);
        assert_eq!(s.max_report_len(ReportType::Feature), 4 + 1);
        assert_eq!(s.buffer_size(2), 64);
        assert_eq!(s.reports().len(), 3);
    }

    #[test]
    fn scan_errors_and_push_pop() {
        assert_eq!(
            ReportSizes::scan(&[0x85, 0x00]),
            Err(ScanError::ReportIdZero)
        );
        assert_eq!(ReportSizes::scan(&[0xb4]), Err(ScanError::Stack));
        assert_eq!(
            ReportSizes::scan(&[0xa4, 0xa4, 0xa4, 0xa4, 0xa4]),
            Err(ScanError::Stack)
        );
        assert_eq!(ReportSizes::scan(&[0x75]), Err(ScanError::Truncated(0)));
        // Push/Pop restores the size.
        let s = ReportSizes::scan(&[0x75, 0x08, 0x95, 0x01, 0xa4, 0x75, 0x10, 0xb4, 0x81, 0x02])
            .unwrap();
        assert_eq!(s.get(ReportType::Input, 0).unwrap().bits, 8);
        assert!(!s.numbered());
        assert_eq!(s.max_report_len(ReportType::Input), 1);
        // A big report outgrows the minimum buffer.
        let big = ReportSizes::scan(&[0x75, 0x08, 0x96, 0x00, 0x01, 0x81, 0x02]).unwrap();
        assert_eq!(big.buffer_size(0), 256);
        assert_eq!(big.buffer_size(2), 258);
        assert_eq!(ReportType::from_bits(0), None);
        assert_eq!(ReportType::from_bits(3).map(ReportType::bits), Some(3));
        assert_eq!(ReportType::Feature.main_tag(), main::FEATURE);
    }
}
