//! Input-report framing (HID over I2C 1.0 §6.1; Linux `i2c_hid_get_input`).
//!
//! The host reads the input register (a plain I2C read, no register
//! address) for `wMaxInputLength` bytes, capped at its buffer. The first
//! two bytes are the little-endian length of what follows *including
//! themselves*; a length of zero is the device's "reset complete" (or, if
//! no reset is pending, nothing to report). [`classify`] is Linux's
//! decision on that length, as a pure function.

use hid::{Report, ReportSizes, ReportType};
use hw::ByteSource;

/// Size of the length field at the front of every input report.
pub const LENGTH_SIZE: usize = 2;

/// The length an `I2C_HID_QUIRK_BOGUS_IRQ` device reports when it raised
/// its interrupt with nothing to say.
pub const BOGUS_LENGTH: u16 = 0xffff;

/// What one input-register read holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Frame {
    /// Length 0: a reset completed (host- or device-initiated), or no data.
    Empty,
    /// Length `0xffff` on an `I2C_HID_QUIRK_BOGUS_IRQ` device ("IRQ
    /// triggered but there's no data"); dropped.
    Bogus,
    /// A report: `len` bytes of report data follow the length field.
    /// `clamped` when the device's length was out of range and
    /// `I2C_HID_QUIRK_BAD_INPUT_SIZE` replaced it with the read size.
    Report {
        /// Bytes of report data after the length field.
        len: u16,
        /// The length was replaced by the read size.
        clamped: bool,
    },
    /// The length is below 2 or beyond what was read and the device has no
    /// `BAD_INPUT_SIZE` quirk ("incomplete report"); dropped.
    Incomplete {
        /// The length the device claimed.
        claimed: u16,
    },
}

/// The length field at the front of an input read.
#[inline(always)]
#[must_use]
pub fn length<B: ByteSource + ?Sized>(b: &B) -> u16 {
    b.u16_at(0)
}

/// `i2c_hid_get_input`'s decision on a read of `read_size` bytes whose
/// length field is `ret_size`, with the two quirks that change it.
///
/// A `read_size` below [`LENGTH_SIZE`] holds no length; the driver never
/// reads that little, and a clamp to it is reported as `Incomplete`
/// rather than a negative report length (where Linux would underflow).
#[inline]
#[must_use]
pub const fn classify(
    ret_size: u16,
    read_size: u16,
    bogus_irq: bool,
    bad_input_size: bool,
) -> Frame {
    if ret_size == 0 {
        return Frame::Empty;
    }
    if bogus_irq && ret_size == BOGUS_LENGTH {
        return Frame::Bogus;
    }
    if ret_size > read_size || (ret_size as usize) < LENGTH_SIZE {
        if bad_input_size && read_size as usize >= LENGTH_SIZE {
            return Frame::Report {
                len: read_size - LENGTH_SIZE as u16,
                clamped: true,
            };
        }
        return Frame::Incomplete { claimed: ret_size };
    }
    Frame::Report {
        len: ret_size - LENGTH_SIZE as u16,
        clamped: false,
    }
}

/// How many bytes to read from the input register: `wMaxInputLength`
/// capped at the buffer (`i2c_hid_get_input`: `size = min(wMaxInputLength,
/// bufsize)`), and never more than a 16-bit length can describe.
#[inline(always)]
#[must_use]
pub const fn read_size(max_input_length: u16, buf_len: usize) -> u16 {
    if buf_len < max_input_length as usize {
        buf_len as u16
    } else {
        max_input_length
    }
}

/// A report's length as the input or data register carries it: the
/// report (id first when numbered) plus the 2-byte length field
/// (`i2c_hid_get_report_length`).
#[inline]
#[must_use]
pub const fn wire_len(sizes: &ReportSizes, r: &Report) -> u32 {
    sizes.report_len(r) + LENGTH_SIZE as u32
}

/// The longest [`wire_len`] of the reports of `kind`, 0 if there are none
/// (`i2c_hid_find_max_report`).
#[must_use]
pub fn max_wire_len(sizes: &ReportSizes, kind: ReportType) -> u32 {
    sizes
        .reports()
        .iter()
        .filter(|r| r.kind == kind)
        .map(|r| wire_len(sizes, r))
        .max()
        .unwrap_or(0)
}

/// `i2c_hid_start`'s buffer size: the longest input, output or feature
/// report with its length field, at least `HID_MIN_BUFFER_SIZE` (64).
#[must_use]
pub fn buffer_size(sizes: &ReportSizes) -> u32 {
    sizes.buffer_size(LENGTH_SIZE as u32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_cases() {
        assert_eq!(classify(0, 64, false, false), Frame::Empty);
        assert_eq!(classify(0xffff, 64, true, false), Frame::Bogus);
        assert_eq!(
            classify(0xffff, 64, false, false),
            Frame::Incomplete { claimed: 0xffff }
        );
        assert_eq!(
            classify(6, 64, false, false),
            Frame::Report {
                len: 4,
                clamped: false
            }
        );
        assert_eq!(
            classify(1, 64, false, false),
            Frame::Incomplete { claimed: 1 }
        );
        assert_eq!(
            classify(100, 64, false, true),
            Frame::Report {
                len: 62,
                clamped: true
            }
        );
        assert_eq!(
            classify(2, 64, false, false),
            Frame::Report {
                len: 0,
                clamped: false
            }
        );
        assert_eq!(
            classify(3, 1, false, true),
            Frame::Incomplete { claimed: 3 }
        );
        assert_eq!(read_size(30, 64), 30);
        assert_eq!(read_size(300, 64), 64);
        assert_eq!(read_size(300, 1 << 20), 300);
        assert_eq!(length(&[0x34u8, 0x12, 0][..]), 0x1234);
    }
}
