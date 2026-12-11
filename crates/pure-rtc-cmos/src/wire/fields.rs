//! How the time, alarm and rate registers encode their values: BCD or
//! binary (`RTC_DM_BINARY`, `RTC_ALWAYS_BCD`), 12- or 24-hour
//! (`RTC_24H`), the two-digit year plus a century byte, the alarm
//! wildcards, the periodic rate code.
//!
//! Everything here is a pure function of register bytes; the control path
//! in [`crate::ctrl`] only sequences the accesses.

use super::bcd::{bcd2bin, bin2bcd};
use crate::error::Invalid;
use crate::regs::{RTC_24H, RTC_ALARM_DONT_CARE, RTC_DM_BINARY};

/// How the chip's time bytes are encoded, from `RTC_CONTROL`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Encoding {
    /// Bytes are BCD. `mc146818_get_time`: `!(ctrl & RTC_DM_BINARY) ||
    /// RTC_ALWAYS_BCD`, so on x86 (`RTC_ALWAYS_BCD = 1`) this is always
    /// true whatever the chip claims.
    pub bcd: bool,
    /// 24-hour mode (`RTC_24H`). Linux assumes it; this crate decodes the
    /// 12-hour form too (MC146818 data sheet: hours bit 7 is PM).
    pub h24: bool,
}

impl Encoding {
    /// From a `RTC_CONTROL` value and the platform's `RTC_ALWAYS_BCD`.
    #[inline]
    #[must_use]
    pub const fn from_control(ctrl: u8, always_bcd: bool) -> Self {
        Self {
            bcd: ctrl & RTC_DM_BINARY == 0 || always_bcd,
            h24: ctrl & RTC_24H != 0,
        }
    }

    /// The register byte for a binary value.
    #[inline]
    #[must_use]
    pub const fn encode(self, v: u8) -> u8 {
        if self.bcd { bin2bcd(v) } else { v }
    }

    /// The binary value of a register byte.
    #[inline]
    #[must_use]
    pub const fn decode(self, raw: u8) -> u8 {
        if self.bcd { bcd2bin(raw) } else { raw }
    }

    /// The `RTC_HOURS` byte for `hour` (0..=23). In 12-hour mode the
    /// data sheet's form: 1..=12 with bit 7 set for PM; midnight is 12
    /// (AM) and noon is 12 with PM.
    #[must_use]
    pub const fn encode_hours(self, hour: u8) -> u8 {
        if self.h24 {
            return self.encode(hour);
        }
        let (h12, pm) = match hour {
            0 => (12, false),
            1..=11 => (hour, false),
            12 => (12, true),
            _ => (hour - 12, true),
        };
        self.encode(h12) | if pm { 0x80 } else { 0 }
    }

    /// `hour` (0..=23) from an `RTC_HOURS` byte, the inverse of
    /// [`encode_hours`](Self::encode_hours). Garbage in the 12-hour form
    /// (0 or above 12) decodes to garbage; the caller validates the time.
    #[must_use]
    pub const fn decode_hours(self, raw: u8) -> u8 {
        if self.h24 {
            return self.decode(raw);
        }
        let pm = raw & 0x80 != 0;
        let v = self.decode(raw & 0x7f);
        match (v, pm) {
            (12, false) => 0,
            (12, true) => 12,
            (_, false) => v,
            (_, true) => v.wrapping_add(12),
        }
    }
}

/// `tm_year` from the `RTC_YEAR` byte and the century byte, as
/// `mc146818_get_time` combines them: both decoded, `year += (century -
/// 19) * 100` when the century reads above 19, then `year <= 69` means
/// 2000..2069 ("Account for differences between how the RTC uses the
/// values and how they are defined in a struct rtc_time").
#[must_use]
pub const fn year_from_registers(year_raw: u8, century_raw: Option<u8>, enc: Encoding) -> u16 {
    let mut year = enc.decode(year_raw) as u16;
    if let Some(c) = century_raw {
        let c = enc.decode(c) as u16;
        if c > 19 {
            year += (c - 19) * 100;
        }
    }
    if year <= 69 {
        year += 100;
    }
    year
}

/// The binary `RTC_YEAR` and century values for a `tm_year`, as
/// `mc146818_set_time` splits them: with a century register `century =
/// (yrs + 1900) / 100; yrs %= 100`; without, two digits only, so
/// `tm_year > 169` is `-EINVAL` and 100..=169 drops the hundred.
pub const fn year_to_registers(tm_year: u16, has_century: bool) -> Result<(u8, u8), Invalid> {
    if tm_year > 255 {
        return Err(Invalid::Year(tm_year));
    }
    let mut yrs = tm_year;
    let mut century = 0;
    if has_century {
        century = (yrs + 1900) / 100;
        yrs %= 100;
    }
    if yrs > 169 {
        return Err(Invalid::Year(tm_year));
    }
    if yrs >= 100 {
        yrs -= 100;
    }
    Ok((yrs as u8, century as u8))
}

/// An alarm field: a value, or "don't care" (match every value; Linux's
/// `-1`).
pub type AlarmField = Option<u8>;

/// The alarm's time fields as `cmos_read_alarm` returns them: `None` is
/// Linux's `-1`. Day and month are `None` unless the chip has the
/// enhanced alarm registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AlarmTime {
    /// Seconds.
    pub sec: AlarmField,
    /// Minutes.
    pub min: AlarmField,
    /// Hour.
    pub hour: AlarmField,
    /// Day of month (enhanced alarms only).
    pub mday: AlarmField,
    /// Month 0..=11 (enhanced alarms only).
    pub mon: AlarmField,
}

/// Which alarm byte is being decoded or encoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AlarmKind {
    /// `RTC_SECONDS_ALARM`: 0..=59.
    Sec,
    /// `RTC_MINUTES_ALARM`: 0..=59.
    Min,
    /// `RTC_HOURS_ALARM`: 0..=23.
    Hour,
    /// The FADT's day alarm: 1..=31.
    Mday,
    /// The FADT's month alarm: 1..=12 as the chip stores it.
    Mon,
}

/// `cmos_read_alarm`'s decoding of one alarm byte. BCD: a byte at or
/// above the field's limit (`0x60`, `0x60`, `0x24`, `0x31`, `0x12` in BCD
/// digits) is "don't care"; the day byte keeps only its low six bits
/// ("ignore upper bits on readback per ACPI spec") and 0 is "don't care"
/// for day and month. Binary (not Linux's case, see
/// [`Encoding::bcd`]): the chip's own rule, both MSBs set is "don't
/// care". Months are returned 0-based.
#[must_use]
pub const fn decode_alarm_field(raw: u8, kind: AlarmKind, enc: Encoding) -> AlarmField {
    match kind {
        AlarmKind::Mday => {
            let v = raw & 0x3f;
            if v == 0 {
                return None;
            }
            if enc.bcd {
                if v <= 0x31 { Some(bcd2bin(v)) } else { None }
            } else {
                Some(v)
            }
        }
        AlarmKind::Mon => {
            if raw == 0 {
                return None;
            }
            if enc.bcd {
                if raw <= 0x12 {
                    Some(bcd2bin(raw).wrapping_sub(1))
                } else {
                    None
                }
            } else if raw & RTC_ALARM_DONT_CARE == RTC_ALARM_DONT_CARE {
                None
            } else {
                Some(raw.wrapping_sub(1))
            }
        }
        _ => {
            if enc.bcd {
                let limit = match kind {
                    AlarmKind::Hour => 0x24,
                    _ => 0x60,
                };
                if raw < limit {
                    Some(bcd2bin(raw))
                } else {
                    None
                }
            } else if raw & RTC_ALARM_DONT_CARE == RTC_ALARM_DONT_CARE {
                None
            } else {
                Some(raw)
            }
        }
    }
}

/// `cmos_set_alarm`'s encoding of one alarm byte: in BCD an in-range
/// value is BCD, anything else is `0xff` ("Writing 0xff means 'don't
/// care' or 'match all'"); in binary the value goes through untouched.
/// `v` for `Mon` is 1-based, as `cmos_set_alarm` passes `tm_mon + 1`.
#[must_use]
pub const fn encode_alarm_field(v: u8, kind: AlarmKind, enc: Encoding) -> u8 {
    if !enc.bcd {
        return v;
    }
    let ok = match kind {
        AlarmKind::Sec | AlarmKind::Min => v < 60,
        AlarmKind::Hour => v < 24,
        AlarmKind::Mday => v >= 1 && v <= 31,
        AlarmKind::Mon => v <= 12,
    };
    if ok { bin2bcd(v) } else { 0xff }
}

/// `RTC_RATE_SELECT` code for a periodic rate in Hz (MC146818 data sheet,
/// 32.768 kHz time base): `hz = 65536 >> rs` for `rs` in 3..=15, so a
/// power of two from 2 Hz to 8192 Hz. Codes 1 and 2 (256 Hz and 128 Hz,
/// aliases of 8 and 9) are never produced. `None` for any other rate.
#[must_use]
pub const fn rate_select_for_hz(hz: u32) -> Option<u8> {
    if hz < 2 || hz > 8192 || !hz.is_power_of_two() {
        return None;
    }
    Some(16 - hz.trailing_zeros() as u8)
}

/// Periodic rate in Hz for a `RTC_RATE_SELECT` code; `None` for 0 (off)
/// or a code above 15.
#[must_use]
pub const fn hz_for_rate_select(rs: u8) -> Option<u32> {
    match rs {
        1 => Some(256),
        2 => Some(128),
        3..=15 => Some(65536 >> rs),
        // 0 is "off"; above 15 is not a 4-bit code.
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    const BCD24: Encoding = Encoding {
        bcd: true,
        h24: true,
    };
    const BIN12: Encoding = Encoding {
        bcd: false,
        h24: false,
    };
    const BCD12: Encoding = Encoding {
        bcd: true,
        h24: false,
    };

    #[test]
    fn encoding_rule() {
        assert_eq!(Encoding::from_control(RTC_24H, true), BCD24);
        assert_eq!(
            Encoding::from_control(RTC_24H | RTC_DM_BINARY, true),
            BCD24,
            "RTC_ALWAYS_BCD wins"
        );
        assert_eq!(Encoding::from_control(RTC_DM_BINARY, false), BIN12);
        assert_eq!(BCD24.encode(59), 0x59);
        assert_eq!(BIN12.encode(59), 59);
    }

    #[test]
    fn hours_forms() {
        assert_eq!(BCD24.encode_hours(23), 0x23);
        assert_eq!(BCD12.encode_hours(0), 0x12);
        assert_eq!(BCD12.encode_hours(12), 0x92);
        assert_eq!(BCD12.encode_hours(13), 0x81);
        assert_eq!(BCD12.encode_hours(11), 0x11);
        assert_eq!(BIN12.encode_hours(23), 0x8b);
        assert_eq!(BCD12.decode_hours(0x92), 12);
        assert_eq!(BCD12.decode_hours(0x12), 0);
    }

    #[test]
    fn year_rules() {
        assert_eq!(year_from_registers(0x24, Some(0x20), BCD24), 124);
        assert_eq!(year_from_registers(0x99, Some(0x19), BCD24), 99);
        assert_eq!(year_from_registers(0x05, None, BCD24), 105);
        assert_eq!(year_from_registers(0x70, None, BCD24), 70);
        assert_eq!(year_from_registers(0x69, Some(0x21), BCD24), 269);
        assert_eq!(year_to_registers(124, true), Ok((24, 20)));
        assert_eq!(year_to_registers(124, false), Ok((24, 0)));
        assert_eq!(year_to_registers(99, false), Ok((99, 0)));
        assert_eq!(year_to_registers(170, false), Err(Invalid::Year(170)));
        assert_eq!(year_to_registers(256, true), Err(Invalid::Year(256)));
        assert_eq!(year_to_registers(255, true), Ok((55, 21)));
    }

    #[test]
    fn alarm_fields() {
        assert_eq!(decode_alarm_field(0x59, AlarmKind::Sec, BCD24), Some(59));
        assert_eq!(decode_alarm_field(0xff, AlarmKind::Sec, BCD24), None);
        assert_eq!(decode_alarm_field(0x60, AlarmKind::Min, BCD24), None);
        assert_eq!(decode_alarm_field(0x23, AlarmKind::Hour, BCD24), Some(23));
        assert_eq!(decode_alarm_field(0x24, AlarmKind::Hour, BCD24), None);
        assert_eq!(
            decode_alarm_field(0xc0 | 0x31, AlarmKind::Mday, BCD24),
            Some(31)
        );
        assert_eq!(decode_alarm_field(0x00, AlarmKind::Mday, BCD24), None);
        assert_eq!(decode_alarm_field(0x12, AlarmKind::Mon, BCD24), Some(11));
        assert_eq!(decode_alarm_field(0x13, AlarmKind::Mon, BCD24), None);
        assert_eq!(decode_alarm_field(0, AlarmKind::Mon, BCD24), None);
        assert_eq!(decode_alarm_field(0xff, AlarmKind::Sec, BIN12), None);
        assert_eq!(decode_alarm_field(59, AlarmKind::Sec, BIN12), Some(59));
        assert_eq!(decode_alarm_field(3, AlarmKind::Mon, BIN12), Some(2));
        assert_eq!(encode_alarm_field(59, AlarmKind::Sec, BCD24), 0x59);
        assert_eq!(encode_alarm_field(60, AlarmKind::Sec, BCD24), 0xff);
        assert_eq!(encode_alarm_field(24, AlarmKind::Hour, BCD24), 0xff);
        assert_eq!(encode_alarm_field(0, AlarmKind::Mday, BCD24), 0xff);
        assert_eq!(encode_alarm_field(12, AlarmKind::Mon, BCD24), 0x12);
        assert_eq!(encode_alarm_field(13, AlarmKind::Mon, BCD24), 0xff);
        assert_eq!(encode_alarm_field(200, AlarmKind::Sec, BIN12), 200);
    }

    #[test]
    fn rate_table() {
        assert_eq!(rate_select_for_hz(1024), Some(6));
        assert_eq!(rate_select_for_hz(8192), Some(3));
        assert_eq!(rate_select_for_hz(2), Some(15));
        assert_eq!(rate_select_for_hz(16384), None);
        assert_eq!(rate_select_for_hz(1000), None);
        assert_eq!(rate_select_for_hz(0), None);
        assert_eq!(hz_for_rate_select(0), None);
        assert_eq!(hz_for_rate_select(1), Some(256));
        assert_eq!(hz_for_rate_select(2), Some(128));
        assert_eq!(hz_for_rate_select(6), Some(1024));
        assert_eq!(hz_for_rate_select(15), Some(2));
        assert_eq!(hz_for_rate_select(16), None);
    }

    proptest! {
        #[test]
        fn hours_roundtrip(h in 0u8..24, bcd: bool, h24: bool) {
            let enc = Encoding { bcd, h24 };
            prop_assert_eq!(enc.decode_hours(enc.encode_hours(h)), h);
        }

        #[test]
        fn year_roundtrip(y in 70u16..=255, c: bool) {
            let enc = Encoding { bcd: true, h24: true };
            if !c && y > 169 {
                // mc146818_set_time: "if (yrs > 169) return -EINVAL".
                prop_assert_eq!(year_to_registers(y, c), Err(Invalid::Year(y)));
                return Ok(());
            }
            let (yrs, cen) = year_to_registers(y, c).unwrap();
            let back = year_from_registers(enc.encode(yrs), if c { Some(enc.encode(cen)) } else { None }, enc);
            if c {
                prop_assert_eq!(back, y);
            } else {
                // Two digits: the century is recovered by the <= 69 rule only.
                prop_assert_eq!(back % 100, y % 100);
                prop_assert_eq!(back, if y % 100 <= 69 { y % 100 + 100 } else { y % 100 });
            }
        }

        #[test]
        fn rate_roundtrip(rs in 3u8..=15) {
            prop_assert_eq!(rate_select_for_hz(hz_for_rate_select(rs).unwrap()), Some(rs));
        }

        #[test]
        fn alarm_roundtrip_in_range(v in 0u8..60, bcd: bool) {
            let enc = Encoding { bcd, h24: true };
            for kind in [AlarmKind::Sec, AlarmKind::Min] {
                prop_assert_eq!(decode_alarm_field(encode_alarm_field(v, kind, enc), kind, enc), Some(v));
            }
            if v < 24 {
                prop_assert_eq!(decode_alarm_field(encode_alarm_field(v, AlarmKind::Hour, enc), AlarmKind::Hour, enc), Some(v));
            }
            if (1..=31).contains(&v) {
                prop_assert_eq!(decode_alarm_field(encode_alarm_field(v, AlarmKind::Mday, enc), AlarmKind::Mday, enc), Some(v));
            }
            if (1..=12).contains(&v) {
                prop_assert_eq!(decode_alarm_field(encode_alarm_field(v, AlarmKind::Mon, enc), AlarmKind::Mon, enc), Some(v - 1));
            }
        }
    }
}
