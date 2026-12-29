//! The pure codecs: what the register bytes mean.
//!
//! Usable without the rest of the driver (a firmware reading a CMOS dump,
//! a model, a fuzzer). Nothing here touches hardware or waits. The
//! calendar ([`RtcTime`], seconds ↔ date) and BCD are `halos-rtc`'s.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`fields`] | BCD/binary and 12/24-hour encodings, the year/century split, alarm wildcards, the periodic rate table |

pub mod fields;

pub use fields::{
    AlarmField, AlarmKind, AlarmTime, Encoding, decode_alarm_field, encode_alarm_field,
    hz_for_rate_select, rate_select_for_hz, year_from_registers, year_to_registers,
};
pub use rtc::RtcTime;
