//! Fuel-gauge scaling and scratchpad addressing.
//! linux: maxfg_common.h and max77779_fg.c.
use core::num::NonZeroU16;
/// Current sense resistance in units of 10 microohms.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sense(NonZeroU16);
impl Sense {
    /// An absent or zero resistance cannot be used for measurements.
    pub const fn new(units: u16) -> Option<Self> {
        match NonZeroU16::new(units) {
            Some(v) => Some(Self(v)),
            None => None,
        }
    }
    /// Resistance in microohms. linux: reg_to_resistance_micro_ohms.
    pub const fn resistance_uohm(self, raw: u16) -> i64 {
        raw.cast_signed() as i64 * 1000 * self.0.get() as i64 / 4096
    }
    pub(crate) const fn current_bin(self, raw: i16) -> u8 {
        (raw as i32 * 80 / self.0.get() as i32).cast_unsigned() as u8 & 15
    }
    /// Signed current in microamps, positive when charging.
    pub const fn current_ua(self, raw: u16) -> i64 {
        raw.cast_signed() as i64 * 156_250 / self.0.get() as i64
    }
    /// Accumulated charge in microamp hours.
    pub const fn capacity_uah(self, counts: i32) -> i64 {
        counts as i64 * 500_000 / self.0.get() as i64
    }
}
/// Cell measurement in microvolts.
pub const fn voltage_uv(raw: u16) -> u32 {
    (raw as u64 * 78_125 / 1000) as u32
}
/// Temperature in tenths of a degree Celsius.
pub const fn temperature(raw: u16) -> i16 {
    (raw.cast_signed() as i32 * 10 / 256) as i16
}
/// Time in seconds, rounded to nearest. Negative values indicate an
/// unavailable estimate in the signed time fields.
pub const fn seconds(raw: u16) -> Option<u32> {
    if raw & 0x8000 != 0 {
        None
    } else {
        Some((raw as u32 * 5625 + 500) / 1000)
    }
}
/// Page, register and byte lane in the 1 KiB scratchpad.
pub const fn location(offset: u16) -> Option<(u8, u8, u8)> {
    if offset >= 1024 {
        return None;
    }
    Some((
        (offset >> 8) as u8,
        0x80 | ((offset as u8) >> 1),
        offset as u8 & 1,
    ))
}
