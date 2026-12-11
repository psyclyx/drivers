//! Everything that can go wrong, as data. `Error::Gone` is register D (at
//! attach) or register A (in the update-cycle wait) reading all ones:
//! nothing answers at the port pair.

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `RTC_UIP` to clear long enough for a consistent read or write
        /// (`mc146818_avoid_UIP` returned false: `-ETIMEDOUT` from
        /// `mc146818_get_time`, `-EIO` from `cmos_read_alarm`).
        UipClear => "RTC_UIP to clear around a register access",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// Not a real date and time (`rtc_valid_tm`: `-EINVAL`). On a read,
        /// the chip holds garbage (`__rtc_read_time`: "Invalid date/time!").
        Time => "not a valid date/time",
        /// A year the chip cannot store (`mc146818_set_time`: `-EINVAL`
        /// outside 1900..=2155, or after 2069 without a century register).
        Year(i32) => "year {} not storable",
        /// The alarm is further ahead than the chip's alarm registers reach
        /// (`cmos_validate_alarm`: "Alarms can be up to one day/month/year
        /// in the future"); `max` is how far this configuration can reach.
        AlarmTooFar { max: AlarmRange } => "alarms can be up to one {max:?} ahead",
        /// An NVRAM offset beyond the configured address space
        /// (`cmos_nvram_read`: `-EIO`).
        NvramOffset(u16) => "NVRAM offset {} out of range",
        /// A periodic rate that is not a power of two in 2..=8192 Hz.
        Rate(u32) => "{} Hz is not a periodic rate the chip has",
    }
    /// What this driver or the device does not offer.
    pub enum Unsupported {
        /// NVRAM bank 2 (ports `0x72`/`0x73`) is not part of this
        /// configuration's address space.
        Bank2 => "no NVRAM bank 2",
        /// Alarms on a chip in 12-hour mode (`RTC_24H` clear):
        /// `cmos_do_probe` refuses the interrupt with "only 24-hr
        /// supported" (`-ENXIO`), since the alarm compare would need the PM
        /// bit Linux never encodes.
        Alarm12Hour => "alarms need 24-hour mode",
    }
}

/// How far ahead an alarm may be set, from which alarm registers the
/// platform has (`cmos_validate_alarm`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AlarmRange {
    /// Seconds, minutes and hours only: within the next 24 hours.
    Day,
    /// Plus a day-of-month register: within the next month.
    Month,
    /// Plus a month register: within the next year.
    Year,
}
