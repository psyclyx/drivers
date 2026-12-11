//! Everything that can go wrong, as data.

use pure_hw::Timeout;

/// A control-path failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed (`mc146818_avoid_UIP` returned false:
    /// `-ETIMEDOUT` from `mc146818_get_time`, `-EIO` from
    /// `cmos_read_alarm`).
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// Register D (at attach) or register A (in the update-cycle wait)
    /// read as all ones: nothing answers at the port pair.
    ControllerGone,
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The chip or configuration lacks what was asked for.
    Unsupported(Unsupported),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `RTC_UIP` to clear long enough for a consistent read or write
    /// (`mc146818_avoid_UIP`).
    UipClear,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// Not a real date and time (`rtc_valid_tm`: `-EINVAL`). On a read,
    /// the chip holds garbage (`__rtc_read_time`: "Invalid date/time!").
    Time,
    /// `tm_year` the chip cannot store (`mc146818_set_time`: `-EINVAL`
    /// above 255, or above 169 without a century register).
    Year(u16),
    /// The alarm is further ahead than the chip's alarm registers reach
    /// (`cmos_validate_alarm`: "Alarms can be up to one day/month/year in
    /// the future").
    AlarmTooFar {
        /// How far this configuration can reach.
        max: AlarmRange,
    },
    /// An NVRAM offset beyond the configured address space
    /// (`cmos_nvram_read`: `-EIO`).
    NvramOffset(u16),
    /// A periodic rate that is not a power of two in 2..=8192 Hz.
    Rate(u32),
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

/// What this driver or the device does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// NVRAM bank 2 (ports `0x72`/`0x73`) is not part of this
    /// configuration's address space.
    Bank2,
    /// Alarms on a chip in 12-hour mode (`RTC_24H` clear): `cmos_do_probe`
    /// refuses the interrupt with "only 24-hr supported" (`-ENXIO`), since
    /// the alarm compare would need the PM bit Linux never encodes.
    Alarm12Hour,
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
    }
}

impl From<Unsupported> for Error {
    fn from(e: Unsupported) -> Self {
        Error::Unsupported(e)
    }
}

impl Error {
    /// A timeout error for `what`.
    #[inline]
    #[must_use]
    pub const fn timed_out(what: Wait, timeout: Timeout) -> Self {
        Error::Timeout {
            waiting_for: what,
            timeout,
        }
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Error::ControllerGone => f.write_str("RTC not responding (register D reads all ones)"),
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl core::error::Error for Error {}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Wait::UipClear => f.write_str("RTC_UIP to clear around a register access"),
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::Time => f.write_str("not a valid date/time"),
            Invalid::Year(y) => write!(f, "tm_year {y} not storable"),
            Invalid::AlarmTooFar { max } => write!(f, "alarms can be up to one {max:?} ahead"),
            Invalid::NvramOffset(o) => write!(f, "NVRAM offset {o} out of range"),
            Invalid::Rate(hz) => write!(f, "{hz} Hz is not a periodic rate the chip has"),
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::Bank2 => f.write_str("no NVRAM bank 2"),
            Unsupported::Alarm12Hour => f.write_str("alarms need 24-hour mode"),
        }
    }
}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;
