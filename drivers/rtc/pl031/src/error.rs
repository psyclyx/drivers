//! What can go wrong. The PL031 never makes the driver wait, so there is
//! no timeout; the cell can be absent, the wrong silicon, or asked for a
//! time it cannot hold.

/// A failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// `CR` read as all ones: nothing answers at this address.
    ControllerGone,
    /// The caller passed something the hardware cannot take.
    Invalid(Invalid),
    /// The cell is not one this driver handles.
    Unsupported(Unsupported),
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A weekday outside `0..=6` for the ST v2 word
    /// (`pl031_stv2_tm_to_time`: "invalid wday value", `-EINVAL`).
    Weekday(u8),
    /// A time outside the variant's `range_min..=range_max`
    /// (`rtc_valid_range`, `-ERANGE`).
    OutOfRange {
        /// Seconds since the epoch requested.
        secs: i64,
        /// Earliest representable.
        min: i64,
        /// Latest representable.
        max: i64,
    },
    /// Fields that do not make a date (`rtc_valid_tm`, `-EINVAL`).
    Date,
}

/// What this driver does not implement or the cell does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// The peripheral id is not in `pl031_ids[]`.
    NotPl031,
    /// The cell has no interrupt line, so alarms cannot be enabled
    /// (`pl031_probe`: `RTC_FEATURE_ALARM` cleared).
    NoAlarm,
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

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::ControllerGone => f.write_str("RTC not responding (CR reads all ones)"),
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::Weekday(w) => write!(f, "invalid wday value {w}"),
            Invalid::OutOfRange { secs, min, max } => {
                write!(f, "time {secs} outside the RTC's range {min}..={max}")
            }
            Invalid::Date => f.write_str("fields do not form a valid date"),
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::NotPl031 => f.write_str("peripheral id is not a PL031"),
            Unsupported::NoAlarm => f.write_str("no interrupt line: alarms unavailable"),
        }
    }
}

impl core::error::Error for Error {}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn displays() {
        assert!(std::format!("{}", Error::ControllerGone).contains("all ones"));
        assert!(std::format!("{}", Error::from(Invalid::Weekday(9))).contains("wday"));
        assert!(std::format!("{}", Error::from(Invalid::Date)).contains("date"));
        assert!(
            std::format!(
                "{}",
                Error::from(Invalid::OutOfRange {
                    secs: 5,
                    min: 0,
                    max: 1
                })
            )
            .contains("0..=1")
        );
        assert!(std::format!("{}", Error::from(Unsupported::NotPl031)).contains("PL031"));
        assert!(std::format!("{}", Error::from(Unsupported::NoAlarm)).contains("alarm"));
    }
}
