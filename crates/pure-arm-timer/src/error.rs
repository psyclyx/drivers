//! What can go wrong. The timer never waits on a register, so there is no
//! timeout; it can be absent, misdescribed or asked for too much.

/// A failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// `CNTFRQ` read as all ones: a memory-mapped frame that is not there.
    ControllerGone,
    /// The caller asked for something the timer cannot do.
    Invalid(Invalid),
    /// The timer or firmware is not usable as described.
    Unsupported(Unsupported),
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A one-shot delta beyond what the counter can express
    /// (`clockevents_config_and_register`'s `max_delta`).
    DeltaTooLarge {
        /// Ticks requested.
        delta: u64,
        /// The most this timer accepts.
        max: u64,
    },
}

/// What this driver does not implement or the platform does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// `CNTFRQ` is zero and no `clock-frequency` was given
    /// (`validate_timer_rate`: `-EINVAL`, "frequency not available").
    NoRate,
    /// No interrupt is available for the selected timer
    /// (`arch_timer_of_init`: "No interrupt available, giving up").
    NoInterrupt,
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
            Error::ControllerGone => {
                f.write_str("timer frame not responding (CNTFRQ reads all ones)")
            }
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::DeltaTooLarge { delta, max } => {
                write!(f, "delta {delta} ticks exceeds the timer's maximum {max}")
            }
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::NoRate => f.write_str("counter frequency not available"),
            Unsupported::NoInterrupt => f.write_str("no interrupt for the selected timer"),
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
        let s = std::format!(
            "{}",
            Error::from(Invalid::DeltaTooLarge { delta: 5, max: 4 })
        );
        assert!(s.contains("delta 5"));
        assert!(std::format!("{}", Error::from(Unsupported::NoRate)).contains("frequency"));
        assert!(std::format!("{}", Error::from(Unsupported::NoInterrupt)).contains("interrupt"));
        assert!(std::format!("{}", Error::ControllerGone).contains("all ones"));
    }
}
