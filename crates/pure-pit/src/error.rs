//! Everything that can go wrong, as data.

use pure_hw::{Timeout, WaitError};

/// A failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// Every read answers all ones: nothing is at the ports (an 8254
    /// latches and answers a real count; an empty port reads `0xff`).
    ControllerGone,
    /// The caller passed something the chip cannot take.
    Invalid(Invalid),
    /// Something this driver does not implement.
    Unsupported(Unsupported),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// The latched count of a channel to change (`arch/x86/kernel/i8253.c`:
    /// "Modern chipsets can disable the PIT clock which makes it unusable").
    Counting,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A tick rate whose `PIT_LATCH` does not fit the 16-bit counter
    /// (below 19 Hz) or is zero.
    Frequency(u32),
    /// A one-shot delta outside the clockevent bounds Linux registers
    /// (`clockevents_config_and_register(.., 0xF, 0x7FFF)`).
    Delta(u16),
    /// A channel index above 2.
    Channel(u8),
}

/// What this driver does not do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// BCD counting: Linux never uses it and the arithmetic here is binary.
    Bcd,
    /// The read-back command on an 8253 (it has none).
    ReadBack,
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
    /// A [`WaitError`] from polling for `what`.
    #[inline]
    #[must_use]
    pub const fn from_wait(what: Wait, e: WaitError) -> Self {
        match e {
            WaitError::Gone => Error::ControllerGone,
            WaitError::Timeout(t) => Error::Timeout {
                waiting_for: what,
                timeout: t,
            },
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
            Error::ControllerGone => f.write_str("PIT not responding (ports read all ones)"),
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl core::error::Error for Error {}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Wait::Counting => f.write_str("the latched count to change"),
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::Frequency(hz) => write!(f, "tick rate {hz} Hz has no 16-bit latch"),
            Invalid::Delta(d) => write!(f, "one-shot delta {d} outside 0xf..=0x7fff"),
            Invalid::Channel(c) => write!(f, "no channel {c}"),
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::Bcd => f.write_str("BCD counting"),
            Unsupported::ReadBack => f.write_str("read-back on an 8253"),
        }
    }
}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;
