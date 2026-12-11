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
    /// A register read as all ones: nothing answers at the block's address
    /// (`hpet_cfg_working()`: "Config register invalid").
    ControllerGone,
    /// The event programmed with `set_next_event` is already in the past or
    /// too close (`hpet_clkevt_set_next_event()` returns `-ETIME`): the
    /// caller should treat it as expired and re-arm further out.
    Elapsed,
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The device lacks what was asked of it.
    Unsupported(Unsupported),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `HPET_CFG` to read something other than all ones
    /// (`hpet_cfg_working()`, the SB700 SMM emulation warm-up).
    CfgWorking,
    /// The main counter to move after a restart (`hpet_counting()`:
    /// "Counter not counting").
    Counting,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A timer index at or beyond `NUM_TIM_CAP + 1`.
    Timer(u8),
    /// A periodic period that converts to a tick count outside
    /// `HPET_MIN_PROG_DELTA..=0x7fff_ffff` (the clockevents bounds Linux
    /// registers with).
    Period {
        /// The period requested, in nanoseconds.
        period_ns: u64,
        /// What it converted to, in ticks.
        ticks: u64,
    },
    /// An I/O APIC input the timer's `Tn_INT_ROUTE_CAP` does not list, or
    /// above 31.
    Route(u8),
}

/// What the device does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// `HPET_PERIOD` outside `HPET_MIN_PERIOD..=HPET_MAX_PERIOD`
    /// (`hpet_enable()` gives up on the block).
    Period(u32),
    /// The timer has no `PERIODIC_CAP`.
    NoPeriodic(u8),
    /// The timer has no `FSB_CAP`.
    NoFsb(u8),
    /// The block has no `LEGSUP`.
    NoLegacyRouting,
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
            Error::ControllerGone => f.write_str("HPET not responding (registers read all ones)"),
            Error::Elapsed => f.write_str("event already elapsed (-ETIME)"),
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl core::error::Error for Error {}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Wait::CfgWorking => f.write_str("HPET_CFG to read a valid value"),
            Wait::Counting => f.write_str("the main counter to move"),
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::Timer(n) => write!(f, "no timer {n}"),
            Invalid::Period { period_ns, ticks } => {
                write!(f, "period {period_ns} ns = {ticks} ticks is out of range")
            }
            Invalid::Route(r) => write!(f, "I/O APIC input {r} not routable"),
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::Period(p) => write!(f, "counter period {p} fs out of range"),
            Unsupported::NoPeriodic(n) => write!(f, "timer {n} has no periodic mode"),
            Unsupported::NoFsb(n) => write!(f, "timer {n} has no FSB delivery"),
            Unsupported::NoLegacyRouting => f.write_str("no legacy replacement routing"),
        }
    }
}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;
