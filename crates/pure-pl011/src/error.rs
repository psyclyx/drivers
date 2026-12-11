//! What can go wrong, as data.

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
    /// `FR` read as all ones: nothing answers at this address.
    ControllerGone,
    /// The caller passed something the hardware cannot take.
    Invalid(Invalid),
    /// The part or request is outside what this driver implements.
    Unsupported(Unsupported),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// The transmitter to drain (`FR.BUSY` clear; `pl011_console_write`'s
    /// unbounded `cpu_relax()` loop, `uart_wait_until_sent`).
    TxDrain,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A baud rate the divisors cannot produce at this clock: zero, above
    /// `uartclk / 16` (`/ 8` with oversampling), or so low `IBRD` overflows.
    Baud {
        /// Requested.
        baud: u32,
        /// The reference clock.
        uartclk: u32,
    },
    /// A zero `uartclk` where the divisors need one.
    NoClock,
}

/// What this driver does not implement or the part does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// The peripheral id is not in `pl011_ids[]`.
    NotPl011,
    /// The ZTE layout (`pl011_zte_offsets`), which moves every register.
    ZteLayout,
    /// The line settings are fixed (SBSA `fixed_options`).
    FixedOptions,
    /// The UART may not be disabled (SBSA `always_enabled`).
    AlwaysEnabled,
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
    /// Map a `wait_bit` failure: all ones is the UART gone, a timeout
    /// names what was polled.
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
            Error::ControllerGone => f.write_str("UART not responding (FR reads all ones)"),
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Wait::TxDrain => f.write_str("the transmitter to drain (FR.BUSY clear)"),
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::Baud { baud, uartclk } => {
                write!(f, "baud {baud} not reachable from a {uartclk} Hz clock")
            }
            Invalid::NoClock => f.write_str("uartclk is zero"),
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::NotPl011 => f.write_str("peripheral id is not a PL011"),
            Unsupported::ZteLayout => f.write_str("ZTE register layout"),
            Unsupported::FixedOptions => f.write_str("line settings are fixed on this part"),
            Unsupported::AlwaysEnabled => f.write_str("this part cannot be disabled"),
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
    fn displays_and_wait_mapping() {
        assert_eq!(
            Error::from_wait(Wait::TxDrain, WaitError::Gone),
            Error::ControllerGone
        );
        let t = Timeout {
            after: core::time::Duration::from_millis(3),
        };
        let e = Error::from_wait(Wait::TxDrain, WaitError::Timeout(t));
        assert!(std::format!("{e}").contains("BUSY"));
        assert!(std::format!("{}", Error::ControllerGone).contains("all ones"));
        assert!(
            std::format!(
                "{}",
                Error::from(Invalid::Baud {
                    baud: 1,
                    uartclk: 2
                })
            )
            .contains("baud 1")
        );
        assert!(std::format!("{}", Error::from(Invalid::NoClock)).contains("zero"));
        for u in [
            Unsupported::NotPl011,
            Unsupported::ZteLayout,
            Unsupported::FixedOptions,
            Unsupported::AlwaysEnabled,
        ] {
            assert_ne!(std::format!("{}", Error::from(u)), "");
        }
    }
}
