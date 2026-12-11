//! Everything that can go wrong, as data.

use pure_hw::{Timeout, WaitError};

/// A control-path failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// A status register read as all ones: nothing answers at this
    /// address (`serial8250_do_startup`: "LSR safety check engaged!",
    /// `-ENODEV`).
    ControllerGone,
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The device or request is outside what this driver implements.
    Unsupported(Unsupported),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `LSR.THRE` (and `TEMT` when asked) to set
    /// (`serial8250_wait_for_xmitr` / `wait_for_lsr`).
    TxEmpty,
    /// `MSR.CTS` to assert before a flow-controlled transmit
    /// (`serial8250_wait_for_xmitr`'s 1 s flow-control wait).
    Cts,
    /// `LSR.DR` for a byte to arrive (`serial8250_get_poll_char`).
    RxReady,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// The baud rate is outside what the clock and the 16-bit divisor
    /// can produce (`serial8250_get_baud_rate`'s `min..=max`).
    Baud {
        /// Requested rate.
        baud: u32,
        /// Lowest rate the port can produce.
        min: u32,
        /// Highest rate the port can produce (1 % tolerance included).
        max: u32,
    },
    /// A register index above `UART_SCR`.
    Register(u8),
    /// A `regshift` above 7 (register 7 would leave a 1 KiB window), or
    /// below the access width's [`AccessWidth::min_regshift`](crate::AccessWidth::min_regshift)
    /// (word or dword accesses that would be unaligned and overlap).
    RegShift(u8),
    /// A clock of zero.
    Clock,
}

/// What this driver does not implement or the device does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// `autoconfig` found no UART: the `IER` test failed
    /// ("We failed; there's nothing here").
    NoPort,
    /// `autoconfig` found no UART: the loopback test failed
    /// (`MSR` did not follow `MCR` with `LOOP` set).
    NoLoopback,
    /// `autoconfig` saw an `IIR` FIFO code of `0x40`, which no known
    /// chip produces (`PORT_UNKNOWN`).
    UnknownPort,
    /// The port type has no FIFO, and the operation needs one.
    NoFifo,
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
    /// Map a `wait_bit`/`wait_field` failure: all ones is the port gone,
    /// a timeout names what was polled.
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
            Error::ControllerGone => f.write_str("no UART answers (registers read all ones)"),
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl core::error::Error for Error {}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Wait::TxEmpty => f.write_str("LSR.THRE/TEMT (transmitter empty)"),
            Wait::Cts => f.write_str("MSR.CTS (flow control)"),
            Wait::RxReady => f.write_str("LSR.DR (a received byte)"),
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::Baud { baud, min, max } => {
                write!(f, "baud {baud} outside {min}..={max}")
            }
            Invalid::Register(r) => write!(f, "register {r} beyond UART_SCR"),
            Invalid::RegShift(s) => write!(f, "regshift {s} out of range for the access width"),
            Invalid::Clock => f.write_str("uartclk is zero"),
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::NoPort => f.write_str("no UART here (IER test failed)"),
            Unsupported::NoLoopback => f.write_str("no UART here (loopback test failed)"),
            Unsupported::UnknownPort => f.write_str("unknown port type (IIR FIFO code 0x40)"),
            Unsupported::NoFifo => f.write_str("port has no FIFO"),
        }
    }
}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;
