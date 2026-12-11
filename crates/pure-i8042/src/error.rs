//! Everything that can go wrong, as data.
//!
//! Linux's i8042 and PS/2 layers return `-1`/`-EIO`/`-ENODEV`/`-EPROTO`
//! and log; here each distinct cause is a variant so the caller sees what
//! happened and what Linux would do next (continue without AUX, give up
//! on the self test, retry the device).

use pure_hw::{Timeout, WaitError};

use crate::wire::Cmd;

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
    /// The status register read as all ones: nothing is decoding the
    /// controller's addresses (an ISA bus returns `0xff`).
    ControllerGone,
    /// `i8042_flush` drained `I8042_BUFFER_SIZE` bytes and `OBF` was still
    /// set (`i8042_controller_check`: "No controller found", `-ENODEV`).
    NoController,
    /// `I8042_CMD_AUX_LOOP` was refused: the `NOLOOP` quirk is set
    /// (`__i8042_command` returns `-1`), or the byte came back without
    /// `I8042_STR_AUXDATA` ("auxerr").
    AuxLoop,
    /// A device sent `0xfe` (NAK) to every attempt (`ps2_do_sendbyte`,
    /// `-EAGAIN`, reported by `__ps2_command` as `-EPROTO`).
    Nak,
    /// A device answered a resend with `0xfc` (`PS2_RET_ERR`, `-EPROTO`).
    DeviceError,
    /// A device answered a command byte with something other than ACK /
    /// NAK / a recognised id (`ps2_do_sendbyte`, `-EIO`).
    UnexpectedReply {
        /// The byte received.
        byte: u8,
    },
    /// The response was shorter than the command's result count
    /// (`__ps2_command`, `-EPROTO`).
    ShortResponse {
        /// Bytes still outstanding.
        missing: u8,
    },
    /// A device is not what the probe expected: the keyboard id is not a
    /// keyboard id, the mouse id is not a mouse id, the BAT did not pass
    /// (`atkbd_probe` / `psmouse_probe` / `psmouse_reset`, `-ENODEV`/`-EIO`).
    NoDevice {
        /// What was received.
        got: [u8; 2],
    },
    /// The controller's command byte could not be read twice alike
    /// (`i8042_controller_init`: "Unable to get stable CTR read", `-EIO`).
    UnstableCtr,
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// Not implemented here or refused by configuration.
    Unsupported(Unsupported),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `I8042_STR_IBF` to clear before a write (`i8042_wait_write`).
    InputBufferEmpty,
    /// `I8042_STR_OBF` to set for a result byte (`i8042_wait_read`).
    OutputBufferFull {
        /// The command whose result was awaited.
        cmd: Cmd,
    },
    /// `I8042_CTR_AUXDIS` to follow an AUX enable/disable (`i8042_toggle_aux`).
    AuxToggle,
    /// The loopback byte of the AUX IRQ test to arrive (`i8042_check_aux`, 250 ms).
    AuxIrqTest,
    /// A device's ACK to a byte (`ps2_do_sendbyte`).
    Ack {
        /// The byte sent.
        byte: u8,
    },
    /// A device's response bytes (`__ps2_command`).
    Response {
        /// The command.
        cmd: Cmd,
    },
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// More parameter or result bytes than the buffer holds.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// A MUX port number at or above `I8042_NUM_MUX_PORTS`.
    MuxPort(u8),
    /// A command whose result count exceeds the PS/2 command buffer
    /// (`__ps2_command`: `WARN_ON(receive > sizeof(cmdbuf))`).
    TooManyResults(usize),
}

/// What this driver does not do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// The port was disabled by configuration (`i8042.nokbd` / `i8042.noaux`).
    PortDisabled,
    /// NCD terminal keyboards need a non-translating controller
    /// (`atkbd_probe`: "NCD terminal keyboards are only supported ...").
    NcdTranslated,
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
    /// Map a `wait_bit` failure: all ones is the controller gone, a timeout
    /// names what was polled.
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
    /// Is this a timeout or a vanished controller (Linux's `-1` from
    /// `i8042_command`)?
    #[inline]
    #[must_use]
    pub const fn is_controller_failure(&self) -> bool {
        matches!(self, Error::Timeout { .. } | Error::ControllerGone)
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Error::ControllerGone => {
                f.write_str("controller not responding (status reads all ones)")
            }
            Error::NoController => {
                f.write_str("no controller found (flush never emptied the buffer)")
            }
            Error::AuxLoop => {
                f.write_str("AUX loopback refused or answered on the wrong interface")
            }
            Error::Nak => f.write_str("device NAKed every attempt"),
            Error::DeviceError => f.write_str("device reported an error (0xfc)"),
            Error::UnexpectedReply { byte } => write!(f, "unexpected reply {byte:#04x}"),
            Error::ShortResponse { missing } => write!(f, "response {missing} byte(s) short"),
            Error::NoDevice { got } => {
                write!(f, "no such device (got {:#04x} {:#04x})", got[0], got[1])
            }
            Error::UnstableCtr => f.write_str("unable to get a stable CTR read"),
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl core::error::Error for Error {}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Wait::InputBufferEmpty => f.write_str("IBF to clear"),
            Wait::OutputBufferFull { cmd } => write!(f, "OBF after command {:#04x}", cmd.opcode()),
            Wait::AuxToggle => f.write_str("CTR.AUXDIS to follow the AUX enable/disable"),
            Wait::AuxIrqTest => f.write_str("the AUX loopback byte to arrive"),
            Wait::Ack { byte } => write!(f, "an ACK for {byte:#04x}"),
            Wait::Response { cmd } => write!(f, "the response to {:#04x}", cmd.opcode()),
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::BufferTooSmall { need, have } => {
                write!(f, "buffer too small: need {need} bytes, have {have}")
            }
            Invalid::MuxPort(p) => write!(f, "MUX port {p} out of range"),
            Invalid::TooManyResults(n) => write!(f, "{n} result bytes exceed the command buffer"),
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::PortDisabled => f.write_str("port disabled by configuration"),
            Unsupported::NcdTranslated => {
                f.write_str("NCD terminal keyboard on a translating controller")
            }
        }
    }
}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;
