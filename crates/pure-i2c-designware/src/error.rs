//! Everything that can go wrong, as data.
//!
//! Linux turns a DesignWare transfer's outcome into an errno in
//! `__i2c_dw_xfer_one_part` and `i2c_dw_handle_tx_abort`; here each
//! outcome is a variant carrying what the hardware said, and
//! [`pure_i2c::BusError::kind`] gives the errno class a client driver sees.

use core::fmt;

use pure_hw::Timeout;
use pure_i2c::{BusError, ErrorKind};

use crate::abort::AbortSource;

/// A failed control-path step or transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// A register read all ones: the controller has left the bus.
    ControllerGone,
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The controller or this driver cannot do it.
    Unsupported(Unsupported),
    /// The controller aborted the transfer (`TX_ABRT`); the decoded
    /// `IC_TX_ABRT_SOURCE` says why (`i2c_dw_handle_tx_abort`).
    Abort(AbortSource),
    /// `STOP_DET` while a read or write was still in progress ("spurious
    /// STOP detected", `-EIO`).
    SpuriousStop,
    /// The transfer ended with messages not fully queued or drained
    /// ("transfer terminated early - interrupt latency too high?", `-EIO`).
    Incomplete,
    /// An `I2C_M_RECV_LEN` block length that does not fit the caller's
    /// read buffer (`len` bytes needed). The bus transaction was finished
    /// the way Linux finishes an invalid length (one more byte, STOP).
    BlockOverflow {
        /// Bytes the block needed (count byte, data, PEC).
        len: usize,
    },
    /// SDA is stuck low and the controller's SDA-stuck recovery did not
    /// release it (`IC_STATUS.SDA_STUCK_NOT_RECOVERED`). The caller's
    /// GPIO recovery (`i2c_generic_scl_recovery`) is the next step.
    BusStuck,
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `IC_STATUS.ACTIVITY` to clear before a transfer
    /// (`i2c_dw_wait_bus_not_busy`).
    BusIdle,
    /// The transfer to complete (`adapter.timeout`, `i2c_dw_wait_transfer`).
    Transfer,
    /// `IC_STATUS.MASTER_ACTIVITY` to clear after `STOP_DET`
    /// (`i2c_dw_is_controller_active`).
    ControllerIdle,
    /// `IC_ENABLE.ABORT` to self-clear (`__i2c_dw_disable`).
    Abort,
    /// `IC_ENABLE_STATUS.IC_EN` to clear (`__i2c_dw_disable`'s loop).
    Disable,
    /// `IC_ENABLE.SDA_STUCK_RECOVERY_ENABLE` to self-clear.
    SdaRecovery,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A bus speed other than 100 kHz, 400 kHz, 1 MHz or 3.4 MHz
    /// (`i2c_dw_validate_speed`).
    BusSpeed(u32),
    /// A zero-length message (`I2C_AQ_NO_ZERO_LEN`).
    ZeroLength {
        /// Index of the message.
        index: usize,
    },
    /// A message to another address than its predecessor in the same
    /// transaction ("invalid target address", `i2c_dw_msg_is_valid`).
    AddressChange {
        /// Index of the message.
        index: usize,
    },
    /// Two consecutive messages in the same direction on a controller that
    /// cannot hold the bus with an empty FIFO ("cannot emit RESTART").
    NoRestart {
        /// Index of the second message.
        index: usize,
    },
    /// A buffer is too short for its purpose (an `I2C_M_RECV_LEN` read
    /// without room for the count byte and PEC).
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
}

/// What the controller or this driver does not do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// `IC_COMP_TYPE` is not `DW_IC_COMP_TYPE_VALUE` in any access mode
    /// ("Unknown Synopsys component type", `-ENODEV`).
    ComponentType(u32),
    /// `IC_COMP_TYPE` reads byte-swapped: the registers need
    /// `dw_reg_read_swab`. Wrap the region in [`crate::access::Swab`] and
    /// attach again.
    ByteSwapped,
    /// `IC_COMP_TYPE` reads `0x0140`: the registers are 16 bits wide
    /// (`dw_reg_read_word`). Wrap the region in [`crate::access::Word16`]
    /// and attach again.
    WordAccess,
    /// `MODEL_AMD_NAVI_GPU`: Linux drives these through
    /// `amd_i2c_dw_xfer_quirk`, which this driver does not implement.
    AmdNaviTransfer,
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

impl BusError for Error {
    fn kind(&self) -> ErrorKind {
        match self {
            Error::Timeout { .. } => ErrorKind::Timeout,
            Error::ControllerGone => ErrorKind::Gone,
            Error::Invalid(_) => ErrorKind::Invalid,
            Error::Unsupported(_) => ErrorKind::Unsupported,
            Error::Abort(src) => src.kind(),
            Error::SpuriousStop | Error::Incomplete => ErrorKind::Io,
            Error::BlockOverflow { .. } => ErrorKind::Overflow,
            Error::BusStuck => ErrorKind::Busy,
        }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Error::ControllerGone => {
                f.write_str("controller not responding (register reads all ones)")
            }
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
            Error::Abort(src) => write!(f, "transfer aborted: {src}"),
            Error::SpuriousStop => f.write_str("spurious STOP detected"),
            Error::Incomplete => {
                f.write_str("transfer terminated early - interrupt latency too high?")
            }
            Error::BlockOverflow { len } => {
                write!(f, "block of {len} bytes does not fit the read buffer")
            }
            Error::BusStuck => f.write_str("SDA stuck low, controller recovery failed"),
        }
    }
}

impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Wait::BusIdle => "the bus to go idle",
            Wait::Transfer => "the transfer to complete",
            Wait::ControllerIdle => "the controller to go idle after STOP",
            Wait::Abort => "IC_ENABLE.ABORT to clear",
            Wait::Disable => "the controller to disable",
            Wait::SdaRecovery => "SDA stuck recovery to finish",
        })
    }
}

impl fmt::Display for Invalid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Invalid::BusSpeed(hz) => write!(
                f,
                "{hz} Hz is unsupported, only 100kHz, 400kHz, 1MHz and 3.4MHz are supported"
            ),
            Invalid::ZeroLength { index } => write!(f, "message {index} has zero length"),
            Invalid::AddressChange { index } => {
                write!(f, "message {index}: invalid target address")
            }
            Invalid::NoRestart { index } => write!(f, "message {index}: cannot emit RESTART"),
            Invalid::BufferTooSmall { need, have } => {
                write!(f, "buffer too small ({have} bytes, need {need})")
            }
        }
    }
}

impl fmt::Display for Unsupported {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Unsupported::ComponentType(t) => {
                write!(f, "Unknown Synopsys component type: {t:#010x}")
            }
            Unsupported::ByteSwapped => {
                f.write_str("registers are byte-swapped (use access::Swab)")
            }
            Unsupported::WordAccess => f.write_str("registers are 16-bit (use access::Word16)"),
            Unsupported::AmdNaviTransfer => f.write_str("AMD NAVI GPU transfer quirk"),
        }
    }
}

impl core::error::Error for Error {}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;
