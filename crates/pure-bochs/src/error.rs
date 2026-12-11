//! Everything that can go wrong, as data.
//!
//! The DISPI interface has no handshake to wait on (every register write
//! takes effect at once), so there is no `Timeout` variant and no
//! `Timeouts` struct.

use core::fmt;

use pure_fb::Fourcc;

use crate::mode::ModeStatus;

/// A failed operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The `ID` register read all ones: nothing answers on the bus.
    ControllerGone,
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The device or request is outside what this driver implements.
    Unsupported(Unsupported),
}

/// Rejected arguments.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A mode operation before [`probe`](crate::Controller::probe).
    NotProbed,
    /// A scanout operation before [`set_mode`](crate::Controller::set_mode).
    NoMode,
    /// The mode does not pass `bochs_mode_config_mode_valid`.
    Mode {
        /// Width asked for.
        width: u32,
        /// Height asked for.
        height: u32,
        /// Why not.
        status: ModeStatus,
    },
    /// `bochs_hw_setbase` arguments the 16-bit registers cannot express.
    Pan {
        /// Stride in bytes.
        stride: u32,
        /// VRAM byte address of the scanout.
        addr: u64,
    },
    /// The scanout would run past the end of VRAM.
    OutOfVram {
        /// Last byte needed.
        end: u64,
        /// VRAM size.
        fb_size: u64,
    },
}

/// What this driver does not implement or the device does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// `ID & 0xfff0 != VBE_DISPI_ID0` ("ID mismatch", `-ENODEV`).
    IdMismatch(u16),
    /// BAR0 is not a memory BAR or is empty (`bochs_hw_init`'s `-ENODEV`).
    NoFramebuffer,
    /// A scanout format other than `XRGB8888`/`BGRX8888`
    /// (`bochs_primary_plane_formats[]`).
    Format(Fourcc),
    /// `BGRX8888` needs the QEMU byte-order register, which this device
    /// (revision < 2, or the I/O-port interface) lacks.
    ByteOrder,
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

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::ControllerGone => f.write_str("no DISPI device answers (ID reads all ones)"),
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl fmt::Display for Invalid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Invalid::NotProbed => f.write_str("device not probed"),
            Invalid::NoMode => f.write_str("no mode set"),
            Invalid::Mode {
                width,
                height,
                status,
            } => write!(f, "mode {width}x{height}: {status:?}"),
            Invalid::Pan { stride, addr } => {
                write!(
                    f,
                    "scanout at {addr:#x} with stride {stride} not expressible"
                )
            }
            Invalid::OutOfVram { end, fb_size } => {
                write!(f, "scanout ends at {end:#x}, VRAM is {fb_size:#x}")
            }
        }
    }
}

impl fmt::Display for Unsupported {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Unsupported::IdMismatch(id) => write!(f, "DISPI ID {id:#06x} is not 0xb0cX"),
            Unsupported::NoFramebuffer => f.write_str("BAR0 is not a framebuffer"),
            Unsupported::Format(c) => write!(f, "scanout format {c}"),
            Unsupported::ByteOrder => f.write_str("no QEMU byte-order register"),
        }
    }
}

impl core::error::Error for Error {}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;
