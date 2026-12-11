//! Everything that can go wrong, as data.

use core::fmt;

use crate::format::Format;

/// A rejected request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The caller passed something the operation cannot use.
    Invalid(Invalid),
    /// The operation is outside what this crate implements.
    Unsupported(Unsupported),
}

/// Arguments that were rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A width or height of zero (`drm_sysfb_get_validated_int0`: "of 0
    /// not allowed").
    ZeroSize,
    /// The stride is shorter than one line of pixels
    /// (`drm_format_info_min_pitch`).
    Pitch {
        /// Bytes a line needs.
        need: u64,
        /// The stride given.
        have: u32,
    },
    /// `height * stride` does not fit the address space
    /// (`check_mul_overflow` in `simpledrm_device_create`).
    TooLarge,
    /// The pixel buffer is shorter than `height * stride`.
    BufferTooSmall {
        /// Bytes needed.
        need: u64,
        /// Bytes given.
        have: usize,
    },
    /// A 1-bit image's data is shorter than `height * ceil(width / 8)`.
    ImageTooShort {
        /// Bytes needed.
        need: u64,
        /// Bytes given.
        have: usize,
    },
}

/// What this crate does not do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// Linux has no conversion between these formats
    /// (`drm_fb_blit()` returns `-EINVAL`).
    Conversion {
        /// Source format.
        from: Format,
        /// Destination format.
        to: Format,
    },
    /// The byte swap of `drm_fb_swab()` needs 2- or 4-byte pixels.
    Swab(Format),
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
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl fmt::Display for Invalid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Invalid::ZeroSize => f.write_str("width or height of 0"),
            Invalid::Pitch { need, have } => {
                write!(f, "stride {have} shorter than a line ({need} bytes)")
            }
            Invalid::TooLarge => f.write_str("height * stride overflows"),
            Invalid::BufferTooSmall { need, have } => {
                write!(f, "pixel buffer of {have} bytes, need {need}")
            }
            Invalid::ImageTooShort { need, have } => {
                write!(f, "1-bit image of {have} bytes, need {need}")
            }
        }
    }
}

impl fmt::Display for Unsupported {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Unsupported::Conversion { from, to } => {
                write!(f, "no conversion from {} to {}", from.fourcc(), to.fourcc())
            }
            Unsupported::Swab(fmt) => write!(f, "cannot byte-swap {}", fmt.fourcc()),
        }
    }
}

impl core::error::Error for Error {}
