//! Everything that can go wrong, as data.
//!
//! A firmware framebuffer has no registers: nothing to time out on and
//! nothing that can vanish from the bus, so there is no `Timeout` and no
//! `ControllerGone`. Every error is a description the drivers refuse.

use core::fmt;

/// A refused framebuffer description.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A field is out of range.
    Invalid(Invalid),
    /// The description is valid but not something this driver binds.
    Unsupported(Unsupported),
}

/// Out-of-range fields (`drm_sysfb_get_validated_*`, `simpledrm_device_create`,
/// `sysfb_create_simplefb`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// Width zero or above `U16_MAX`.
    Width(u64),
    /// Height zero or above `U16_MAX`.
    Height(u64),
    /// Stride zero, above `INT_MAX`, above `size / height`, or shorter than
    /// a line of pixels.
    Stride {
        /// The stride.
        stride: u64,
        /// The largest the memory allows.
        max: u64,
    },
    /// No framebuffer base address ("inaccessible VRAM base").
    NoBase,
    /// No framebuffer memory (size 0).
    NoMemory,
    /// `height * stride` is larger than the memory ("VRAM smaller than
    /// advertised", "framebuffer size ... exceeds memory range").
    VramTooSmall {
        /// Bytes the mode needs.
        need: u64,
        /// Bytes there are.
        have: u64,
    },
    /// The page-aligned framebuffer end overflows the address space.
    TooLarge,
}

/// Descriptions the drivers do not bind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// `screen_info` describes neither a VESA nor an EFI linear
    /// framebuffer (text mode, nothing, a platform-specific type).
    VideoType(u8),
    /// A palette (`lfb_depth <= 8`): neither `efidrm` nor `simplefb` binds
    /// one.
    Indexed,
    /// A direct-colour layout `efidrm` has no format for.
    Layout,
    /// A `simple-framebuffer` `format` string not in `SIMPLEFB_FORMATS`.
    FormatName,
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
            Error::Invalid(i) => write!(f, "invalid framebuffer: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported framebuffer: {u}"),
        }
    }
}

impl fmt::Display for Invalid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Invalid::Width(w) => write!(f, "width {w} not in 1..=65535"),
            Invalid::Height(h) => write!(f, "height {h} not in 1..=65535"),
            Invalid::Stride { stride, max } => write!(f, "stride {stride} not in line..={max}"),
            Invalid::NoBase => f.write_str("no base address"),
            Invalid::NoMemory => f.write_str("no memory"),
            Invalid::VramTooSmall { need, have } => {
                write!(f, "needs {need} bytes, memory has {have}")
            }
            Invalid::TooLarge => f.write_str("page-aligned size overflows"),
        }
    }
}

impl fmt::Display for Unsupported {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Unsupported::VideoType(t) => write!(f, "video type {t:#04x} has no linear framebuffer"),
            Unsupported::Indexed => f.write_str("indexed colour"),
            Unsupported::Layout => f.write_str("pixel layout has no DRM format"),
            Unsupported::FormatName => f.write_str("unknown simple-framebuffer format"),
        }
    }
}

impl core::error::Error for Error {}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;
