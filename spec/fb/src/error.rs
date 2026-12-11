//! Everything that can go wrong, as data.
//!
//! `fb` has no registers and never waits, so its vocabulary has no `Wait`
//! block and nothing here returns `Error::Gone` or `Error::Timeout`: the
//! shared `hw::Error` shape keeps one classification ([`hw::error::Kind`])
//! across every crate a display driver reports through.

use crate::format::Format;

hw::errors! {
    /// Arguments that were rejected.
    pub enum Invalid {
        /// A width or height of zero (`drm_sysfb_get_validated_int0`: "of 0
        /// not allowed").
        ZeroSize => "width or height of 0",
        /// The stride is shorter than one line of pixels
        /// (`drm_format_info_min_pitch`): bytes a line needs, the stride
        /// given.
        Pitch { need: u64, have: u32 } => "stride {have} shorter than a line ({need} bytes)",
        /// `height * stride` does not fit the address space
        /// (`check_mul_overflow` in `simpledrm_device_create`).
        TooLarge => "height * stride overflows",
        /// The pixel buffer is shorter than `height * stride`.
        BufferTooSmall { need: u64, have: usize } => "pixel buffer of {have} bytes, need {need}",
        /// A 1-bit image's data is shorter than `height * ceil(width / 8)`.
        ImageTooShort { need: u64, have: usize } => "1-bit image of {have} bytes, need {need}",
    }
    /// What this crate does not do.
    pub enum Unsupported {
        /// Linux has no conversion between these formats
        /// (`drm_fb_blit()` returns `-EINVAL`).
        Conversion { from: Format, to: Format } => "no conversion from {from} to {to}",
        /// The byte swap of `drm_fb_swab()` needs 2- or 4-byte pixels.
        Swab(Format) => "cannot byte-swap {}",
    }
}
