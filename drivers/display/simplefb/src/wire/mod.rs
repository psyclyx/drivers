//! Firmware descriptions of a framebuffer, as pure codecs usable alone:
//! `struct screen_info` ([`screen_info`]), the UEFI GOP mode
//! ([`gop`]), and the `simple-framebuffer` format names ([`formats`]).

pub mod formats;
pub mod gop;
pub mod screen_info;

pub use formats::{SIMPLEFB_FORMATS, SimplefbFormat};
pub use gop::{GopMode, GopPixelFormat, find_bits};
pub use screen_info::{PixelFormat, ScreenInfo};
