//! On-the-wire data of HID over I2C: the HID descriptor, commands and the
//! register writes that carry them, and input-report framing. Pure
//! encode/decode over bytes and usable alone: a device model, a fuzzer or
//! a tool reading a logic-analyser capture decodes with the same code the
//! driver uses. What is HID rather than I2C (report types, class
//! requests, report descriptors and their sizes) is `halos-hid`'s.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`desc`] | [`HidDesc`] (`struct i2c_hid_desc`), its validation |
//! | [`cmd`] | [`Opcode`], [`PowerState`], [`Command`] (`i2c_hid_encode_command`), the request builders |
//! | [`input`] | input-report framing: [`input::classify`] (`i2c_hid_get_input`'s length rules), report lengths with the length field ([`input::buffer_size`]) |

pub mod cmd;
pub mod desc;
pub mod input;

pub use cmd::{Command, Opcode, PowerState, Request};
pub use desc::{DescError, HID_MAX_DESCRIPTOR_SIZE, HidDesc};
pub use input::Frame;
