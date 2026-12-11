//! On-the-wire data of HID over I2C: the HID descriptor, commands and the
//! register writes that carry them, input-report framing, and a small
//! report-descriptor reader. Pure encode/decode over bytes and usable
//! alone: a device model, a fuzzer or a tool reading a logic-analyser
//! capture decodes with the same code the driver uses.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`desc`] | [`HidDesc`] (`struct i2c_hid_desc`), its validation |
//! | [`cmd`] | [`Opcode`], [`ReportType`], [`PowerState`], [`Command`] (`i2c_hid_encode_command`), the request builders |
//! | [`input`] | input-report framing: [`input::classify`] (`i2c_hid_get_input`'s length rules) |
//! | [`rdesc`] | report-descriptor item tokenizer and per-report sizes (`i2c_hid_find_max_report`) |

pub mod cmd;
pub mod desc;
pub mod input;
pub mod rdesc;

pub use cmd::{Command, Opcode, PowerState, ReportType, Request};
pub use desc::{DescError, HID_MAX_DESCRIPTOR_SIZE, HidDesc};
pub use input::Frame;
pub use rdesc::{ReportSizes, ScanError};

/// `HID_MIN_BUFFER_SIZE` (`include/linux/hid.h`): the buffer Linux
/// allocates before the report descriptor is known, so every input read
/// at probe time (the reset acknowledgement) is at most this long.
pub const HID_MIN_BUFFER_SIZE: u32 = 64;
