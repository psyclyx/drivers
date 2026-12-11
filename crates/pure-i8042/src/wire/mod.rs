//! On-the-wire data: the command-word encoding the i8042 and PS/2 layers
//! share, the keyboard scancode tables, and the mouse packet formats.
//!
//! Everything here is pure encode/decode over bytes and usable without the
//! rest of the driver: a device model, a fuzzer or a tool reading a bus
//! trace can decode it with the same code the driver uses to build it.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`cmd`] | the 16-bit command word (`opcode` plus parameter and result counts in bits 8..16) used by `i8042_command` and `ps2_command`, with every `I8042_CMD_*`, `ATKBD_CMD_*` and `PSMOUSE_CMD_*` constant |
//! | [`set2`] | `atkbd_set2_keycode[]`, `atkbd_set3_keycode[]`, `atkbd_unxlate_table[]`, the scroll keys, the set-2 to set-1 translation a controller performs |
//! | [`mouse`] | the 3-byte PS/2 and 4-byte IntelliMouse / Explorer packet decoders |

pub mod cmd;
pub mod mouse;
pub mod set2;

pub use cmd::Cmd;
pub use mouse::{MouseEvent, MouseProtocol, decode_packet};
pub use set2::{ATKBD_KEYMAP_SIZE, ATKBD_SET2_KEYCODE, ATKBD_SET3_KEYCODE, ATKBD_UNXLATE_TABLE};
