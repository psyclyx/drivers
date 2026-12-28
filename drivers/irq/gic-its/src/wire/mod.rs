//! What goes through memory: commands and table layouts.
mod cmd;
mod table;
pub use cmd::{COMMAND_BYTES, Command};
pub use table::{Layout, PageSize, layout};
