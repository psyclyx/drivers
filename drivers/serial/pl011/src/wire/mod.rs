//! Pure encodings: the baud-rate divisor (`pl011_set_termios`), the
//! line-control word, the receive data word. Usable without the driver.

pub mod baud;
pub mod line;

pub use baud::{Divisor, actual_baud, max_baud, quot_for};
pub use line::{DataBits, LineControl, Parity, StopBits};
