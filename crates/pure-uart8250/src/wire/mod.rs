//! Pure codecs: everything the driver computes from or into register
//! bytes without touching a register. Usable alone (a tool decoding a
//! register dump, a model, a fuzzer).
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`divisor`] | baud ↔ divisor latch (`uart_get_divisor`, the SMSC magic multiplier, the Oxford 952 `UART_BUG_QUOT`), the producible baud range (`serial8250_get_baud_rate`), the rate a divisor yields |
//! | [`line`](mod@line) | data bits / stop bits / parity ↔ `LCR` (`serial8250_compute_lcr`) |
//! | [`irq`] | `IIR` → interrupt source (`serial8250_handle_irq`'s dispatch, `UART_IIR_FIFO_ENABLED` port codes) |
//! | [`status`] | `LSR` → received-byte classification (`serial8250_read_char`), `MSR` ↔ modem lines (`serial8250_MSR_to_TIOCM`, `serial8250_TIOCM_to_MCR`) |

pub mod divisor;
pub mod irq;
pub mod line;
pub mod status;

pub use divisor::{BaudRange, Divisor, baud_range, divisor_for, rate_of};
pub use irq::{FifoCode, IrqEvent, IrqSource};
pub use line::{DataBits, LineSettings, Parity, StopBits};
pub use status::{Mctrl, ModemStatus, RxFlag, RxStatus};
