//! # halos-pl011
//!
//! A pure, verified, `no_std` driver for the ARM PrimeCell PL011 UART and
//! its ST and SBSA relatives: the hardware knowledge of Linux
//! `drivers/tty/serial/amba-pl011.c` and `include/linux/amba/serial.h`
//! without the kernel: no `uart_port`, no tty layer, no DMA engine, no
//! console registration, no RS-485 timers.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the register map with Linux's `UART01x_*`/`UART011_*` names, every bit field, the ST register variants |
//! | [`wire`] | baud divisor arithmetic (`pl011_set_termios`), the line-control word, the received-data word; pure, usable alone |
//! | [`io`] | the data path: one byte in or out, FIFO flags, interrupt status and acknowledge (`pl011_tx_char`, `pl011_fifo_to_tty`, `pl011_int`) |
//! | [`quirks`] | `pl011_ids[]` and `struct vendor_data` for the ARM, ST, NVIDIA and SBSA variants |
//! | [`ctrl`] | `Config`/`Timeouts`, [`Port`]: hwinit, startup, line settings, interrupt enables, shutdown, the drain wait |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! One [`Port<M>`] per UART. The register handle is the state: `put`,
//! `get`, the flag reads and the interrupt acknowledge take `&self`, so a
//! console can live in a `static` and print from anywhere; the methods
//! that change the interrupt mask or the line settings take `&mut self`
//! (they are Linux's `uap->im` bookkeeping). Bytes never pass through a
//! buffer here: the caller's tty or console hands them in one at a time
//! and `put` says whether the FIFO took it.
//!
//! The interrupt context is an [`IrqHandle<M>`](ctrl::IrqHandle)
//! (`Port::irq_handle`, for `M: Clone`): the register handle and the
//! vendor's CTS workaround flag. Its `take_irq(&self)` reads `MIS`,
//! acknowledges and classifies, with no `hal` and no driver state, so it
//! runs beside a control path that holds `&mut Port`.
//!
//! ## Waiting
//!
//! Only [`Port::flush`] waits (for the transmitter to drain), bounded by
//! [`Timeouts::tx_drain`](ctrl::Timeouts::tx_drain); everything else is
//! synchronous and returns at once. The ST variants' "wait 10 PCLKs
//! between the two `LCRH` writes" is done the way Linux does it: ten
//! dummy register writes, no clock.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Port::new`] (reads `FR`; writes nothing) | `pl011_probe` / `pl011_setup_port` |
//! | handoff | — (a firmware console may be running; `startup` preserves `RTS`/`DTR` as Linux does) | `pl011_startup`'s `cr &= RTS \| DTR` |
//! | reset | [`shutdown`](ctrl::Port::shutdown) | `pl011_shutdown` → `pl011_disable_interrupts`, `pl011_disable_uart` |
//! | configure | [`hwinit`](ctrl::Port::hwinit), [`set_line`](ctrl::Port::set_line) | `pl011_hwinit`, `pl011_set_termios` |
//! | start | [`startup`](ctrl::Port::startup) | `pl011_startup` (`IFLS`, `CR`, `pl011_enable_interrupts`) |
//! | stop | [`shutdown`](ctrl::Port::shutdown) | `pl011_shutdown` |
//! | recover | [`take_irq`](ctrl::Port::take_irq) acknowledges and classifies; [`get`](ctrl::Port::get) carries the error flags | `pl011_int`, `pl011_fifo_to_tty` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! cfg  = Config::for_amba_checked(AmbaId::identify(&regs)?, uartclk)?   // PeriphID -> pl011_ids row, FIFO from the revision (Gone: id all ones)
//! port = Port::new(regs, cfg)?
//! port.startup()                                   // pl011_startup: hwinit, IFLS, CR, RX interrupts
//! port.set_line(115200, LineControl::N8_1, false)? // pl011_set_termios: FBRD, IBRD, LCRH, CR
//! tx:  while !port.put(b) { wfi() }                // or enable TXIM with start_tx and feed from the handler
//! irq: let ev = irq.take_irq();     // irq = port.irq_handle(), or port.take_irq() if ev.rx { while let Some(b) = port.get() { .. } }
//! console write: for b in s { while !port.put(b) {} }; port.flush(hal).await?
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "pl011";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod io;
pub mod quirks;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, IrqHandle, Mctrl, Port, Timeouts};
pub use error::{Error, Invalid, Result, Unsupported, Wait};
pub use hw::AmbaId;
pub use io::{IrqEvents, RxByte};
pub use quirks::{AmbaMatch, FifoDepth, RegMap, Vendor};
pub use regs::{Cr, Fr, Ifls, Irq, LcrH};
pub use wire::{DataBits, Divisor, LineControl, Parity, StopBits};
