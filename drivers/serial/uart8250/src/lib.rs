//! # halos-uart8250
//!
//! A pure, verified, `no_std` driver for the 8250/16450/16550/16750 family
//! of UARTs: the hardware knowledge of Linux
//! `drivers/tty/serial/8250/8250_port.c` (port detection, FIFO handling,
//! baud programming, modem control, the quirk bits) without the kernel:
//! no tty layer, no `uart_port`, no interrupt plumbing, no runtime PM.
//! Every register sequence and every number is Linux's and is cited where
//! it is used.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the eight registers with `serial_reg.h` names (and the `hw::regs!` maps [`regs::map::UART8250`], `UART8250_SHIFT2` and `UART8250_MEM32` for tracers, picked by [`regs::map::for_port`]), `bitfield!` types for `IER IIR FCR LCR MCR LSR MSR EFR`, the `regshift`/access-width view [`regs::Regs`] |
//! | [`wire`] | pure codecs: divisor math, `LCR` from line settings, `IIR` decode, `LSR`/`MSR` decode; usable alone |
//! | [`quirks`] | `uart_config[]` as [`quirks::PortType`] + [`quirks::PortConfig`], the `UART_CAP_*`/`UART_BUG_*`/`UPF_*` flag sets |
//! | [`ctrl`] | [`Config`]/[`Timeouts`] (what the caller configures), [`Detected`] (what probing found), [`Controller`]: `autoconfig`, `startup`, `configure`, `shutdown`, modem control, the bounded transmitter wait |
//! | [`io`] | the sync data path on the same `Controller`: `write_fifo`, `read_byte`, `modem_status`; the interrupt path: [`IrqHandle::take_irq`] → [`Irq`] → [`Controller::on_irq`] → [`Work`] |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements one trait: [`Mmio`](hw::Mmio) over the
//! port's register window. For the PC's COM ports that is a
//! `hw::PortWindow` over the caller's port I/O (byte offset `n` is
//! port `base + n`); for an 8250 in a PCI BAR or an SoC block it is a
//! memory window, with [`Config::regshift`] and [`Config::width`] saying
//! how the eight registers are spread. The driver never knows which.
//!
//! There is exactly one mutable value: a [`Controller<M>`] per port. It
//! owns the shadows of the chip's write-only and banked registers
//! (`LCR`, `MCR`, `IER`, `FCR`: a hardware fact, not a Linux one), the [`Detected`] value, and
//! the saved `LSR`/`MSR` flags. Whoever owns it drives both directions;
//! an interrupt handler and a writer share it under the caller's lock,
//! which the `&mut self` on every status-changing method makes a
//! compile-time fact. The interrupt context needs only an [`IrqHandle`]
//! (`Controller::irq_handle`, a clone of the register view): its
//! [`take_irq`](IrqHandle::take_irq) reads `IIR` and `LSR` with no `Hal`, so
//! it cannot log or wait, and the owner applies the [`Irq`] with
//! [`Controller::on_irq`]. No DMA, so no `DmaBuffer` and no fences.
//!
//! ## Waiting
//!
//! Data-path methods never wait. The one bounded wait,
//! [`Controller::wait_for_xmitr`] (`serial8250_wait_for_xmitr()`), is an
//! `async fn` that yields only through [`Sleep::sleep`](hw::Sleep::sleep)
//! with its bound in [`Timeouts`]; `autoconfig` is `async` for the 20 ms
//! `size_fifo()` settle on the full probe. Everything else in the control
//! path is a plain function: programming an 8250 is register writes with
//! no handshake to wait for. Every wait is labelled ([`Wait`]) and reports
//! itself to an observing `Diag::event`; the driver does not log timeouts.
//!
//! ## Lifecycle
//!
//! [`State`] (`New` → `Probed` → `Running` → `Shutdown`) is the same table for
//! machines (`hw::staged!`); every transition is an `Event::Entered`.
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (caches the configuration; touches nothing) | `serial8250_register_8250_port()` |
//! | handoff | none (firmware leaves the port programmed; `startup` clears it) | |
//! | reset | [`Controller::autoconfig`] (detects the type, then `serial8250_clear_fifos()` + `IER = 0`) | `autoconfig()` |
//! | configure | [`Controller::configure`] (divisor, `LCR`, `FCR`, `EFR`, `MCR.AFE`) | `serial8250_do_set_termios()` |
//! | start | [`Controller::startup`] (returns [`Detected`]) (clear FIFOs and interrupts, the THRE and TXEN tests, `LCR = WLEN8`, `MCR`) | `serial8250_do_startup()` |
//! | stop | [`Controller::shutdown`] (`IER = 0`, drop `OUT2`, clear break, clear FIFOs) | `serial8250_do_shutdown()` |
//! | recover | the `UART_BUG_THRE`/`UART_BUG_TXEN` observations in [`Detected::bugs`] (returned by `startup`, never folded into the configuration); `on_irq` clears and reinits the FIFOs on `FIFOE` without `DR` | `serial8250_THRE_test()`, `serial8250_iir_txen_test()`, `serial8250_handle_irq_locked()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! cfg  = Config::pc_com()                         // 1.8432 MHz, regshift 0, byte access, autoconfig, STD_COMX_FLAGS
//!     // or Config::for_pci(PciKey::read_from(&pci))?  // serial_pci_tbl's class rows (pbn_default): QEMU pci-serial, 16550-class functions
//! uart = Controller::new(PortWindow::new(ports, 0x2f8), cfg)?
//! found = uart.autoconfig(hal).await?             // Detected { port_type: Port16550A, caps, fifo_size, tx_loadsz, .. } on QEMU
//! found = uart.startup(hal).await?                // serial8250_do_startup minus the IRQ request; found.bugs: THRE/TXEN
//! uart.configure(LineSettings::EIGHT_N1, 115_200, false)?   // serial8250_do_set_termios
//! uart.set_mctrl(Mctrl { dtr: true, rts: true, ..Mctrl::NONE })
//!
//! transmit: while let n = uart.write_fifo(&buf[sent..]) { sent += n; if n == 0 { spin or wait_for_xmitr } }
//! receive:  while let Some((byte, status)) = uart.read_byte() { .. }
//! irq:      let w = uart.on_irq(handle.take_irq());   // handle = uart.irq_handle(), in the IRQ context
//!           if w.rx { drain read_byte } if w.tx { write_fifo } if w.modem { modem_status() }
//! stop:     uart.shutdown(hal)
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "uart8250";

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

pub use ctrl::{Config, Controller, Detected, State, Timeouts};
pub use error::{Error, Invalid, Result, Unsupported, Wait};
pub use io::{Irq, IrqHandle, Work};
pub use quirks::{Bugs, Caps, PortConfig, PortFlags, PortType};
pub use regs::{AccessWidth, Regs};
pub use wire::{
    DataBits, Divisor, IrqEvent, IrqSource, LineSettings, Mctrl, ModemStatus, Parity, RxFlag,
    RxStatus, StopBits,
};
