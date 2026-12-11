//! The data path: synchronous, never waits, no formatting.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::lsr`] | `serial_lsr_in()` (preserves the error bits across status polls) |
//! | [`Controller::tx_ready`], [`tx_empty`](Controller::tx_empty) | `UART_LSR_THRE`, `uart_lsr_tx_empty()` |
//! | [`Controller::write_byte`], [`write_fifo`](Controller::write_fifo) | the `serial_out(up, UART_TX, c)` loop of `serial8250_tx_chars()`, `tx_loadsz` deep |
//! | [`Controller::rx_ready`], [`read_byte`](Controller::read_byte) | `serial8250_read_char()` |
//! | [`Controller::poll_irq`] | the `IIR` read of `serial8250_default_handle_irq()` |
//! | [`Controller::modem_status`] | `serial8250_modem_status()` |

use pure_hw::Mmio;

use crate::ctrl::Controller;
use crate::quirks::Caps;
use crate::regs::{Iir, Lsr, Msr, UART_IIR, UART_LSR, UART_MSR, UART_RX, UART_SCR, UART_TX};
use crate::wire::{IrqEvent, ModemStatus, RxStatus};

impl<M: Mmio> Controller<M> {
    /// `serial_lsr_in()`: read `LSR`, remembering the break/error bits a
    /// status poll would otherwise consume (`lsr_save_mask ==
    /// LSR_SAVE_FLAGS == UART_LSR_BRK_ERROR_BITS`) so the next
    /// [`read_byte`](Self::read_byte) still sees them.
    #[inline]
    pub fn lsr(&mut self) -> Lsr {
        let lsr = self.lsr_saved | self.regs.read(UART_LSR);
        self.lsr_saved = lsr & Lsr::BRK_ERROR_BITS;
        Lsr(lsr)
    }

    /// Is there room in the transmit holding register (`LSR.THRE`)?
    #[inline]
    pub fn tx_ready(&mut self) -> bool {
        self.lsr().is_set(Lsr::THRE)
    }

    /// Have both the holding and the shift register drained
    /// (`uart_lsr_tx_empty()`; `serial8250_tx_empty()`)?
    #[inline]
    pub fn tx_empty(&mut self) -> bool {
        self.lsr().tx_empty()
    }

    /// Write one byte into `THR` without checking `THRE`; the caller
    /// checked [`tx_ready`](Self::tx_ready) (or is filling a FIFO it knows
    /// has room).
    #[inline]
    pub fn write_byte(&self, byte: u8) {
        self.regs.write(UART_TX, byte);
        if self.bugs.contains(crate::quirks::Bugs::TXRACE) {
            // Aspeed VUART: a read cycle between back-to-back writes.
            self.regs.read(UART_SCR);
        }
    }

    /// `serial8250_tx_chars()`'s loop: if `THRE` is set, write up to
    /// `tx_loadsz` bytes from `data` (one on a FIFO-less port) and return
    /// how many were written. Zero when the holding register is full.
    ///
    /// The `UART_CAP_HFIFO` and `UART_CAP_MINI` ports stop early when
    /// `LSR` says the (hidden) FIFO is full, as Linux does.
    #[inline]
    pub fn write_fifo(&mut self, data: &[u8]) -> usize {
        if data.is_empty() || !self.tx_ready() {
            return 0;
        }
        let n = data.len().min(usize::from(self.tx_loadsz));
        let hidden = self.caps.contains(Caps::HFIFO);
        let mini = self.caps.contains(Caps::MINI);
        let mut written = 0;
        for &b in &data[..n] {
            self.write_byte(b);
            written += 1;
            if hidden && !Lsr(self.regs.read(UART_LSR)).tx_empty() {
                break;
            }
            if mini && !Lsr(self.regs.read(UART_LSR)).is_set(Lsr::THRE) {
                break;
            }
        }
        written
    }

    /// Is a byte (or a break) waiting (`LSR.DR | LSR.BI`)?
    #[inline]
    pub fn rx_ready(&mut self) -> bool {
        self.lsr().0 & (Lsr::DR.mask() | Lsr::BI.mask()) != 0
    }

    /// `serial8250_read_char()`: the next received byte with its line
    /// status, or `None` when nothing is waiting. A break without `DR`
    /// (the Intel 8257x Serial-over-LAN case) yields a zero byte flagged
    /// `Break` without touching `RX`.
    #[inline]
    pub fn read_byte(&mut self) -> Option<(u8, RxStatus)> {
        let lsr = self.lsr();
        if lsr.0 & (Lsr::DR.mask() | Lsr::BI.mask()) == 0 {
            return None;
        }
        let ch = if lsr.is_set(Lsr::DR) {
            self.regs.read(UART_RX)
        } else {
            0
        };
        // The saved error bits belong to this byte.
        self.lsr_saved = 0;
        Some((ch, RxStatus::from_lsr(lsr)))
    }

    /// Read `IIR` and say what the UART is reporting
    /// (`serial8250_default_handle_irq()`'s first step; the handling is the
    /// caller's loop over [`read_byte`](Self::read_byte),
    /// [`write_fifo`](Self::write_fifo) and [`modem_status`](Self::modem_status)).
    #[inline]
    pub fn poll_irq(&self) -> IrqEvent {
        IrqEvent::decode(Iir(self.regs.read(UART_IIR)))
    }

    /// The raw `IIR`.
    #[inline]
    pub fn iir(&self) -> Iir {
        Iir(self.regs.read(UART_IIR))
    }

    /// `serial8250_modem_status()`: read `MSR`, merging delta bits a
    /// previous read saved (`msr_saved_flags`).
    #[inline]
    pub fn modem_status(&mut self) -> ModemStatus {
        let msr = self.regs.read(UART_MSR) | self.msr_saved;
        self.msr_saved = 0;
        ModemStatus::from_msr(Msr(msr))
    }

    /// Read `MSR` for a status poll, saving its delta bits for the next
    /// [`modem_status`](Self::modem_status) (`wait_for_xmitr`'s
    /// `msr_saved_flags |= msr & MSR_SAVE_FLAGS`).
    #[inline]
    pub fn msr_peek(&mut self) -> Msr {
        let msr = self.regs.read(UART_MSR);
        self.msr_saved |= msr & Msr::ANY_DELTA;
        Msr(msr | self.msr_saved)
    }
}
