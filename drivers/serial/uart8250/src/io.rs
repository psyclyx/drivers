//! The data path: synchronous, never waits, no formatting.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::lsr`] | `serial_lsr_in()` (preserves the error bits across status polls) |
//! | [`Controller::tx_ready`], [`tx_empty`](Controller::tx_empty) | `UART_LSR_THRE`, `uart_lsr_tx_empty()` |
//! | [`Controller::write_byte`], [`write_fifo`](Controller::write_fifo) | the `serial_out(up, UART_TX, c)` loop of `serial8250_tx_chars()`, `tx_loadsz` deep |
//! | [`Controller::rx_ready`], [`read_byte`](Controller::read_byte) | `serial8250_read_char()` |
//! | [`IrqHandle::take_irq`], [`Controller::on_irq`] | `serial8250_default_handle_irq()`: the `IIR` and `LSR` reads, then `serial8250_handle_irq_locked()`'s decisions |
//! | [`Controller::modem_status`] | `serial8250_modem_status()` |

use hw::Mmio;

use crate::ctrl::Controller;
use crate::quirks::Caps;
use crate::regs::{
    Ier, Iir, Lsr, Msr, Regs, UART_IIR, UART_LSR, UART_MSR, UART_RX, UART_SCR, UART_TX,
};
use crate::wire::{IrqEvent, IrqSource, ModemStatus, RxStatus};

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
        if self.detected.bugs.contains(crate::quirks::Bugs::TXRACE) {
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
        let n = data.len().min(usize::from(self.detected.tx_loadsz));
        let hidden = self.detected.caps.contains(Caps::HFIFO);
        let mini = self.detected.caps.contains(Caps::MINI);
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

    /// [`lsr`](Self::lsr), or `None` for an `LSR` of all ones: no UART
    /// answers (`serial8250_do_startup()`'s "LSR safety check"), so there
    /// is nothing to receive and no error bits to keep.
    #[inline]
    fn lsr_present(&mut self) -> Option<Lsr> {
        let raw = self.regs.read(UART_LSR);
        if raw == u8::MAX {
            return None;
        }
        let lsr = self.lsr_saved | raw;
        self.lsr_saved = lsr & Lsr::BRK_ERROR_BITS;
        Some(Lsr(lsr))
    }

    /// Is a byte (or a break) waiting (`LSR.DR | LSR.BI`)? Never on a port
    /// whose `LSR` reads all ones.
    #[inline]
    pub fn rx_ready(&mut self) -> bool {
        self.lsr_present()
            .is_some_and(|lsr| lsr.0 & (Lsr::DR.mask() | Lsr::BI.mask()) != 0)
    }

    /// `serial8250_read_char()`: the next received byte with its line
    /// status, or `None` when nothing is waiting. A break without `DR`
    /// (the Intel 8257x Serial-over-LAN case) yields a zero byte flagged
    /// `Break` without touching `RX`. `None` when `LSR` reads all ones: a
    /// departed port would otherwise "receive" `0xff` with every error
    /// flag forever, and a drain loop over it would never end.
    #[inline]
    pub fn read_byte(&mut self) -> Option<(u8, RxStatus)> {
        let lsr = self.lsr_present()?;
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

    /// A handle for the interrupt context: the register view and nothing
    /// else, so an IRQ handler can [`take_irq`](IrqHandle::take_irq)
    /// without the controller. Needs `M: Clone` (a port window or a
    /// mapped BAR pointer is).
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
        }
    }

    /// [`IrqHandle::take_irq`] on the controller itself, for an owner
    /// that runs its interrupt handler with the controller in hand.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        take_irq(&self.regs)
    }

    /// Apply what [`take_irq`](Self::take_irq) read
    /// (`serial8250_handle_irq_locked()`): keep the `LSR` error bits for
    /// the next [`read_byte`](Self::read_byte), recover a FIFO error with
    /// no data (`serial8250_clear_and_reinit_fifos()`), and say which
    /// services the owner runs: drain [`read_byte`](Self::read_byte) when
    /// `rx`, refill [`write_fifo`](Self::write_fifo) when `tx` (`THRE` with
    /// `IER.THRI` on), read [`modem_status`](Self::modem_status) when
    /// `modem`.
    #[inline]
    pub fn on_irq(&mut self, irq: Irq) -> Work {
        if !irq.event.is_pending() {
            return Work::NONE;
        }
        let lsr = irq.lsr;
        self.lsr_saved |= lsr.0 & Lsr::BRK_ERROR_BITS;
        if !lsr.is_set(Lsr::DR) && lsr.is_set(Lsr::FIFOE) {
            self.clear_and_reinit_fifos();
        }
        Work {
            rx: lsr.0 & (Lsr::DR.mask() | Lsr::BI.mask()) != 0,
            tx: lsr.is_set(Lsr::THRE) && self.ier().is_set(Ier::THRI),
            modem: irq.event == IrqEvent::Pending(IrqSource::ModemStatus),
        }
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

/// What one interrupt reported: `IIR` decoded and, when something was
/// pending, the `LSR` read that goes with it (which acknowledges a
/// line-status interrupt). Plain data, built without a `Hal`: nothing in
/// the interrupt path can log or wait.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// The `IIR` decode.
    pub event: IrqEvent,
    /// `LSR` (zero when nothing was pending, so it was not read).
    pub lsr: Lsr,
}

/// Which services an interrupt asks the owner to run
/// ([`Controller::on_irq`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Work {
    /// Received bytes (or a break) wait.
    pub rx: bool,
    /// The transmitter wants more bytes.
    pub tx: bool,
    /// `MSR` changed.
    pub modem: bool,
}

impl Work {
    /// Nothing to do.
    pub const NONE: Self = Self {
        rx: false,
        tx: false,
        modem: false,
    };
}

/// The interrupt-context view of a port: its registers only
/// ([`Controller::irq_handle`]).
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: Regs<M>,
}

impl<M: Mmio> IrqHandle<M> {
    /// Read `IIR` and, if an interrupt is pending, `LSR`
    /// (`serial8250_default_handle_irq()` up to `serial_lsr_in()`). The
    /// owner hands the result to [`Controller::on_irq`].
    #[inline]
    pub fn take_irq(&self) -> Irq {
        take_irq(&self.regs)
    }
}

#[inline]
fn take_irq<M: Mmio>(regs: &Regs<M>) -> Irq {
    let event = IrqEvent::decode(Iir(regs.read(UART_IIR)));
    let lsr = if event.is_pending() {
        Lsr(regs.read(UART_LSR))
    } else {
        Lsr(0)
    };
    Irq { event, lsr }
}
