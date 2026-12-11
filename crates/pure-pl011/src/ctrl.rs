//! The control path: configuration from the peripheral id, hardware
//! initialisation, startup, line settings, interrupt enables, shutdown,
//! the drain wait, and the interrupt handler's classification.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Config::for_amba`] | `amba_lookup` over `pl011_ids[]`, `pl011_probe`'s `fifosize` |
//! | [`Port::new`] | `pl011_setup_port` (reads nothing it keeps but the flag register) |
//! | [`Port::hwinit`] | `pl011_hwinit` |
//! | [`Port::startup`] | `pl011_startup` (`pl011_hwinit`, `pl011_allocate_irq`'s `IMSC` write, `IFLS`, `CR`, `pl011_enable_interrupts`) |
//! | [`Port::set_line`] | `pl011_set_termios` |
//! | [`Port::break_ctl`] | `pl011_break_ctl` |
//! | [`Port::start_tx`] / [`Port::stop_tx`] / [`Port::stop_rx`] / [`Port::enable_ms`] | the `uart_ops` of the same names |
//! | [`Port::handle_irq`] | one pass of `pl011_int` |
//! | [`Port::shutdown`] | `pl011_shutdown` (`pl011_disable_interrupts`, `pl011_disable_uart`) |
//! | [`Port::flush`] | `pl011_console_write`'s wait for `fr_busy` to clear |

use core::time::Duration;

use pure_hw::wait::wait_bit;
use pure_hw::{AmbaId, Hal, Mmio};

use crate::error::{Error, Invalid, Result, Unsupported, Wait};
use crate::io::{self, RxByte};
use crate::quirks::{self, Vendor};
use crate::regs::{self, Cr, Fr, Irq, LcrH};
use crate::wire::baud::{Divisor, actual_baud, needs_ovsfact};
use crate::wire::line::LineControl;

/// Every bounded wait the control path performs. A bound `x` is polled
/// every `x_poll`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// The transmitter to drain in [`Port::flush`]. Linux's console write
    /// spins unbounded on `fr_busy` (`pl011_console_write`); the tty core's
    /// `uart_wait_until_sent` bounds it by the FIFO's worst-case drain time
    /// plus 20 ms. A 16-deep FIFO at 300 baud drains in 530 ms, so one
    /// second covers every rate a console uses.
    pub tx_drain: Duration,
    /// Poll interval for the above (`cpu_relax()`; 10 µs here).
    pub tx_drain_poll: Duration,
}

impl Timeouts {
    /// The Linux-derived values.
    pub const LINUX: Self = Self {
        tx_drain: Duration::from_secs(1),
        tx_drain_poll: Duration::from_micros(10),
    };
}

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// Caller-supplied configuration: the `pl011_ids` row and what the clock
/// tree and firmware say.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The peripheral id matched (zero for an SBSA UART, which has none).
    pub id: AmbaId,
    /// The vendor data.
    pub vendor: Vendor,
    /// `port->uartclk`: the reference clock in Hz (zero on SBSA).
    pub uartclk: u32,
    /// FIFO depth (`uap->fifosize`).
    pub fifosize: u16,
    /// `uap->fixed_baud`: the rate an SBSA UART runs at.
    pub fixed_baud: Option<u32>,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// The configuration for a peripheral id at `uartclk`, `None` if
    /// `uart-pl011` would not bind it (the ZTE row is reported through
    /// [`for_amba_checked`](Self::for_amba_checked)).
    #[must_use]
    pub fn for_amba(id: AmbaId, uartclk: u32) -> Option<Self> {
        quirks::vendor_for(id).map(|vendor| Self {
            id,
            vendor,
            uartclk,
            fifosize: vendor.fifosize.depth(id.revision()),
            fixed_baud: None,
            timeouts: Timeouts::LINUX,
        })
    }
    /// [`for_amba`](Self::for_amba) distinguishing "not a PL011" from the
    /// ZTE layout this driver does not implement.
    pub fn for_amba_checked(id: AmbaId, uartclk: u32) -> Result<Self> {
        if quirks::is_zte(id) {
            return Err(Unsupported::ZteLayout.into());
        }
        Self::for_amba(id, uartclk).ok_or(Unsupported::NotPl011.into())
    }
    /// [`for_amba`](Self::for_amba) with the id read from the cell's
    /// `PeriphID` registers; `None` also when the page is not a PrimeCell.
    pub fn for_regs<M: Mmio + ?Sized>(regs: &M, uartclk: u32) -> Option<Self> {
        Self::for_amba(AmbaId::read_from(regs)?, uartclk)
    }
    /// `sbsa_uart_probe`: the SBSA generic UART at `baud` (`None` for
    /// Linux's default 115200), `fifosize` from the firmware description
    /// (`None` for 32).
    #[must_use]
    pub fn sbsa(baud: Option<u32>, fifosize: Option<u16>) -> Self {
        Self {
            id: AmbaId(0),
            vendor: quirks::VENDOR_SBSA,
            uartclk: 0,
            fifosize: fifosize.unwrap_or(32),
            fixed_baud: Some(baud.unwrap_or(quirks::SBSA_DEFAULT_BAUD)),
            timeouts: Timeouts::LINUX,
        }
    }
}

/// What one pass of the interrupt handler found (`pl011_int`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IrqEvents {
    /// `RTIS | RXIS`: characters (or a receive timeout) are waiting;
    /// drain them with [`Port::get`].
    pub rx: bool,
    /// `TXIS`: the transmit FIFO fell below its trigger; refill with
    /// [`Port::put`] (up to `fifosize / 2` characters are guaranteed to fit).
    pub tx: bool,
    /// A modem status line changed (`DSRMIS | DCDMIS | CTSMIS | RIMIS`).
    pub modem: bool,
    /// The full masked status this pass acknowledged; empty means the
    /// interrupt was not this UART's (`IRQ_NONE`).
    pub status: Irq,
}

/// The modem-control outputs `pl011_set_mctrl` drives (`TIOCM_DTR`,
/// `TIOCM_RTS`, `TIOCM_OUT1`, `TIOCM_OUT2`, `TIOCM_LOOP`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Mctrl {
    /// Data terminal ready (`CR.DTR`).
    pub dtr: bool,
    /// Request to send (`CR.RTS`).
    pub rts: bool,
    /// `CR.OUT1`.
    pub out1: bool,
    /// `CR.OUT2`.
    pub out2: bool,
    /// Internal loopback (`CR.LBE`).
    pub loopback: bool,
}

/// A UART.
pub struct Port<M: Mmio> {
    regs: M,
    cfg: Config,
    /// `uap->im`: the interrupt mask the driver believes it programmed.
    im: Irq,
    /// `uap->old_status`: the modem inputs at the last check.
    old_status: u32,
    /// The combined divisor programmed, for `actual_baud`.
    quot: u32,
}

impl<M: Mmio> Port<M> {
    /// Attach: read `FR` to check the cell answers. Writes nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let fr: Fr = regs.read(regs::FR);
        if fr.is_all_ones() {
            return Err(Error::ControllerGone);
        }
        Ok(Self {
            regs,
            cfg,
            im: Irq(0),
            old_status: 0,
            quot: 0,
        })
    }

    /// The register handle.
    pub fn regs(&self) -> &M {
        &self.regs
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// FIFO depth.
    #[must_use]
    pub const fn fifosize(&self) -> u16 {
        self.cfg.fifosize
    }
    /// The interrupt mask the driver programmed (`uap->im`).
    #[must_use]
    pub const fn irq_mask(&self) -> Irq {
        self.im
    }
    /// The baud rate the programmed divisors produce (the fixed rate on
    /// SBSA; zero before [`set_line`](Self::set_line)).
    #[must_use]
    pub fn baud(&self) -> u32 {
        if let Some(b) = self.cfg.fixed_baud {
            return b;
        }
        let ovs = self.cfg.vendor.oversampling && self.regs.read(regs::CR).is_set(Cr::OVSFACT);
        actual_baud(self.cfg.uartclk, self.quot, ovs)
    }

    // --- data path -------------------------------------------------------

    /// One character out, if the FIFO has room ([`io::put`]).
    #[inline(always)]
    pub fn put(&self, byte: u8) -> bool {
        io::put(&self.regs, byte)
    }
    /// One character out without the `TXFF` check ([`io::put_unchecked`]).
    #[inline(always)]
    pub fn put_unchecked(&self, byte: u8) {
        io::put_unchecked(&self.regs, byte);
    }
    /// One character in, with its flags ([`io::get`]).
    #[inline(always)]
    pub fn get(&self) -> Option<RxByte> {
        io::get(&self.regs)
    }
    /// Is the transmit FIFO full?
    #[inline(always)]
    pub fn tx_full(&self) -> bool {
        io::tx_full(&self.regs)
    }
    /// Is the receive FIFO empty?
    #[inline(always)]
    pub fn rx_empty(&self) -> bool {
        io::rx_empty(&self.regs)
    }
    /// `pl011_tx_empty`: FIFO and shift register both empty.
    #[inline(always)]
    pub fn tx_empty(&self) -> bool {
        io::tx_empty(&self.regs, self.cfg.vendor.fr_busy)
    }
    /// The interrupts raised and enabled (`RIS & im`).
    #[inline(always)]
    pub fn pending(&self) -> Irq {
        io::pending(&self.regs, self.im)
    }
    /// Acknowledge `status` as `pl011_int` does.
    #[inline(always)]
    pub fn ack(&self, status: Irq) {
        io::ack(&self.regs, status);
    }
    /// The flag register.
    #[inline(always)]
    pub fn flags(&self) -> Fr {
        self.regs.read(regs::FR)
    }

    /// One pass of `pl011_int`: read `RIS & im`, apply the ST CTS
    /// workaround, acknowledge, classify. The caller drains the receive
    /// FIFO, refills the transmit FIFO and reads the modem lines as the
    /// flags say, then calls again until `status` is empty (Linux loops up
    /// to `AMBA_ISR_PASS_LIMIT` times).
    pub fn handle_irq(&mut self) -> IrqEvents {
        let status = self.pending();
        if status.is_empty() {
            return IrqEvents::default();
        }
        if self.cfg.vendor.cts_event_workaround {
            // check_apply_cts_event_workaround: "make sure that all bits are
            // unlocked", then two dummy reads for one UART clock of delay.
            self.regs.write(regs::ICR, Irq(0));
            let _ = self.regs.read(regs::ICR);
            let _ = self.regs.read(regs::ICR);
        }
        self.ack(status);
        IrqEvents {
            rx: !status.and(Irq::RX_ENABLE).is_empty(),
            tx: status.is_set(Irq::TX),
            modem: !status.and(Irq::MODEM).is_empty(),
            status,
        }
    }

    /// `pl011_modem_status`: the modem inputs that changed since the last
    /// call (`delta`) and their current state, as `(delta, status)` masks
    /// of `FR.CTS/DSR/DCD`.
    pub fn modem_status(&mut self) -> (u32, u32) {
        let status = io::modem_inputs(&self.regs);
        let delta = status ^ self.old_status;
        self.old_status = status;
        (delta, status)
    }

    // --- control path ----------------------------------------------------

    /// `pl011_hwinit`: clear the pending error and receive interrupts,
    /// remember the interrupt mask in effect (`uap->im`) and enable the
    /// receive interrupts "in case the interrupt is used for NMI entry".
    pub fn hwinit(&mut self) {
        self.regs.write(regs::ICR, Irq::HWINIT_CLEAR);
        self.im = self.regs.read(regs::IMSC);
        self.regs.write(regs::IMSC, Irq::RX_ENABLE);
    }

    /// `pl011_startup`: [`hwinit`](Self::hwinit), the saved mask back
    /// (`pl011_allocate_irq`), the vendor's FIFO triggers, `CR` with the
    /// UART, receiver and transmitter enabled (`RTS`/`DTR` preserved), the
    /// initial modem status, then [`enable_interrupts`](Self::enable_interrupts).
    /// On SBSA (`sbsa_uart_startup`) only the interrupt work is done.
    pub fn startup(&mut self) {
        self.hwinit();
        self.regs.write(regs::IMSC, self.im);
        if self.cfg.vendor.always_enabled {
            self.old_status = 0;
        } else {
            self.regs.write(regs::IFLS, self.cfg.vendor.ifls);
            let cr: Cr = self.regs.read(regs::CR);
            let cr = Cr(cr.0 & (Cr::RTS.mask() | Cr::DTR.mask()))
                .with(Cr::UARTEN, 1)
                .with(Cr::RXE, 1)
                .with(Cr::TXE, 1);
            self.regs.write(regs::CR, cr);
            self.old_status = io::modem_inputs(&self.regs);
        }
        self.enable_interrupts();
    }

    /// `pl011_enable_interrupts`: clear spurious receive interrupts, drain
    /// a receive FIFO that may already be above its trigger (where `RXIS`
    /// would otherwise never fire), then enable `RT | RX`.
    pub fn enable_interrupts(&mut self) {
        self.regs.write(regs::ICR, Irq::RX_ENABLE);
        for _ in 0..u32::from(self.cfg.fifosize) * 2 {
            if self.rx_empty() {
                break;
            }
            let _ = self.regs.read(regs::DR);
        }
        self.im = Irq::RX_ENABLE;
        self.regs.write(regs::IMSC, self.im);
    }

    /// `pl011_set_termios`'s register side: hardware flow control, the ST
    /// oversampling bit, `FBRD` then `IBRD` (never on NVIDIA, which
    /// retunes its clock), `LCRH` ("MUST BE WRITTEN AFTER REG_FBRD &
    /// REG_IBRD"), then `CR` with the receiver re-enabled. Returns the
    /// rate the divisors produce. Rejected on SBSA (`fixed_options`).
    pub fn set_line(&mut self, baud: u32, line: LineControl, hw_flow: bool) -> Result<u32> {
        if self.cfg.vendor.fixed_options {
            return Err(Unsupported::FixedOptions.into());
        }
        if self.cfg.uartclk == 0 {
            return Err(Invalid::NoClock.into());
        }
        let v = self.cfg.vendor;
        let divisor = Divisor::for_baud(self.cfg.uartclk, baud, v.oversampling)?;
        let mut lcr_h = line.encode();
        if self.cfg.fifosize <= 1 {
            lcr_h = lcr_h.without(LcrH::FEN);
        }
        let mut cr: Cr = self.regs.read(regs::CR);
        if hw_flow {
            if cr.is_set(Cr::RTS) {
                cr = cr.with(Cr::RTSEN, 1);
            }
            cr = cr.with(Cr::CTSEN, 1);
        } else {
            cr = cr.without(Cr::CTSEN).without(Cr::RTSEN);
        }
        if v.oversampling {
            cr = cr.with(
                Cr::OVSFACT,
                u32::from(needs_ovsfact(self.cfg.uartclk, baud)),
            );
        }
        if !v.skip_ibrd_fbrd {
            self.regs.write(regs::FBRD, u32::from(divisor.fbrd));
            self.regs.write(regs::IBRD, u32::from(divisor.ibrd));
        }
        self.quot = divisor.to_quot();
        self.write_lcr_h(lcr_h);
        cr = cr.with(Cr::RXE, 1);
        self.regs.write(regs::CR, cr);
        Ok(self.baud())
    }

    /// `pl011_write_lcr_h`: the receive register, then on the split ST
    /// layout ten dummy `MIS` writes ("wait 10 PCLKs") and the transmit one.
    fn write_lcr_h(&self, lcr_h: LcrH) {
        let map = self.cfg.vendor.regs;
        self.regs.write(map.lcrh_rx(), lcr_h);
        if map.split_lcrh() {
            for _ in 0..10 {
                self.regs.write32(regs::MIS.offset, 0xff);
            }
            self.regs.write(map.lcrh_tx(), lcr_h);
        }
    }

    /// `pl011_break_ctl`: set or clear `LCRH.BRK` on the transmit side.
    pub fn break_ctl(&self, on: bool) {
        let reg = self.cfg.vendor.regs.lcrh_tx();
        let lcr: LcrH = self.regs.read(reg);
        self.regs.write(reg, lcr.with(LcrH::BRK, u32::from(on)));
    }

    /// `pl011_start_tx_pio`'s mask side: enable `TXIM` so the handler is
    /// told when the FIFO drops below its trigger.
    pub fn start_tx(&mut self) {
        self.im = self.im.or(Irq::TX_IRQ);
        self.regs.write(regs::IMSC, self.im);
    }
    /// `pl011_stop_tx`: disable `TXIM`.
    pub fn stop_tx(&mut self) {
        self.im = self.im.minus(Irq::TX_IRQ);
        self.regs.write(regs::IMSC, self.im);
    }
    /// `pl011_stop_rx`: disable the receive and error interrupts.
    pub fn stop_rx(&mut self) {
        self.im = self.im.minus(Irq::RX_ALL);
        self.regs.write(regs::IMSC, self.im);
    }
    /// `pl011_enable_ms`: enable the modem status interrupts.
    pub fn enable_ms(&mut self) {
        self.im = self.im.or(Irq::MODEM);
        self.regs.write(regs::IMSC, self.im);
    }
    /// `pl011_set_mctrl`: drive `DTR`, `RTS`, `OUT1`, `OUT2`, loopback.
    pub fn set_mctrl(&self, m: Mctrl) {
        let cr: Cr = self.regs.read(regs::CR);
        let cr = cr
            .with(Cr::DTR, u32::from(m.dtr))
            .with(Cr::RTS, u32::from(m.rts))
            .with(Cr::OUT1, u32::from(m.out1))
            .with(Cr::OUT2, u32::from(m.out2))
            .with(Cr::LBE, u32::from(m.loopback));
        self.regs.write(regs::CR, cr);
    }

    /// `pl011_disable_interrupts`: mask everything and clear everything.
    pub fn disable_interrupts(&mut self) {
        self.im = Irq(0);
        self.regs.write(regs::IMSC, self.im);
        self.regs.write(regs::ICR, Irq::ALL);
    }

    /// `pl011_shutdown`: [`disable_interrupts`](Self::disable_interrupts),
    /// then `pl011_disable_uart`: `CR` keeps `RTS`/`DTR`, keeps the UART
    /// and transmitter on (a console may still print), and the break and
    /// FIFO bits of `LCRH` are cleared. On SBSA only the interrupts go.
    pub fn shutdown(&mut self) {
        self.disable_interrupts();
        if self.cfg.vendor.always_enabled {
            return;
        }
        let cr: Cr = self.regs.read(regs::CR);
        let cr = Cr(cr.0 & (Cr::RTS.mask() | Cr::DTR.mask()))
            .with(Cr::UARTEN, 1)
            .with(Cr::TXE, 1);
        self.regs.write(regs::CR, cr);
        let map = self.cfg.vendor.regs;
        let rx: LcrH = self.regs.read(map.lcrh_rx());
        self.regs
            .write(map.lcrh_rx(), rx.without(LcrH::BRK).without(LcrH::FEN));
        if map.split_lcrh() {
            let tx: LcrH = self.regs.read(map.lcrh_tx());
            self.regs
                .write(map.lcrh_tx(), tx.without(LcrH::BRK).without(LcrH::FEN));
        }
    }

    /// Wait for the transmitter to drain (`FR.BUSY` clear), as
    /// `pl011_console_write` does before restoring `CR`, bounded by
    /// [`Timeouts::tx_drain`].
    pub async fn flush<H: Hal>(&self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        wait_bit(
            hal,
            &self.regs,
            regs::FR,
            Fr::BUSY,
            false,
            t.tx_drain,
            t.tx_drain_poll,
        )
        .await
        .map(|_| ())
        .map_err(|e| Error::from_wait(Wait::TxDrain, e))
    }

    /// Give the register handle back.
    pub fn into_regs(self) -> M {
        self.regs
    }
}
