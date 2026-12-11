//! The control path: port detection, start-up, line programming, modem
//! control, shutdown.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `serial8250_register_8250_port()`'s copy of the caller's description; nothing touched |
//! | [`Controller::autoconfig`] | `autoconfig()`, `autoconfig_8250()`, `autoconfig_16550a()`, `autoconfig_has_efr()`, `size_fifo()`, `autoconfig_read_divisor_id()` |
//! | [`Controller::clear_fifos`] | `serial8250_clear_fifos()` |
//! | [`Controller::startup`] | `serial8250_do_startup()` minus `setup_irq`/`setup_timer`/DMA, with `serial8250_THRE_test()` and `serial8250_iir_txen_test()` |
//! | [`Controller::configure`] | `serial8250_do_set_termios()` |
//! | [`Controller::shutdown`] | `serial8250_do_shutdown()` |
//! | [`Controller::set_mctrl`], [`get_mctrl`](Controller::get_mctrl) | `serial8250_do_set_mctrl()`, `serial8250_do_get_mctrl()` |
//! | [`Controller::set_break`] | `serial8250_do_break_ctl()` |
//! | [`Controller::wait_for_xmitr`] | `serial8250_wait_for_xmitr()` / `wait_for_lsr()` |
//! | [`Controller::set_interrupts`] | the `IER` writes of `serial8250_set_ier()`, `serial8250_enable_ms()`, `__start_tx()`, `__stop_tx()` |

use core::time::Duration;

use hw::lifecycle;
use hw::time::{ms, s, us};
use hw::{Bound, Diag, Mmio, PciKey, Sleep, log, wait};

use crate::error::{Error, Invalid, Result, Unsupported, Wait};
use crate::quirks::{Bugs, Caps, PortConfig, PortFlags, PortType};
use crate::regs::{
    AccessWidth, Efr, Fcr, Ier, Iir, Lcr, Lsr, Mcr, Msr, Regs, UART_DIV_MAX, UART_EFR, UART_FCR,
    UART_IER, UART_IIR, UART_LCR, UART_LCR_CONF_MODE_A, UART_LCR_CONF_MODE_B, UART_LSR, UART_MCR,
    UART_MSR, UART_RX, UART_SCR, UART_TX,
};
use crate::wire::divisor::{Divisor, baud_range, divisor_for};
use crate::wire::irq::FifoCode;
use crate::wire::{LineSettings, Mctrl, ModemStatus};

/// Every bounded wait and fixed delay the control path performs, with
/// Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `wait_for_lsr()`'s fallback bound when the frame time is unknown:
    /// `tmout = 10000` iterations of `udelay(1)`. With a configured line
    /// the limit is two frame times ([`Controller::xmitr_timeout`]); the
    /// poll interval is this one's either way.
    pub xmitr: Bound,
    /// `serial8250_wait_for_xmitr()`'s flow-control wait for `MSR.CTS`
    /// (`tmout = 1000000` × `udelay(1)`).
    pub cts: Bound,
    /// `size_fifo()`'s settle for 256 looped-back bytes at the fastest
    /// rate (`mdelay(20)`).
    pub fifo_drain: Duration,
    /// `serial8250_THRE_test()`'s "allow THRE to set" (`udelay(1)`).
    pub thre_settle: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        xmitr: Bound::new(ms(10), us(1)),
        cts: Bound::new(s(1), us(1)),
        fifo_drain: ms(20),
        thre_settle: us(1),
    };
}

/// `wait_for_lsr()`'s limit: two frame times when the line is
/// configured (`port->frame_time * 2`), else `fallback`.
#[must_use]
pub const fn xmitr_timeout(frame_time_ns: u64, fallback: Duration) -> Duration {
    if frame_time_ns == 0 {
        fallback
    } else {
        Duration::from_nanos(frame_time_ns * 2)
    }
}

/// `PCI_CLASS_COMMUNICATION_SERIAL` (`include/linux/pci_ids.h`).
pub const PCI_CLASS_COMMUNICATION_SERIAL: u32 = 0x0700;
/// `PCI_CLASS_COMMUNICATION_MODEM`.
pub const PCI_CLASS_COMMUNICATION_MODEM: u32 = 0x0703;
/// `pbn_default.uart_offset`: bytes between ports in a PCI serial BAR.
pub const PCI_UART_OFFSET: usize = 8;

/// The caller's description of a port: what `struct uart_8250_port` /
/// `struct uart_port` carry in from `SERIAL_PORT_DFNS`, ACPI, PCI or
/// device tree. Configuration only: what probing finds is [`Detected`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// `port->regshift`: register `n` is at byte offset `n << regshift`.
    pub regshift: u8,
    /// `port->iotype`'s access width (`UPIO_PORT`/`UPIO_MEM` byte,
    /// `UPIO_MEM16`, `UPIO_MEM32`).
    pub width: AccessWidth,
    /// `port->uartclk`: the reference clock in Hz (`BASE_BAUD * 16 ==
    /// 1843200` on a PC).
    pub uartclk: u32,
    /// `port->type`: `None` asks [`Controller::autoconfig`] to find out
    /// (`UPF_BOOT_AUTOCONF` with `PORT_UNKNOWN`), `Some` fixes it
    /// (`UPF_FIXED_TYPE`).
    pub port_type: Option<PortType>,
    /// `port->flags` (`UPF_*`) and the one `UPQ_*` quirk the driver acts on.
    pub flags: PortFlags,
    /// Is an interrupt line wired? Decides `MCR.OUT2` (the PC's interrupt
    /// gate: `serial8250_init_mctrl()` raises it when `port->irq`) and
    /// whether `startup` runs the THRE test.
    pub irq: bool,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// `SERIAL_PORT_DFNS`' description of a PC COM port (`arch/x86/include/asm/serial.h`):
    /// `BASE_BAUD * 16` = 1.8432 MHz, byte port I/O, `STD_COMX_FLAGS =
    /// UPF_BOOT_AUTOCONF | UPF_SKIP_TEST`, no interrupt wired (poll-only).
    #[must_use]
    pub const fn pc_com() -> Self {
        Self {
            regshift: 0,
            width: AccessWidth::Byte,
            uartclk: 1_843_200,
            port_type: None,
            flags: PortFlags::BOOT_AUTOCONF.with(PortFlags::SKIP_TEST),
            irq: false,
            timeouts: Timeouts::LINUX,
        }
    }

    /// A port whose type is known (`UPF_FIXED_TYPE`): no probing.
    #[must_use]
    pub const fn fixed(
        port_type: PortType,
        uartclk: u32,
        regshift: u8,
        width: AccessWidth,
    ) -> Self {
        Self {
            regshift,
            width,
            uartclk,
            port_type: Some(port_type),
            flags: PortFlags::FIXED_TYPE,
            irq: false,
            timeouts: Timeouts::LINUX,
        }
    }

    /// One port of a PCI serial function that Linux binds by class:
    /// `serial_pci_tbl`'s `PCI_CLASS_COMMUNICATION_SERIAL` and
    /// `PCI_CLASS_COMMUNICATION_MODEM` rows (`pbn_default`), which is how
    /// QEMU's `pci-serial` (`1b36:0002`) and any 16450/16550-compatible
    /// function bind. Only `key.class` (the 24-bit class code,
    /// `dev->class`) matters; `None` where
    /// `serial_pci_is_class_communication()` refuses (another class, or a
    /// programming interface above 6) or for a multiport function, which
    /// Linux does not guess. `Config::for_pci(PciKey::read_from(cfg))`
    /// reads it from configuration space.
    ///
    /// linux: `pciserial_init_one()` / `setup_port()`: `base_baud * 16`
    /// (115200, so 1.8432 MHz), `UPF_SKIP_TEST | UPF_BOOT_AUTOCONF`, byte
    /// access, an interrupt wired. The ports sit in the first I/O BAR
    /// [`PCI_UART_OFFSET`] bytes apart, `len / 8` of them
    /// (`serial_pci_guess_board()`); finding the BAR is the caller's.
    #[must_use]
    pub const fn for_pci(key: PciKey) -> Option<Self> {
        let class = key.class;
        let base = class >> 8;
        if (base != PCI_CLASS_COMMUNICATION_SERIAL && base != PCI_CLASS_COMMUNICATION_MODEM)
            || class & 0xff > 6
        {
            return None;
        }
        Some(Self {
            regshift: 0,
            width: AccessWidth::Byte,
            uartclk: 115_200 * 16,
            port_type: None,
            flags: PortFlags::BOOT_AUTOCONF.with(PortFlags::SKIP_TEST),
            irq: true,
            timeouts: Timeouts::LINUX,
        })
    }

    /// The baud rates this port can produce (`serial8250_get_baud_rate()`).
    #[must_use]
    pub const fn baud_range(&self) -> crate::wire::BaudRange {
        baud_range(
            self.uartclk,
            self.flags.contains(PortFlags::MAGIC_MULTIPLIER),
        )
    }
}

/// What the driver found out about the chip, as opposed to what the
/// caller configured: the port type `autoconfig()` identified (or the
/// fixed one), its `uart_config[]` row, and the `UART_BUG_*` bits the
/// start-up tests observed (`up->bugs`). [`Controller::autoconfig`] and
/// [`Controller::startup`] return it; [`Controller::detected`] reads it
/// back. The configured flag set (`Config::flags`) is never changed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// The port type (`port->type`).
    pub port_type: PortType,
    /// `up->capabilities`.
    pub caps: Caps,
    /// `up->bugs`: what probing and `startup` found wrong with the chip.
    pub bugs: Bugs,
    /// `port->fifosize`.
    pub fifo_size: u16,
    /// `up->tx_loadsz`: bytes a `THRE` lets the driver write at once.
    pub tx_loadsz: u16,
}

impl Detected {
    /// The `uart_config[]` row of `t`, with no bugs observed.
    #[must_use]
    pub const fn of(t: PortType) -> Self {
        let pc: PortConfig = t.config();
        Self {
            port_type: t,
            caps: pc.caps,
            bugs: Bugs::NONE,
            fifo_size: pc.fifo_size,
            tx_loadsz: pc.tx_loadsz,
        }
    }
}

/// The capabilities and bugs `autoconfig_16550a()`'s variant tests see
/// while they run.
struct Found {
    caps: Caps,
    bugs: Bugs,
}

impl Found {
    const NONE: Self = Self {
        caps: Caps::NONE,
        bugs: Bugs::NONE,
    };
}

/// Where a port is in its lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached; nothing touched.
    New,
    /// `autoconfig` identified the chip and left it reset (`IER = 0`, FIFOs clear).
    Probed,
    /// `startup` ran: the port transmits and receives.
    Running,
    /// `shutdown` ran.
    Shutdown,
}

hw::staged! {
    State {
        New => Attached,
        Probed => Reset,
        Running => Running,
        Shutdown => Stopped,
    }
}

/// One 8250-family port.
///
/// Owns the register view, what probing found ([`Detected`]) and the
/// shadows of the chip's write-only and banked registers (`FCR` cannot be
/// read back, `LCR`'s value is needed while `DLAB` hides `RX`/`IER`, `MCR`
/// carries the driver's `AFE` beside the caller's outputs, `IER` is
/// re-derived on every `configure`), plus the `LSR`/`MSR` bits a status
/// poll consumes before the reader sees them.
#[derive(Debug)]
pub struct Controller<M> {
    pub(crate) regs: Regs<M>,
    cfg: Config,
    pub(crate) detected: Detected,
    state: State,
    /// The `FCR` value for the current line settings (write-only register).
    fcr: u8,
    /// The `LCR` value without `DLAB`.
    lcr: u8,
    /// The `AFE` bit the driver owns; OR'd into every `MCR` write.
    mcr: u8,
    /// Interrupt enables.
    ier: u8,
    /// The caller's modem control outputs.
    mctrl: Mctrl,
    /// The 16C950's `ACR` (an indexed, write-only register).
    acr: u8,
    pub(crate) lsr_saved: u8,
    pub(crate) msr_saved: u8,
    line: LineSettings,
    baud: u32,
}

impl<M: Mmio> Controller<M> {
    /// Attach to a port. Validates the configuration and touches no
    /// register. With `cfg.port_type == Some(..)` the `uart_config[]` row
    /// is applied at once (`serial8250_do_startup()`'s "if (!port->fifosize)"
    /// defaults); otherwise [`autoconfig`](Self::autoconfig) must run
    /// before [`startup`](Self::startup).
    pub fn new(mmio: M, cfg: Config) -> Result<Self> {
        if cfg.uartclk == 0 {
            return Err(Invalid::Clock.into());
        }
        if cfg.regshift > 7 || cfg.regshift < cfg.width.min_regshift() {
            return Err(Invalid::RegShift(cfg.regshift).into());
        }
        let detected = Detected::of(cfg.port_type.unwrap_or(PortType::Unknown));
        Ok(Self {
            regs: Regs::new(mmio, cfg.regshift, cfg.width),
            cfg,
            fcr: detected.port_type.config().fcr,
            detected,
            state: State::New,
            lcr: 0,
            mcr: 0,
            ier: 0,
            mctrl: Mctrl::NONE,
            acr: 0,
            lsr_saved: 0,
            msr_saved: 0,
            line: LineSettings::EIGHT_N1,
            baud: 0,
        })
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The register view.
    #[must_use]
    pub const fn regs(&self) -> &Regs<M> {
        &self.regs
    }
    /// What probing and start-up found: port type, capabilities, FIFO
    /// size, `UART_BUG_*`.
    #[must_use]
    pub const fn detected(&self) -> Detected {
        self.detected
    }
    /// The lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The `FCR` value in use.
    #[must_use]
    pub const fn fcr(&self) -> Fcr {
        Fcr(self.fcr)
    }
    /// The line control value in use (without `DLAB`).
    #[must_use]
    pub const fn lcr(&self) -> Lcr {
        Lcr(self.lcr)
    }
    /// The interrupt enables in effect.
    #[must_use]
    pub const fn ier(&self) -> Ier {
        Ier(self.ier)
    }
    /// The last `MCR` value the driver wrote (the caller's outputs plus `AFE`).
    #[must_use]
    pub fn mcr(&self) -> Mcr {
        Mcr(self.mctrl.mcr().0 | self.mcr)
    }
    /// The caller's modem control outputs.
    #[must_use]
    pub const fn mctrl(&self) -> Mctrl {
        self.mctrl
    }
    /// The line settings and rate programmed by [`configure`](Self::configure)
    /// (`baud == 0` before the first call).
    #[must_use]
    pub const fn line(&self) -> (LineSettings, u32) {
        (self.line, self.baud)
    }
    /// Has [`startup`](Self::startup) run (and [`shutdown`](Self::shutdown) not)?
    #[must_use]
    pub fn is_started(&self) -> bool {
        self.state == State::Running
    }
    /// `wait_for_lsr()`'s limit for the current line.
    #[must_use]
    pub const fn xmitr_timeout(&self) -> Duration {
        xmitr_timeout(
            self.line.frame_time_ns(self.baud),
            self.cfg.timeouts.xmitr.limit,
        )
    }

    // ----- MCR -------------------------------------------------------------

    /// `serial8250_out_MCR()`.
    #[inline]
    fn out_mcr(&self, v: u8) {
        self.regs.write(UART_MCR, v);
    }
    /// `serial8250_in_MCR()`.
    #[inline]
    fn in_mcr(&self) -> u8 {
        self.regs.read(UART_MCR)
    }

    /// `serial8250_do_set_mctrl()`: drive the outputs, keeping the
    /// driver's own `AFE` bit.
    pub fn set_mctrl(&mut self, mctrl: Mctrl) {
        self.mctrl = mctrl;
        self.out_mcr(mctrl.mcr().0 | self.mcr);
    }

    /// `serial8250_do_get_mctrl()`: the modem input lines.
    pub fn get_mctrl(&mut self) -> ModemStatus {
        self.modem_status()
    }

    /// `serial8250_do_break_ctl()`: assert or release a break on the line.
    pub fn set_break(&mut self, on: bool) {
        if on {
            self.lcr |= Lcr::SBC.mask();
        } else {
            self.lcr &= !Lcr::SBC.mask();
        }
        self.regs.write(UART_LCR, self.lcr);
    }

    /// Program `IER` (the shadow `up->ier` and the register). On
    /// `UART_CAP_UUE` ports bit 6 stays set; on `UART_CAP_RTOIE` ports
    /// bit 4 (`serial8250_set_ier()`).
    pub fn set_interrupts(&mut self, ier: Ier) {
        let mut v = ier.0;
        if self.detected.caps.contains(Caps::UUE) {
            v |= Ier::UUE.mask();
        }
        if self.detected.caps.contains(Caps::RTOIE) {
            v |= Ier::SLEEP.mask();
        }
        self.ier = v;
        self.regs.write(UART_IER, v);
    }

    /// `__serial8250_clear_IER()`: everything off (bit 6 stays on XScale).
    fn clear_ier(&mut self) {
        self.ier = 0;
        if self.detected.caps.contains(Caps::UUE) {
            self.regs.write(UART_IER, Ier::UUE.mask());
        } else {
            self.regs.write(UART_IER, 0);
        }
    }

    // ----- FIFOs -----------------------------------------------------------

    /// `serial8250_clear_fifos()`: `FCR = ENABLE_FIFO`, `FCR = ENABLE_FIFO |
    /// CLEAR_RCVR | CLEAR_XMIT`, `FCR = 0`. Nothing on a FIFO-less port.
    pub fn clear_fifos(&self) {
        if self.detected.caps.contains(Caps::FIFO) {
            self.regs.write(UART_FCR, Fcr::ENABLE_FIFO.mask());
            self.regs.write(
                UART_FCR,
                Fcr::ENABLE_FIFO.mask() | Fcr::CLEAR_RCVR.mask() | Fcr::CLEAR_XMIT.mask(),
            );
            self.regs.write(UART_FCR, 0);
        }
    }

    /// `serial8250_clear_and_reinit_fifos()`: clear, then restore `up->fcr`
    /// (what `serial8250_handle_irq()` does on `FIFOE` without `DR`).
    pub fn clear_and_reinit_fifos(&self) {
        self.clear_fifos();
        self.regs.write(UART_FCR, self.fcr);
    }

    /// `serial8250_clear_interrupts()`: read `LSR`, `RX`, `IIR`, `MSR`.
    fn clear_interrupts(&self) {
        self.regs.read(UART_LSR);
        self.regs.read(UART_RX);
        self.regs.read(UART_IIR);
        self.regs.read(UART_MSR);
    }

    // ----- autoconfig --------------------------------------------------------

    /// `autoconfig()`: find out what is at this address.
    ///
    /// The IER existence test (skipped with `UPF_BUGGY_UART`), the
    /// loopback test (skipped with `UPF_SKIP_TEST`, as on the PC's COM
    /// ports), `EFR = 0` through `LCR = 0xbf`, then `FCR = ENABLE_FIFO`
    /// and the `IIR` FIFO code: `0x00` → `autoconfig_8250()` (scratch
    /// register tells 16450 from 8250), `0x80` → 16550, `0xc0` →
    /// `autoconfig_16550a()`, else `PORT_UNKNOWN`. Ends with the
    /// `uart_config[]` row applied, `MCR` restored, FIFOs cleared, `RX`
    /// read and `IER` cleared.
    ///
    /// `autoconfig_16550a()` stops at 16550A unless
    /// `PortFlags::FULL_PROBE` (Linux: `CONFIG_SERIAL_8250_16550A_VARIANTS`,
    /// off on x86 by default) asks for the variant tests: 16650 (EFR with
    /// DLAB), `autoconfig_has_efr()` (16C950 by ICR id, XR16850 by divisor
    /// id, 16654 vs 16650V2 by `size_fifo()`), the NatSemi bank test,
    /// 16750 (64-byte mode only with DLAB), XScale (`IER.UUE`), U6_16550A
    /// (`size_fifo() == 64`).
    ///
    /// Returns what it found (also [`detected`](Self::detected)); the
    /// configuration is untouched.
    pub async fn autoconfig<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<Detected> {
        let flags = self.cfg.flags;

        if !flags.contains(PortFlags::BUGGY_UART) {
            // Existence test: IER must hold 0 and then 0x0f. A read of all
            // ones after either write is an empty bus, not a broken chip
            // (no IER keeps bits 4..8 set after a write cleared them).
            let scratch = self.regs.read(UART_IER);
            self.regs.write(UART_IER, 0);
            let raw2 = self.regs.read(UART_IER);
            self.regs.write(UART_IER, Ier::ALL_INTR);
            let raw3 = self.regs.read(UART_IER);
            self.regs.write(UART_IER, scratch);
            if raw2 == 0xff || raw3 == 0xff {
                return Err(Error::Gone);
            }
            let (scratch2, scratch3) = (raw2 & Ier::ALL_INTR, raw3 & Ier::ALL_INTR);
            if scratch2 != 0 || scratch3 != Ier::ALL_INTR {
                log!(hal, Debug, "no port here (IER test failed)");
                return Err(Unsupported::NoPort.into());
            }
        }

        let save_mcr = self.in_mcr();
        let save_lcr = self.regs.read(UART_LCR);

        if !flags.contains(PortFlags::SKIP_TEST) {
            self.out_mcr(Mcr::LOOP.mask() | Mcr::OUT2.mask() | Mcr::RTS.mask());
            let raw = self.regs.read(UART_MSR);
            self.out_mcr(save_mcr);
            // In loopback RI follows OUT1, which is clear: all ones is no MSR.
            if raw == 0xff {
                return Err(Error::Gone);
            }
            let status1 = raw & Msr::STATUS_BITS;
            if status1 != Msr::DCD.mask() | Msr::CTS.mask() {
                log!(
                    hal,
                    Debug,
                    "no port here (loopback test failed, MSR {status1:#04x})"
                );
                return Err(Unsupported::NoLoopback.into());
            }
        }

        // EFR (if any) to zero, then FCR = ENABLE_FIFO and look at IIR.
        self.regs.write(UART_LCR, UART_LCR_CONF_MODE_B);
        self.regs.write(UART_EFR, 0);
        self.regs.write(UART_LCR, 0);
        self.regs.write(UART_FCR, Fcr::ENABLE_FIFO.mask());

        // All ones is no IIR: "no interrupt pending" (bit 0) with interrupt
        // id 7, which no chip reports. Linux decodes it as a 16550A here; an
        // empty bus then fails the LSR safety check in startup.
        let iir = self.regs.read(UART_IIR);
        if iir == 0xff {
            self.regs.write(UART_LCR, save_lcr);
            return Err(Error::Gone);
        }
        let mut found = Found::NONE;
        let t = match FifoCode::decode(Iir(iir)) {
            FifoCode::None => self.autoconfig_8250(),
            FifoCode::Broken => PortType::Port16550,
            FifoCode::Working => self.autoconfig_16550a(hal, &mut found).await,
            FifoCode::Unknown => PortType::Unknown,
        };
        self.regs.write(UART_LCR, save_lcr);
        // Every test above decides on values read back; a chip that left
        // during them reads all ones here too. `serial8250_do_startup()`'s
        // "LSR safety check" (an `LSR` of 0xff is no UART), made here so a
        // type decoded from all ones is never reported.
        if self.regs.read(UART_LSR) == 0xff {
            return Err(Error::Gone);
        }

        // The table row wins over the caps the variant tests saw ("detected
        // caps %08x should be %08x"); the bugs they saw are kept.
        let d = Detected {
            bugs: found.bugs,
            ..Detected::of(t)
        };
        if found.caps != Caps::NONE && found.caps != d.caps {
            log!(
                hal,
                Warn,
                "detected caps {:?} should be {:?}",
                found.caps,
                d.caps
            );
        }
        self.detected = d;
        self.fcr = t.config().fcr;

        if t == PortType::Unknown {
            return Err(Unsupported::UnknownPort.into());
        }
        // Reset the UART.
        self.out_mcr(save_mcr);
        self.clear_fifos();
        self.regs.read(UART_RX);
        self.clear_ier();
        lifecycle::enter(hal, &mut self.state, State::Probed);
        log!(
            hal,
            Info,
            "detected {} (fifo {}, tx_loadsz {}, caps {:?})",
            t.name(),
            d.fifo_size,
            d.tx_loadsz,
            d.caps
        );
        Ok(d)
    }

    /// `autoconfig_8250()`: a FIFO-less chip is a 16450 if it has a
    /// scratch register, else an 8250.
    fn autoconfig_8250(&mut self) -> PortType {
        let scratch = self.regs.read(UART_SCR);
        self.regs.write(UART_SCR, 0xa5);
        let status1 = self.regs.read(UART_SCR);
        self.regs.write(UART_SCR, 0x5a);
        let status2 = self.regs.read(UART_SCR);
        self.regs.write(UART_SCR, scratch);
        if status1 == 0xa5 && status2 == 0x5a {
            PortType::Port16450
        } else {
            PortType::Port8250
        }
    }

    /// `autoconfig_16550a()`.
    async fn autoconfig_16550a<H: Sleep + ?Sized>(
        &mut self,
        hal: &H,
        found: &mut Found,
    ) -> PortType {
        found.caps |= Caps::FIFO;
        if !self.cfg.flags.contains(PortFlags::FULL_PROBE) {
            return PortType::Port16550A;
        }

        // EFR visible with DLAB set: only the ST16C650 V1 passes.
        self.regs.write(UART_LCR, UART_LCR_CONF_MODE_A);
        if self.regs.read(UART_EFR) == 0 {
            self.regs.write(UART_EFR, 0xa8);
            let t = if self.regs.read(UART_EFR) != 0 {
                found.caps |= Caps::EFR | Caps::SLEEP;
                PortType::Port16650
            } else {
                self.regs.write(UART_LCR, 0);
                self.regs
                    .write(UART_FCR, Fcr::ENABLE_FIFO.mask() | Fcr::FCR7_64BYTE);
                let status1 = self.regs.read(UART_IIR) & Iir::FIFO_ENABLED_16750;
                self.regs.write(UART_FCR, 0);
                self.regs.write(UART_LCR, 0);
                if status1 == Iir::FIFO_ENABLED_16750 {
                    PortType::Port16550aFsl64
                } else {
                    PortType::Port16550A
                }
            };
            self.regs.write(UART_EFR, 0);
            return t;
        }

        // EFR through LCR = 0xbf: ST16C650V2 and friends.
        self.regs.write(UART_LCR, UART_LCR_CONF_MODE_B);
        if self.regs.read(UART_EFR) == 0 && !self.broken_efr(hal).await {
            return self.autoconfig_has_efr(hal, found).await;
        }

        // National Semiconductor SuperIO: bank 2's EXCR1 mirrors MCR.LOOP.
        self.regs.write(UART_LCR, 0);
        let status1 = self.in_mcr();
        self.regs.write(UART_LCR, 0xe0);
        let mut status2 = self.regs.read(0x02);
        if (status2 ^ status1) & Mcr::LOOP.mask() == 0 {
            self.regs.write(UART_LCR, 0);
            self.out_mcr(status1 ^ Mcr::LOOP.mask());
            self.regs.write(UART_LCR, 0xe0);
            status2 = self.regs.read(0x02);
            self.regs.write(UART_LCR, 0);
            self.out_mcr(status1);
            if (status2 ^ status1) & Mcr::LOOP.mask() != 0 {
                // The high-speed switch (`ns16550a_goto_highspeed`) and the
                // uartclk change are the caller's: report the type.
                self.regs.write(UART_LCR, 0);
                found.caps |= Caps::NATSEMI;
                return PortType::PortNs16550A;
            }
        }

        // TI16750: 64-byte mode only sets IIR[5] with DLAB set.
        self.regs.write(UART_LCR, 0);
        self.regs
            .write(UART_FCR, Fcr::ENABLE_FIFO.mask() | Fcr::FCR7_64BYTE);
        let status1 = self.regs.read(UART_IIR) & Iir::FIFO_ENABLED_16750;
        self.regs.write(UART_FCR, Fcr::ENABLE_FIFO.mask());
        self.regs.write(UART_LCR, UART_LCR_CONF_MODE_A);
        self.regs
            .write(UART_FCR, Fcr::ENABLE_FIFO.mask() | Fcr::FCR7_64BYTE);
        let status2 = self.regs.read(UART_IIR) & Iir::FIFO_ENABLED_16750;
        self.regs.write(UART_FCR, Fcr::ENABLE_FIFO.mask());
        self.regs.write(UART_LCR, 0);
        if status1 == Iir::FIFO_ENABLED_16550A && status2 == Iir::FIFO_ENABLED_16750 {
            found.caps |= Caps::AFE | Caps::SLEEP;
            return PortType::Port16750;
        }

        // XScale: IER bit 6 (UUE) can be written.
        let iersave = self.regs.read(UART_IER);
        self.regs.write(UART_IER, iersave & !Ier::UUE.mask());
        if self.regs.read(UART_IER) & Ier::UUE.mask() == 0 {
            self.regs.write(UART_IER, iersave | Ier::UUE.mask());
            if self.regs.read(UART_IER) & Ier::UUE.mask() != 0 {
                found.caps |= Caps::UUE | Caps::RTOIE;
                return PortType::PortXscale;
            }
        }
        self.regs.write(UART_IER, iersave);

        // 16550A with a 64-byte FIFO is a U6.
        if self.size_fifo(hal).await == 64 {
            found.caps |= Caps::AFE;
            return PortType::PortU616550A;
        }
        PortType::Port16550A
    }

    /// `autoconfig_has_efr()`: 16C950 by ICR id, XR16850 by divisor id,
    /// else 16654 vs 16650V2 by FIFO size.
    async fn autoconfig_has_efr<H: Sleep + ?Sized>(
        &mut self,
        hal: &H,
        found: &mut Found,
    ) -> PortType {
        found.caps |= Caps::EFR | Caps::SLEEP;
        self.acr = 0;
        self.regs.write(UART_LCR, UART_LCR_CONF_MODE_B);
        self.regs.write(UART_EFR, Efr::ECB.mask());
        self.regs.write(UART_LCR, 0);
        let id1 = self.icr_read(UART_ID1);
        let id2 = self.icr_read(UART_ID2);
        let id3 = self.icr_read(UART_ID3);
        let rev = self.icr_read(UART_REV);
        if id1 == 0x16 && id2 == 0xc9 && (id3 == 0x50 || id3 == 0x52 || id3 == 0x54) {
            if id3 == 0x52 && rev == 0x01 {
                found.bugs |= Bugs::QUOT;
            }
            return PortType::Port16C950;
        }
        let id = self.read_divisor_id();
        let id2 = id >> 8;
        if id2 == 0x10 || id2 == 0x12 || id2 == 0x14 {
            return PortType::Port16850;
        }
        if self.size_fifo(hal).await == 64 {
            PortType::Port16654
        } else {
            PortType::Port16650V2
        }
    }

    /// `broken_efr()`: the Exar ST16C2550 "A2" that fakes an EFR.
    async fn broken_efr<H: Sleep + ?Sized>(&mut self, hal: &H) -> bool {
        self.read_divisor_id() == 0x0201 && self.size_fifo(hal).await == 16
    }

    /// `autoconfig_read_divisor_id()`: with `DLL = DLM = 0` some chips
    /// answer their revision and type in the latch.
    fn read_divisor_id(&self) -> u16 {
        let old_lcr = self.regs.read(UART_LCR);
        self.regs.write(UART_LCR, UART_LCR_CONF_MODE_A);
        let old_dl = self.regs.dl_read();
        self.regs.dl_write(0);
        let id = self.regs.dl_read();
        self.regs.dl_write(old_dl);
        self.regs.write(UART_LCR, old_lcr);
        id
    }

    /// `size_fifo()`: loop 256 bytes back at divisor 1 and count how many
    /// come out after the settle (20 ms); the count is the FIFO depth.
    async fn size_fifo<H: Sleep + ?Sized>(&mut self, hal: &H) -> u16 {
        let old_lcr = self.regs.read(UART_LCR);
        self.regs.write(UART_LCR, 0);
        let old_fcr = self.regs.read(UART_FCR);
        let old_mcr = self.in_mcr();
        self.regs.write(
            UART_FCR,
            Fcr::ENABLE_FIFO.mask() | Fcr::CLEAR_RCVR.mask() | Fcr::CLEAR_XMIT.mask(),
        );
        self.out_mcr(Mcr::LOOP.mask());
        self.regs.write(UART_LCR, UART_LCR_CONF_MODE_A);
        let old_dl = self.regs.dl_read();
        self.regs.dl_write(0x0001);
        self.regs.write(UART_LCR, Lcr::WLEN8);
        for count in 0..=255u8 {
            self.regs.write(UART_TX, count);
        }
        hal.sleep(self.cfg.timeouts.fifo_drain).await;
        let mut count: u16 = 0;
        while self.regs.read(UART_LSR) & Lsr::DR.mask() != 0 && count < 256 {
            self.regs.read(UART_RX);
            count += 1;
        }
        self.regs.write(UART_FCR, old_fcr);
        self.out_mcr(old_mcr);
        self.regs.write(UART_LCR, UART_LCR_CONF_MODE_A);
        self.regs.dl_write(old_dl);
        self.regs.write(UART_LCR, old_lcr);
        count
    }

    /// `serial_icr_write()` (16C950 indexed registers through `SCR`/`ICR`).
    fn icr_write(&self, offset: u8, value: u8) {
        self.regs.write(UART_SCR, offset);
        self.regs.write(UART_ICR, value);
    }

    /// `serial_icr_read()`.
    fn icr_read(&self, offset: u8) -> u8 {
        self.icr_write(UART_ACR, self.acr | UART_ACR_ICRRD);
        self.regs.write(UART_SCR, offset);
        let v = self.regs.read(UART_ICR);
        self.icr_write(UART_ACR, self.acr);
        v
    }

    // ----- startup / shutdown ------------------------------------------------

    /// `serial8250_do_startup()` without the interrupt request, the timer
    /// and DMA: `MCR` shadow reset, `clear_fifos`, `clear_interrupts`, the
    /// `LSR == 0xff` safety check, the THRE test (when an interrupt is
    /// wired and `UPF_NO_THRE_TEST` is clear), `serial8250_initialize()`
    /// (`LCR = WLEN8`, `MCR` with `OUT2` for an interrupt, the TXEN test),
    /// `clear_interrupts` again, the saved flags reset, and `IER = RLSI |
    /// RDI` as the shadow the next [`configure`](Self::configure) writes
    /// when an interrupt is wired.
    ///
    /// Returns [`Detected`] with the `UART_BUG_THRE`/`UART_BUG_TXEN` bits
    /// the tests observed (and `THRE` when the caller configured
    /// `UPF_BUG_THRE`). The table defaults Linux fills in here when
    /// `fifosize` is zero were applied when the type became known.
    pub async fn startup<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<Detected> {
        self.mcr = 0;

        if self.detected.port_type == PortType::Port16C950 {
            // "Wake up and initialize UART": ACR 0, EFR.ECB, IER 0, CSR reset.
            self.acr = 0;
            self.regs.write(UART_LCR, UART_LCR_CONF_MODE_B);
            self.regs.write(UART_EFR, Efr::ECB.mask());
            self.regs.write(UART_IER, 0);
            self.regs.write(UART_LCR, 0);
            self.icr_write(UART_CSR, 0);
            self.regs.write(UART_LCR, UART_LCR_CONF_MODE_B);
            self.regs.write(UART_EFR, Efr::ECB.mask());
            self.regs.write(UART_LCR, 0);
        }

        self.clear_fifos();
        self.clear_interrupts();

        if !self.cfg.flags.contains(PortFlags::BUGGY_UART) && self.regs.read(UART_LSR) == 0xff {
            log!(hal, Info, "LSR safety check engaged!");
            return Err(Error::Gone);
        }

        let mut bugs = self.detected.bugs;
        let thre_tested = self.cfg.irq && !self.cfg.flags.contains(PortFlags::NO_THRE_TEST);
        if (thre_tested && self.thre_test(hal).await?)
            || self.cfg.flags.contains(PortFlags::BUG_THRE)
        {
            bugs = bugs.with(Bugs::THRE);
        }

        // serial8250_initialize
        self.regs.write(UART_LCR, Lcr::WLEN8);
        self.lcr = Lcr::WLEN8;
        if self.cfg.irq {
            self.mctrl.out2 = true;
        }
        let mctrl = self.mctrl;
        self.set_mctrl(mctrl);
        if !self.cfg.flags.contains(PortFlags::NO_TXEN_TEST) {
            if self.iir_txen_test() {
                if !bugs.contains(Bugs::TXEN) {
                    log!(hal, Debug, "enabling bad tx status workarounds");
                }
                bugs = bugs.with(Bugs::TXEN);
            } else {
                bugs = bugs.without(Bugs::TXEN);
            }
        }
        self.detected.bugs = bugs;

        self.clear_interrupts();
        self.lsr_saved = 0;
        self.msr_saved = 0;
        self.ier = if self.cfg.irq {
            Ier::RLSI.mask() | Ier::RDI.mask()
        } else {
            0
        };
        lifecycle::enter(hal, &mut self.state, State::Running);
        Ok(self.detected)
    }

    /// `serial8250_THRE_test()`: a real 16550 re-asserts the THRE interrupt
    /// whenever the transmitter is idle and the interrupt is enabled; one
    /// that does not has `UART_BUG_THRE` (`true`). The decision is
    /// [`thre_bug_decision`].
    async fn thre_test<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<bool> {
        self.wait_for_xmitr(hal, false).await?;
        self.regs.write(UART_IER, Ier::THRI.mask());
        hal.sleep(self.cfg.timeouts.thre_settle).await;
        let iir_noint1 = self.regs.read(UART_IIR) & Iir::NO_INT.mask() != 0;
        self.regs.write(UART_IER, 0);
        self.regs.write(UART_IER, Ier::THRI.mask());
        hal.sleep(self.cfg.timeouts.thre_settle).await;
        let iir_noint2 = self.regs.read(UART_IIR) & Iir::NO_INT.mask() != 0;
        self.regs.write(UART_IER, 0);
        let bug = thre_bug_decision(iir_noint1, iir_noint2);
        if bug {
            log!(
                hal,
                Debug,
                "THRE is not reasserted, kicking the UART on a timer is the caller's"
            );
        }
        Ok(bug)
    }

    /// `serial8250_iir_txen_test()`: enable the TX interrupt with an empty
    /// transmitter; if `IIR` shows nothing pending the chip has
    /// `UART_BUG_TXEN` (Intel SoL emulation and the like): `true`.
    fn iir_txen_test(&self) -> bool {
        self.regs.write(UART_IER, Ier::THRI.mask());
        let lsr_temt = self.regs.read(UART_LSR) & Lsr::TEMT.mask() != 0;
        let iir_noint = self.regs.read(UART_IIR) & Iir::NO_INT.mask() != 0;
        self.regs.write(UART_IER, 0);
        txen_bug_decision(lsr_temt, iir_noint)
    }

    /// `serial8250_do_shutdown()`: `IER = 0`, drop `OUT2`, release a break,
    /// clear the FIFOs, read `RX`. Synchronous; `hal` only observes the
    /// transition.
    pub fn shutdown<H: Diag + ?Sized>(&mut self, hal: &H) {
        self.ier = 0;
        self.regs.write(UART_IER, 0);
        self.mctrl.out2 = false;
        let mctrl = self.mctrl;
        self.set_mctrl(mctrl);
        let lcr = self.regs.read(UART_LCR) & !Lcr::SBC.mask();
        self.regs.write(UART_LCR, lcr);
        self.lcr &= !Lcr::SBC.mask();
        self.clear_fifos();
        self.regs.read(UART_RX);
        lifecycle::enter(hal, &mut self.state, State::Shutdown);
    }

    // ----- set_termios -------------------------------------------------------

    /// `serial8250_do_set_termios()`: program `line` at `baud` with
    /// (`crtscts`) or without hardware flow control.
    ///
    /// Computes `LCR` (`serial8250_compute_lcr()`) and the divisor
    /// (`serial8250_get_divisor()`; `Invalid::Baud` outside the port's
    /// range), lowers the receive trigger below 2400 baud
    /// (`serial8250_set_trigger_for_slow_speed()`), sets `MCR.AFE` on
    /// `UART_CAP_AFE` ports with flow control (`serial8250_set_afe()`),
    /// writes `IER` (`serial8250_set_ier()`: `MSI` with flow control unless
    /// `UART_BUG_NOMSR`), `EFR.CTS` on `UART_CAP_EFR` ports
    /// (`serial8250_set_efr()`), the divisor (`serial8250_do_set_divisor()`:
    /// `LCR = lcr | DLAB`, `DLL`, `DLM`; bank `0xe0` on NatSemi), `FCR`
    /// (`serial8250_set_fcr()`: the 16750 writes `FCR` before `LCR` so
    /// 64-byte mode takes, everyone else `LCR` then `FCR = ENABLE_FIFO`
    /// then `FCR = fcr`), and finally `MCR`.
    pub fn configure(&mut self, line: LineSettings, baud: u32, crtscts: bool) -> Result<Divisor> {
        let magic = self.cfg.flags.contains(PortFlags::MAGIC_MULTIPLIER);
        let Some(div) = divisor_for(
            self.cfg.uartclk,
            baud,
            magic,
            self.detected.bugs.contains(Bugs::QUOT),
        ) else {
            let r = self.cfg.baud_range();
            return Err(Invalid::Baud {
                baud,
                min: r.min,
                max: r.max,
            }
            .into());
        };
        self.lcr = line.lcr().0;
        self.line = line;
        self.baud = div.actual;

        // serial8250_set_trigger_for_slow_speed
        let pc = self.detected.port_type.config();
        self.fcr = pc.fcr;
        if self.detected.caps.contains(Caps::FIFO) && self.detected.fifo_size > 1 && baud < 2400 {
            self.fcr = (self.fcr & !Fcr::TRIGGER_MASK) | Fcr::TRIGGER_1;
        }
        // serial8250_set_afe
        if self.detected.caps.contains(Caps::AFE) {
            self.mcr &= !Mcr::AFE.mask();
            if crtscts {
                self.mcr |= Mcr::AFE.mask();
            }
        }
        // serial8250_set_ier
        let mut ier = self.ier & !Ier::MSI.mask();
        if crtscts && !self.detected.bugs.contains(Bugs::NOMSR) && self.cfg.irq {
            ier |= Ier::MSI.mask();
        }
        self.set_interrupts(Ier(ier));
        // serial8250_set_efr
        if self.detected.caps.contains(Caps::EFR) {
            let efr = if crtscts { Efr::CTS.mask() } else { 0 };
            self.regs.write(UART_LCR, UART_LCR_CONF_MODE_B);
            self.regs.write(UART_EFR, efr);
        }
        // serial8250_do_set_divisor
        if self.detected.caps.contains(Caps::NATSEMI) {
            self.regs.write(UART_LCR, 0xe0);
        } else {
            self.regs.write(UART_LCR, self.lcr | Lcr::DLAB_BIT);
        }
        self.regs.dl_write(div.quot);
        // serial8250_set_fcr
        let is_16750 = self.detected.port_type == PortType::Port16750;
        if is_16750 {
            self.regs.write(UART_FCR, self.fcr);
        }
        self.regs.write(UART_LCR, self.lcr);
        if !is_16750 {
            if self.fcr & Fcr::ENABLE_FIFO.mask() != 0 {
                self.regs.write(UART_FCR, Fcr::ENABLE_FIFO.mask());
            }
            self.regs.write(UART_FCR, self.fcr);
        }
        let mctrl = self.mctrl;
        self.set_mctrl(mctrl);
        Ok(div)
    }

    /// Read the divisor latch back (`autoconfig_read_divisor_id()`'s
    /// access pattern: `LCR = lcr | DLAB`, read, restore). A diagnostic;
    /// not on the data path.
    pub fn read_divisor(&self) -> u16 {
        self.regs.write(UART_LCR, self.lcr | Lcr::DLAB_BIT);
        let q = self.regs.dl_read();
        self.regs.write(UART_LCR, self.lcr);
        q
    }

    // ----- waiting -----------------------------------------------------------

    /// `serial8250_wait_for_xmitr()`: wait for `LSR.THRE` (and `TEMT` when
    /// `both`) within [`xmitr_timeout`](Self::xmitr_timeout), then, if
    /// flow control is on (`AFE` programmed) wait up to `Timeouts::cts` for
    /// `MSR.CTS`. An `LSR` of all ones is [`Error::Gone`]. The error bits
    /// and modem deltas the polls read are kept for the next
    /// [`read_byte`](Self::read_byte) / [`modem_status`](Self::modem_status),
    /// as `serial_lsr_in()` and `msr_saved_flags` do.
    pub async fn wait_for_xmitr<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        both: bool,
    ) -> Result<Lsr> {
        let bits = if both {
            Lsr::BOTH_EMPTY
        } else {
            Lsr::THRE.mask()
        };
        let bound = self.cfg.timeouts.xmitr.with_limit(self.xmitr_timeout());
        let regs = &self.regs;
        let mut saved = self.lsr_saved;
        let r = wait::until(hal, Wait::TxEmpty, bound, || {
            let raw = regs.read(UART_LSR);
            if raw == 0xff {
                return Some(Err(Error::Gone));
            }
            let lsr = raw | saved;
            saved = lsr & Lsr::BRK_ERROR_BITS;
            (lsr & bits == bits).then_some(Ok(Lsr(lsr)))
        })
        .await;
        self.lsr_saved = saved;
        let lsr = r??;
        if self.flow_control_active() {
            let mut msr_saved = self.msr_saved;
            let r = wait::until(hal, Wait::Cts, self.cfg.timeouts.cts, || {
                let msr = regs.read(UART_MSR);
                msr_saved |= msr & Msr::ANY_DELTA;
                (msr & Msr::CTS.mask() != 0).then_some(())
            })
            .await;
            self.msr_saved = msr_saved;
            r?;
        }
        Ok(lsr)
    }

    /// Is hardware flow control programmed (`UPSTAT_AUTOCTS`-ish: `MCR.AFE`
    /// on an `AFE` port)?
    #[must_use]
    pub fn flow_control_active(&self) -> bool {
        self.mcr & Mcr::AFE.mask() != 0
    }

    /// `serial8250_put_poll_char()` without the `IER` dance: wait for
    /// `THRE`, write the byte. For consoles and tests.
    pub async fn write_byte_blocking<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        byte: u8,
    ) -> Result<()> {
        self.wait_for_xmitr(hal, false).await?;
        self.write_byte(byte);
        Ok(())
    }

    /// Wait up to `limit` for a received byte (`serial8250_get_poll_char()`
    /// shape, bounded; polled at `Timeouts::xmitr`'s interval).
    pub async fn read_byte_blocking<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        limit: Duration,
    ) -> Result<(u8, crate::wire::RxStatus)> {
        let bound = self.cfg.timeouts.xmitr.with_limit(limit);
        let regs = &self.regs;
        let mut saved = self.lsr_saved;
        let r = wait::until(hal, Wait::RxReady, bound, || {
            let raw = regs.read(UART_LSR);
            if raw == 0xff {
                return Some(Err(Error::Gone));
            }
            // serial_lsr_in(): the error bits belong to the byte read next.
            let lsr = raw | saved;
            saved = lsr & Lsr::BRK_ERROR_BITS;
            (lsr & (Lsr::DR.mask() | Lsr::BI.mask()) != 0).then_some(Ok(()))
        })
        .await;
        self.lsr_saved = saved;
        r??;
        Ok(self
            .read_byte()
            .unwrap_or((0, crate::wire::RxStatus::default())))
    }

    /// Does the divisor fit (a check for callers programming one directly)?
    #[must_use]
    pub const fn divisor_fits(quot: u32) -> bool {
        quot >= 1 && quot <= UART_DIV_MAX
    }
}

/// `serial8250_THRE_test()`'s verdict: `UART_BUG_THRE` when the first
/// enable raised the interrupt but re-enabling it did not.
#[inline]
#[must_use]
pub const fn thre_bug_decision(iir_noint1: bool, iir_noint2: bool) -> bool {
    !iir_noint1 && iir_noint2
}

/// `serial8250_iir_txen_test()`'s verdict: `UART_BUG_TXEN` when the
/// transmitter is empty yet enabling the interrupt shows nothing pending.
#[inline]
#[must_use]
pub const fn txen_bug_decision(lsr_temt: bool, iir_noint: bool) -> bool {
    lsr_temt && iir_noint
}

/// 16C950 indexed registers (`serial_reg.h`).
const UART_ICR: u8 = 0x05;
const UART_ACR: u8 = 0x00;
const UART_CSR: u8 = 0x0c;
const UART_ID1: u8 = 0x08;
const UART_ID2: u8 = 0x09;
const UART_ID3: u8 = 0x0a;
const UART_REV: u8 = 0x0b;
const UART_ACR_ICRRD: u8 = 0x40;
