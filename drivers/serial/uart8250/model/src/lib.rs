//! # halos-uart8250-model
//!
//! A software 8250-family UART implementing [`sim::Device`], written
//! from the PC16550D datasheet and checked against QEMU's
//! `hw/char/serial.c` where the datasheet is silent, for exercising
//! `halos-uart8250` against something that behaves like silicon:
//!
//! * the eight byte registers at `n << regshift`, `LCR.DLAB` banking of
//!   the divisor latch, the scratch register (16450 and later), `IER`
//!   write masks per chip;
//! * the FIFO identification codes in `IIR[7:6]` exactly as the chips
//!   answer `FCR.ENABLE_FIFO` (8250/16450 `0x00`, 16550 `0x80`, 16550A
//!   `0xc0`, 16750 `0xe0` in 64-byte mode, which only takes with `DLAB`);
//! * transmit timing under virtual time: the holding register (or FIFO)
//!   feeds a shift register that takes one frame (`frame_bits / baud` at
//!   the programmed divisor) per byte; `THRE`/`TEMT` follow;
//! * the receive FIFO with per-byte error flags, the trigger levels of
//!   `uart_config[PORT_16550A].rxtrig_bytes`, overrun, the character
//!   timeout interrupt, `FIFOE`;
//! * `IIR` priority (`RLSI > RDI/timeout > THRI > MSI`), the `THRI`
//!   edge semantics the Linux THRE test relies on (asserted when the
//!   holding register empties and when `IER.THRI` is turned on with it
//!   empty; cleared by reading `IIR` or writing `THR`);
//! * `MCR.LOOP`: transmitted bytes arrive on the receiver after their
//!   frame time, `MSR` mirrors `RTS→CTS`, `DTR→DSR`, `OUT1→RI`,
//!   `OUT2→DCD` with delta bits;
//! * `MCR.OUT2` gating the interrupt line as on a PC;
//! * fault injection: no port (`IER` dead), no loopback, `THRE` stuck,
//!   no `THRE` re-assertion (Linux `UART_BUG_THRE`), no TX interrupt on
//!   enable (`UART_BUG_TXEN`), a device that vanishes.
//!
//! The model decodes `LCR`, `FCR`, `IIR` and the divisor with
//! `uart8250::regs`/`wire`; everything about *behaviour* is written
//! here independently so the two check each other.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::VecDeque;
use std::time::Duration;

use hw::Instant;
use sim::{Ctx, Device, Presence, Width};
use uart8250::regs::{
    Fcr, Ier, Iir, Lcr, Lsr, Mcr, Msr, UART_DLL, UART_DLM, UART_FCR, UART_IER, UART_IIR, UART_LCR,
    UART_LSR, UART_MCR, UART_MSR, UART_RX, UART_SCR, UART_TX,
};
use uart8250::wire::{LineSettings, Mctrl};

/// Which chip the model behaves as.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Chip {
    /// No scratch register, no FIFO.
    U8250,
    /// Scratch register, no FIFO.
    U16450,
    /// A FIFO that identifies as broken (`IIR[7:6] == 0x80`); behaves as
    /// a 16450 otherwise.
    U16550,
    /// 16-byte FIFOs (QEMU's `serial.c`).
    U16550A,
    /// 64-byte FIFOs with the `FCR` bit 5 / `DLAB` rule, `IER` sleep bit.
    U16750,
}

/// Static properties.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// The chip.
    pub chip: Chip,
    /// Register `n` at byte offset `n << regshift`.
    pub regshift: u8,
    /// Reference clock in Hz.
    pub uartclk: u32,
    /// FIFO depth when the chip has one (`None` = the chip's: 16 or 64).
    pub fifo_depth: Option<u16>,
    /// `MCR.OUT2` must be set for the interrupt line to be driven (a PC).
    pub out2_gates_irq: bool,
    /// Initial modem input levels (CTS, DSR, RI, DCD) when not in loopback.
    pub inputs: Inputs,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            chip: Chip::U16550A,
            regshift: 0,
            uartclk: 1_843_200,
            fifo_depth: None,
            out2_gates_irq: true,
            inputs: Inputs::default(),
        }
    }
}

/// The modem input lines as the cable drives them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Inputs {
    /// CTS.
    pub cts: bool,
    /// DSR.
    pub dsr: bool,
    /// RI.
    pub ri: bool,
    /// DCD.
    pub dcd: bool,
}

impl Inputs {
    fn msr_levels(self) -> u8 {
        let mut v = 0;
        if self.cts {
            v |= Msr::CTS.mask();
        }
        if self.dsr {
            v |= Msr::DSR.mask();
        }
        if self.ri {
            v |= Msr::RI.mask();
        }
        if self.dcd {
            v |= Msr::DCD.mask();
        }
        v
    }
}

/// A misbehaviour to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `IER` does not hold what is written (nothing at this address but
    /// bus float): `autoconfig` must say `NoPort`.
    IerDead,
    /// `MCR.LOOP` does not mirror the outputs into `MSR`.
    NoLoopback,
    /// `LSR.THRE`/`TEMT` never set: the transmitter is stuck.
    ThreStuck,
    /// Re-enabling `IER.THRI` with an empty transmitter does not re-assert
    /// the interrupt (Linux `UART_BUG_THRE`).
    NoThreReassert,
    /// Enabling `IER.THRI` with an empty transmitter shows nothing in `IIR`
    /// (Linux `UART_BUG_TXEN`, the Intel SoL emulation).
    TxenNoIrq,
}

/// Error flags to attach to an injected received byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxError {
    /// Parity error.
    pub parity: bool,
    /// Framing error.
    pub framing: bool,
    /// Break (the byte is forced to zero).
    pub brk: bool,
}

impl RxError {
    fn lsr_bits(self) -> u8 {
        let mut v = 0;
        if self.parity {
            v |= Lsr::PE.mask();
        }
        if self.framing {
            v |= Lsr::FE.mask();
        }
        if self.brk {
            v |= Lsr::BI.mask();
        }
        v
    }
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Bytes written to `THR`.
    pub tx_written: u64,
    /// Bytes that finished shifting out.
    pub tx_sent: u64,
    /// Bytes dropped because the transmit FIFO was full.
    pub tx_dropped: u64,
    /// Bytes read from `RX`.
    pub rx_read: u64,
    /// Receive overruns.
    pub rx_overruns: u64,
    /// `FCR` writes with `CLEAR_RCVR` or `CLEAR_XMIT`.
    pub fifo_clears: u64,
    /// Register accesses of a width other than the model's.
    pub bad_width: u64,
    /// Accesses to offsets that are not a register.
    pub bad_offset: u64,
}

/// The model.
#[derive(Debug)]
pub struct Uart8250Model {
    cfg: ModelConfig,
    now: Instant,
    presence: Presence,
    faults: Vec<Fault>,
    stats: Stats,
    // Registers.
    ier: u8,
    lcr: u8,
    mcr: u8,
    scr: u8,
    dll: u8,
    dlm: u8,
    fcr: u8,
    fifo_enabled: bool,
    fifo64: bool,
    // Transmitter.
    tx_fifo: VecDeque<u8>,
    tsr: Option<u8>,
    tsr_done: Instant,
    thri_pending: bool,
    /// Has `IER.THRI` been enabled with an empty transmitter yet (for
    /// `Fault::NoThreReassert`)?
    thre_seen: bool,
    /// Has `THR` been written since `IER.THRI` was last enabled (for
    /// `Fault::TxenNoIrq`: such a chip only reports `THRI` after a real
    /// transmission)?
    tx_since_enable: bool,
    tx_out: Vec<u8>,
    // Receiver.
    rx_fifo: VecDeque<(u8, u8)>,
    /// Error bits latched for `LSR` (cleared on read).
    lsr_err: u8,
    rx_last: Instant,
    // Modem status.
    msr_levels: u8,
    msr_delta: u8,
}

impl Uart8250Model {
    /// A model with `cfg`.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let levels = cfg.inputs.msr_levels();
        let presence = Presence::new(8 << cfg.regshift);
        Self {
            cfg,
            now: Instant::ZERO,
            presence,
            faults: Vec::new(),
            stats: Stats::default(),
            ier: 0,
            lcr: 0,
            mcr: 0,
            scr: 0,
            dll: 0x0c,
            dlm: 0,
            fcr: 0,
            fifo_enabled: false,
            fifo64: false,
            tx_fifo: VecDeque::new(),
            tsr: None,
            tsr_done: Instant::ZERO,
            thri_pending: false,
            thre_seen: false,
            tx_since_enable: false,
            tx_out: Vec::new(),
            rx_fifo: VecDeque::new(),
            lsr_err: 0,
            rx_last: Instant::ZERO,
            msr_levels: levels,
            msr_delta: 0,
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Counters.
    #[must_use]
    pub fn stats(&self) -> Stats {
        self.stats
    }
    /// Inject a fault (stays until [`clear_faults`](Self::clear_faults)).
    pub fn inject(&mut self, f: Fault) {
        if !self.faults.contains(&f) {
            self.faults.push(f);
        }
    }
    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }
    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }
    /// Leave the bus: every read answers all ones, writes are dropped.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// Bytes that finished transmitting (not in loopback), in order; drained.
    pub fn take_tx(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.tx_out)
    }
    /// Bytes waiting in the transmit holding register / FIFO.
    #[must_use]
    pub fn tx_pending(&self) -> usize {
        self.tx_fifo.len() + usize::from(self.tsr.is_some())
    }
    /// Bytes waiting in the receive FIFO.
    #[must_use]
    pub fn rx_pending(&self) -> usize {
        self.rx_fifo.len()
    }

    /// Deliver bytes from the line into the receiver, error-free.
    pub fn push_rx(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.receive(b, 0);
        }
    }
    /// Deliver one byte with error flags.
    pub fn push_rx_with(&mut self, byte: u8, err: RxError) {
        let b = if err.brk { 0 } else { byte };
        self.receive(b, err.lsr_bits());
    }
    /// Deliver a break.
    pub fn push_break(&mut self) {
        self.receive(0, Lsr::BI.mask());
    }
    /// Drive the modem input lines (ignored while in loopback).
    pub fn set_inputs(&mut self, inputs: Inputs) {
        self.cfg.inputs = inputs;
        if self.mcr & Mcr::LOOP.mask() == 0 {
            self.update_msr_levels(inputs.msr_levels());
        }
    }

    // ----- shadows the driver should have produced -----------------------------

    /// The current `IER`.
    #[must_use]
    pub fn ier(&self) -> Ier {
        Ier(self.ier)
    }
    /// The current `LCR`.
    #[must_use]
    pub fn lcr(&self) -> Lcr {
        Lcr(self.lcr)
    }
    /// The current `MCR`.
    #[must_use]
    pub fn mcr(&self) -> Mcr {
        Mcr(self.mcr)
    }
    /// The last `FCR` written.
    #[must_use]
    pub fn fcr(&self) -> Fcr {
        Fcr(self.fcr)
    }
    /// Is the FIFO enabled?
    #[must_use]
    pub fn fifo_enabled(&self) -> bool {
        self.fifo_enabled
    }
    /// The divisor latch.
    #[must_use]
    pub fn divisor(&self) -> u16 {
        u16::from(self.dll) | (u16::from(self.dlm) << 8)
    }
    /// The baud rate the latch selects (`uartclk / (16 × divisor)`; a zero
    /// divisor is treated as 1 so time still moves).
    #[must_use]
    pub fn baud(&self) -> u32 {
        self.cfg.uartclk / (16 * u32::from(self.divisor().max(1)))
    }
    /// The line settings `LCR` selects.
    #[must_use]
    pub fn line(&self) -> LineSettings {
        LineSettings::from_lcr(Lcr(self.lcr))
    }
    /// One frame at the current settings.
    #[must_use]
    pub fn frame_time(&self) -> Duration {
        Duration::from_nanos(self.line().frame_time_ns(self.baud()).max(1))
    }

    // ----- internals ---------------------------------------------------------

    fn has_fifo_hw(&self) -> bool {
        matches!(self.cfg.chip, Chip::U16550A | Chip::U16750)
    }

    fn fifo_depth(&self) -> usize {
        if !self.fifo_enabled || !self.has_fifo_hw() {
            return 1;
        }
        if let Some(d) = self.cfg.fifo_depth {
            return usize::from(d.max(1));
        }
        if self.cfg.chip == Chip::U16750 && self.fifo64 {
            64
        } else {
            16
        }
    }

    fn rx_trigger(&self) -> usize {
        if !self.fifo_enabled || !self.has_fifo_hw() {
            return 1;
        }
        let idx = usize::from(Fcr::r_trig_bits(self.fcr));
        let table: [usize; 4] = match self.cfg.chip {
            Chip::U16750 if self.fifo64 => [1, 16, 32, 56],
            _ => [1, 4, 8, 14],
        };
        table[idx]
    }

    fn ier_mask(&self) -> u8 {
        match self.cfg.chip {
            Chip::U16750 => 0x1f,
            _ => 0x0f,
        }
    }

    fn receive(&mut self, byte: u8, flags: u8) {
        if !self.presence.is_present() {
            return;
        }
        if self.rx_fifo.len() >= self.fifo_depth() {
            // Overrun: the FIFO keeps what it has, the new byte is lost
            // (PC16550D §8.5: "the character in the shift register is
            // overwritten").
            self.lsr_err |= Lsr::OE.mask();
            self.stats.rx_overruns += 1;
            return;
        }
        let was_empty = self.rx_fifo.is_empty();
        self.rx_fifo.push_back((byte, flags));
        if was_empty {
            self.lsr_err |= flags;
        }
        self.rx_last = self.now;
    }

    fn update_msr_levels(&mut self, levels: u8) {
        let changed = (levels ^ self.msr_levels) & Msr::STATUS_BITS;
        if changed & Msr::CTS.mask() != 0 {
            self.msr_delta |= Msr::DCTS.mask();
        }
        if changed & Msr::DSR.mask() != 0 {
            self.msr_delta |= Msr::DDSR.mask();
        }
        if changed & Msr::RI.mask() != 0 && levels & Msr::RI.mask() == 0 {
            // TERI: trailing edge only.
            self.msr_delta |= Msr::TERI.mask();
        }
        if changed & Msr::DCD.mask() != 0 {
            self.msr_delta |= Msr::DDCD.mask();
        }
        self.msr_levels = levels;
    }

    fn apply_mcr_to_msr(&mut self) {
        let levels = if self.mcr & Mcr::LOOP.mask() != 0 && !self.has(Fault::NoLoopback) {
            Mctrl::from_mcr(Mcr(self.mcr)).loopback_msr_levels().0
        } else {
            self.cfg.inputs.msr_levels()
        };
        self.update_msr_levels(levels);
    }

    fn thre(&self) -> bool {
        !self.has(Fault::ThreStuck) && self.tx_fifo.is_empty()
    }

    fn lsr_value(&self) -> u8 {
        let mut v = self.lsr_err;
        if !self.rx_fifo.is_empty() {
            v |= Lsr::DR.mask();
        }
        if self.thre() {
            v |= Lsr::THRE.mask();
            if self.tsr.is_none() {
                v |= Lsr::TEMT.mask();
            }
        }
        if self.fifo_enabled
            && self.has_fifo_hw()
            && self
                .rx_fifo
                .iter()
                .any(|(_, f)| *f & Lsr::BRK_ERROR_BITS != 0)
        {
            v |= Lsr::FIFOE.mask();
        }
        v
    }

    fn rx_timeout_pending(&self) -> bool {
        self.fifo_enabled
            && self.has_fifo_hw()
            && !self.rx_fifo.is_empty()
            && self.rx_fifo.len() < self.rx_trigger()
            && self.now.since(self.rx_last) >= self.frame_time() * 4
    }

    /// The interrupt id bits (`IIR[3:0]`), by priority.
    fn iir_id(&self) -> u8 {
        let ier = self.ier;
        if ier & Ier::RLSI.mask() != 0 && self.lsr_err & Lsr::BRK_ERROR_BITS != 0 {
            return 0x06;
        }
        if ier & Ier::RDI.mask() != 0 {
            if self.rx_fifo.len() >= self.rx_trigger() {
                return 0x04;
            }
            if self.rx_timeout_pending() {
                return 0x0c;
            }
        }
        if ier & Ier::THRI.mask() != 0
            && self.thri_pending
            && self.thre()
            && (!self.has(Fault::TxenNoIrq) || self.tx_since_enable)
        {
            return 0x02;
        }
        if ier & Ier::MSI.mask() != 0 && self.msr_delta != 0 {
            return 0x00;
        }
        0x01
    }

    fn iir_fifo_bits(&self) -> u8 {
        match self.cfg.chip {
            Chip::U8250 | Chip::U16450 => 0,
            Chip::U16550 => {
                if self.fifo_enabled {
                    Iir::FIFO_ENABLED_16550
                } else {
                    0
                }
            }
            Chip::U16550A => {
                if self.fifo_enabled {
                    Iir::FIFO_ENABLED_16550A
                } else {
                    0
                }
            }
            Chip::U16750 => {
                if self.fifo_enabled && self.fifo64 {
                    Iir::FIFO_ENABLED_16750
                } else if self.fifo_enabled {
                    Iir::FIFO_ENABLED_16550A
                } else {
                    0
                }
            }
        }
    }

    fn iir_value(&self) -> u8 {
        self.iir_id() | self.iir_fifo_bits()
    }

    /// Is an interrupt pending (before the `OUT2` gate)?
    #[must_use]
    pub fn irq_pending(&self) -> bool {
        self.iir_id() & 1 == 0
    }

    fn start_tsr_if_free(&mut self) {
        if self.tsr.is_none()
            && let Some(b) = self.tx_fifo.pop_front()
        {
            self.tsr = Some(b);
            self.tsr_done = self.now + self.frame_time();
            if self.tx_fifo.is_empty() {
                self.thri_pending = true;
            }
        }
    }

    fn advance(&mut self, now: Instant) {
        self.now = self.now.max(now);
        loop {
            match self.tsr {
                Some(b) if self.now >= self.tsr_done => {
                    self.tsr = None;
                    self.stats.tx_sent += 1;
                    if self.mcr & Mcr::LOOP.mask() != 0 {
                        self.receive(b, 0);
                    } else {
                        self.tx_out.push(b);
                    }
                    self.start_tsr_if_free();
                }
                _ => break,
            }
        }
    }

    fn write_reg(&mut self, reg: u8, v: u8) {
        let dlab = self.lcr & Lcr::DLAB_BIT != 0;
        match reg {
            UART_DLL if dlab => self.dll = v,
            UART_TX => {
                self.stats.tx_written += 1;
                self.thri_pending = false;
                self.tx_since_enable = true;
                let depth = self.fifo_depth();
                if self.tx_fifo.len() >= depth {
                    // Holding register overwritten / FIFO full: lost.
                    self.stats.tx_dropped += 1;
                } else {
                    self.tx_fifo.push_back(v);
                }
                self.start_tsr_if_free();
            }
            UART_DLM if dlab => self.dlm = v,
            UART_IER => {
                if self.has(Fault::IerDead) {
                    return;
                }
                let new = v & self.ier_mask();
                let thri_on = new & Ier::THRI.mask() != 0 && self.ier & Ier::THRI.mask() == 0;
                self.ier = new;
                if thri_on {
                    self.tx_since_enable = false;
                }
                if thri_on && self.thre() {
                    // A real 16550 raises THRI whenever it is enabled with
                    // an empty holding register.
                    let reassert_ok = !self.has(Fault::NoThreReassert) || !self.thre_seen;
                    if !self.has(Fault::TxenNoIrq) && reassert_ok {
                        self.thri_pending = true;
                    }
                    self.thre_seen = true;
                }
            }
            UART_FCR => {
                // FCR. EFR writes (LCR == 0xbf) land here on chips without one.
                let was = self.fifo_enabled;
                let enable = v & Fcr::ENABLE_FIFO.mask() != 0;
                self.fifo_enabled = enable && !matches!(self.cfg.chip, Chip::U8250 | Chip::U16450);
                if self.fifo_enabled != was
                    || v & (Fcr::CLEAR_RCVR.mask() | Fcr::CLEAR_XMIT.mask()) != 0
                {
                    if v & Fcr::CLEAR_RCVR.mask() != 0 || self.fifo_enabled != was {
                        self.rx_fifo.clear();
                        self.lsr_err &= !(Lsr::BRK_ERROR_BITS);
                    }
                    if v & Fcr::CLEAR_XMIT.mask() != 0 || self.fifo_enabled != was {
                        self.tx_fifo.clear();
                        self.thri_pending = true;
                    }
                    if v & (Fcr::CLEAR_RCVR.mask() | Fcr::CLEAR_XMIT.mask()) != 0 {
                        self.stats.fifo_clears += 1;
                    }
                }
                if self.cfg.chip == Chip::U16750 {
                    // Bit 5 is only writable with DLAB set (TI16C750 §FCR).
                    if dlab {
                        self.fifo64 = v & Fcr::FCR7_64BYTE != 0;
                    }
                } else {
                    self.fifo64 = false;
                }
                self.fcr = if self.has_fifo_hw() { v } else { 0 };
            }
            UART_LCR => self.lcr = v,
            UART_MCR => {
                self.mcr = v & 0x1f;
                self.apply_mcr_to_msr();
            }
            UART_LSR | UART_MSR => {
                // LSR/MSR are read-only (QEMU ignores writes, as do the chips).
            }
            UART_SCR => {
                if self.cfg.chip != Chip::U8250 {
                    self.scr = v;
                }
            }
            _ => self.stats.bad_offset += 1,
        }
    }

    fn read_reg(&mut self, reg: u8) -> u8 {
        let dlab = self.lcr & Lcr::DLAB_BIT != 0;
        match reg {
            UART_DLL if dlab => self.dll,
            UART_RX => {
                let Some((b, _)) = self.rx_fifo.pop_front() else {
                    return 0;
                };
                self.stats.rx_read += 1;
                self.rx_last = self.now;
                // The next byte's flags become visible.
                if let Some((_, f)) = self.rx_fifo.front() {
                    self.lsr_err |= *f;
                }
                b
            }
            UART_DLM if dlab => self.dlm,
            UART_IER => {
                if self.has(Fault::IerDead) {
                    0
                } else {
                    self.ier
                }
            }
            UART_IIR => {
                let v = self.iir_value();
                if v & 0x0f == 0x02 {
                    self.thri_pending = false;
                }
                v
            }
            UART_LCR => self.lcr,
            UART_MCR => self.mcr,
            UART_LSR => {
                let v = self.lsr_value();
                self.lsr_err = 0;
                v
            }
            UART_MSR => {
                let v = self.msr_levels | self.msr_delta;
                self.msr_delta = 0;
                v
            }
            UART_SCR => {
                if self.cfg.chip == Chip::U8250 {
                    0
                } else {
                    self.scr
                }
            }
            _ => {
                self.stats.bad_offset += 1;
                0
            }
        }
    }

    fn reg_of(&mut self, offset: usize, width: Width) -> Option<u8> {
        let shift = usize::from(self.cfg.regshift);
        if offset & ((1 << shift) - 1) != 0 {
            self.stats.bad_offset += 1;
            return None;
        }
        let expected = match self.cfg.regshift {
            0 => Width::W8,
            1 => Width::W16,
            _ => Width::W32,
        };
        if width != expected && !(self.cfg.regshift == 0 && width == Width::W8) {
            self.stats.bad_width += 1;
        }
        let reg = offset >> shift;
        if reg > 7 {
            self.stats.bad_offset += 1;
            return None;
        }
        Some(reg as u8)
    }
}

impl Device for Uart8250Model {
    fn mmio_read(&mut self, _cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if !self.presence.is_present() {
            return width.mask();
        }
        match self.reg_of(offset, width) {
            Some(reg) => u64::from(self.read_reg(reg)),
            None => 0,
        }
    }

    fn mmio_write(&mut self, _cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.is_present() {
            return;
        }
        if let Some(reg) = self.reg_of(offset, width) {
            self.write_reg(reg, value as u8);
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.advance(now);
        if self.tsr.is_some() {
            return Some(self.tsr_done);
        }
        if self.fifo_enabled && !self.rx_fifo.is_empty() && !self.rx_timeout_pending() {
            return Some(self.rx_last + self.frame_time() * 4);
        }
        None
    }

    fn irq_asserted(&self) -> bool {
        if !self.presence.is_present() {
            return false;
        }
        let gate = !self.cfg.out2_gates_irq || self.mcr & Mcr::OUT2.mask() != 0;
        gate && self.irq_pending()
    }
}
