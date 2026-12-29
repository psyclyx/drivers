//! # halos-pl011-model
//!
//! A software PL011 implementing [`sim::Device`], derived from the
//! PrimeCell UART TRM (ARM DDI 0183) and checked against QEMU's
//! `hw/char/pl011.c`:
//!
//! * transmit and receive FIFOs of the configured depth (one entry with
//!   `LCRH.FEN` clear), `FR` computed from them;
//! * transmission timed under virtual time from the programmed divisors:
//!   each character takes `frame_bits × 16 × (IBRD + FBRD/64) / uartclk`
//!   (×8 with the ST `OVSFACT`), so the driver's baud arithmetic is checked
//!   end to end and `FR.BUSY` means what it means;
//! * the interrupts: `RX` at the `IFLS` trigger, `TX` at or below it, `RT`
//!   after 32 bit periods of receive idleness, the four error bits, the
//!   modem deltas; `MIS = RIS & IMSC`, `ICR` write-one-to-clear;
//! * the ARM layout (one `LCRH`) and the ST layout (`LCRH_RX`/`LCRH_TX`),
//!   each with its `PeriphID`;
//! * host access: inject received bytes with error flags, read what was
//!   transmitted, drive the modem lines;
//! * fault injection: a transmitter that never drains, a vanished cell.
//!
//! The model decodes `LCRH` with the driver's `wire::line` and `CR`/`Irq`
//! with its `regs`; the behaviour is written here independently.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::VecDeque;
use std::time::Duration;

use hw::Instant;
use hw::amba::{AMBA_CID, PCELL_ID, PERIPH_ID};
use pl011::regs::{self, Cr, Ifls, Irq, LcrH};
use pl011::wire::LineControl;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};

/// Which silicon the model presents.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variant {
    /// ARM PL011, `PeriphID 0x00041011` with the given revision (QEMU: 1,
    /// 16-deep FIFOs; revision 3 and up have 32).
    Arm {
        /// `PeriphID` revision field.
        rev: u8,
    },
    /// ST derivative, `PeriphID 0x00380802`, 64-deep FIFOs, split `LCRH`.
    St,
}

/// What the model looks like at reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// The silicon.
    pub variant: Variant,
    /// The reference clock in Hz (QEMU `virt`: 24 MHz).
    pub uartclk: u32,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            variant: Variant::Arm { rev: 1 },
            uartclk: 24_000_000,
        }
    }
}

/// Faults a test can inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The transmitter stops shifting: `BUSY` stays set, nothing leaves.
    TxStuck,
}

/// Receive-side error flags attached to an injected character.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxFlags {
    /// Framing error.
    pub fe: bool,
    /// Parity error.
    pub pe: bool,
    /// Break.
    pub be: bool,
    /// Overrun.
    pub oe: bool,
}

/// The modem status inputs the model drives (`FR.CTS`, `FR.DSR`, `FR.DCD`, `FR.RI`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Modem {
    /// Clear to send.
    pub cts: bool,
    /// Data set ready.
    pub dsr: bool,
    /// Data carrier detect.
    pub dcd: bool,
    /// Ring indicator.
    pub ri: bool,
}

/// The UART.
#[derive(Debug, Clone)]
pub struct Pl011Model {
    cfg: ModelConfig,
    now: Instant,
    bus: Presence,
    tx_stuck: bool,
    /// Received words (data + flags) waiting for the driver.
    rx: VecDeque<u32>,
    /// Characters queued to transmit with the virtual time they finish.
    tx: VecDeque<(u8, Instant)>,
    transmitted: Vec<u8>,
    last_tx_finish: Instant,
    last_rx_at: Option<Instant>,
    /// A character arrived since the last tick; its arrival time is the
    /// next tick (the host does not know virtual time when it injects).
    rx_fresh: bool,
    ibrd: u32,
    fbrd: u32,
    lcrh_rx: u32,
    lcrh_tx: u32,
    cr: u32,
    ifls: u32,
    imsc: u32,
    /// Sticky raw bits: errors, receive timeout, modem deltas.
    ris_sticky: u32,
    rsr: u32,
    dmacr: u32,
    ilpr: u32,
    /// `FR` modem inputs: CTS, DSR, DCD (bits 0..3) and RI (bit 8).
    modem: u32,
    fired: u32,
    last_mis: bool,
}

impl Pl011Model {
    /// A cell at virtual time zero: FIFOs empty, UART disabled, 8N1 FIFOs
    /// off (`LCRH = 0`), as after reset.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            now: Instant::ZERO,
            bus: Presence::new(regs::SIZE),
            tx_stuck: false,
            rx: VecDeque::new(),
            tx: VecDeque::new(),
            transmitted: Vec::new(),
            last_tx_finish: Instant::ZERO,
            last_rx_at: None,
            rx_fresh: false,
            ibrd: 0,
            fbrd: 0,
            lcrh_rx: 0,
            lcrh_tx: 0,
            cr: 0x300,
            ifls: 0x12,
            imsc: 0,
            ris_sticky: 0,
            rsr: 0,
            dmacr: 0,
            ilpr: 0,
            modem: 0,
            fired: 0,
            last_mis: false,
        }
    }
    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject a fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::TxStuck => self.tx_stuck = true,
        }
    }
    /// Remove the cell from the bus: every read returns all ones.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// Deliver `bytes` on the receive line, no errors.
    pub fn inject_rx(&mut self, bytes: &[u8]) {
        for b in bytes {
            self.inject_rx_with(*b, RxFlags::default());
        }
    }
    /// Deliver one character with error flags. A full FIFO drops the
    /// character and marks the newest entry with an overrun, as the TRM
    /// describes.
    pub fn inject_rx_with(&mut self, byte: u8, f: RxFlags) {
        let word = u32::from(byte)
            | u32::from(f.fe) << 8
            | u32::from(f.pe) << 9
            | u32::from(f.be) << 10
            | u32::from(f.oe) << 11;
        if self.rx.len() >= self.fifo_depth() {
            if let Some(last) = self.rx.back_mut() {
                *last |= 1 << 11;
            }
            self.ris_sticky |= Irq::OE.mask();
        } else {
            self.rx.push_back(word);
            self.ris_sticky |= (word >> 8 & 0xf) << 7;
        }
        self.rx_fresh = true;
        self.update_edges();
    }
    /// Deliver a break condition (a zero character with `BE`).
    pub fn inject_break(&mut self) {
        self.inject_rx_with(
            0,
            RxFlags {
                be: true,
                ..RxFlags::default()
            },
        );
    }
    /// Drive the modem inputs.
    pub fn set_modem(&mut self, m: Modem) {
        let new =
            u32::from(m.cts) | u32::from(m.dsr) << 1 | u32::from(m.dcd) << 2 | u32::from(m.ri) << 8;
        let delta = new ^ self.modem;
        // Modem interrupt bits: RI 0, CTS 1, DCD 2, DSR 3.
        if delta & (1 << 8) != 0 {
            self.ris_sticky |= Irq::RIM.mask();
        }
        if delta & 1 != 0 {
            self.ris_sticky |= Irq::CTSM.mask();
        }
        if delta & 4 != 0 {
            self.ris_sticky |= Irq::DCDM.mask();
        }
        if delta & 2 != 0 {
            self.ris_sticky |= Irq::DSRM.mask();
        }
        self.modem = new;
        self.update_edges();
    }
    /// Everything transmitted so far, in order.
    #[must_use]
    pub fn transmitted(&self) -> &[u8] {
        &self.transmitted
    }
    /// Take the transmitted bytes, leaving the record empty.
    pub fn take_transmitted(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.transmitted)
    }
    /// Characters still in the transmit FIFO or shifting out.
    #[must_use]
    pub fn tx_pending(&self) -> usize {
        self.tx.len()
    }
    /// Characters waiting in the receive FIFO.
    #[must_use]
    pub fn rx_pending(&self) -> usize {
        self.rx.len()
    }
    /// How many times `MIS` went from zero to non-zero.
    #[must_use]
    pub fn fired(&self) -> u32 {
        self.fired
    }
    /// The picoseconds one bit takes at the programmed divisors (zero
    /// when they are not programmed): `quot / 64 × samples / uartclk`.
    #[must_use]
    pub fn bit_ps(&self) -> u64 {
        let quot = u64::from(self.ibrd) * 64 + u64::from(self.fbrd);
        if quot == 0 || self.cfg.uartclk == 0 {
            return 0;
        }
        let ovs = self.cfg.variant == Variant::St && Cr(self.cr).is_set(Cr::OVSFACT);
        let samples: u64 = if ovs { 8 } else { 16 };
        quot * samples * 1_000_000_000_000 / (64 * u64::from(self.cfg.uartclk))
    }
    /// The nanoseconds one bit takes, rounded.
    #[must_use]
    pub fn bit_ns(&self) -> u64 {
        (self.bit_ps() + 500) / 1000
    }
    /// Nanoseconds one character takes, rounded.
    #[must_use]
    pub fn char_ns(&self) -> u64 {
        let line = LineControl::decode(LcrH(self.lcrh_tx));
        (u64::from(line.frame_bits()) * self.bit_ps() + 500) / 1000
    }

    fn periphid(&self) -> u32 {
        match self.cfg.variant {
            Variant::Arm { rev } => 0x0004_1011 | (u32::from(rev & 0xf) << 20),
            Variant::St => 0x0038_0802,
        }
    }
    fn hw_fifo(&self) -> usize {
        match self.cfg.variant {
            Variant::Arm { rev } if rev < 3 => 16,
            Variant::Arm { .. } => 32,
            Variant::St => 64,
        }
    }
    fn fifo_depth(&self) -> usize {
        if LcrH(self.lcrh_rx).is_set(LcrH::FEN) {
            self.hw_fifo()
        } else {
            1
        }
    }
    fn trigger(&self, eighths: Option<u32>) -> usize {
        let depth = self.hw_fifo();
        match eighths {
            Some(e) => depth * e as usize / 8,
            None => depth / 2,
        }
    }
    fn fr(&self) -> u32 {
        let depth = self.fifo_depth();
        let mut fr = self.modem & 0x107;
        if !self.tx.is_empty() {
            fr |= 1 << 3; // BUSY
        }
        if self.rx.is_empty() {
            fr |= 1 << 4; // RXFE
        }
        if self.tx.len() >= depth {
            fr |= 1 << 5; // TXFF
        }
        if self.rx.len() >= depth {
            fr |= 1 << 6; // RXFF
        }
        if self.tx.is_empty() {
            fr |= 1 << 7; // TXFE
        }
        fr
    }
    fn ris(&self) -> u32 {
        let mut r = self.ris_sticky;
        let fen = LcrH(self.lcrh_rx).is_set(LcrH::FEN);
        let ifls = Ifls(self.ifls);
        // RX: at or above the trigger with FIFOs, any character without.
        let rx_trig = if fen {
            self.trigger(ifls.rx_eighths()).max(1)
        } else {
            1
        };
        if self.rx.len() >= rx_trig {
            r |= Irq::RX.mask();
        }
        // TX: at or below the trigger with FIFOs, empty without.
        let tx_trig = if fen {
            self.trigger(ifls.tx_eighths())
        } else {
            0
        };
        if self.tx.len() <= tx_trig && Cr(self.cr).is_set(Cr::UARTEN) {
            r |= Irq::TX.mask();
        }
        r
    }
    fn mis(&self) -> u32 {
        self.ris() & self.imsc
    }
    fn update_edges(&mut self) {
        let m = self.mis() != 0;
        if m && !self.last_mis {
            self.fired += 1;
        }
        self.last_mis = m;
    }
    fn drain_tx(&mut self) {
        if self.tx_stuck {
            return;
        }
        let cr = Cr(self.cr);
        if !(cr.is_set(Cr::UARTEN) && cr.is_set(Cr::TXE)) {
            return;
        }
        while let Some((b, finish)) = self.tx.front().copied() {
            if finish > self.now {
                break;
            }
            self.tx.pop_front();
            if cr.is_set(Cr::LBE) {
                let flags = RxFlags::default();
                self.inject_rx_with(b, flags);
            } else {
                self.transmitted.push(b);
            }
        }
    }
    fn update_rt(&mut self) {
        if self.rx_fresh {
            self.last_rx_at = Some(self.now);
            self.rx_fresh = false;
        }
        if self.rx.is_empty() {
            return;
        }
        if let Some(at) = self.last_rx_at {
            let idle = 32 * self.bit_ns().max(1);
            if self.now.since(at) >= Duration::from_nanos(idle) {
                self.ris_sticky |= Irq::RT.mask();
            }
        }
    }
    fn schedule_tx(&mut self, byte: u8) {
        let start = self.now.max(self.last_tx_finish);
        let finish = start + Duration::from_nanos(self.char_ns().max(1));
        self.last_tx_finish = finish;
        self.tx.push_back((byte, finish));
    }
}

impl DwordRegs for Pl011Model {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        let st = self.cfg.variant == Variant::St;
        let v = match offset {
            o if o == regs::DR.offset => {
                let w = self.rx.pop_front().unwrap_or(0);
                self.rsr = (w >> 8) & 0xf;
                if self.rx.is_empty() {
                    self.ris_sticky &= !Irq::RT.mask();
                }
                w
            }
            o if o == regs::RSR.offset => self.rsr,
            o if o == regs::FR.offset => self.fr(),
            o if o == regs::ST_LCRH_RX.offset && st => self.lcrh_rx,
            o if o == regs::ILPR.offset => self.ilpr,
            o if o == regs::IBRD.offset => self.ibrd,
            o if o == regs::FBRD.offset => self.fbrd,
            o if o == regs::LCRH.offset => self.lcrh_tx,
            o if o == regs::CR.offset => self.cr,
            o if o == regs::IFLS.offset => self.ifls,
            o if o == regs::IMSC.offset => self.imsc,
            o if o == regs::RIS.offset => self.ris(),
            o if o == regs::MIS.offset => self.mis(),
            o if o == regs::DMACR.offset => self.dmacr,
            PERIPH_ID..=0xfef => (self.periphid() >> (8 * ((offset - PERIPH_ID) / 4))) & 0xff,
            PCELL_ID..=0xfff => (AMBA_CID >> (8 * ((offset - PCELL_ID) / 4))) & 0xff,
            _ => 0,
        };
        self.update_edges();
        v
    }

    fn write_dword(&mut self, _cx: &mut Ctx, offset: usize, value: u32) {
        let st = self.cfg.variant == Variant::St;
        match offset {
            o if o == regs::DR.offset => {
                if self.tx.len() < self.fifo_depth() {
                    self.schedule_tx(value as u8);
                }
            }
            o if o == regs::ECR.offset => self.rsr = 0,
            o if o == regs::ST_LCRH_RX.offset && st => self.lcrh_rx = value & 0xff,
            o if o == regs::ILPR.offset => self.ilpr = value & 0xff,
            o if o == regs::IBRD.offset => self.ibrd = value & 0xffff,
            o if o == regs::FBRD.offset => self.fbrd = value & 0x3f,
            o if o == regs::LCRH.offset => {
                self.lcrh_tx = value & 0xff;
                if !st {
                    self.lcrh_rx = value & 0xff;
                }
            }
            o if o == regs::CR.offset => self.cr = value & 0xffff,
            o if o == regs::IFLS.offset => self.ifls = value & 0x3f,
            o if o == regs::IMSC.offset => self.imsc = value & 0x7ff,
            o if o == regs::ICR.offset => self.ris_sticky &= !(value & 0x7ff),
            o if o == regs::DMACR.offset => self.dmacr = value & 0x7,
            _ => {}
        }
        self.drain_tx();
        self.update_edges();
    }
}

impl Device for Pl011Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.bus.accepts(offset, width) {
            return;
        }
        self.write_dwords(cx, offset, width, value);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.now = self.now.max(now);
        self.drain_tx();
        self.update_rt();
        self.update_edges();
        let mut next: Option<Instant> = None;
        if !self.tx_stuck
            && let Some((_, f)) = self.tx.front()
        {
            next = Some(*f);
        }
        if !self.rx.is_empty()
            && self.ris_sticky & Irq::RT.mask() == 0
            && let Some(at) = self.last_rx_at
        {
            let t = at + Duration::from_nanos(32 * self.bit_ns().max(1));
            next = Some(next.map_or(t, |n| n.min(t)));
        }
        next.map(|n| n.max(self.now + Duration::from_nanos(1)))
    }
    fn irq_asserted(&self) -> bool {
        self.mis() != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;

    fn setup(m: &mut Pl011Model, bus: &mut Ctx) {
        // 115200 at 24 MHz: IBRD 13 FBRD 1; 8N1 FIFOs; UART + TX + RX on.
        m.write_dwords(bus, 0x28, Width::W32, 1);
        m.write_dwords(bus, 0x24, Width::W32, 13);
        m.write_dwords(bus, 0x2c, Width::W32, 0x70);
        m.write_dwords(bus, 0x30, Width::W32, 0x301);
    }

    #[test]
    fn transmits_at_the_programmed_rate() {
        let mut bus = Ctx::new(BusAddr(0));
        let mut m = Pl011Model::new(ModelConfig::default());
        setup(&mut m, &mut bus);
        // bit = 833/64 * 16 / 24e6 = 8.677 us; char = 86.77 us.
        assert_eq!(m.bit_ns(), 8_677);
        assert_eq!(m.char_ns(), 86_771);
        for b in b"hello, world!!!!!!" {
            m.write_dwords(&mut bus, 0x00, Width::W32, u64::from(*b));
        }
        assert_eq!(m.tx_pending(), 16, "FIFO depth 16: two dropped");
        let fr = m.read_dwords(&mut bus, 0x18, Width::W32) as u32;
        assert_eq!(fr & (1 << 5), 1 << 5, "TXFF");
        assert_eq!(fr & (1 << 3), 1 << 3, "BUSY");
        assert_eq!(fr & (1 << 7), 0, "not TXFE");
        let next = m.tick(bus.at(Instant::ZERO)).unwrap();
        assert_eq!(next, Instant::from_nanos(86_771));
        m.tick(bus.at(Instant::from_nanos(86_771 * 8)));
        assert_eq!(m.transmitted(), b"hello, w");
        // Half the FIFO drained: TXIS at the 4/8 trigger (8 entries left).
        assert_ne!(
            m.read_dwords(&mut bus, 0x3c, Width::W32) as u32 & Irq::TX.mask(),
            0
        );
        m.tick(bus.at(Instant::from_nanos(86_771 * 16)));
        assert_eq!(m.take_transmitted(), b"hello, world!!!!");
        let fr = m.read_dwords(&mut bus, 0x18, Width::W32) as u32;
        assert_eq!(fr & 0xa8, 0x80, "TXFE, not BUSY, not TXFF");
        assert_eq!(m.fired(), 0, "nothing enabled in IMSC");
    }

    #[test]
    fn receives_with_flags_triggers_and_timeout() {
        let mut bus = Ctx::new(BusAddr(0));
        let mut m = Pl011Model::new(ModelConfig::default());
        setup(&mut m, &mut bus);
        m.write_dwords(&mut bus, 0x38, Width::W32, 0x50); // RT | RX
        m.inject_rx(b"abcdefg");
        assert!(!m.irq_asserted(), "7 < trigger 8");
        m.inject_rx(b"h");
        assert!(m.irq_asserted());
        assert_eq!(m.fired(), 1);
        assert_eq!(m.read_dwords(&mut bus, 0x00, Width::W32), u64::from(b'a'));
        assert!(!m.irq_asserted(), "below trigger again");
        // Idle 32 bit times: receive timeout (the arrival is anchored at the
        // first tick after injection).
        m.tick(bus.at(Instant::ZERO));
        m.tick(bus.at(Instant::from_nanos(32 * 8_677)));
        assert!(m.irq_asserted());
        assert_ne!(
            m.read_dwords(&mut bus, 0x40, Width::W32) as u32 & Irq::RT.mask(),
            0
        );
        for _ in 0..7 {
            m.read_dwords(&mut bus, 0x00, Width::W32);
        }
        assert!(!m.irq_asserted(), "RT clears when the FIFO empties");
        assert_eq!(
            m.read_dwords(&mut bus, 0x18, Width::W32) as u32 & (1 << 4),
            1 << 4
        );
        // Errors and overrun.
        m.inject_break();
        m.inject_rx_with(
            b'x',
            RxFlags {
                pe: true,
                ..RxFlags::default()
            },
        );
        let w = m.read_dwords(&mut bus, 0x00, Width::W32) as u32;
        assert_eq!(w, 1 << 10);
        assert_eq!(m.read_dwords(&mut bus, 0x04, Width::W32), 0b100, "RSR.BE");
        let w = m.read_dwords(&mut bus, 0x00, Width::W32) as u32;
        assert_eq!(w, u32::from(b'x') | (1 << 9));
        let ris = m.read_dwords(&mut bus, 0x3c, Width::W32) as u32;
        assert_ne!(ris & (Irq::BE.mask() | Irq::PE.mask()), 0);
        m.write_dwords(&mut bus, 0x44, Width::W32, 0x7ff);
        assert_eq!(m.read_dwords(&mut bus, 0x3c, Width::W32) as u32 & 0x780, 0);
        m.inject_rx(&[0u8; 20]);
        assert_eq!(m.rx_pending(), 16);
        assert_ne!(
            m.read_dwords(&mut bus, 0x3c, Width::W32) as u32 & Irq::OE.mask(),
            0
        );
        // Modem lines.
        m.set_modem(Modem {
            cts: true,
            dcd: true,
            ..Modem::default()
        });
        let fr = m.read_dwords(&mut bus, 0x18, Width::W32) as u32;
        assert_eq!(fr & 0x7, 0b101);
        assert_ne!(m.read_dwords(&mut bus, 0x3c, Width::W32) as u32 & 0b110, 0);
        assert_eq!(m.read_dwords(&mut bus, 0xfe0, Width::W32), 0x11);
        assert_eq!(m.read_dwords(&mut bus, 0xfe8, Width::W32), 0x14);
        assert_eq!(m.read_dwords(&mut bus, 0xff0, Width::W32), 0x0d);
    }

    #[test]
    fn st_layout_loopback_and_faults() {
        let mut bus = Ctx::new(BusAddr(0));
        let mut m = Pl011Model::new(ModelConfig {
            variant: Variant::St,
            uartclk: 48_000_000,
        });
        assert_eq!(m.read_dwords(&mut bus, 0xfe8, Width::W32), 0x38);
        m.write_dwords(&mut bus, 0x1c, Width::W32, 0x70);
        assert_eq!(m.read_dwords(&mut bus, 0x2c, Width::W32), 0, "split LCRH");
        m.write_dwords(&mut bus, 0x2c, Width::W32, 0x70);
        assert_eq!(m.fifo_depth(), 64);
        // Loopback: transmitted bytes come back on the receive side.
        m.write_dwords(&mut bus, 0x24, Width::W32, 26);
        m.write_dwords(&mut bus, 0x30, Width::W32, 0x301 | (1 << 7));
        m.write_dwords(&mut bus, 0x00, Width::W32, 0x5a);
        m.tick(bus.at(Instant::from_nanos(m.char_ns() + 1)));
        assert_eq!(m.rx_pending(), 1);
        assert_eq!(m.transmitted(), []);
        // Stuck transmitter.
        m.inject(Fault::TxStuck);
        m.write_dwords(&mut bus, 0x30, Width::W32, 0x301);
        m.write_dwords(&mut bus, 0x00, Width::W32, 0x41);
        assert!(m.tick(bus.at(Instant::from_nanos(1_000_000_000))).is_none());
        assert_ne!(
            m.read_dwords(&mut bus, 0x18, Width::W32) as u32 & (1 << 3),
            0,
            "BUSY forever"
        );
        m.vanish();
        assert_eq!(
            m.mmio_read(&mut bus, regs::FR.offset, Width::W32),
            u64::from(u32::MAX)
        );
        assert_eq!(m.config().uartclk, 48_000_000);
    }
}
