//! # halos-arm-timer-model
//!
//! A software Arm Generic Timer in its memory-mapped form (a `CNTBaseN`
//! frame, Arm ARM I5.8) implementing [`sim::Device`], driven by the
//! simulator's virtual clock:
//!
//! * `CNTPCT`/`CNTVCT` advance at the configured frequency from virtual
//!   time (`CNTVCT = CNTPCT - CNTVOFF`);
//! * both timers: `CVAL` (64-bit, written as two dwords), `TVAL` (signed,
//!   relative), `CTL` with `ENABLE`/`IMASK` writable and `ISTATUS` computed
//!   from the compare condition;
//! * the interrupt output (`irq_asserted`) is `ISTATUS && !IMASK`, with the
//!   physical timer on vector 0 and the virtual timer on vector 1;
//! * `CNTFRQ` read-only, `CNTEL0ACR` read-write;
//! * fault injection: a stuck counter, a zero frequency, a vanished frame.
//!
//! The model decodes `CTL` with the driver's `regs::Ctl` but implements the
//! timer condition independently from the architecture text.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

pub mod control;
use arm_timer::clock::ticks_to_ns;
use arm_timer::regs::{Ctl, frame};
use hw::Instant;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};

/// Dword offsets of the frame, from the driver's `regs::frame` map (the
/// 64-bit registers are two dwords, low first).
mod off {
    use super::frame;
    pub(super) const PCT: usize = frame::CNTPCT.offset;
    pub(super) const PCT_HI: usize = PCT + 4;
    pub(super) const VCT: usize = frame::CNTVCT.offset;
    pub(super) const VCT_HI: usize = VCT + 4;
    pub(super) const FRQ: usize = frame::CNTFRQ.offset;
    pub(super) const EL0ACR: usize = frame::CNTEL0ACR.offset;
    pub(super) const VOFF: usize = frame::CNTVOFF.offset;
    pub(super) const VOFF_HI: usize = VOFF + 4;
    pub(super) const P_CVAL: usize = frame::CNTP_CVAL.offset;
    pub(super) const P_CVAL_HI: usize = P_CVAL + 4;
    pub(super) const P_TVAL: usize = frame::CNTP_TVAL.offset;
    pub(super) const P_CTL: usize = frame::CNTP_CTL.offset;
    pub(super) const V_CVAL: usize = frame::CNTV_CVAL.offset;
    pub(super) const V_CVAL_HI: usize = V_CVAL + 4;
    pub(super) const V_TVAL: usize = frame::CNTV_TVAL.offset;
    pub(super) const V_CTL: usize = frame::CNTV_CTL.offset;
}

/// What the model looks like before anything is written.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// `CNTFRQ`, Hz. QEMU's `virt` machine reports 62.5 MHz.
    pub freq_hz: u32,
    /// The physical counter's value at virtual time zero.
    pub phys_base: u64,
    /// `CNTVOFF`: subtracted from the physical count to give the virtual one.
    pub virt_offset: u64,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            freq_hz: 62_500_000,
            phys_base: 0x1_0000,
            virt_offset: 0x100,
        }
    }
}

/// Faults a test can inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The counter stops advancing (an unstable-counter erratum at its worst).
    CounterStuck,
    /// `CNTFRQ` reads zero (firmware never programmed it).
    ZeroFrequency,
}

/// The timer frame.
#[derive(Debug, Clone)]
pub struct TimerModel {
    cfg: ModelConfig,
    now: Instant,
    stuck_at: Option<u64>,
    zero_freq: bool,
    bus: Presence,
    cval: [u64; 2],
    ctl: [u32; 2],
    el0acr: u32,
    /// Per timer: how many times the output rose.
    fired: [u32; 2],
    last_output: [bool; 2],
}

const PHYS: usize = 0;
const VIRT: usize = 1;

impl TimerModel {
    /// A frame at virtual time zero.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            now: Instant::ZERO,
            stuck_at: None,
            zero_freq: false,
            bus: Presence::new(frame::SIZE),
            cval: [0; 2],
            ctl: [0; 2],
            el0acr: 0,
            fired: [0; 2],
            last_output: [false; 2],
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
            Fault::CounterStuck => self.stuck_at = Some(self.pct()),
            Fault::ZeroFrequency => self.zero_freq = true,
        }
    }
    /// Remove the frame from the bus: every read returns all ones.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// The physical count now.
    #[must_use]
    pub fn pct(&self) -> u64 {
        if let Some(s) = self.stuck_at {
            return s;
        }
        self.cfg
            .phys_base
            .wrapping_add(ns_to_ticks_floor(self.now.as_nanos(), self.cfg.freq_hz))
    }
    /// The virtual count now.
    #[must_use]
    pub fn vct(&self) -> u64 {
        self.pct().wrapping_sub(self.cfg.virt_offset)
    }
    fn count(&self, t: usize) -> u64 {
        if t == PHYS { self.pct() } else { self.vct() }
    }
    /// `ISTATUS` of timer `t`: enabled and the condition `CNT - CVAL >= 0`
    /// (signed) holds.
    fn istatus(&self, t: usize) -> bool {
        let ctl = Ctl(self.ctl[t]);
        ctl.is_set(Ctl::ENABLE) && self.count(t).wrapping_sub(self.cval[t]).cast_signed() >= 0
    }
    /// The interrupt output of timer `t`.
    fn output(&self, t: usize) -> bool {
        self.istatus(t) && !Ctl(self.ctl[t]).is_set(Ctl::IMASK)
    }
    /// How many times the physical (`[0]`) and virtual (`[1]`) outputs rose.
    #[must_use]
    pub fn fired(&self) -> [u32; 2] {
        self.fired
    }
    /// The programmed compare value of the physical (`0`) or virtual (`1`) timer.
    #[must_use]
    pub fn cval(&self, t: usize) -> u64 {
        self.cval[t]
    }
    /// The control register of the physical (`0`) or virtual (`1`) timer.
    #[must_use]
    pub fn ctl(&self, t: usize) -> Ctl {
        Ctl(self.ctl[t]).with(Ctl::ISTATUS, u32::from(self.istatus(t)))
    }
    fn note_edges(&mut self) {
        for t in 0..2 {
            let o = self.output(t);
            if o && !self.last_output[t] {
                self.fired[t] += 1;
            }
            self.last_output[t] = o;
        }
    }
    /// Virtual time of the next output change, if a timer is armed and
    /// not yet fired.
    fn next_event(&self) -> Option<Instant> {
        let mut next: Option<Instant> = None;
        for t in 0..2 {
            let ctl = Ctl(self.ctl[t]);
            if !ctl.is_set(Ctl::ENABLE) || ctl.is_set(Ctl::IMASK) || self.istatus(t) {
                continue;
            }
            if self.stuck_at.is_some() {
                continue;
            }
            let remaining = self.cval[t].wrapping_sub(self.count(t));
            let ns = ticks_to_ns(remaining, self.cfg.freq_hz).max(1);
            let at = self.now + core::time::Duration::from_nanos(ns);
            next = Some(next.map_or(at, |n| n.min(at)));
        }
        next
    }
}

/// `ns * freq / 1e9` rounded down (the counter has not yet reached the
/// next tick).
fn ns_to_ticks_floor(ns: u64, freq: u32) -> u64 {
    let f = u64::from(freq);
    (ns / 1_000_000_000) * f + (ns % 1_000_000_000) * f / 1_000_000_000
}

impl DwordRegs for TimerModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        let lo = |v: u64| v as u32;
        let hi = |v: u64| (v >> 32) as u32;
        match offset {
            off::PCT => lo(self.pct()),
            off::PCT_HI => hi(self.pct()),
            off::VCT => lo(self.vct()),
            off::VCT_HI => hi(self.vct()),
            off::FRQ => {
                if self.zero_freq {
                    0
                } else {
                    self.cfg.freq_hz
                }
            }
            off::EL0ACR => self.el0acr,
            off::VOFF => lo(self.cfg.virt_offset),
            off::VOFF_HI => hi(self.cfg.virt_offset),
            off::P_CVAL => lo(self.cval[PHYS]),
            off::P_CVAL_HI => hi(self.cval[PHYS]),
            off::P_TVAL => self.cval[PHYS].wrapping_sub(self.pct()) as u32,
            off::P_CTL => self.ctl(PHYS).0,
            off::V_CVAL => lo(self.cval[VIRT]),
            off::V_CVAL_HI => hi(self.cval[VIRT]),
            off::V_TVAL => self.cval[VIRT].wrapping_sub(self.vct()) as u32,
            off::V_CTL => self.ctl(VIRT).0,
            _ => 0,
        }
    }

    fn write_dword(&mut self, _cx: &mut Ctx, offset: usize, value: u32) {
        let set_lo = |v: &mut u64| *v = (*v & !0xffff_ffff) | u64::from(value);
        let set_hi = |v: &mut u64| *v = (*v & 0xffff_ffff) | (u64::from(value) << 32);
        match offset {
            off::EL0ACR => self.el0acr = value & 0x3_03ff,
            off::P_CVAL => set_lo(&mut self.cval[PHYS]),
            off::P_CVAL_HI => set_hi(&mut self.cval[PHYS]),
            // TVAL: CVAL = CNT + sign-extended TVAL.
            off::P_TVAL => {
                self.cval[PHYS] = self
                    .pct()
                    .wrapping_add(i64::from(value.cast_signed()).cast_unsigned());
            }
            off::P_CTL => self.ctl[PHYS] = value & 0b11,
            off::V_CVAL => set_lo(&mut self.cval[VIRT]),
            off::V_CVAL_HI => set_hi(&mut self.cval[VIRT]),
            off::V_TVAL => {
                self.cval[VIRT] = self
                    .vct()
                    .wrapping_add(i64::from(value.cast_signed()).cast_unsigned());
            }
            off::V_CTL => self.ctl[VIRT] = value & 0b11,
            _ => {}
        }
        self.note_edges();
    }
}

impl Device for TimerModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        // CNTPCT/CNTVCT run between ticks: catch up to the access time first.
        sim::catch_up(self, cx);
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.bus.accepts(offset, width) {
            return;
        }
        sim::catch_up(self, cx);
        self.write_dwords(cx, offset, width, value);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.now = self.now.max(now);
        self.note_edges();
        self.next_event()
    }
    fn irq_asserted(&self) -> bool {
        self.output(PHYS) || self.output(VIRT)
    }
    fn asserted_vectors(&self) -> Vec<u16> {
        let mut v = Vec::new();
        if self.output(PHYS) {
            v.push(0);
        }
        if self.output(VIRT) {
            v.push(1);
        }
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;

    #[test]
    fn counts_and_fires() {
        let mut bus = Ctx::new(BusAddr(0));
        let mut m = TimerModel::new(ModelConfig::default());
        assert_eq!(m.read_dwords(&mut bus, 0x10, Width::W32), 62_500_000);
        assert_eq!(m.read_dwords(&mut bus, 0x00, Width::W64), 0x1_0000);
        assert_eq!(m.read_dwords(&mut bus, 0x08, Width::W64), 0x1_0000 - 0x100);
        m.tick(bus.at(Instant::from_nanos(1_000_000_000)));
        assert_eq!(m.pct(), 0x1_0000 + 62_500_000);
        // Arm the virtual timer 1 ms ahead by CVAL, then by TVAL.
        let cval = m.vct() + 62_500;
        m.write_dwords(&mut bus, 0x30, Width::W64, cval);
        m.write_dwords(&mut bus, 0x3c, Width::W32, 1);
        assert!(!m.irq_asserted());
        let next = m.tick(bus.at(m.now)).unwrap();
        assert_eq!(next, Instant::from_nanos(1_001_000_000));
        m.tick(bus.at(next));
        assert!(m.irq_asserted());
        assert_eq!(m.asserted_vectors(), vec![1]);
        assert_eq!(m.read_dwords(&mut bus, 0x3c, Width::W32), 0b101);
        // Mask: output drops, ISTATUS stays.
        m.write_dwords(&mut bus, 0x3c, Width::W32, 0b11);
        assert!(!m.irq_asserted());
        assert_eq!(m.read_dwords(&mut bus, 0x3c, Width::W32), 0b111);
        assert_eq!(m.fired(), [0, 1]);
        // TVAL on the physical timer: 10 ticks ahead.
        m.write_dwords(&mut bus, 0x28, Width::W32, 10);
        assert_eq!(m.cval(0), m.pct() + 10);
        assert_eq!(m.read_dwords(&mut bus, 0x28, Width::W32), 10);
        m.write_dwords(&mut bus, 0x2c, Width::W32, 1);
        m.tick(bus.at(m.now + core::time::Duration::from_nanos(160)));
        assert_eq!(m.asserted_vectors(), vec![0]);
        assert_eq!(m.ctl(0).0, 0b101);
        // A negative TVAL fires at once.
        m.write_dwords(&mut bus, 0x28, Width::W32, u64::from(u32::MAX));
        assert!(m.istatus(0));
        m.write_dwords(&mut bus, 0x14, Width::W32, 0x3_03ff);
        assert_eq!(m.read_dwords(&mut bus, 0x14, Width::W32), 0x3_03ff);
        assert_eq!(m.read_dwords(&mut bus, 0x18, Width::W64), 0x100);
        assert_eq!(m.read_dwords(&mut bus, 0x100, Width::W32), 0);
        assert_eq!(m.config().freq_hz, 62_500_000);
    }

    #[test]
    fn faults() {
        let mut bus = Ctx::new(BusAddr(0));
        let mut m = TimerModel::new(ModelConfig::default());
        m.inject(Fault::ZeroFrequency);
        assert_eq!(m.read_dwords(&mut bus, 0x10, Width::W32), 0);
        m.inject(Fault::CounterStuck);
        let p = m.pct();
        m.tick(bus.at(Instant::from_nanos(5_000_000_000)));
        assert_eq!(m.pct(), p);
        m.write_dwords(&mut bus, 0x30, Width::W64, m.vct() + 5);
        m.write_dwords(&mut bus, 0x3c, Width::W32, 1);
        assert!(m.tick(bus.at(m.now)).is_none(), "stuck: never fires");
        m.vanish();
        assert_eq!(
            m.mmio_read(&mut bus, off::FRQ, Width::W32),
            u64::from(u32::MAX)
        );
        m.mmio_write(&mut bus, off::V_CTL, Width::W32, 0);
        assert_eq!(m.ctl(1).0 & 1, 1, "writes dropped once gone");
    }
}
