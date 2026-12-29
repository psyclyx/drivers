//! # halos-pit-model
//!
//! A software Intel 8254 implementing [`sim::Device`], derived from
//! the 8254 datasheet and checked against QEMU's `hw/timer/i8254.c`
//! behaviour, for exercising `halos-pit` against something that behaves
//! like silicon:
//!
//! * three counters clocked at `PIT_TICK_RATE` from virtual time, in modes
//!   0 (interrupt on terminal count, continuing to wrap afterwards), 2
//!   (rate generator), 3 (square wave, counting by two) and 4/5 (strobes;
//!   mode 1 counts like mode 0), binary only (BCD is recorded and counted
//!   as a bad write);
//! * the LSB / MSB / LSB-then-MSB write and read sequencing, the counter
//!   latch command, the 8254 read-back command with its status byte (OUT,
//!   NULL COUNT, the programmed mode) and the 8253 variant without it;
//! * channel 2's gate (port `0x61` bit 0 in a PC; here a model method):
//!   low freezes the count;
//! * channel 0's OUT as the interrupt line (level), with an edge counter
//!   per channel for assertions;
//! * fault injection: a counter whose clock is gated off, a status byte of
//!   all ones, a chip that vanishes from the ports.
//!
//! The model decodes control words with `pit::wire`; everything about
//! *behaviour* is written here independently so the two check each other.
//! Simplifications, all documented: a new count in modes 2/3 takes effect
//! at once rather than at the end of the current period; a gate low in
//! modes 2/3 freezes the count rather than forcing OUT high; odd square
//! wave counts are approximated by the even-count waveform.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use hw::Instant;
use pit::regs::{ControlWord, PIT_TICK_RATE, ReadBack};
use pit::wire::ctl::{Access, Channel, Control, Mode, ReadBackCmd, StatusInfo};
use sim::{Ctx, Device, Presence, Width};

/// Static chip properties and the state firmware leaves it in.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// An 8254 (read-back command) rather than an 8253.
    pub is_8254: bool,
    /// Channel 2's gate at power-on (QEMU: low until port `0x61` bit 0 is set).
    pub gate2_high: bool,
    /// Firmware left channel 0 in mode 3 with a count of 0 (65536), as
    /// SeaBIOS does (`timer_setup`: `outb(PM_SEL_TIMER0 | PM_ACCESS_WORD |
    /// PM_MODE3, PORT_PIT_MODE)`).
    pub firmware_ch0: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            is_8254: true,
            gate2_high: false,
            firmware_ch0: true,
        }
    }
}

/// A fault to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The input clock is gated off: no count ever changes.
    CounterStuck,
    /// The read-back status byte answers all ones.
    BogusReadBack,
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Control words written (any kind).
    pub control_writes: u64,
    /// Counter latch commands.
    pub latches: u64,
    /// Read-back commands.
    pub read_backs: u64,
    /// Completed count writes.
    pub count_writes: u64,
    /// Writes the chip cannot honour: BCD, read-back on an 8253, writes to
    /// a channel data register with the latch access selected.
    pub bad_writes: u64,
    /// Accesses of a width other than 8 bits.
    pub bad_width: u64,
}

#[derive(Debug, Clone)]
struct Chan {
    mode: Mode,
    access: Access,
    bcd: bool,
    /// Reload value, 1..=65536.
    reload: u32,
    /// A count has been loaded into the counting element.
    armed: bool,
    /// Elapsed counting time before the last pause/resume.
    elapsed_ns: u64,
    /// Counting since this instant (None while paused or unarmed).
    running_since: Option<Instant>,
    gate: bool,
    /// First byte of an LSB-then-MSB write.
    write_lo: Option<u8>,
    /// Second byte of an LSB-then-MSB read (latched or on the fly).
    read_hi: Option<u8>,
    latched_count: Option<u16>,
    latched_status: Option<u8>,
    null_count: bool,
}

impl Chan {
    fn new(gate: bool) -> Self {
        Self {
            mode: Mode::InterruptOnTerminalCount,
            access: Access::LsbMsb,
            bcd: false,
            reload: 0x10000,
            armed: false,
            elapsed_ns: 0,
            running_since: None,
            gate,
            write_lo: None,
            read_hi: None,
            latched_count: None,
            latched_status: None,
            null_count: false,
        }
    }
}

/// The chip.
#[derive(Debug, Clone)]
pub struct PitModel {
    cfg: ModelConfig,
    ch: [Chan; 3],
    /// The time of the last access or tick: what `irq_asserted` (which gets no
    /// `Ctx`) reports the line at.
    seen: Instant,
    stuck: bool,
    bogus_status: bool,
    presence: Presence,
    stats: Stats,
}

impl PitModel {
    /// A chip in its power-on (or firmware-left) state.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            ch: [Chan::new(true), Chan::new(true), Chan::new(cfg.gate2_high)],
            seen: Instant::ZERO,
            stuck: false,
            bogus_status: false,
            presence: Presence::new(4),
            stats: Stats::default(),
            cfg,
        };
        if m.cfg.firmware_ch0 {
            let c = &mut m.ch[0];
            c.mode = Mode::SquareWave;
            c.access = Access::LsbMsb;
            c.reload = 0x10000;
            c.armed = true;
            c.running_since = Some(Instant::ZERO);
        }
        m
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
    /// Apply a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::CounterStuck => self.stuck = true,
            Fault::BogusReadBack => self.bogus_status = true,
        }
    }
    /// Clear every injected fault.
    pub fn clear_faults(&mut self) {
        self.stuck = false;
        self.bogus_status = false;
    }
    /// Leave the bus: every read answers all ones, writes are dropped.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// Channel 2's gate (port `0x61` bit 0).
    pub fn set_gate2(&mut self, now: Instant, high: bool) {
        self.seen = now;
        let c = &mut self.ch[2];
        if c.gate == high {
            return;
        }
        c.gate = high;
        if c.armed {
            if high {
                c.running_since = Some(now);
            } else if let Some(t0) = c.running_since.take() {
                c.elapsed_ns += now.since(t0).as_nanos() as u64;
            }
        }
    }
    /// Channel 2's gate.
    #[must_use]
    pub fn gate2(&self) -> bool {
        self.ch[2].gate
    }
    /// Port `0x61` as a PC would read it: bit 0 the gate, bit 5 channel 2's OUT.
    #[must_use]
    pub fn nmi_sc(&self, now: Instant) -> u8 {
        u8::from(self.ch[2].gate) | (u8::from(self.out(now, Channel::Ch2)) << 5)
    }

    /// The mode a channel is programmed with.
    #[must_use]
    pub fn mode(&self, ch: Channel) -> Mode {
        self.ch[ch.offset()].mode
    }
    /// The reload value a channel holds (1..=65536).
    #[must_use]
    pub fn reload(&self, ch: Channel) -> u32 {
        self.ch[ch.offset()].reload
    }
    /// Has a count been loaded?
    #[must_use]
    pub fn armed(&self, ch: Channel) -> bool {
        self.ch[ch.offset()].armed
    }
    /// The counting element now.
    #[must_use]
    pub fn count(&self, now: Instant, ch: Channel) -> u16 {
        self.state(now, ch.offset()).0
    }
    /// The OUT pin now.
    #[must_use]
    pub fn out(&self, now: Instant, ch: Channel) -> bool {
        self.state(now, ch.offset()).1
    }
    /// Terminal counts (mode 0/4/5) or periods completed (modes 2/3) since
    /// the count was loaded.
    #[must_use]
    pub fn events(&self, now: Instant, ch: Channel) -> u64 {
        self.state(now, ch.offset()).2
    }

    fn ticks(&self, now: Instant, c: &Chan) -> u64 {
        if self.stuck || !c.armed {
            return 0;
        }
        let mut ns = c.elapsed_ns;
        if let Some(t0) = c.running_since {
            ns += now.since(t0).as_nanos() as u64;
        }
        (u128::from(ns) * u128::from(PIT_TICK_RATE) / 1_000_000_000) as u64
    }

    /// `(count, out, events)` of channel `n` at the model's time.
    fn state(&self, now: Instant, n: usize) -> (u16, bool, u64) {
        let c = &self.ch[n];
        let reload = u64::from(c.reload);
        if !c.armed {
            // Undefined on silicon; QEMU shows the last written count.
            let out = !matches!(c.mode, Mode::InterruptOnTerminalCount);
            return (c.reload as u16, out, 0);
        }
        let e = self.ticks(now, c);
        match c.mode {
            Mode::InterruptOnTerminalCount | Mode::HardwareOneShot => {
                // Counts to zero, OUT goes high, keeps wrapping.
                let count = reload.wrapping_sub(e) as u16;
                (count, e >= reload, u64::from(e >= reload))
            }
            Mode::SoftwareStrobe | Mode::HardwareStrobe => {
                // OUT high except for one clock at terminal count.
                let count = reload.wrapping_sub(e) as u16;
                (count, e != reload, u64::from(e >= reload))
            }
            Mode::RateGenerator => {
                let phase = e % reload;
                let count = (reload - phase) as u16;
                (count, count != 1, e / reload)
            }
            Mode::SquareWave => {
                let phase = e % reload;
                let half = reload.div_ceil(2);
                if phase < half {
                    ((reload - 2 * phase) as u16, true, e / reload)
                } else {
                    ((reload - 2 * (phase - half)) as u16, false, e / reload)
                }
            }
        }
    }

    fn status_byte(&self, now: Instant, n: usize) -> u8 {
        let c = &self.ch[n];
        let (_, out, _) = self.state(now, n);
        StatusInfo {
            out,
            null_count: c.null_count,
            access: c.access,
            mode: c.mode,
            bcd: c.bcd,
        }
        .encode()
        .0
    }

    fn load(&mut self, now: Instant, n: usize, word: u16) {
        let c = &mut self.ch[n];
        c.reload = if word == 0 { 0x10000 } else { u32::from(word) };
        c.armed = true;
        c.null_count = false;
        c.elapsed_ns = 0;
        c.running_since = c.gate.then_some(now);
        self.stats.count_writes += 1;
    }

    fn write_control(&mut self, now: Instant, w: u8) {
        self.stats.control_writes += 1;
        if w >> 6 == 3 {
            if !self.cfg.is_8254 {
                self.stats.bad_writes += 1;
                return;
            }
            self.stats.read_backs += 1;
            let rb = ReadBackCmd::decode(ReadBack(w)).expect("SC == 3");
            for n in 0..3 {
                if rb.channels & (1 << n) == 0 {
                    continue;
                }
                if rb.status && self.ch[n].latched_status.is_none() {
                    let s = if self.bogus_status {
                        0xff
                    } else {
                        self.status_byte(now, n)
                    };
                    self.ch[n].latched_status = Some(s);
                }
                if rb.count && self.ch[n].latched_count.is_none() {
                    let count = self.state(now, n).0;
                    self.ch[n].latched_count = Some(count);
                }
            }
            return;
        }
        let ctl = Control::decode(ControlWord(w)).expect("SC != 3");
        let n = ctl.channel.offset();
        if ctl.access == Access::LatchCount {
            self.stats.latches += 1;
            if self.ch[n].latched_count.is_none() {
                let count = self.state(now, n).0;
                self.ch[n].latched_count = Some(count);
                self.ch[n].read_hi = None;
            }
            return;
        }
        if ctl.bcd {
            self.stats.bad_writes += 1;
        }
        let c = &mut self.ch[n];
        c.mode = ctl.mode;
        c.access = ctl.access;
        c.bcd = ctl.bcd;
        // A control word stops the counter and resets the sequencing
        // (datasheet: "the counter is placed in the programmed mode; OUT
        // goes to its initial state").
        c.armed = false;
        c.running_since = None;
        c.elapsed_ns = 0;
        c.write_lo = None;
        c.read_hi = None;
        c.null_count = false;
    }

    fn write_data(&mut self, now: Instant, n: usize, v: u8) {
        let access = self.ch[n].access;
        match access {
            Access::LatchCount => self.stats.bad_writes += 1,
            Access::Lsb => self.load(now, n, u16::from(v)),
            Access::Msb => self.load(now, n, u16::from(v) << 8),
            Access::LsbMsb => {
                if let Some(lo) = self.ch[n].write_lo.take() {
                    self.load(now, n, u16::from(lo) | u16::from(v) << 8);
                } else {
                    let c = &mut self.ch[n];
                    c.write_lo = Some(v);
                    c.null_count = true;
                    // Mode 0: writing the first byte stops the count.
                    if c.mode == Mode::InterruptOnTerminalCount {
                        c.armed = false;
                        c.running_since = None;
                    }
                }
            }
        }
    }

    fn read_data(&mut self, now: Instant, n: usize) -> u8 {
        if let Some(s) = self.ch[n].latched_status.take() {
            return s;
        }
        if let Some(hi) = self.ch[n].read_hi.take() {
            return hi;
        }
        let latched = self.ch[n].latched_count.take();
        let count = latched.unwrap_or_else(|| self.state(now, n).0);
        match self.ch[n].access {
            Access::Lsb => count as u8,
            Access::Msb => (count >> 8) as u8,
            Access::LsbMsb | Access::LatchCount => {
                self.ch[n].read_hi = Some((count >> 8) as u8);
                count as u8
            }
        }
    }
}

impl Device for PitModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        self.seen = cx.now();
        if width != Width::W8 {
            self.stats.bad_width += 1;
        }
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        match offset {
            0..=2 => u64::from(self.read_data(cx.now(), offset)),
            // The control word register is write-only; reads float high.
            _ => 0xff,
        }
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        self.seen = cx.now();
        if width != Width::W8 {
            self.stats.bad_width += 1;
        }
        if !self.presence.is_present() {
            return;
        }
        let v = value as u8;
        match offset {
            0..=2 => self.write_data(cx.now(), offset, v),
            3 => self.write_control(cx.now(), v),
            _ => self.stats.bad_writes += 1,
        }
    }

    /// Nothing runs between accesses (the counters are computed from
    /// `cx.now()`); a tick only moves the instant `irq_asserted` reports at.
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.seen = cx.now();
        None
    }

    /// IRQ0: channel 0's OUT as a level, at the last access or tick.
    fn irq_asserted(&self) -> bool {
        self.out(self.seen, Channel::Ch0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use pit::regs::Status;

    fn t(ns: u64) -> Instant {
        Instant::from_nanos(ns)
    }

    #[test]
    fn mode0_counts_down_then_wraps() {
        let mut m = PitModel::new(ModelConfig::default());
        let mut bus = Ctx::new(BusAddr(0));
        m.set_gate2(t(0), true);
        m.mmio_write(&mut bus, 3, Width::W8, 0xb0);
        m.mmio_write(&mut bus, 2, Width::W8, 0x10);
        assert!(m.ch[2].null_count);
        m.mmio_write(&mut bus, 2, Width::W8, 0x00);
        assert_eq!(m.reload(Channel::Ch2), 16);
        assert!(!m.out(t(0), Channel::Ch2));
        // 10 ticks = 8381 ns.
        assert_eq!(m.count(t(8_381), Channel::Ch2), 6);
        let end = t(16 * 838 + 10);
        assert!(m.out(end, Channel::Ch2));
        assert_eq!(m.count(end, Channel::Ch2), 0);
        assert_eq!(m.events(end, Channel::Ch2), 1);
        let after = t(17 * 838 + 10);
        assert_eq!(m.count(after, Channel::Ch2), 0xffff);
        assert_eq!(m.nmi_sc(after), 0x21);
    }

    #[test]
    fn gate_low_freezes_channel_2() {
        let mut m = PitModel::new(ModelConfig::default());
        let mut bus = Ctx::new(BusAddr(0));
        m.mmio_write(&mut bus, 3, Width::W8, 0xb0);
        m.mmio_write(&mut bus, 2, Width::W8, 0xff);
        m.mmio_write(&mut bus, 2, Width::W8, 0xff);
        assert_eq!(
            m.count(t(1_000_000), Channel::Ch2),
            0xffff,
            "gate low: no counting"
        );
        m.set_gate2(t(1_000_000), true);
        let c = m.count(t(2_000_000), Channel::Ch2);
        assert!((0xffff - 1194..=0xffff - 1192).contains(&c), "{c}");
        m.set_gate2(t(2_000_000), false);
        assert_eq!(m.count(t(5_000_000), Channel::Ch2), c);
    }

    #[test]
    fn firmware_square_wave_counts_by_two_and_latch_holds() {
        let mut m = PitModel::new(ModelConfig::default());
        let mut bus = Ctx::new(BusAddr(0));
        assert_eq!(m.mode(Channel::Ch0), Mode::SquareWave);
        let c = m.count(t(10_000_000), Channel::Ch0);
        // 11931.8 ticks, counting by two: 65536 - 23864 = 41672.
        assert!((41670..=41674).contains(&c), "{c}");
        m.tick(bus.at(t(10_000_000)));
        assert!(m.irq_asserted(), "first half of the square wave is high");
        // Latch, advance, read: the latched value is served.
        m.mmio_write(&mut bus, 3, Width::W8, 0x00);
        bus.set_now(t(20_000_000));
        let lo = m.mmio_read(&mut bus, 0, Width::W8) as u16;
        let hi = m.mmio_read(&mut bus, 0, Width::W8) as u16;
        assert_eq!(lo | hi << 8, c);
        assert_eq!(m.stats().latches, 1);
        // Read-back status: OUT depends on phase, mode 3, LSB/MSB.
        m.mmio_write(&mut bus, 3, Width::W8, 0xe2);
        let s = StatusInfo::decode(Status(m.mmio_read(&mut bus, 0, Width::W8) as u8));
        assert_eq!(s.mode, Mode::SquareWave);
        assert_eq!(s.access, Access::LsbMsb);
        assert!(!s.null_count);
    }

    #[test]
    fn rate_generator_periods() {
        let mut m = PitModel::new(ModelConfig::default());
        let mut bus = Ctx::new(BusAddr(0));
        m.mmio_write(&mut bus, 3, Width::W8, 0x34);
        m.mmio_write(&mut bus, 0, Width::W8, 0x9c); // 11932 = 0x2e9c
        m.mmio_write(&mut bus, 0, Width::W8, 0x2e);
        assert_eq!(m.reload(Channel::Ch0), 11932);
        assert_eq!(m.events(t(55_000_000), Channel::Ch0), 5);
        let c = m.count(t(55_000_000), Channel::Ch0);
        assert!((5960..=5970).contains(&c), "{c}");
        m.inject(Fault::CounterStuck);
        assert_eq!(
            m.count(t(60_000_000), Channel::Ch0),
            11932,
            "stuck: reads as zero elapsed, i.e. the reload value"
        );
        m.clear_faults();
        m.vanish();
        assert_eq!(m.mmio_read(&mut bus, 0, Width::W8), 0xff);
    }

    #[test]
    fn an_8253_ignores_read_back() {
        let mut m = PitModel::new(ModelConfig {
            is_8254: false,
            ..ModelConfig::default()
        });
        let mut bus = Ctx::new(BusAddr(0));
        m.mmio_write(&mut bus, 3, Width::W8, 0xe2);
        assert_eq!(m.stats().bad_writes, 1);
        assert_eq!(m.stats().read_backs, 0);
        m.mmio_write(&mut bus, 3, Width::W8, 0x35); // BCD
        assert_eq!(m.stats().bad_writes, 2);
        m.mmio_read(&mut bus, 0, Width::W16);
        assert_eq!(m.stats().bad_width, 1);
        assert_eq!(m.mmio_read(&mut bus, 3, Width::W8), 0xff);
    }
}
