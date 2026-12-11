//! # pure-rtc-cmos-model
//!
//! A software MC146818 implementing [`pure_sim::Device`], derived from the
//! Motorola data sheet and checked against QEMU's `hw/rtc/mc146818rtc.c`
//! (BCD, 24-hour, century at `0x32`), for exercising `pure-rtc-cmos`
//! against something that behaves like the chip:
//!
//! * the index/data port pair at bytes 0/1 (bit 7 of the index ignored)
//!   and the bank-2 pair at bytes 2/3 when the NVRAM has 256 bytes;
//! * a clock ticking in virtual time: one update per second, `UIP`
//!   raised for a configurable window before each update, `UF` on every
//!   update, the alarm compare with the `0xC0` "don't care" rule (and the
//!   enhanced day/month alarm registers when configured), the periodic
//!   flag at the `RTC_RATE_SELECT` rate, `IRQF` as the OR of enabled
//!   flags and the IRQ 8 line from it;
//! * `RTC_SET` freezing updates, register C cleared by read, register D
//!   read-only, BCD or binary and 12- or 24-hour forms as the model's own
//!   configuration says (the driver reads register B to find out);
//! * fault injection: `UIP` stuck, `UIP` on the next *n* register A
//!   reads, a seconds value that changes between the driver's two reads,
//!   `VRT` clear, the device vanished.
//!
//! The model shares the calendar arithmetic (`pure_rtc_cmos::wire::time`)
//! with the driver, as a model may share pure codecs; its BCD, 12-hour
//! and alarm behaviour is written here independently so the two check
//! each other.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::time::Duration;

use pure_hw::Instant;
use pure_rtc_cmos::wire::time::{RtcTime, time64_to_tm};
use pure_sim::{Bus, Device, Width};

/// Register indices (the data sheet's numbering).
const SECONDS: u8 = 0;
const SECONDS_ALARM: u8 = 1;
const MINUTES: u8 = 2;
const MINUTES_ALARM: u8 = 3;
const HOURS: u8 = 4;
const HOURS_ALARM: u8 = 5;
const DAY_OF_WEEK: u8 = 6;
const DAY_OF_MONTH: u8 = 7;
const MONTH: u8 = 8;
const YEAR: u8 = 9;
const REG_A: u8 = 10;
const REG_B: u8 = 11;
const REG_C: u8 = 12;
const REG_D: u8 = 13;

const A_UIP: u8 = 0x80;
const A_DV: u8 = 0x70;
const A_RS: u8 = 0x0f;
const B_SET: u8 = 0x80;
const B_PIE: u8 = 0x40;
const B_AIE: u8 = 0x20;
const B_UIE: u8 = 0x10;
const B_DM: u8 = 0x04;
const B_24H: u8 = 0x02;
const C_IRQF: u8 = 0x80;
const C_PF: u8 = 0x40;
const C_AF: u8 = 0x20;
const C_UF: u8 = 0x10;
const D_VRT: u8 = 0x80;

/// Static chip properties and the clock's starting point.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// Time bytes are binary (`RTC_DM_BINARY` set) rather than BCD.
    pub binary: bool,
    /// 24-hour mode (`RTC_24H` set); otherwise hours bit 7 is PM.
    pub h24: bool,
    /// Where the century byte lives, if the "firmware" maintains one.
    pub century_reg: Option<u8>,
    /// An enhanced day-of-month alarm register, if any.
    pub day_alarm_reg: Option<u8>,
    /// An enhanced month alarm register, if any (needs `day_alarm_reg`).
    pub mon_alarm_reg: Option<u8>,
    /// The clock at virtual time zero, seconds since the epoch.
    pub start_time: i64,
    /// How long `UIP` reads set before each update (the data sheet's
    /// 244 µs + 1.984 ms; 2.228 ms total).
    pub uip_window: Duration,
    /// Bytes of address space: 128, or 256 with bank 2 at bytes 2/3.
    pub nvram_size: usize,
    /// `RTC_VRT` at start.
    pub vrt: bool,
    /// Register A divider bits at start (`RTC_REF_CLCK_32KHZ`).
    pub divider: u8,
}

impl Default for ModelConfig {
    /// QEMU's `mc146818rtc`: BCD, 24-hour, century at `0x32`, 128 bytes,
    /// the clock at 2024-11-14 12:34:56 UTC.
    fn default() -> Self {
        Self {
            binary: false,
            h24: true,
            century_reg: Some(0x32),
            day_alarm_reg: None,
            mon_alarm_reg: None,
            start_time: 1_731_587_696,
            uip_window: Duration::from_micros(2228),
            nvram_size: 128,
            vrt: true,
            divider: 0x20,
        }
    }
}

/// A fault to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `UIP` reads set forever (a dead oscillator).
    UipStuck,
    /// `UIP` reads set on the next `n` register A reads, then behaves.
    UipReads(u32),
    /// The next `n` times the driver re-reads `RTC_SECONDS` to revalidate,
    /// the value differs (an update slipped in between).
    SecondsRace(u32),
    /// `RTC_VRT` clear: the battery is dead.
    VrtClear,
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Register writes of any kind.
    pub writes: u64,
    /// Writes to time/date registers.
    pub time_writes: u64,
    /// Reads of register C (each clears the flags).
    pub reg_c_reads: u64,
    /// Updates (second boundaries) performed.
    pub updates: u64,
    /// Updates skipped because `SET` was held.
    pub frozen_updates: u64,
    /// Accesses of a width other than 8 bits.
    pub bad_width: u64,
    /// Writes to register C, D or an undefined offset.
    pub bad_writes: u64,
}

/// The MC146818.
#[derive(Debug)]
pub struct RtcModel {
    cfg: ModelConfig,
    /// The whole address space; bytes 0..14 of the time registers are
    /// shadows refreshed from `time` on every update.
    ram: Vec<u8>,
    /// The clock as of the last update, seconds since the epoch.
    time: i64,
    /// Virtual time of the last update.
    epoch: Instant,
    now: Instant,
    index: u8,
    index2: u8,
    reg_a: u8,
    reg_b: u8,
    reg_c: u8,
    reg_d: u8,
    next_pf: Option<Instant>,
    uip_stuck: bool,
    uip_reads: u32,
    race: u32,
    seconds_reads: u32,
    gone: bool,
    stats: Stats,
}

impl RtcModel {
    /// A chip described by `cfg`, with the clock running.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            ram: vec![0; cfg.nvram_size.max(64)],
            time: cfg.start_time,
            epoch: Instant::ZERO,
            now: Instant::ZERO,
            index: 0,
            index2: 0,
            reg_a: cfg.divider & A_DV,
            reg_b: (if cfg.binary { B_DM } else { 0 }) | (if cfg.h24 { B_24H } else { 0 }),
            reg_c: 0,
            reg_d: if cfg.vrt { D_VRT } else { 0 },
            next_pf: None,
            uip_stuck: false,
            uip_reads: 0,
            race: 0,
            seconds_reads: 0,
            gone: false,
            stats: Stats::default(),
            cfg,
        };
        m.refresh_shadow();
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
    /// The clock as of the last update, seconds since the epoch.
    #[must_use]
    pub fn time(&self) -> i64 {
        self.time
    }
    /// Move the clock (as if the battery had been swapped).
    pub fn set_time(&mut self, unix: i64) {
        self.time = unix;
        self.refresh_shadow();
    }
    /// Register B as the chip holds it.
    #[must_use]
    pub fn reg_b(&self) -> u8 {
        self.reg_b
    }
    /// Register A as the chip holds it (without the live `UIP` bit).
    #[must_use]
    pub fn reg_a(&self) -> u8 {
        self.reg_a
    }
    /// Register C (the pending flags) without clearing it.
    #[must_use]
    pub fn reg_c(&self) -> u8 {
        self.reg_c_value()
    }
    /// The raw address space (time shadows at 0..14, alarms, NVRAM).
    #[must_use]
    pub fn ram(&self) -> &[u8] {
        &self.ram
    }
    /// Mutable address space, for a test seeding NVRAM.
    pub fn ram_mut(&mut self) -> &mut [u8] {
        &mut self.ram
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::UipStuck => self.uip_stuck = true,
            Fault::UipReads(n) => self.uip_reads = n,
            Fault::SecondsRace(n) => self.race = n,
            Fault::VrtClear => self.reg_d &= !D_VRT,
        }
    }
    /// Clear every injected fault.
    pub fn clear_faults(&mut self) {
        self.uip_stuck = false;
        self.uip_reads = 0;
        self.race = 0;
        self.reg_d = if self.cfg.vrt { D_VRT } else { 0 };
    }
    /// Leave the bus: every read returns all ones, writes are dropped.
    pub fn vanish(&mut self) {
        self.gone = true;
    }

    // -- encoding, the model's own -----------------------------------------

    fn enc(&self, v: u8) -> u8 {
        if self.reg_b & B_DM != 0 {
            v
        } else {
            (v / 10) * 16 + v % 10
        }
    }
    fn dec(&self, raw: u8) -> u8 {
        if self.reg_b & B_DM != 0 {
            raw
        } else {
            (raw >> 4) * 10 + (raw & 0x0f)
        }
    }
    fn enc_hours(&self, h: u8) -> u8 {
        if self.reg_b & B_24H != 0 {
            return self.enc(h);
        }
        // Data sheet: 12-hour mode, bit 7 PM, 12 = midnight/noon.
        let pm = h >= 12;
        let mut h12 = h % 12;
        if h12 == 0 {
            h12 = 12;
        }
        self.enc(h12) | if pm { 0x80 } else { 0 }
    }
    fn dec_hours(&self, raw: u8) -> u8 {
        if self.reg_b & B_24H != 0 {
            return self.dec(raw);
        }
        let pm = raw & 0x80 != 0;
        let h12 = self.dec(raw & 0x7f) % 12;
        h12 + if pm { 12 } else { 0 }
    }

    fn fields(&self) -> (RtcTime, u8) {
        let bd = time64_to_tm(self.time);
        (bd.time, bd.wday)
    }

    /// Rewrite the time shadows from `time`.
    fn refresh_shadow(&mut self) {
        let (t, wday) = self.fields();
        self.ram[SECONDS as usize] = self.enc(t.sec);
        self.ram[MINUTES as usize] = self.enc(t.min);
        self.ram[HOURS as usize] = self.enc_hours(t.hour);
        self.ram[DAY_OF_WEEK as usize] = self.enc(wday + 1);
        self.ram[DAY_OF_MONTH as usize] = self.enc(t.mday);
        self.ram[MONTH as usize] = self.enc(t.mon + 1);
        self.ram[YEAR as usize] = self.enc((t.year % 100) as u8);
        if let Some(c) = self.cfg.century_reg {
            self.ram[c as usize] = self.enc((t.full_year() / 100) as u8);
        }
    }

    /// Recompute `time` from the shadows after the driver wrote one.
    fn absorb_shadow(&mut self) {
        let year2 = self.dec(self.ram[YEAR as usize]) as u32;
        let century = self
            .cfg
            .century_reg
            .map_or(if year2 < 70 { 20 } else { 19 }, |c| {
                self.dec(self.ram[c as usize]) as u32
            });
        let t = RtcTime::civil(
            (century * 100 + year2) as u16,
            self.dec(self.ram[MONTH as usize]),
            self.dec(self.ram[DAY_OF_MONTH as usize]),
            self.dec_hours(self.ram[HOURS as usize]),
            self.dec(self.ram[MINUTES as usize]),
            self.dec(self.ram[SECONDS as usize]),
        );
        self.time = t.to_time64();
    }

    fn alarm_matches(&self) -> bool {
        let dont_care = |b: u8| b & 0xc0 == 0xc0;
        let m =
            |reg: u8, cur: u8| dont_care(self.ram[reg as usize]) || self.ram[reg as usize] == cur;
        let mut ok = m(SECONDS_ALARM, self.ram[SECONDS as usize])
            && m(MINUTES_ALARM, self.ram[MINUTES as usize])
            && m(HOURS_ALARM, self.ram[HOURS as usize]);
        if let Some(d) = self.cfg.day_alarm_reg {
            let v = self.ram[d as usize] & 0x3f;
            ok &= v == 0 || dont_care(self.ram[d as usize]) || v == self.ram[DAY_OF_MONTH as usize];
            if let Some(mo) = self.cfg.mon_alarm_reg {
                let v = self.ram[mo as usize];
                ok &= v == 0 || dont_care(v) || v == self.ram[MONTH as usize];
            }
        }
        ok
    }

    fn reg_c_value(&self) -> u8 {
        let c = self.reg_c & 0x70;
        let enabled = c & self.reg_b & (B_PIE | B_AIE | B_UIE);
        c | if enabled != 0 { C_IRQF } else { 0 }
    }

    fn period(&self) -> Option<Duration> {
        let hz = match self.reg_a & A_RS {
            0 => return None,
            1 => 256,
            2 => 128,
            rs => 65536u32 >> rs,
        };
        Some(Duration::from_nanos(1_000_000_000 / u64::from(hz)))
    }

    fn one_update(&mut self) {
        self.time += 1;
        self.refresh_shadow();
        self.reg_c |= C_UF;
        if self.alarm_matches() {
            self.reg_c |= C_AF;
        }
        self.stats.updates += 1;
    }

    fn uip_live(&self) -> bool {
        if self.reg_b & B_SET != 0 {
            return false;
        }
        let since = self.now.since(self.epoch);
        since + self.cfg.uip_window >= Duration::from_secs(1)
    }

    fn read_reg(&mut self, idx: u8) -> u8 {
        let idx = idx & 0x7f;
        match idx {
            SECONDS => {
                self.seconds_reads += 1;
                let v = self.ram[SECONDS as usize];
                if self.race > 0 && self.seconds_reads.is_multiple_of(2) {
                    self.race -= 1;
                    return self.enc((self.dec(v) + 1) % 60);
                }
                v
            }
            REG_A => {
                let mut uip = self.uip_live() || self.uip_stuck;
                if self.uip_reads > 0 {
                    self.uip_reads -= 1;
                    uip = true;
                }
                (self.reg_a & 0x7f) | if uip { A_UIP } else { 0 }
            }
            REG_B => self.reg_b,
            REG_C => {
                self.stats.reg_c_reads += 1;
                let v = self.reg_c_value();
                self.reg_c = 0;
                v
            }
            REG_D => self.reg_d,
            _ => self.ram.get(idx as usize).copied().unwrap_or(0xff),
        }
    }

    fn write_reg(&mut self, idx: u8, v: u8) {
        let idx = idx & 0x7f;
        self.stats.writes += 1;
        match idx {
            REG_A => {
                self.reg_a = v & 0x7f;
                self.next_pf = self.period().map(|p| self.now + p);
            }
            REG_B => {
                let was_set = self.reg_b & B_SET != 0;
                self.reg_b = v;
                if was_set && v & B_SET == 0 {
                    // Updates resume; the first happens a full second later
                    // (the divider was reset by the driver's DIV_RESET2).
                    self.absorb_shadow();
                    self.epoch = self.now;
                }
                self.refresh_shadow();
            }
            REG_C | REG_D => self.stats.bad_writes += 1,
            SECONDS | MINUTES | HOURS | DAY_OF_WEEK | DAY_OF_MONTH | MONTH | YEAR => {
                self.stats.time_writes += 1;
                self.ram[idx as usize] = v;
                if self.reg_b & B_SET == 0 {
                    self.absorb_shadow();
                    self.refresh_shadow();
                }
            }
            _ => {
                if let Some(b) = self.ram.get_mut(idx as usize) {
                    *b = v;
                    if Some(idx) == self.cfg.century_reg && self.reg_b & B_SET == 0 {
                        self.absorb_shadow();
                        self.refresh_shadow();
                    }
                } else {
                    self.stats.bad_writes += 1;
                }
            }
        }
    }

    fn bank2(&self) -> bool {
        self.cfg.nvram_size > 128
    }
}

impl Device for RtcModel {
    fn mmio_read(&mut self, _bus: &mut Bus, offset: usize, width: Width) -> u64 {
        if width != Width::W8 {
            self.stats.bad_width += 1;
        }
        if self.gone {
            return width.mask();
        }
        let v = match offset {
            1 => self.read_reg(self.index),
            3 if self.bank2() => self.ram[128 + usize::from(self.index2 & 0x7f)],
            _ => 0xff,
        };
        u64::from(v)
    }

    fn mmio_write(&mut self, _bus: &mut Bus, offset: usize, width: Width, value: u64) {
        if width != Width::W8 {
            self.stats.bad_width += 1;
        }
        if self.gone {
            return;
        }
        let v = value as u8;
        match offset {
            0 => self.index = v & 0x7f,
            1 => self.write_reg(self.index, v),
            2 if self.bank2() => self.index2 = v & 0x7f,
            3 if self.bank2() => {
                self.stats.writes += 1;
                self.ram[128 + usize::from(self.index2 & 0x7f)] = v;
            }
            _ => self.stats.bad_writes += 1,
        }
    }

    fn tick(&mut self, _bus: &mut Bus, now: Instant) -> Option<Instant> {
        self.now = now;
        let second = Duration::from_secs(1);
        if self.reg_b & B_SET != 0 {
            // Frozen: the divider is held, nothing advances.
            while now.since(self.epoch) >= second {
                self.epoch = self.epoch + second;
                self.stats.frozen_updates += 1;
            }
        } else {
            while now.since(self.epoch) >= second {
                self.epoch = self.epoch + second;
                self.one_update();
            }
        }
        if let (Some(p), Some(next)) = (self.period(), self.next_pf)
            && now >= next
        {
            self.reg_c |= C_PF;
            let mut n = next;
            while n <= now {
                n = n + p;
            }
            self.next_pf = Some(n);
        }
        let next_update = self.epoch + second;
        // Wake at the start of the UIP window (so `now` is current when it
        // opens; `uip_live` is computed from it) and at the update. Inside
        // the window nothing changes until the update.
        let uip_start = Instant::from_nanos(
            next_update
                .as_nanos()
                .saturating_sub(self.cfg.uip_window.as_nanos() as u64),
        );
        let mut next = if now < uip_start {
            uip_start
        } else {
            next_update
        };
        if let Some(pf) = self.next_pf {
            next = next.min(pf);
        }
        Some(next.max(Instant::from_nanos(now.as_nanos() + 1)))
    }

    fn irq_asserted(&self) -> bool {
        !self.gone && self.reg_c_value() & C_IRQF != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::BusAddr;

    fn rd(m: &mut RtcModel, bus: &mut Bus, idx: u8) -> u8 {
        m.mmio_write(bus, 0, Width::W8, u64::from(idx));
        m.mmio_read(bus, 1, Width::W8) as u8
    }

    #[test]
    fn shadows_are_bcd_24h_with_century() {
        let mut bus = Bus::new(BusAddr(0));
        let mut m = RtcModel::new(ModelConfig::default());
        // 2024-11-14 12:34:56
        assert_eq!(rd(&mut m, &mut bus, SECONDS), 0x56);
        assert_eq!(rd(&mut m, &mut bus, MINUTES), 0x34);
        assert_eq!(rd(&mut m, &mut bus, HOURS), 0x12);
        assert_eq!(rd(&mut m, &mut bus, DAY_OF_MONTH), 0x14);
        assert_eq!(rd(&mut m, &mut bus, MONTH), 0x11);
        assert_eq!(rd(&mut m, &mut bus, YEAR), 0x24);
        assert_eq!(rd(&mut m, &mut bus, 0x32), 0x20);
        assert_eq!(
            rd(&mut m, &mut bus, DAY_OF_WEEK),
            5,
            "Thursday is 5 (Sunday = 1)"
        );
        assert_eq!(rd(&mut m, &mut bus, REG_B), B_24H);
        assert_eq!(rd(&mut m, &mut bus, REG_D), D_VRT);
        assert_eq!(m.mmio_read(&mut bus, 0, Width::W8), 0xff);
    }

    #[test]
    fn ticks_update_and_flag() {
        let mut bus = Bus::new(BusAddr(0));
        let mut m = RtcModel::new(ModelConfig::default());
        m.tick(&mut bus, Instant::from_nanos(2_500_000_000));
        assert_eq!(m.time(), 1_731_587_698);
        assert_eq!(m.stats().updates, 2);
        assert_eq!(rd(&mut m, &mut bus, REG_C), C_UF, "UF without IRQF");
        assert_eq!(rd(&mut m, &mut bus, REG_C), 0, "cleared by read");
        // UIP in the window before the next update.
        m.tick(&mut bus, Instant::from_nanos(2_999_000_000));
        assert_ne!(rd(&mut m, &mut bus, REG_A) & A_UIP, 0);
        m.tick(&mut bus, Instant::from_nanos(3_100_000_000));
        assert_eq!(rd(&mut m, &mut bus, REG_A) & A_UIP, 0);
    }

    #[test]
    fn twelve_hour_binary_and_writes() {
        let mut bus = Bus::new(BusAddr(0));
        let cfg = ModelConfig {
            binary: true,
            h24: false,
            start_time: 1_731_587_696 + 3600, // 13:34:56
            ..ModelConfig::default()
        };
        let mut m = RtcModel::new(cfg);
        assert_eq!(rd(&mut m, &mut bus, HOURS), 0x81);
        assert_eq!(rd(&mut m, &mut bus, MINUTES), 34);
        // Write 23:00:00 through the registers with SET held.
        m.mmio_write(&mut bus, 0, Width::W8, u64::from(REG_B));
        m.mmio_write(&mut bus, 1, Width::W8, u64::from(B_SET | B_DM));
        for (i, v) in [(HOURS, 0x8bu8), (MINUTES, 0), (SECONDS, 0)] {
            m.mmio_write(&mut bus, 0, Width::W8, u64::from(i));
            m.mmio_write(&mut bus, 1, Width::W8, u64::from(v));
        }
        m.mmio_write(&mut bus, 0, Width::W8, u64::from(REG_B));
        m.mmio_write(&mut bus, 1, Width::W8, u64::from(B_DM));
        assert_eq!(time64_to_tm(m.time()).time.hour, 23);
        assert_eq!(rd(&mut m, &mut bus, HOURS), 0x8b);
    }

    #[test]
    fn alarm_and_periodic() {
        let mut bus = Bus::new(BusAddr(0));
        let mut m = RtcModel::new(ModelConfig::default());
        // Alarm at 12:34:58 with AIE.
        for (i, v) in [
            (SECONDS_ALARM, 0x58u8),
            (MINUTES_ALARM, 0xff),
            (HOURS_ALARM, 0xff),
            (REG_B, B_24H | B_AIE),
        ] {
            m.mmio_write(&mut bus, 0, Width::W8, u64::from(i));
            m.mmio_write(&mut bus, 1, Width::W8, u64::from(v));
        }
        m.tick(&mut bus, Instant::from_nanos(1_500_000_000));
        assert!(!m.irq_asserted());
        m.tick(&mut bus, Instant::from_nanos(2_500_000_000));
        assert!(m.irq_asserted());
        assert_eq!(rd(&mut m, &mut bus, REG_C), C_IRQF | C_AF | C_UF);
        assert!(!m.irq_asserted());
        // 1024 Hz periodic.
        m.mmio_write(&mut bus, 0, Width::W8, u64::from(REG_A));
        m.mmio_write(&mut bus, 1, Width::W8, 0x26);
        let next = m
            .tick(&mut bus, Instant::from_nanos(2_500_000_000))
            .unwrap();
        assert!(next.as_nanos() <= 2_500_000_000 + 1_000_000);
        m.tick(&mut bus, Instant::from_nanos(2_502_000_000));
        assert_ne!(rd(&mut m, &mut bus, REG_C) & C_PF, 0);
    }
}
