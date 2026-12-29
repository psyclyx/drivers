//! # halos-pl031-model
//!
//! A software PL031 implementing [`sim::Device`], derived from the
//! PrimeCell RTC TRM (ARM DDI 0224) and checked against QEMU's
//! `hw/rtc/pl031.c`:
//!
//! * a one-second counter from virtual time, `LR` loads it, `DR` reads it;
//! * the alarm: `RIS.AI` rises when the counter reaches `MR` (QEMU fires on
//!   equality through a timer; the model fires when the counter crosses or
//!   lands on `MR`), `MIS = RIS & IMSC`, `ICR` clears;
//! * `CR` with `EN`/`CWEN` writable (the counter runs regardless, as on QEMU
//!   and the ARM silicon);
//! * the ST variants: `YDR`/`YLR`/`YMR` and the packed `DR` word of ST v2
//!   (decoded with the driver's `wire::stv2`, the arithmetic is the model's
//!   own), the broken reset weekday ST v1/v2 ship with;
//! * `PeriphID`/`PCellID` per variant so `Config::for_regs` finds the right
//!   row;
//! * fault injection: an alarm that never fires, a vanished cell.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use hw::Instant;
use hw::amba::{AMBA_CID, PCELL_ID, PERIPH_ID};
use pl031::quirks::Variant;
use pl031::regs;
use pl031::wire::stv2::{Stv2, Stv2Time};
use rtc::RtcTime;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};

/// What the model looks like at reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Which silicon.
    pub variant: Variant,
    /// The counter at virtual time zero, seconds since the epoch (ARM/ST
    /// v1: the `DR` reset value; ST v2: encoded into the date word).
    pub initial_secs: i64,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            variant: Variant::Arm,
            // 2026-11-14 03:46:07 UTC
            initial_secs: 1_794_541_567,
        }
    }
}

/// Faults a test can inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The match comparator is dead: `RIS.AI` never rises.
    AlarmNeverFires,
}

/// The RTC cell.
#[derive(Debug, Clone)]
pub struct RtcModel {
    cfg: ModelConfig,
    now: Instant,
    /// Seconds since the epoch at virtual time zero, after `LR` loads.
    base: i64,
    /// Virtual time of the last `LR` load (the counter restarts from there).
    loaded_at: Instant,
    mr: u32,
    ymr: u32,
    cr: u32,
    imsc: u32,
    ris: u32,
    tlr: u32,
    tcr: u32,
    last_secs: i64,
    alarm_dead: bool,
    presence: Presence,
    /// How many times `MIS.AI` rose.
    fired: u32,
    last_mis: bool,
    /// The weekday field an ST load wrote that disagrees with the date.
    st_wday_override: Option<u8>,
}

impl RtcModel {
    /// A cell at virtual time zero.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            now: Instant::ZERO,
            base: cfg.initial_secs,
            loaded_at: Instant::ZERO,
            mr: 0,
            ymr: 0,
            cr: 0,
            imsc: 0,
            ris: 0,
            tlr: 0,
            tcr: 0,
            last_secs: cfg.initial_secs,
            alarm_dead: false,
            presence: Presence::new(regs::SIZE),
            fired: 0,
            last_mis: false,
            st_wday_override: None,
        };
        if cfg.variant != Variant::Arm {
            // The ST reset value pl031_probe corrects: 2000-01-01 labelled
            // Monday (weekday field 2) instead of Saturday.
            m.base = RtcTime {
                year: 2000,
                month: 1,
                day: 1,
                hour: 0,
                min: 0,
                sec: 0,
            }
            .to_secs();
            m.last_secs = m.base;
            m.st_wday_override = Some(0);
        }
        m
    }
    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject a fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::AlarmNeverFires => self.alarm_dead = true,
        }
    }
    /// Remove the cell from the bus: every read returns all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// The counter now, seconds since the epoch.
    #[must_use]
    pub fn secs(&self) -> i64 {
        let elapsed = self.now.since(self.loaded_at).as_secs();
        self.base + elapsed.cast_signed()
    }
    /// The programmed alarm, seconds since the epoch (ARM/ST v1) or the raw
    /// packed word (ST v2).
    #[must_use]
    pub fn alarm_raw(&self) -> u32 {
        self.mr
    }
    /// How many times the alarm interrupt rose.
    #[must_use]
    pub fn fired(&self) -> u32 {
        self.fired
    }
    /// `CR` as written.
    #[must_use]
    pub fn cr(&self) -> u32 {
        self.cr
    }
    /// The weekday the ST date word reports instead of the computed one,
    /// if a load set one (`None` after the probe fix clears it).
    #[must_use]
    pub fn st_weekday_override(&self) -> Option<u8> {
        self.st_wday_override
    }

    fn dr(&self) -> u32 {
        match self.cfg.variant {
            Variant::Arm | Variant::StV1 => self.secs().cast_unsigned() as u32,
            Variant::StV2 => {
                let tm = RtcTime::from_secs(self.secs());
                let e = Stv2Time::encode(&tm, self.st_wday_override).expect("valid weekday");
                e.time.0
            }
        }
    }
    fn ydr(&self) -> u32 {
        Stv2Time::encode(&RtcTime::from_secs(self.secs()), None)
            .expect("valid")
            .bcd_year
    }
    /// Does the alarm match now? ARM: counter equals `MR`; ST v2: the date
    /// word and year both match.
    fn alarm_matches(&self, secs: i64) -> bool {
        match self.cfg.variant {
            Variant::Arm | Variant::StV1 => secs.cast_unsigned() as u32 == self.mr,
            Variant::StV2 => {
                let e = Stv2Time::encode(&RtcTime::from_secs(secs), None).expect("valid");
                // The weekday field takes part in the comparison on real silicon;
                // the model compares everything but it, as the alarm is set by date.
                let mask = !Stv2::WDAY.mask();
                e.time.0 & mask == self.mr & mask && e.bcd_year == self.ymr
            }
        }
    }
    fn mis(&self) -> u32 {
        self.ris & self.imsc
    }
    fn advance(&mut self) {
        let now_secs = self.secs();
        if !self.alarm_dead {
            // Fire once for every second the counter passed through.
            let mut s = self.last_secs;
            while s <= now_secs {
                if s > self.last_secs && self.alarm_matches(s) {
                    self.ris |= 1;
                    break;
                }
                s += 1;
                if s - self.last_secs > 400 * 86_400 {
                    // Beyond a year in one step: check the endpoint only.
                    if self.alarm_matches(now_secs) {
                        self.ris |= 1;
                    }
                    break;
                }
            }
        }
        self.last_secs = now_secs;
        let m = self.mis() & 1 != 0;
        if m && !self.last_mis {
            self.fired += 1;
        }
        self.last_mis = m;
    }
    fn load(&mut self, secs: i64) {
        self.base = secs;
        self.loaded_at = self.now;
        self.last_secs = secs;
    }
}

// The driver's register map, as offsets a `match` can name.
const DR: usize = regs::DR.offset;
const MR: usize = regs::MR.offset;
const LR: usize = regs::LR.offset;
const CR: usize = regs::CR.offset;
const IMSC: usize = regs::IMSC.offset;
const RIS: usize = regs::RIS.offset;
const MIS: usize = regs::MIS.offset;
const ICR: usize = regs::ICR.offset;
const TDR: usize = regs::TDR.offset;
const TLR: usize = regs::TLR.offset;
const TCR: usize = regs::TCR.offset;
const YDR: usize = regs::YDR.offset;
const YMR: usize = regs::YMR.offset;
const YLR: usize = regs::YLR.offset;

impl DwordRegs for RtcModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        if !self.presence.is_present() {
            return u32::MAX;
        }
        let v2 = self.cfg.variant == Variant::StV2;
        let st = self.cfg.variant != Variant::Arm;
        match offset {
            DR => self.dr(),
            MR => self.mr,
            // LR and ICR are write-only.
            LR | ICR => 0,
            CR => self.cr,
            IMSC => self.imsc,
            RIS => self.ris,
            MIS => self.mis(),
            TDR | TLR if st => self.tlr,
            TCR if st => self.tcr,
            YDR if v2 => self.ydr(),
            YMR if v2 => self.ymr,
            YLR if v2 => 0,
            PERIPH_ID..=0xfef => {
                let id: u32 = match self.cfg.variant {
                    Variant::Arm => 0x0004_1031,
                    Variant::StV1 => 0x0018_0031,
                    Variant::StV2 => 0x0028_0031,
                };
                (id >> (8 * ((offset - PERIPH_ID) / 4))) & 0xff
            }
            PCELL_ID..=0xfff => (AMBA_CID >> (8 * ((offset - PCELL_ID) / 4))) & 0xff,
            _ => 0,
        }
    }

    fn write_dword(&mut self, _cx: &mut Ctx, offset: usize, value: u32) {
        if !self.presence.is_present() {
            return;
        }
        let v2 = self.cfg.variant == Variant::StV2;
        let st = self.cfg.variant != Variant::Arm;
        match offset {
            MR => {
                self.mr = value;
                // A match register equal to the current second fires at once.
                self.last_secs = self.secs() - 1;
            }
            LR => {
                if v2 {
                    let st = Stv2Time {
                        time: Stv2(value),
                        bcd_year: self.ydr(),
                    };
                    let (tm, wday) = st.decode();
                    self.st_wday_override = (wday != tm.weekday()).then_some(wday);
                    self.load(tm.to_secs());
                } else {
                    self.load(i64::from(value));
                }
            }
            CR => self.cr = value & (regs::Cr::EN.mask() | regs::Cr::CWEN.mask()),
            IMSC => self.imsc = value & 0b11,
            ICR => self.ris &= !(value & 0b11),
            TLR if st => self.tlr = value,
            TCR if st => self.tcr = value & regs::Tcr::EN.mask(),
            YMR if v2 => self.ymr = value & 0xffff,
            YLR if v2 => {
                // The year load takes effect with the next LR write; keep the
                // date and change the year.
                let tm = RtcTime::from_secs(self.secs());
                let year = pl031::wire::stv2::bcd_to_year(value);
                let mut t = tm;
                t.year = year;
                if t.is_valid() {
                    self.load(t.to_secs());
                }
            }
            _ => {}
        }
        self.advance();
    }
}

impl Device for RtcModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        // RTCDR counts seconds between ticks: catch up to the access time first.
        sim::catch_up(self, cx);
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        sim::catch_up(self, cx);
        self.write_dwords(cx, offset, width, value);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.now = self.now.max(now);
        self.advance();
        // Next second boundary, while an alarm could still fire.
        if self.alarm_dead || self.ris & 1 != 0 {
            return None;
        }
        let elapsed_ns = self.now.since(self.loaded_at).as_nanos() as u64;
        let next = elapsed_ns
            .div_ceil(1_000_000_000)
            .max(elapsed_ns / 1_000_000_000 + 1)
            * 1_000_000_000;
        Some(self.loaded_at + core::time::Duration::from_nanos(next))
    }
    fn irq_asserted(&self) -> bool {
        self.mis() != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::time::Duration;
    use hw::BusAddr;

    #[test]
    fn counts_loads_and_alarms() {
        let mut bus = Ctx::new(BusAddr(0));
        let mut m = RtcModel::new(ModelConfig::default());
        let t0 = ModelConfig::default().initial_secs.cast_unsigned();
        assert_eq!(m.read_dwords(&mut bus, 0x00, Width::W32), t0);
        m.tick(bus.at(Instant::from_nanos(2_500_000_000)));
        assert_eq!(m.read_dwords(&mut bus, 0x00, Width::W32), t0 + 2);
        // Load 100 and alarm at 103.
        m.write_dwords(&mut bus, 0x08, Width::W32, 100);
        assert_eq!(m.read_dwords(&mut bus, 0x00, Width::W32), 100);
        m.write_dwords(&mut bus, 0x04, Width::W32, 103);
        m.write_dwords(&mut bus, 0x10, Width::W32, 1);
        let next = m.tick(bus.at(m.now)).unwrap();
        assert_eq!(next, Instant::from_nanos(3_500_000_000));
        m.tick(bus.at(Instant::from_nanos(5_400_000_000)));
        assert_eq!(m.read_dwords(&mut bus, 0x00, Width::W32), 102);
        assert!(!m.irq_asserted());
        m.tick(bus.at(Instant::from_nanos(5_600_000_000)));
        assert_eq!(m.read_dwords(&mut bus, 0x00, Width::W32), 103);
        assert!(m.irq_asserted());
        assert_eq!(m.read_dwords(&mut bus, 0x18, Width::W32), 1);
        m.write_dwords(&mut bus, 0x1c, Width::W32, 1);
        assert!(!m.irq_asserted());
        assert_eq!(m.fired(), 1);
        // Skipping over the match second still fires.
        m.write_dwords(&mut bus, 0x04, Width::W32, 110);
        m.tick(bus.at(m.now + Duration::from_secs(20)));
        assert!(m.irq_asserted());
        // Masked: RIS set, MIS clear.
        m.write_dwords(&mut bus, 0x10, Width::W32, 0);
        assert!(!m.irq_asserted());
        assert_eq!(m.read_dwords(&mut bus, 0x14, Width::W32), 1);
        m.write_dwords(&mut bus, 0x0c, Width::W32, 1);
        assert_eq!(m.cr(), 1);
        assert_eq!(m.read_dwords(&mut bus, 0xfe0, Width::W32), 0x31);
        assert_eq!(m.read_dwords(&mut bus, 0xfe8, Width::W32), 0x04);
        assert_eq!(m.read_dwords(&mut bus, 0xff0, Width::W32), 0x0d);
        assert_eq!(
            m.read_dwords(&mut bus, 0x30, Width::W32),
            0,
            "no YDR on ARM"
        );
        assert_eq!(m.alarm_raw(), 110);
    }

    #[test]
    fn stv2_date_word_and_reset_bug() {
        let mut bus = Ctx::new(BusAddr(0));
        let mut m = RtcModel::new(ModelConfig {
            variant: Variant::StV2,
            initial_secs: 0,
        });
        assert_eq!(m.read_dwords(&mut bus, 0x30, Width::W32), 0x2000);
        let dr = m.read_dwords(&mut bus, 0x00, Width::W32) as u32;
        assert_eq!(dr & ((0xf << 25) | (0x1f << 20) | (0x7 << 17)), 0x0212_0000);
        assert_eq!(m.st_weekday_override(), Some(0));
        // The probe fix: YLR 0x2000 then LR with weekday 7.
        m.write_dwords(&mut bus, 0x38, Width::W32, 0x2000);
        m.write_dwords(&mut bus, 0x08, Width::W32, u64::from(dr | (7 << 17)));
        assert_eq!(m.st_weekday_override(), None);
        assert_eq!(m.secs(), 946_684_800);
        // Alarm one minute later by date word.
        let at = RtcTime::from_secs(946_684_860);
        let e = Stv2Time::encode(&at, None).unwrap();
        m.write_dwords(&mut bus, 0x34, Width::W32, u64::from(e.bcd_year));
        m.write_dwords(&mut bus, 0x04, Width::W32, u64::from(e.time.0));
        m.write_dwords(&mut bus, 0x10, Width::W32, 1);
        m.tick(bus.at(Instant::from_nanos(59_000_000_000)));
        assert!(!m.irq_asserted());
        m.tick(bus.at(Instant::from_nanos(60_000_000_000)));
        assert!(m.irq_asserted());
        assert_eq!(m.read_dwords(&mut bus, 0xfe8, Width::W32), 0x28);
        assert_eq!(
            m.read_dwords(&mut bus, 0x34, Width::W32),
            u64::from(e.bcd_year)
        );
    }

    #[test]
    fn faults() {
        let mut bus = Ctx::new(BusAddr(0));
        let mut m = RtcModel::new(ModelConfig::default());
        m.inject(Fault::AlarmNeverFires);
        m.write_dwords(
            &mut bus,
            0x04,
            Width::W32,
            u64::from(m.secs().cast_unsigned() as u32 + 1),
        );
        m.write_dwords(&mut bus, 0x10, Width::W32, 1);
        assert!(m.tick(bus.at(Instant::from_nanos(5_000_000_000))).is_none());
        assert!(!m.irq_asserted());
        m.vanish();
        assert_eq!(m.read_dwords(&mut bus, 0x0c, Width::W32), u32::MAX as u64);
        m.write_dwords(&mut bus, 0x0c, Width::W32, 1);
        assert_eq!(m.cr(), 0);
        assert_eq!(m.config().variant, Variant::Arm);
    }
}
