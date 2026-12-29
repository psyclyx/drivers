//! # halos-hpet-model
//!
//! A software HPET block implementing [`sim::Device`], derived from
//! the IA-PC HPET 1.0a specification and checked against QEMU's
//! `hw/timer/hpet.c` behaviour (its identity `0x8086a201`, 3 timers,
//! 100 MHz, 64-bit counter, legacy routing), for exercising `halos-hpet`
//! against something that behaves like silicon:
//!
//! * the 1 KiB dword register file with the spec's read-only capability
//!   bits, the RW1C `HPET_STATUS`, the writable mask of `HPET_Tn_CFG`
//!   (QEMU's `HPET_TN_CFG_WRITE_MASK`) and the self-clearing `SETVAL`;
//! * a main counter that runs from virtual time while `HPET_CFG.ENABLE`
//!   is set, 32 or 64 bits wide, writable while stopped;
//! * comparators in one-shot and periodic mode with the accumulator
//!   protocol (with `SETVAL` the first comparator write sets the match
//!   point, every write sets the period while periodic), 32-bit mode,
//!   level-triggered status bits and edge pulses, `Tn_INT_ROUTE_CAP`
//!   routing and the FSB route register;
//! * fault injection: a counter that does not count, a configuration
//!   register that answers all ones for a while (the SB700 SMM emulation),
//!   a block that vanishes.
//!
//! The model decodes registers with `hpet::regs` and `hpet::wire`;
//! everything about *behaviour* is written here independently so the two
//! check each other.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use hpet::regs::{self, Cfg, HPET_MMAP_SIZE, Id, TnCfg};
use hpet::wire::Capabilities;
use hw::Instant;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};

/// Static block properties.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// `COUNTER_CLK_PERIOD` in femtoseconds (QEMU: 10 ns = 100 MHz).
    pub period_fs: u32,
    /// Number of timers, 1..=32 (QEMU: 3).
    pub timers: u8,
    /// `COUNT_SIZE_CAP`: 64-bit main counter.
    pub count_size_64: bool,
    /// `LEG_RT_CAP`.
    pub legacy_cap: bool,
    /// `Tn_FSB_INT_DELCAP` on every timer (QEMU: only with `msi=on`).
    pub fsb_cap: bool,
    /// `Tn_PER_INT_CAP` on every timer.
    pub periodic_cap: bool,
    /// `Tn_SIZE_CAP` on every timer (QEMU: yes).
    pub timer_64bit: bool,
    /// Vendor id in `HPET_ID`.
    pub vendor: u16,
    /// Revision in `HPET_ID`.
    pub revision: u8,
    /// `Tn_INT_ROUTE_CAP` on every timer (QEMU PC: `HPET_INTCAP`, inputs
    /// 2, 8 and 16..=23 by default).
    pub route_cap: u32,
    /// `HPET_CFG` as firmware left it.
    pub boot_cfg: u32,
    /// `Tn_INT_ROUTE_CNF` as firmware left it on every timer.
    pub boot_route: u8,
    /// Extra bits firmware left in `HPET_CFG` / `HPET_Tn_CFG` (to exercise
    /// the "Unknown bits" warnings).
    pub boot_unknown_bits: u32,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            period_fs: 10_000_000,
            timers: 3,
            count_size_64: true,
            legacy_cap: true,
            fsb_cap: false,
            periodic_cap: true,
            timer_64bit: true,
            vendor: 0x8086,
            revision: 1,
            route_cap: 0x00ff_0104,
            boot_cfg: 0,
            boot_route: 0,
            boot_unknown_bits: 0,
        }
    }
}

/// A fault to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The main counter never moves (`hpet_counting()` fails).
    CounterStuck,
    /// The next `n` reads of `HPET_CFG` answer all ones (the AMD SB700
    /// SMM emulation warming up).
    CfgInvalidReads(u32),
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Writes to a comparator.
    pub comparator_writes: u64,
    /// Comparator writes that landed with `SETVAL` set (accumulator loads).
    pub setval_writes: u64,
    /// `HPET_STATUS` acknowledgements.
    pub status_acks: u64,
    /// Main counter writes while the counter was running (undefined per spec).
    pub counter_writes_running: u64,
    /// Writes of a width other than 32 bits (the driver should never issue one).
    pub bad_width: u64,
    /// Writes to reserved or read-only offsets.
    pub bad_writes: u64,
}

#[derive(Debug, Clone, Default)]
struct TimerState {
    /// Low dword of `Tn_CFG`: the writable bits plus the capability bits.
    cfg: u32,
    /// Comparator (the next match point).
    cmp: u64,
    /// Period while periodic.
    period: u64,
    /// FSB route: address high, data low.
    route: u64,
    /// Level-mode status bit.
    pending: bool,
    /// An edge fired since the last tick.
    edge: bool,
    /// Matches so far.
    fired: u64,
}

/// The block.
#[derive(Debug, Clone)]
pub struct HpetModel {
    cfg: ModelConfig,
    gcfg: u32,
    /// Counter value at `started_at` (or frozen value while stopped).
    base: u64,
    started_at: Option<Instant>,
    /// When the next comparator match was scheduled, at the last tick.
    match_due: Option<Instant>,
    now: Instant,
    /// Counter value the comparators were last checked against.
    last: u64,
    timers: Vec<TimerState>,
    stuck: bool,
    cfg_invalid_reads: u32,
    presence: Presence,
    stats: Stats,
}

impl HpetModel {
    /// A block in its power-on / firmware-left state.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let timers = (0..cfg.timers)
            .map(|_| TimerState {
                cfg: Self::cap_bits(&cfg)
                    | (u32::from(cfg.boot_route) << regs::HPET_TN_ROUTE_SHIFT)
                    | (cfg.boot_unknown_bits & !TnCfg::KNOWN),
                cmp: u64::MAX,
                ..TimerState::default()
            })
            .collect();
        let gcfg = cfg.boot_cfg | (cfg.boot_unknown_bits & !3);
        let mut m = Self {
            gcfg,
            base: 0,
            started_at: None,
            match_due: None,
            now: Instant::ZERO,
            last: 0,
            timers,
            stuck: false,
            cfg_invalid_reads: 0,
            presence: Presence::new(HPET_MMAP_SIZE),
            stats: Stats::default(),
            cfg,
        };
        if gcfg & 1 != 0 {
            m.started_at = Some(Instant::ZERO);
        }
        m
    }

    fn cap_bits(cfg: &ModelConfig) -> u32 {
        let mut c = 0;
        if cfg.periodic_cap {
            c |= 0x10;
        }
        if cfg.timer_64bit {
            c |= 0x20;
        }
        if cfg.fsb_cap {
            c |= 0x8000;
        }
        c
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
            Fault::CfgInvalidReads(n) => self.cfg_invalid_reads = n,
        }
    }
    /// Clear every injected fault.
    pub fn clear_faults(&mut self) {
        self.stuck = false;
        self.cfg_invalid_reads = 0;
    }
    /// Leave the bus: every read answers all ones, writes are dropped.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// The capabilities the block reports.
    #[must_use]
    pub fn capabilities(&self) -> Capabilities {
        Capabilities {
            revision: self.cfg.revision,
            timers: self.cfg.timers,
            counter_64bit: self.cfg.count_size_64,
            legacy_routing: self.cfg.legacy_cap,
            vendor: self.cfg.vendor,
            period_fs: self.cfg.period_fs,
        }
    }

    /// Is the main counter running?
    #[must_use]
    pub fn running(&self) -> bool {
        self.gcfg & 1 != 0
    }
    /// Is legacy replacement routing on?
    #[must_use]
    pub fn legacy_routing(&self) -> bool {
        self.gcfg & 2 != 0
    }
    /// How many times timer `n` has matched.
    #[must_use]
    pub fn fired(&self, n: u8) -> u64 {
        self.timers[usize::from(n)].fired
    }
    /// Timer `n`'s comparator as the model holds it.
    #[must_use]
    pub fn comparator(&self, n: u8) -> u64 {
        self.timers[usize::from(n)].cmp
    }
    /// Timer `n`'s period as the model holds it.
    #[must_use]
    pub fn period(&self, n: u8) -> u64 {
        self.timers[usize::from(n)].period
    }
    /// Timer `n`'s FSB route word.
    #[must_use]
    pub fn fsb_route(&self, n: u8) -> u64 {
        self.timers[usize::from(n)].route
    }
    /// Timer `n`'s configuration dword.
    #[must_use]
    pub fn timer_cfg(&self, n: u8) -> u32 {
        self.timers[usize::from(n)].cfg
    }
    /// The main counter at the model's current time.
    #[must_use]
    pub fn counter(&self) -> u64 {
        self.counter_at(self.now)
    }

    fn width_mask(&self) -> u64 {
        if self.cfg.count_size_64 {
            u64::MAX
        } else {
            u64::from(u32::MAX)
        }
    }

    fn ticks(&self, elapsed_ns: u64) -> u64 {
        (u128::from(elapsed_ns) * 1_000_000 / u128::from(self.cfg.period_fs)) as u64
    }

    fn ns_for_ticks(&self, ticks: u64) -> u64 {
        // Round up so the scheduled tick lands at or after the match.
        (u128::from(ticks) * u128::from(self.cfg.period_fs)).div_ceil(1_000_000) as u64
    }

    fn counter_at(&self, now: Instant) -> u64 {
        match self.started_at {
            Some(t0) if !self.stuck => {
                let elapsed = now.since(t0).as_nanos() as u64;
                self.base.wrapping_add(self.ticks(elapsed)) & self.width_mask()
            }
            _ => self.base & self.width_mask(),
        }
    }

    fn timer_mask(&self, n: usize) -> u64 {
        let t = &self.timers[n];
        if self.cfg.count_size_64 && self.cfg.timer_64bit && t.cfg & T_32BIT == 0 {
            u64::MAX
        } else {
            u64::from(u32::MAX)
        }
    }

    /// Move time forward: fire every comparator the counter passed.
    fn advance(&mut self, now: Instant) {
        self.now = now;
        let c = self.counter_at(now);
        if !self.running() || self.stuck {
            self.last = c;
            return;
        }
        let last = self.last;
        for n in 0..self.timers.len() {
            let mask = self.timer_mask(n);
            let d_now = c.wrapping_sub(last) & mask;
            loop {
                let t = &self.timers[n];
                let cmp = t.cmp & mask;
                let d_cmp = cmp.wrapping_sub(last) & mask;
                if d_cmp == 0 || d_cmp > d_now {
                    break;
                }
                let t = &mut self.timers[n];
                t.fired += 1;
                if t.cfg & T_ENABLE != 0 {
                    if t.cfg & T_LEVEL != 0 {
                        t.pending = true;
                    } else {
                        t.edge = true;
                    }
                }
                if t.cfg & T_PERIODIC != 0 && (t.period & mask) != 0 {
                    t.cmp = (t.cmp.wrapping_add(t.period)) & mask;
                } else {
                    break;
                }
            }
        }
        self.last = c;
    }

    /// When the next comparator will match, if the counter runs.
    fn next_match(&self) -> Option<Instant> {
        if !self.running() || self.stuck {
            return None;
        }
        let c = self.counter_at(self.now);
        let mut best: Option<u64> = None;
        for n in 0..self.timers.len() {
            let mask = self.timer_mask(n);
            let d = (self.timers[n].cmp & mask).wrapping_sub(c) & mask;
            let d = if d == 0 { mask } else { d };
            best = Some(best.map_or(d, |b| b.min(d)));
        }
        best.map(|ticks| self.now + core::time::Duration::from_nanos(self.ns_for_ticks(ticks)))
    }

    fn read_dword_inner(&mut self, offset: usize) -> u32 {
        match offset {
            ID => self.capabilities().encode_id().raw(),
            PERIOD => self.cfg.period_fs,
            CFG => {
                if self.cfg_invalid_reads > 0 {
                    self.cfg_invalid_reads -= 1;
                    return u32::MAX;
                }
                self.gcfg
            }
            STATUS => self
                .timers
                .iter()
                .enumerate()
                .fold(0u32, |s, (i, t)| s | (u32::from(t.pending) << i)),
            COUNTER => self.counter_at(self.now) as u32,
            COUNTER_HI => (self.counter_at(self.now) >> 32) as u32,
            TIMERS..=TIMERS_END => {
                let n = (offset - TIMERS) / TIMER_STRIDE;
                if n >= self.timers.len() {
                    return 0;
                }
                let t = &self.timers[n];
                match (offset - TIMERS) % TIMER_STRIDE {
                    T_CFG => t.cfg,
                    T_ROUTE_CAP => self.cfg.route_cap,
                    T_CMP => t.cmp as u32,
                    T_CMP_HI => (t.cmp >> 32) as u32,
                    T_ROUTE => t.route as u32,
                    T_ROUTE_ADDR => (t.route >> 32) as u32,
                    _ => 0,
                }
            }
            _ => 0,
        }
    }

    fn write_dword_inner(&mut self, offset: usize, value: u32) {
        match offset {
            CFG => {
                let was_running = self.running();
                let now_running = value & 1 != 0;
                if was_running && !now_running {
                    self.base = self.counter_at(self.now);
                    self.started_at = None;
                } else if !was_running && now_running {
                    self.started_at = Some(self.now);
                    self.last = self.base & self.width_mask();
                }
                self.gcfg = value & 3;
            }
            STATUS => {
                self.stats.status_acks += 1;
                for (i, t) in self.timers.iter_mut().enumerate() {
                    if value & (1 << i) != 0 {
                        t.pending = false;
                    }
                }
            }
            COUNTER | COUNTER_HI => {
                if self.running() {
                    self.stats.counter_writes_running += 1;
                }
                let cur = self.counter_at(self.now);
                let new = if offset == COUNTER {
                    (cur & !0xffff_ffff) | u64::from(value)
                } else {
                    (cur & 0xffff_ffff) | (u64::from(value) << 32)
                };
                self.base = new & self.width_mask();
                if self.running() {
                    self.started_at = Some(self.now);
                }
                self.last = self.base & self.width_mask();
            }
            TIMERS..=TIMERS_END => {
                let n = (offset - TIMERS) / TIMER_STRIDE;
                if n >= self.timers.len() {
                    self.stats.bad_writes += 1;
                    return;
                }
                let caps = Self::cap_bits(&self.cfg);
                match (offset - TIMERS) % TIMER_STRIDE {
                    T_CFG => {
                        // QEMU HPET_TN_CFG_WRITE_MASK: LEVEL, ENABLE, PERIODIC,
                        // SETVAL, 32BIT, ROUTE, FSB; capability bits stay.
                        let mut writable = 0x7f4e;
                        if !self.cfg.fsb_cap {
                            writable &= !T_FSB;
                        }
                        let t = &mut self.timers[n];
                        t.cfg = (value & writable) | caps;
                        if !self.cfg.timer_64bit {
                            t.cfg &= !T_32BIT;
                        }
                    }
                    T_CMP | T_CMP_HI => {
                        self.stats.comparator_writes += 1;
                        let mask = self.timer_mask(n);
                        let t = &mut self.timers[n];
                        let periodic = t.cfg & T_PERIODIC != 0;
                        let setval = t.cfg & T_SETVAL != 0;
                        let hi = (offset - TIMERS) % TIMER_STRIDE == T_CMP_HI;
                        let merge = |old: u64, v: u32| {
                            if hi {
                                (old & 0xffff_ffff) | (u64::from(v) << 32)
                            } else {
                                (old & !0xffff_ffff) | u64::from(v)
                            }
                        };
                        if setval {
                            self.stats.setval_writes += 1;
                        }
                        // HPET 1.0a §2.3.9.2.2: in periodic mode the
                        // comparator (accumulator) is only loaded directly
                        // with Tn_VAL_SET_CNF; every write sets the period.
                        if !periodic || setval {
                            t.cmp = merge(t.cmp, value) & mask;
                        }
                        if periodic {
                            t.period = merge(t.period, value) & (mask >> 1);
                        }
                        t.cfg &= !T_SETVAL;
                    }
                    T_ROUTE => {
                        let t = &mut self.timers[n];
                        t.route = (t.route & !0xffff_ffff) | u64::from(value);
                    }
                    T_ROUTE_ADDR => {
                        let t = &mut self.timers[n];
                        t.route = (t.route & 0xffff_ffff) | (u64::from(value) << 32);
                    }
                    _ => self.stats.bad_writes += 1,
                }
            }
            _ => self.stats.bad_writes += 1,
        }
    }
}

impl DwordRegs for HpetModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        self.read_dword_inner(offset)
    }
    fn write_dword(&mut self, _cx: &mut Ctx, offset: usize, value: u32) {
        self.write_dword_inner(offset, value);
    }
}

impl Device for HpetModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        // The counter and the comparators are functions of time: bring
        // them to the access's instant.
        self.advance(cx.now());
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        self.advance(cx.now());
        if !self.presence.accepts(offset, width) {
            return;
        }
        if width != Width::W32 {
            self.stats.bad_width += 1;
        }
        self.write_dwords(cx, offset, width, value);
        // A new comparator or a counter start may bring the next match forward.
        if let Some(t) = self.next_match() {
            cx.wake_at(t);
        }
    }
    /// Ticked only at the next comparator match, which is what raises an
    /// interrupt between accesses.
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        // An edge pulse stays visible until the next scheduled match.
        if self.match_due.is_none_or(|due| now >= due) {
            for t in &mut self.timers {
                t.edge = false;
            }
        }
        self.advance(now);
        self.match_due = self.next_match();
        self.match_due
    }
    fn irq_asserted(&self) -> bool {
        self.timers
            .iter()
            .any(|t| t.cfg & T_ENABLE != 0 && (t.pending || t.edge))
    }
    fn asserted_vectors(&self) -> Vec<u16> {
        let mut v: Vec<u16> = self
            .timers
            .iter()
            .enumerate()
            .filter(|(_, t)| t.cfg & T_ENABLE != 0 && (t.pending || t.edge))
            .map(|(i, t)| {
                if t.cfg & T_FSB != 0 {
                    (t.route & 0xff) as u16
                } else if self.legacy_routing() && i < 2 {
                    if i == 0 { 2 } else { 8 }
                } else {
                    ((t.cfg >> 9) & 0x1f) as u16
                }
            })
            .collect();
        v.sort_unstable();
        v.dedup();
        v
    }
}

/// The identity QEMU reports, for tests.
pub const QEMU_ID: Id = Id(0x8086_a201);
/// `Cfg` with only `ENABLE`, for tests.
pub const CFG_ENABLE: Cfg = Cfg(1);

// The driver's register map, as offsets a `match` can name.
const ID: usize = regs::HPET_ID.offset;
const PERIOD: usize = regs::HPET_PERIOD.offset;
const CFG: usize = regs::HPET_CFG.offset;
const STATUS: usize = regs::HPET_STATUS.offset;
const COUNTER: usize = regs::HPET_COUNTER.offset;
const COUNTER_HI: usize = regs::HPET_COUNTER_HI.offset;
const TIMERS: usize = regs::timer_base(0);
const TIMER_STRIDE: usize = regs::timer_base(1) - TIMERS;
const TIMERS_END: usize = regs::timer_base(31) + TIMER_STRIDE - 1;
const T_CFG: usize = regs::hpet_tn_cfg(0).offset - TIMERS;
const T_ROUTE_CAP: usize = regs::hpet_tn_route_cap(0).offset - TIMERS;
const T_CMP: usize = regs::hpet_tn_cmp(0).offset - TIMERS;
const T_CMP_HI: usize = regs::hpet_tn_cmp_hi(0).offset - TIMERS;
const T_ROUTE: usize = regs::hpet_tn_route(0).offset - TIMERS;
const T_ROUTE_ADDR: usize = regs::hpet_tn_route_addr(0).offset - TIMERS;
// And its `Tn_CFG` bits.
const T_LEVEL: u32 = 1 << TnCfg::LEVEL.shift;
const T_ENABLE: u32 = 1 << TnCfg::ENABLE.shift;
const T_PERIODIC: u32 = 1 << TnCfg::PERIODIC.shift;
const T_SETVAL: u32 = 1 << TnCfg::SETVAL.shift;
const T_32BIT: u32 = 1 << TnCfg::BIT32.shift;
const T_FSB: u32 = 1 << TnCfg::FSB.shift;
