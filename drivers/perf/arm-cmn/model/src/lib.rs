//! CI-700 mesh model. Decodes the programmed PMU routing words and
//! accumulates local counter wraps in each DTC's global bank.
#![forbid(unsafe_code)]
mod layout;
use arm_cmn::{
    Kind, Selector,
    regs::{
        DT_DTC_CTL, DT_PMCCNTR, DT_PMCR, DT_PMEVCNT, DT_PMOVSR, DT_PMOVSR_CLR, DTM_OFFSET,
        DTM_PMEVCNT, DTM_PMU_CONFIG, DTM_WP_CONFIG, DTM_WP_MASK, DTM_WP_VAL, OVFL_INTR_EN,
        PMU_EVENT_SEL, WP_STRIDE,
    },
};
use hw::{Instant, time::NSEC_PER_SEC};
use layout::FRAME;
pub use layout::{Crosspoint, DevicePort, ModelConfig, TABLE};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

#[derive(Default)]
struct File(BTreeMap<usize, u32>);
impl File {
    fn read(&self, at: usize) -> u32 {
        self.0.get(&at).copied().unwrap_or(0)
    }
    fn pair(&self, at: usize) -> u64 {
        u64::from(self.read(at)) | (u64::from(self.read(at + 4)) << 32)
    }
    fn put(&mut self, at: usize, v: u32) {
        self.0.insert(at, v);
    }
    fn set(&mut self, at: usize, v: u64) {
        self.put(at, v as u32);
        self.put(at + 4, (v >> 32) as u32);
    }
    fn raise(&mut self, dtc: usize, n: usize) {
        let at = dtc + DT_PMOVSR.offset;
        self.put(at, self.read(at) | (1 << n));
    }
}

/// Hardware fault or externally supplied initial state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Injection {
    /// Ignore PMU writes.
    Lock(bool),
    /// Replace an arbitrary aligned register pair.
    Pair(usize, u64),
}
/// Sparse register model. Cycle counters follow virtual time.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    regs: File,
    time: Instant,
    locked: bool,
    /// Counter or selector accesses without the global freeze.
    pub live: usize,
    /// Writes on the bus, including ignored writes.
    pub writes: usize,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Populate the configuration ROM.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = File::default();
        cfg.populate(&mut regs);
        Self {
            presence: Presence::new(cfg.mapping().bytes as usize),
            cfg,
            regs,
            time: Instant::from_nanos(0),
            locked: false,
            live: 0,
            writes: 0,
        }
    }
    /// Immutable discovery ROM configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Modify a register or lock the PMU.
    pub fn inject(&mut self, event: Injection) {
        match event {
            Injection::Pair(at, value) => self.regs.set(at, value),
            Injection::Lock(v) => self.locked = v,
        }
    }
    /// Remove the MMIO mapping.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inspect a register pair without a bus access.
    #[must_use]
    pub fn pair(&self, at: usize) -> u64 {
        self.regs.pair(at)
    }
    fn running(&self, d: usize) -> bool {
        self.presence.is_present()
            && self.regs.read(self.cfg.dtc(0) + DT_PMCR.offset) & 1 != 0
            && self.regs.read(self.cfg.dtc(d) + DT_PMCR.offset) & 1 != 0
            && self.regs.read(self.cfg.dtc(d) + DT_DTC_CTL.offset) & 1 != 0
    }
    fn advance(&mut self, now: Instant) {
        if self.time >= now {
            return;
        }
        let ticks = |t: Instant| {
            u128::from(t.as_nanos()) * u128::from(self.cfg.hertz) / u128::from(NSEC_PER_SEC)
        };
        let delta = ticks(now) - ticks(self.time);
        self.time = now;
        for d in 0..self.cfg.count() {
            if !self.running(d) {
                continue;
            }
            let b = self.cfg.dtc(d);
            let at = b + DT_PMCCNTR.offset;
            let v = u128::from(self.regs.pair(at)) + delta;
            if v >> 40 != 0 {
                self.regs.raise(b, 8);
            }
            self.regs.set(at, v as u64 & 0xff_ffff_ffff);
        }
    }
    fn increment(&mut self, dtm: usize, dtc: usize, lane: usize, global: usize, n: u64) {
        let reg = dtm + DTM_PMEVCNT.offset;
        let shift = lane * 16;
        let before = self.regs.pair(reg);
        let cur = u128::from((before >> shift) & 65535) + u128::from(n);
        self.regs.set(
            reg,
            (before & !(65535 << shift)) | ((cur as u64 & 65535) << shift),
        );
        if cur >= 65536 {
            let at = dtc + DT_PMEVCNT.offset + (global / 2) * 16 + (global & 1) * 4;
            let sum = u64::from(self.regs.read(at)) + (cur >> 16) as u64;
            self.regs.put(at, sum as u32);
            if sum >> 32 != 0 {
                self.regs.raise(dtc, global);
            }
        }
    }
    fn deliver(
        &mut self,
        xp: usize,
        block: usize,
        n: u64,
        matches: impl Fn(&File, usize, u8) -> bool,
    ) {
        let d = usize::from(self.cfg.mesh[xp].domain);
        if !self.running(d) {
            return;
        }
        let dtm = self.cfg.xp(xp) + block * DTM_OFFSET as usize;
        let route = self.regs.pair(dtm + DTM_PMU_CONFIG.offset);
        if route & 1 == 0 {
            return;
        }
        for lane in 0..4 {
            if route & (16 << lane) != 0
                && matches(&self.regs, lane, (route >> (32 + 8 * lane)) as u8)
            {
                let global = (route >> (16 + lane * 4)) as usize & 7;
                self.increment(dtm, self.cfg.dtc(d), lane, global, n);
            }
        }
    }
    /// Drive an event at one device, indexed within its parent XP.
    pub fn signal(&mut self, xp: usize, device: usize, selector: Selector, events: u64) {
        let endpoint = self.cfg.mesh[xp].devices[device];
        let bank = match (endpoint.kind, selector.kind) {
            (Kind::Hnp, Kind::Hnp) | (Kind::CclaRni, Kind::Ccla) => 8,
            (Kind::Hnp, Kind::Hni) | (Kind::CclaRni | Kind::Rnd, Kind::Rni) => 0,
            (a, b) if a == b => 0,
            _ => return,
        };
        let at = self.cfg.node(xp, device) + PMU_EVENT_SEL.offset + bank;
        let (block, port) = if self.cfg.multi {
            (usize::from(endpoint.port / 2), endpoint.port & 1)
        } else {
            (0, endpoint.port)
        };
        self.deliver(xp, block, events, |r, lane, input| {
            if input < 16
                || input / 16 - 1 != port
                || (input >> 2) & 3 != endpoint.device
                || usize::from(input & 3) != lane
            {
                return false;
            }
            let selected = (r.read(at) >> (8 * lane)) as u8;
            let filtered = matches!(
                (selector.kind, selector.event),
                (Kind::Dn, 12) | (Kind::Hnf, 15)
            );
            selected == selector.event
                && (!filtered || r.read(at + 4) as u8 & 7 == selector.occupancy)
        });
    }
    /// Drive a crosspoint signal.
    pub fn crosspoint(&mut self, xp: usize, event: u8, n: u64) {
        let at = self.cfg.xp(xp) + PMU_EVENT_SEL.offset;
        self.deliver(xp, 0, n, |r, lane, input| {
            usize::from(input) == lane + 4 && (r.read(at) >> (8 * lane)) as u8 == event
        });
    }
    /// Drive hits *after* matching, inversion and comparator combination.
    pub fn hits(&mut self, xp: usize, port: u8, index: u8, n: u64) {
        let block = if self.cfg.multi {
            usize::from(port / 2)
        } else {
            0
        };
        let base = self.cfg.xp(xp) + block * DTM_OFFSET as usize;
        let at = base + usize::from(index) * WP_STRIDE;
        self.deliver(xp, block, n, |r, _, input| {
            let cfg = r.read(at + DTM_WP_CONFIG.offset);
            let p = (cfg & 1) | (((cfg >> 17) & 3) << 1);
            input == index
                && index < 4
                && p == u32::from(port)
                && (r.pair(at + DTM_WP_MASK.offset) != 0
                    || r.pair(at + DTM_WP_VAL.offset) != u64::MAX)
        });
    }
    fn access(&mut self, cx: &Ctx, at: usize) {
        self.advance(cx.now());
        let off = at % FRAME;
        if ((0x2000..0x2100).contains(&off) || off >= 0x21a0) && self.running(0) {
            self.live += 1;
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, at: usize) -> u32 {
        self.access(cx, at);
        self.regs.read(at)
    }
    fn write_dword(&mut self, cx: &mut Ctx, at: usize, value: u32) {
        self.access(cx, at);
        self.writes += 1;
        if self.locked {
            return;
        }
        if at % FRAME == DT_PMOVSR_CLR.offset {
            let status = at - DT_PMOVSR_CLR.offset + DT_PMOVSR.offset;
            self.regs.put(status, self.regs.read(status) & !value);
        } else {
            self.regs.put(at, value);
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && ((0..self.cfg.count()).any(|d| {
                let b = self.cfg.dtc(d);
                self.regs.read(b + DT_PMCR.offset) & OVFL_INTR_EN != 0
                    && self.regs.read(b + DT_PMOVSR.offset) != 0
            }))
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.advance(cx.now());
        None
    }
}
