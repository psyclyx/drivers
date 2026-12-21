//! Firmware LUT, cycle counters, rate limiting and L3 vote slots.
#![forbid(unsafe_code)]
use hw::Instant;
use qcom_epss::{
    Inputs,
    regs::{
        GT_IRQ_STATUS, REG_CYCLE_CNTR, REG_DOMAIN_STATE, REG_ENABLE, REG_FREQ_LUT, REG_INTR_CLR,
        REG_INTR_STATUS, REG_PERF_STATE, REG_VOLT_LUT,
    },
    table::ROWS,
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Fixture clocks.
pub const INPUTS: Inputs = Inputs {
    xo: 19_200_000,
    alternate: 600_000_000,
};
/// Model-only offsets for the optional auxiliary mirrors.
pub const PDMEM: usize = 0x3000;
/// Model-only SDPM word.
pub const SDPM: usize = PDMEM + 4;
/// Initial firmware state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// EPSS enable.
    pub enabled: bool,
    /// Source clocks.
    pub inputs: Inputs,
    /// Raw frequency words.
    pub lut: [u32; ROWS],
    /// Raw voltage words.
    pub volts: [u32; ROWS],
    /// Boot performance index.
    pub boot: u32,
}

impl Default for ModelConfig {
    fn default() -> Self {
        let mut lut = [(1 << 30) | (1 << 16) | 0x5a; ROWS];
        lut[..3].copy_from_slice(&[
            6 << 16,
            (1 << 30) | (6 << 16) | 0x28,
            (1 << 30) | (6 << 16) | 0x50,
        ]);
        let mut volts = [990; ROWS];
        volts[..3].copy_from_slice(&[600, 720, 910]);
        Self {
            enabled: true,
            inputs: INPUTS,
            lut,
            volts,
            boot: 1,
        }
    }
}
/// Runtime changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Set or clear the maximum XO multiplier.
    Limit(Option<u8>),
    /// Ignore writes.
    Locked(bool),
    /// Latch status bits.
    Status(u32),
    /// Force the specified counter.
    Cycle(usize, u32),
}

/// EPSS or L3 view, with a shared table fixture.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    index: u32,
    regs: Vec<u32>,
    cycles: [u32; 8],
    last: Instant,
    fraction: u32,
    cap: Option<u8>,
    locked: bool,
    status: u32,
    /// Writes in issue order.
    pub writes: Vec<(usize, u32)>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Synthesize an EPSS domain.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(SDPM + 4),
            index: cfg.boot,
            regs: vec![0; (SDPM + 4) / 4],
            cycles: [0; 8],
            last: Instant::ZERO,
            fraction: 0,
            cap: None,
            locked: false,
            status: 0,
            writes: Vec::new(),
        }
    }
    /// Startup image.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Apply a fault or change the throttling threshold.
    pub fn inject(&mut self, cx: &Ctx, f: Injection) {
        self.tick(cx.now());
        match f {
            Injection::Locked(locked) => self.locked = locked,
            Injection::Status(flags) => self.status |= flags,
            Injection::Cycle(i, value) => self.cycles[i] = value,
            Injection::Limit(cap) => self.cap = cap,
        }
        self.trip();
    }
    /// Remove the peripheral.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn rate(&self) -> u64 {
        let row = self.cfg.lut.get(self.index as usize).copied().unwrap_or(0);
        if row >> 30 == 0 {
            u64::from(self.cfg.inputs.alternate / 2)
        } else {
            u64::from(row & 255) * u64::from(self.cfg.inputs.xo)
        }
    }
    fn actual(&self) -> u64 {
        self.cap.map_or(self.rate(), |c| {
            self.rate()
                .min(u64::from(c) * u64::from(self.cfg.inputs.xo))
        })
    }
    fn trip(&mut self) {
        if self.actual() < self.rate() {
            self.status |= GT_IRQ_STATUS;
        }
    }
    fn tick(&mut self, now: Instant) {
        let ticks =
            now.since(self.last).as_nanos() * u128::from(self.actual()) + u128::from(self.fraction);
        self.fraction = (ticks % 1_000_000_000) as u32;
        self.last = now;
        for v in &mut self.cycles {
            *v = v.wrapping_add((ticks / 1_000_000_000) as u32);
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        self.tick(cx.now());
        let i = |b: usize| o.wrapping_sub(b) / 4;
        if i(REG_FREQ_LUT.offset) < ROWS {
            return self.cfg.lut[i(REG_FREQ_LUT.offset)];
        }
        if i(REG_VOLT_LUT.offset) < ROWS {
            return self.cfg.volts[i(REG_VOLT_LUT.offset)];
        }
        if i(REG_CYCLE_CNTR.offset) < 8 {
            return self.cycles[i(REG_CYCLE_CNTR.offset)];
        }
        match o {
            x if x == REG_ENABLE.offset => u32::from(self.cfg.enabled),
            x if x == REG_PERF_STATE.offset => self.index,
            x if x == REG_INTR_STATUS.offset => self.status,
            x if x == REG_DOMAIN_STATE.offset => {
                let xo = u64::from(self.cfg.inputs.xo.max(1));
                ((self.actual() + xo / 2) / xo) as u32
            }
            _ => self.regs[o / 4],
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        self.tick(cx.now());
        self.writes.push((o, v));
        if self.locked {
            return;
        }
        match o {
            x if x == REG_PERF_STATE.offset => self.index = v,
            x if x == REG_INTR_CLR.offset => self.status &= !v,
            _ => self.regs[o / 4] = v,
        }
        self.trip();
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
        self.presence.is_present() && (self.status & GT_IRQ_STATUS != 0)
    }
}
