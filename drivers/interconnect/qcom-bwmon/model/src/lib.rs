//! Timed traffic accumulator, programmable zone actions and two interrupt levels.
#![forbid(unsafe_code)]
use hw::{Instant, time::ns};
use qcom_bwmon::{
    Config, Zones,
    regs::{GLB_INT_CLR, GLB_INT_EN, GLB_INT_STATUS, Layout, MON2_BYTE_CNT, MON3_BYTE_CNT, V4, V5},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Offset of the local monitor relative to its global interrupt bank.
pub const LOCAL: usize = 0x100;
/// Hardware geometry shared with the driver's configuration.
pub type ModelConfig = Config;
/// `ddr@31091000` of the OnePlus 15: 19.2 MHz timer, 64 KiB counts.
pub const CONFIG_V5: Config = Config {
    port: 0,
    timer_hz: 19_200_000,
    unit: 65_536,
    throttle: 0,
    mask: 0,
    matching: 0,
};
/// Simulated sampling clock, counter size and mport.
pub const CONFIG: Config = Config {
    port: 3,
    timer_hz: 19_200_000,
    unit: 65_536,
    throttle: 0,
    mask: 0,
    matching: 0,
};
/// Four milliseconds with thresholds at 16 and 64 units.
pub const ZONES: Zones = Zones {
    window_ms: 4,
    low: 0,
    down: 262_144_000,
    up: 1_048_576_000,
    down_samples: 3,
};
/// Runtime changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Ignore writes to the monitor enable.
    Lock(bool),
    /// Assert zone IRQs.
    Events(u8),
    /// Drop configuration during a power collapse.
    Reset,
}

/// One monitor, one global IRQ bank.
pub struct Model {
    presence: Presence,
    cfg: Config,
    version: u8,
    at: &'static Layout,
    base: usize,
    regs: [u32; 256],
    bytes: u64,
    end: Option<Instant>,
    lock: bool,
    /// Register writes.
    pub writes: Vec<(usize, u32)>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(CONFIG)
    }
}
impl Model {
    /// Build an empty monitor.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(0x400),
            cfg,
            version: 4,
            at: &V4,
            base: LOCAL,
            regs: [0; 256],
            bytes: 0,
            end: None,
            lock: false,
            writes: Vec::new(),
        }
    }
    /// Build an empty version 5 monitor, whose registers start at zero. Its
    /// clear registers keep the written value, like those of the parts that
    /// Linux works around.
    pub fn v5(cfg: ModelConfig) -> Self {
        Self {
            version: 5,
            at: &V5,
            base: 0,
            ..Self::new(cfg)
        }
    }
    /// Hardware geometry.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.end = None;
    }
    /// Set an event or fault.
    pub fn inject(&mut self, event: Injection) {
        match event {
            Injection::Lock(v) => self.lock = v,
            Injection::Events(mask) => self.latch(mask),
            Injection::Reset => {
                self.regs.fill(0);
                self.bytes = 0;
                self.end = None;
            }
        }
    }
    fn local(&self, r: hw::mmio::Reg<u32>) -> u32 {
        self.regs[self.index(r)]
    }
    fn running(&self) -> bool {
        self.local(self.at.enable) & 1 != 0
    }
    /// Feed a transaction into the current hardware window.
    pub fn traffic(&mut self, master: u32, bytes: u64) {
        if self.running() && (master ^ self.local(self.at.matching)) & self.local(self.at.mask) == 0
        {
            self.bytes = self.bytes.saturating_add(bytes);
        }
    }
    fn index(&self, r: hw::mmio::Reg<u32>) -> usize {
        (self.base + r.offset) / 4
    }
    fn pending(&self) -> bool {
        self.local(self.at.irqs) & self.local(self.at.status) & self.at.events() != 0
    }
    fn latch(&mut self, mask: u8) {
        // A clear register that keeps its value holds the events down.
        if self.local(self.at.ack) == 0 {
            let i = self.index(self.at.status);
            self.regs[i] |= u32::from(mask & 15) << self.at.shift;
        }
        if self.version == 4 && self.pending() {
            self.regs[GLB_INT_STATUS.offset / 4] |= 1u32 << (self.cfg.port & 31);
        }
    }
    fn complete(&mut self) {
        if self.local(self.at.clear) != 0 {
            self.bytes = 0;
            return;
        }
        let unit = u64::from(self.cfg.unit.max(1));
        let measured = self.bytes.div_ceil(unit).min(0x1_0000_0000 / unit);
        self.bytes = 0;
        let z = [self.at.low, self.at.medium, self.at.high]
            .into_iter()
            .filter(|&r| measured >= u64::from(self.local(r)))
            .count();
        let actions = self.local(self.at.actions).to_le_bytes()[z];
        let limits = self.local(self.at.limits).to_le_bytes();
        let mut counts = self.local(self.at.counts).to_le_bytes();
        for (i, count) in counts.iter_mut().enumerate() {
            match (actions >> (2 * i)) & 3 {
                1 => *count = 0,
                2 => {
                    *count = count.saturating_add(1);
                    if *count >= limits[i] {
                        self.latch(1 << i);
                    }
                }
                _ => (),
            }
        }
        let i = self.index(self.at.counts);
        self.regs[i] = u32::from_le_bytes(counts);
        let i = self.index(self.at.peaks) + z;
        let maximum = &mut self.regs[i];
        *maximum = (*maximum).max(measured.saturating_sub(1) as u32);
    }
    fn arm(&mut self, now: Instant) {
        let interval = u64::from(self.local(self.at.window)) * 1_000_000_000;
        if self.running() && interval > 0 {
            let next = now + ns(interval.div_ceil(u64::from(self.cfg.timer_hz.max(1))));
            self.end = (next > now).then_some(next);
        } else {
            self.end = None;
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        let count = if self.version == 4 {
            MON2_BYTE_CNT
        } else {
            MON3_BYTE_CNT
        };
        if o == self.base + count.offset {
            return self.bytes as u32;
        }
        self.regs[o / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        self.writes.push((o, v));
        match o {
            x if x == self.base + self.at.enable.offset => {
                if self.lock {
                    return;
                }
                let old = self.running();
                self.regs[o / 4] = v;
                if self.running() != old {
                    self.arm(cx.now());
                    if let Some(t) = self.end {
                        cx.wake_at(t);
                    }
                }
            }
            x if x == self.base + self.at.clear.offset => {
                if v != 0 {
                    let i = self.index(self.at.counts);
                    self.regs[i] = 0;
                    let i = self.index(self.at.peaks);
                    self.regs[i..i + 4].fill(0);
                    self.bytes = 0;
                }
                if self.at.sticky {
                    self.regs[o / 4] = v;
                }
            }
            x if x == self.base + self.at.ack.offset => {
                let i = self.index(self.at.status);
                self.regs[i] &= !v;
                if self.at.sticky {
                    self.regs[o / 4] = v;
                }
            }
            x if self.version == 4 && x == GLB_INT_CLR.offset => {
                self.regs[GLB_INT_STATUS.offset / 4] &= !v;
            }
            _ => self.regs[o / 4] = v,
        }
        self.latch(0);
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
            && if self.version == 4 {
                self.regs[GLB_INT_STATUS.offset / 4]
                    & self.regs[GLB_INT_EN.offset / 4]
                    & (1 << (self.cfg.port & 31))
                    != 0
            } else {
                self.pending()
            }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if self.end.is_some_and(|t| t <= cx.now()) {
            self.complete();
            self.arm(cx.now());
        }
        self.end
    }
}
