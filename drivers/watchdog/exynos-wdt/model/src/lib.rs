//! Independent watchdog countdowns driven by virtual rate clocks.
#![forbid(unsafe_code)]
use exynos_wdt::{
    Cluster, Snapshot,
    regs::{
        EXYNOS_WTMINCNT, S3C2410_WTCLRINT, S3C2410_WTCNT, S3C2410_WTCON, S3C2410_WTCON_ENABLE,
        S3C2410_WTCON_INTEN, S3C2410_WTCON_RSTEN, S3C2410_WTDAT, WDT,
    },
};
use hw::Instant;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Distance between timer mappings in this model.
pub const STRIDE: usize = 0x100;
/// Register map of both model windows.
pub fn map() -> hw::RegMap {
    static MAP: std::sync::LazyLock<Vec<hw::RegInfo>> =
        std::sync::LazyLock::new(|| WDT.iter().map(|r| r.array(2, STRIDE)).collect());
    &MAP
}
const CLEARED: Snapshot = Snapshot {
    control: 0,
    reload: 0,
    remaining: 0,
    window: 0,
};
/// Handoff and source rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Shared timer rate in Hz.
    pub hz: u32,
    /// Initial cluster register images.
    pub timers: [Snapshot; 2],
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            hz: 24_000_000,
            timers: [CLEARED; 2],
        }
    }
}
/// External fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Ignore writes to an offset in the model aperture.
    Lock(usize),
    /// Clear registers and interrupts at both timers.
    LoseContext,
}

#[derive(Clone, Copy)]
struct Timer {
    regs: Snapshot,
    epoch: Instant,
    irq: bool,
    expired: bool,
    resets: u32,
}
impl Timer {
    fn new(regs: Snapshot) -> Self {
        Self {
            regs,
            epoch: Instant::ZERO,
            irq: false,
            expired: false,
            resets: 0,
        }
    }
    fn count(&self, now: Instant, hz: u32) -> u16 {
        let r = self.regs;
        if !r.running() || self.expired {
            return r.remaining;
        }
        let scale = ((r.control >> 8) & 255) + 1;
        let div = 16 << ((r.control >> 3) & 3);
        let ticks = now.since(self.epoch).as_nanos() * u128::from(hz)
            / (u128::from(scale * div) * 1_000_000_000);
        u128::from(r.remaining).saturating_sub(ticks) as u16
    }
    fn next(&mut self, now: Instant, hz: u32) -> Option<Instant> {
        if self.expired {
            return None;
        }
        let deadline = self.epoch + self.regs.time_left(hz)?;
        if now < deadline {
            return Some(deadline);
        }
        self.expired = true;
        self.regs.remaining = 0;
        self.irq = self.regs.control & S3C2410_WTCON_INTEN != 0;
        if self.regs.control & S3C2410_WTCON_RSTEN != 0 {
            self.regs.control &= !S3C2410_WTCON_ENABLE;
            self.resets += 1;
        }
        None
    }
}
/// Two cluster timers with independent interrupts.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    timers: [Timer; 2],
    hz: u32,
    lock: Option<usize>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create a timer pair.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(2 * STRIDE),
            cfg,
            timers: cfg.timers.map(Timer::new),
            hz: cfg.hz,
            lock: None,
        }
    }
    /// Initial conditions.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Reset count.
    pub fn resets(&self, bank: Cluster) -> u32 {
        self.timers[bank as usize].resets
    }
    /// Pending interrupt at a specific cluster.
    pub fn irq(&self, bank: Cluster) -> bool {
        self.presence.is_present() && self.timers[bank as usize].irq
    }
    /// Change clock source. Reprogram immediately after the transition.
    pub fn set_rate(&mut self, hz: u32) {
        self.hz = hz;
    }
    /// Fault injection or recovery.
    pub fn inject(&mut self, f: Option<Injection>) {
        self.lock = match f {
            Some(Injection::Lock(offset)) => Some(offset),
            Some(Injection::LoseContext) => {
                for t in &mut self.timers {
                    t.regs = CLEARED;
                    t.irq = false;
                    t.expired = false;
                }
                None
            }
            None => None,
        };
    }
    /// Remove both timer windows.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        let t = &self.timers[o / STRIDE];
        let off = o % STRIDE;
        if off == S3C2410_WTCON.offset {
            t.regs.control
        } else if off == S3C2410_WTDAT.offset {
            u32::from(t.regs.reload)
        } else if off == S3C2410_WTCNT.offset {
            u32::from(t.count(cx.now(), self.hz))
        } else if off == EXYNOS_WTMINCNT.offset {
            t.regs.window
        } else if off == S3C2410_WTCLRINT.offset {
            0
        } else {
            u32::MAX
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if self.lock == Some(o) {
            return;
        }
        let t = &mut self.timers[o / STRIDE];
        let off = o % STRIDE;
        if off == S3C2410_WTCON.offset {
            t.regs.remaining = t.count(cx.now(), self.hz);
            t.epoch = cx.now();
            t.regs.control = v;
        } else if off == S3C2410_WTDAT.offset {
            t.regs.reload = v as u16;
        } else if off == S3C2410_WTCNT.offset {
            t.regs.remaining = v as u16;
            t.epoch = cx.now();
            t.expired = false;
        } else if off == EXYNOS_WTMINCNT.offset {
            t.regs.window = v;
        } else if off == S3C2410_WTCLRINT.offset && v & 1 != 0 {
            t.irq = false;
        }
        if let Some(deadline) = t.next(cx.now(), self.hz) {
            cx.wake_at(deadline);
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
        self.presence.is_present() && (self.timers.iter().any(|t| t.irq))
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        self.timers
            .iter_mut()
            .filter_map(|t| t.next(cx.now(), self.hz))
            .min()
    }
}
