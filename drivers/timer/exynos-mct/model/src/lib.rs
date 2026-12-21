//! Virtual-time MCT source, delayed clock crossings and per-CPU interrupts.
#![forbid(unsafe_code)]
use core::time::Duration;
use exynos_mct::regs::{
    EXYNOS_MCT_CLKMUX_SEL, EXYNOS_MCT_CNT_L, EXYNOS_MCT_CNT_U, EXYNOS_MCT_COMP_ENABLE,
    EXYNOS_MCT_COMP_L, EXYNOS_MCT_COMP_MODE, EXYNOS_MCT_COMP_PERIOD, EXYNOS_MCT_COMP_U,
    EXYNOS_MCT_COMPENSATE_VALUE, EXYNOS_MCT_DIVCHG_ACK, EXYNOS_MCT_INT_CSTAT, EXYNOS_MCT_INT_ENB,
    EXYNOS_MCT_MCT_CFG, EXYNOS_MCT_MCT_FRC_ENABLE, EXYNOS_MCT_MCT_INCR_RTCCLK, EXYNOS_MCT_VER,
    MCT_DIV_REQ_BIT, MCT_NR_COMPS, STRIDE,
};
use hw::{Instant, time::NSEC_PER_SEC};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Input clock and firmware state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Input frequency.
    pub fin_hz: u32,
    /// Counter value at time zero.
    pub initial: u64,
    /// Encoded initial divider.
    pub divider: u8,
    /// Already running.
    pub active: bool,
    /// Enable handshake delay.
    pub latency: Duration,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            fin_hz: 24_000_000,
            initial: 0,
            divider: 0,
            active: false,
            latency: Duration::ZERO,
        }
    }
}
/// Faults and edge conditions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Ignore a register write.
    Lock(usize),
    /// Clear global and comparator settings.
    LoseContext,
    /// Wrap the low counter during the next split read.
    Rollover,
    /// Corrupt consecutive high samples.
    Unstable,
}

#[derive(Clone, Copy, Default)]
struct Comparator {
    enabled: bool,
    circular: bool,
    period: u32,
    irq_enable: bool,
    irq: bool,
    pending: Option<(Instant, bool)>,
    target: u128,
}
impl Comparator {
    fn update(&mut self, now: Instant, cycles: u128) {
        if let Some((at, on)) = self.pending
            && at <= now
        {
            self.pending = None;
            self.enabled = on;
            if on {
                self.target = cycles + u128::from(self.period);
            }
        }
        if self.enabled && cycles >= self.target {
            self.irq = true;
            if self.circular && self.period != 0 {
                let period = u128::from(self.period);
                self.target += ((cycles - self.target) / period + 1) * period;
            } else {
                self.enabled = false;
            }
        }
    }
    fn wake(&self, hz: u32, epoch: Instant) -> Option<Instant> {
        let pending = self.pending.map(|(at, _)| at);
        if !self.enabled || hz == 0 {
            return pending;
        }
        let nanos = (self.target * u128::from(NSEC_PER_SEC)).div_ceil(u128::from(hz));
        let next = epoch + Duration::from_nanos(u64::try_from(nanos).ok()?);
        Some(pending.map_or(next, |at| at.min(next)))
    }
}
/// Global and comparator state.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    regs: [Comparator; MCT_NR_COMPS],
    divider: u8,
    active: bool,
    base: u64,
    epoch: Instant,
    increment: u32,
    compensate: u32,
    fault: Option<Injection>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create a clock with independently scheduled comparators.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(0xe00),
            cfg,
            regs: [Comparator::default(); MCT_NR_COMPS],
            divider: cfg.divider,
            active: cfg.active,
            base: cfg.initial,
            epoch: Instant::ZERO,
            increment: 0,
            compensate: 0,
            fault: None,
        }
    }
    /// Handoff settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject or clear a fault.
    pub fn inject(&mut self, f: Option<Injection>) {
        self.fault = f;
        if f == Some(Injection::LoseContext) {
            self.divider = 0;
            self.active = false;
            self.increment = 0;
            self.compensate = 0;
            self.base = 0;
            self.regs.fill(Comparator::default());
        }
    }
    /// Surprise removal.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Active interrupt lines.
    pub fn irqs(&self) -> u16 {
        if !self.presence.is_present() {
            return 0;
        }
        self.regs
            .iter()
            .enumerate()
            .fold(0, |m, (i, r)| m | (u16::from(r.irq && r.irq_enable) << i))
    }
    fn hz(&self) -> u32 {
        if self.active {
            self.cfg.fin_hz / (1 + u32::from(self.divider))
        } else {
            0
        }
    }
    fn elapsed(&self, now: Instant) -> u128 {
        now.since(self.epoch).as_nanos() * u128::from(self.hz()) / u128::from(NSEC_PER_SEC)
    }
    fn count(&self, now: Instant) -> u64 {
        self.base.wrapping_add(self.elapsed(now) as u64)
    }
    fn update(&mut self, now: Instant) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        let cycles = self.elapsed(now);
        let hz = self.hz();
        let mut next = None;
        for r in &mut self.regs {
            r.update(now, cycles);
            if let Some(at) = r.wake(hz, self.epoch)
                && at > now
            {
                next = Some(next.map_or(at, |old: Instant| old.min(at)));
            }
        }
        next
    }
    fn decode(o: usize) -> Option<(usize, usize)> {
        let i = o.checked_sub(EXYNOS_MCT_COMP_L.offset)? / STRIDE;
        (i < MCT_NR_COMPS).then_some((i, o - i * STRIDE))
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        if let Some((i, off)) = Self::decode(o) {
            let r = self.regs[i];
            let target = self.base.wrapping_add(r.target as u64);
            return if off == EXYNOS_MCT_COMP_L.offset {
                target as u32
            } else if off == EXYNOS_MCT_COMP_U.offset {
                (target >> 32) as u32
            } else if off == EXYNOS_MCT_COMP_MODE.offset {
                u32::from(r.circular)
            } else if off == EXYNOS_MCT_COMP_PERIOD.offset {
                r.period
            } else if off == EXYNOS_MCT_COMP_ENABLE.offset {
                u32::from(r.enabled)
            } else if off == EXYNOS_MCT_INT_ENB.offset {
                u32::from(r.irq_enable)
            } else if off == EXYNOS_MCT_INT_CSTAT.offset {
                u32::from(r.irq)
            } else {
                u32::MAX
            };
        }
        if o == EXYNOS_MCT_MCT_CFG.offset {
            u32::from(self.divider)
        } else if o == EXYNOS_MCT_MCT_FRC_ENABLE.offset {
            u32::from(self.active)
        } else if o == EXYNOS_MCT_MCT_INCR_RTCCLK.offset {
            self.increment
        } else if o == EXYNOS_MCT_COMPENSATE_VALUE.offset {
            self.compensate
        } else if o == EXYNOS_MCT_CNT_L.offset {
            self.count(cx.now()) as u32
        } else if o == EXYNOS_MCT_CNT_U.offset {
            let upper = (self.count(cx.now()) >> 32) as u32;
            match self.fault {
                Some(Injection::Rollover) => {
                    self.base = self.base.wrapping_add(1);
                    self.fault = None;
                }
                Some(Injection::Unstable) => self.base = self.base.wrapping_add(1 << 32),
                _ => {}
            }
            upper
        } else if o == EXYNOS_MCT_VER.offset {
            0x300
        } else if o == EXYNOS_MCT_DIVCHG_ACK.offset {
            1
        } else if o == EXYNOS_MCT_CLKMUX_SEL.offset {
            0
        } else {
            u32::MAX
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if self.fault == Some(Injection::Lock(o)) {
            return;
        }
        let now = cx.now();
        if let Some((i, off)) = Self::decode(o) {
            let r = &mut self.regs[i];
            if off == EXYNOS_MCT_COMP_MODE.offset {
                r.circular = v & 1 != 0;
            } else if off == EXYNOS_MCT_COMP_PERIOD.offset {
                r.period = v;
            } else if off == EXYNOS_MCT_COMP_ENABLE.offset {
                let on = v & 1 != 0;
                r.pending = (on != r.enabled).then_some((now + self.cfg.latency, on));
            } else if off == EXYNOS_MCT_INT_ENB.offset {
                r.irq_enable = v & 1 != 0;
            } else if off == EXYNOS_MCT_INT_CSTAT.offset && v & 1 != 0 {
                r.irq = false;
            }
        } else if o == EXYNOS_MCT_MCT_CFG.offset && v & (1 << MCT_DIV_REQ_BIT) != 0 {
            self.base = self.count(now);
            self.epoch = now;
            self.divider = v as u8;
        } else if o == EXYNOS_MCT_MCT_FRC_ENABLE.offset {
            self.base = self.count(now);
            self.epoch = now;
            self.active = v & 1 != 0;
        } else if o == EXYNOS_MCT_MCT_INCR_RTCCLK.offset {
            self.increment = v;
        } else if o == EXYNOS_MCT_COMPENSATE_VALUE.offset {
            self.compensate = v;
        }
        if let Some(at) = self.update(now) {
            cx.wake_at(at);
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
        self.presence.is_present() && (self.irqs() != 0)
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.update(cx.now())
    }
}
