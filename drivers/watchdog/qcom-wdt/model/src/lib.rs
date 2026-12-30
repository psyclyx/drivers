//! APSS watchdog driven by virtual time. Model one level-triggered
//! warning line and the reset cause visible at the next handoff.
#![forbid(unsafe_code)]
use hw::Instant;
use qcom_wdt::{
    Limits,
    regs::{COUNT_MASK, EN, WDT_HZ, WDT0_BARK_TIME, WDT0_BITE_TIME, WDT0_EN, WDT0_RST, WDT0_STS},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Reset state or firmware handoff.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Timer clock.
    pub hz: u32,
    /// Boot enable bits.
    pub control: u32,
    /// Warning and reset thresholds.
    pub limits: Limits,
    /// A previous watchdog reset.
    pub prior_reset: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            hz: WDT_HZ,
            control: 0,
            limits: Limits { bark: 0, bite: 0 },
            prior_reset: false,
        }
    }
}
/// Externally injected fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Block writes to a register.
    Lock(usize),
    /// A write is only seen after so many reads of that register.
    Late(usize),
    /// A clock or power transition loses all settings.
    LoseContext,
    /// Halt timer progression.
    Halt,
}
/// Timer state.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    control: u32,
    limits: Limits,
    epoch: Instant,
    reset_cause: bool,
    irq: bool,
    fault: Option<Injection>,
    late: Option<(usize, u32, usize)>,
    /// Resets since power-on, excluding the handoff cause.
    pub resets: u32,
    /// Times the hardware accepted a reload.
    pub reloads: u32,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Construct a timer at virtual time zero.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(0x18),
            cfg,
            control: cfg.control,
            limits: cfg.limits,
            epoch: Instant::ZERO,
            reset_cause: cfg.prior_reset,
            irq: false,
            fault: None,
            late: None,
            resets: 0,
            reloads: 0,
        }
    }
    /// Handoff configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject or withdraw hardware faults.
    pub fn inject(&mut self, f: Option<Injection>) {
        if f == Some(Injection::LoseContext) {
            self.control = 0;
            self.irq = false;
            self.limits = Limits { bark: 0, bite: 0 };
        }
        self.fault = f;
    }
    /// Remove the block.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn count(&self, now: Instant) -> u32 {
        if self.control & EN == 0 || self.fault == Some(Injection::Halt) {
            return 0;
        }
        let elapsed = now.since(self.epoch).as_nanos();
        ((elapsed * u128::from(self.cfg.hz) / 1_000_000_000).min(u128::from(COUNT_MASK))) as u32
    }
    fn next(&mut self, now: Instant) -> Option<Instant> {
        if !self.presence.is_present()
            || self.control & EN == 0
            || self.fault == Some(Injection::Halt)
        {
            return None;
        }
        let count = self.count(now);
        if self.limits.bite != 0 && count >= self.limits.bite {
            self.irq = false;
            self.control &= !EN;
            self.resets += 1;
            self.reset_cause = true;
            return None;
        }
        self.irq = self.limits.bark != 0 && count >= self.limits.bark;
        let next = if self.irq || self.limits.bark == 0 {
            self.limits.bite
        } else {
            self.limits.bark.min(self.limits.bite)
        };
        if next <= count {
            return None;
        }
        Some(self.epoch + watchdog::duration(next, self.cfg.hz)?)
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, off: usize) -> u32 {
        if let Some((at, old, left)) = self.late.filter(|l| l.0 == off && l.2 != 0) {
            self.late = Some((at, old, left - 1));
            return old;
        }
        if off == WDT0_EN.offset {
            self.control
        } else if off == WDT0_STS.offset {
            self.count(cx.now()) << 1 | u32::from(self.reset_cause)
        } else if off == WDT0_BARK_TIME.offset {
            self.limits.bark
        } else if off == WDT0_BITE_TIME.offset {
            self.limits.bite
        } else if off == WDT0_RST.offset {
            0
        } else {
            u32::MAX
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, value: u32) {
        if self.fault == Some(Injection::Lock(off)) {
            return;
        }
        if let Some(Injection::Late(reads)) = self.fault
            && off != WDT0_RST.offset
        {
            self.late = None;
            let old = self.read_dword(cx, off);
            self.late = Some((off, old, reads));
        }
        if off == WDT0_EN.offset {
            if value & EN != 0 && self.control & EN == 0 {
                self.epoch = cx.now();
            }
            self.control = value;
            if value & EN == 0 {
                self.irq = false;
            }
        } else if off == WDT0_RST.offset && value & 1 != 0 {
            self.epoch = cx.now();
            self.irq = false;
            self.reloads += 1;
        } else if off == WDT0_BARK_TIME.offset {
            self.limits.bark = value & COUNT_MASK;
        } else if off == WDT0_BITE_TIME.offset {
            self.limits.bite = value & COUNT_MASK;
        }
        if let Some(next) = self.next(cx.now()) {
            cx.wake_at(next);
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
        self.presence.is_present() && (self.irq)
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.next(cx.now())
    }
}
