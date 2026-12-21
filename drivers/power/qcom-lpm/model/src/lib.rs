//! Virtual-time RIMPS countdown and reprogramming protocol.
#![forbid(unsafe_code)]
use hw::{Instant, time::tick_duration};
use qcom_lpm::regs::{
    ARCH_TIMER_HZ, TIMER_CONTROL_EN, TIMER_CTRL, TIMER_PENDING, TIMER_THRESHOLD, TIMER_VAL,
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
pub mod fixture;
/// Initial register values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ModelConfig {
    /// Initial threshold.
    pub threshold: u32,
    /// Inherited control value.
    pub control: u32,
    /// Latched event at handoff.
    pub pending: bool,
}

/// Faults and external events.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Suppress expiration.
    Stall,
    /// Raise an event immediately.
    Expire,
    /// Lose all writes that select this enable state.
    DropControl(bool),
    /// Lose writes to the minimum residency threshold.
    DropThreshold,
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
enum Phase {
    #[default]
    Idle,
    Acknowledged,
    Disabled,
    Loaded,
}
/// One timer bank.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    control: u32,
    threshold: u32,
    reload: u32,
    deadline: Option<Instant>,
    pending: bool,
    fault: Option<Injection>,
    phase: Phase,
    /// Programming protocol violations.
    pub errors: usize,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Seed the bank.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            control: cfg.control,
            threshold: cfg.threshold,
            pending: cfg.pending,
            presence: Presence::new(0x20),
            reload: 0,
            deadline: None,
            fault: None,
            errors: 0,
            phase: Phase::Idle,
        }
    }
    /// Firmware settings.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Fault selection. Restore ordinary operation with `None`.
    pub fn inject(&mut self, f: Option<Injection>) {
        self.fault = f;
        if f == Some(Injection::Expire) {
            self.pending = true;
            self.deadline = None;
        }
    }
    /// Remove the timer.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Expected expiration on the simulation clock.
    #[must_use]
    pub const fn deadline(&self) -> Option<Instant> {
        self.deadline
    }
    fn advance(&mut self, now: Instant) -> Option<Instant> {
        if self.fault == Some(Injection::Stall) || !self.presence.is_present() {
            return None;
        }
        if self.deadline.is_some_and(|t| t <= now) {
            self.pending = true;
            self.deadline = None;
        }
        self.deadline
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        self.advance(cx.now());
        if o == TIMER_CTRL.offset {
            self.control
        } else if o == TIMER_THRESHOLD.offset {
            self.threshold
        } else if o == TIMER_VAL.offset {
            self.reload
        } else if o == TIMER_PENDING.offset {
            self.phase = Phase::Acknowledged;
            u32::from(core::mem::take(&mut self.pending))
        } else {
            u32::MAX
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        self.advance(cx.now());
        if o == TIMER_CTRL.offset {
            if self.fault == Some(Injection::DropControl(v & TIMER_CONTROL_EN != 0)) {
                return;
            }
            self.control = v;
            if v & TIMER_CONTROL_EN != 0 {
                if self.phase != Phase::Loaded || self.reload == 0 {
                    self.errors += 1;
                }
                self.phase = Phase::Idle;
                self.deadline = Some(
                    cx.now()
                        .saturating_add(tick_duration(self.reload, ARCH_TIMER_HZ).unwrap()),
                );
            } else {
                self.deadline = None;
                self.phase = if self.phase == Phase::Acknowledged {
                    Phase::Disabled
                } else {
                    Phase::Idle
                };
            }
        } else if o == TIMER_VAL.offset {
            if self.phase != Phase::Disabled {
                self.errors += 1;
            }
            self.reload = v;
            self.phase = Phase::Loaded;
        } else if o == TIMER_THRESHOLD.offset {
            if self.control & TIMER_CONTROL_EN != 0 {
                self.errors += 1;
            }
            if self.fault != Some(Injection::DropThreshold) {
                self.threshold = v;
            }
        } else {
            self.errors += 1;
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
        self.presence.is_present() && (self.pending)
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.advance(cx.now())
    }
}
