//! Timed power-control transitions, hardware triggering and shared votes.
#![forbid(unsafe_code)]
pub mod canoe;
pub mod gpu;
use core::time::Duration;
use hw::{Instant, time::us};
use qcom_gdsc::{
    Status,
    regs::{HW_CONTROL, PWR_ON, SW_COLLAPSE},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Firmware handoff and hardware response time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Initial GDSCR word.
    pub ctrl: u32,
    /// Transition latency after a software request.
    pub latency: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            ctrl: SW_COLLAPSE,
            latency: us(4),
        }
    }
}
/// Device-level behavior until cleared.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Freeze the physical power state.
    Stuck,
    /// Ignore writes from software.
    Locked,
}
/// One domain.
pub struct Model {
    presence: Presence,
    ctrl: u32,
    transition: Option<(Instant, bool)>,
    cfg: ModelConfig,
    fault: Option<Fault>,
    /// Another master requests power.
    pub other_vote: bool,
    /// Whether hardware is idle after automatic handoff.
    pub idle: bool,
    /// Writes issued to GDSCR.
    pub writes: Vec<u32>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Initialize from firmware state.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(4),
            ctrl: cfg.ctrl,
            transition: None,
            cfg,
            fault: None,
            other_vote: false,
            idle: false,
            writes: Vec::new(),
        }
    }
    /// Original handoff state and latency.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Set a fault. A frozen transition needs a fresh software request.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
        if fault == Some(Fault::Stuck) {
            self.transition = None;
        }
    }
    /// Physical and requested state.
    pub const fn status(&self) -> Status {
        Status::decode(self.ctrl)
    }
    /// Remove the block.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, _: usize) -> u32 {
        sim::catch_up(self, cx);
        self.ctrl
    }
    fn write_dword(&mut self, cx: &mut Ctx, _: usize, value: u32) {
        sim::catch_up(self, cx);
        self.writes.push(value);
        if self.fault == Some(Fault::Locked) {
            return;
        }
        self.ctrl = (self.ctrl & PWR_ON) | (value & !PWR_ON);
        let desired =
            self.other_vote || value & SW_COLLAPSE == 0 && (value & HW_CONTROL == 0 || !self.idle);
        self.transition = None;
        if desired != self.status().powered && self.fault != Some(Fault::Stuck) {
            let when = cx.now().saturating_add(self.cfg.latency);
            self.transition = Some((when, desired));
            cx.wake_at(when);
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
        false
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let (due, on) = self.transition?;
        if cx.now() < due {
            return Some(due);
        }
        self.ctrl = (self.ctrl & !PWR_ON) | if on { PWR_ON } else { 0 };
        self.transition = None;
        None
    }
}
