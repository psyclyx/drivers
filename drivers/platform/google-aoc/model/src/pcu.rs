//! PCU watchdog, countdown and dedicated ACPM reset event.
use google_aoc::regs::{WATCHDOG_CONTROL, WATCHDOG_KEY, WATCHDOG_VALUE};
use hw::{Instant, time::tick_duration};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Model inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Watchdog clock in Hz.
    pub frequency: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            frequency: 4_100_000,
        }
    }
}
/// Inject a missed programming step or notification.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Fault {
    /// Reject the key.
    Locked,
    /// Reset occurs, but no ACPM event reaches the host.
    NoEvent,
}
/// PCU subwindow. Use its simulation clock for the restart future.
/// Forward each pending event to the caller-bound ACPM channel.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    fault: Option<Fault>,
    enabled: bool,
    value: u32,
    deadline: Option<Instant>,
    pending: bool,
    /// Trigger time and count value at each accepted start.
    pub starts: Vec<(Instant, u32)>,
    /// Time of each expired countdown.
    pub resets: Vec<Instant>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Locked, powered register window.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(WATCHDOG_VALUE.offset + 4),
            cfg,
            fault: None,
            enabled: false,
            value: 0,
            deadline: None,
            pending: false,
            starts: Vec::new(),
            resets: Vec::new(),
        }
    }
    /// Clock parameters.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Set or clear a fault.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Remove the window and cancel any pending countdown.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.pending = false;
        self.deadline = None;
    }
    /// Forward one completed watchdog event to the dedicated service.
    pub fn take(&mut self) -> bool {
        core::mem::take(&mut self.pending)
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o == WATCHDOG_CONTROL.offset {
            u32::from(self.enabled) << 2
        } else if o == WATCHDOG_VALUE.offset {
            self.value
        } else {
            0
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, value: u32) {
        if o == WATCHDOG_KEY.offset {
            self.enabled = value == 0xa55a_a55a && self.fault != Some(Fault::Locked);
            self.value = 0;
        } else if self.enabled && o == WATCHDOG_VALUE.offset {
            self.value = value;
        } else if self.enabled && o == WATCHDOG_CONTROL.offset && value == 0x3f && self.value != 0 {
            self.enabled = false;
            self.starts.push((cx.now(), self.value));
            if let Some(dt) = tick_duration(self.value, self.cfg.frequency) {
                let end = cx.now() + dt;
                self.deadline = Some(end);
                cx.wake_at(end);
            }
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
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if self.deadline.is_some_and(|end| cx.now() >= end) {
            self.deadline = None;
            self.resets.push(cx.now());
            self.pending |= self.fault != Some(Fault::NoEvent);
        }
        self.deadline
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}
