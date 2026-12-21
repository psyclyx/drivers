//! Holi request RAM, edge and level detection, RPM notification
//! and architectural timer wake on a virtual clock.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, time::NSEC_PER_SEC};
use qcom_mpm::{
    Mask, Pin, Settings,
    regs::{
        ARCH_TIMER_HZ, IPC, IPC_TRIGGER, MPM_NOTIFY, MPM_REG_ENABLE, MPM_REG_FALLING_EDGE,
        MPM_REG_POLARITY, MPM_REG_RISING_EDGE, MPM_REG_STATUS, TIMER_HI, TIMER_LO, VMPM, WORDS,
    },
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Model location of the separate notify register.
pub const IPC_BASE: usize = 0x1000;
/// Model audit map.
pub fn map() -> hw::RegMap {
    static MAP: std::sync::LazyLock<Vec<hw::RegInfo>> = std::sync::LazyLock::new(|| {
        VMPM.iter()
            .copied()
            .chain(IPC.iter().map(|r| hw::RegInfo {
                offset: IPC_BASE + r.offset,
                ..*r
            }))
            .collect()
    });
    &MAP
}
/// Firmware handoff.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Wake settings.
    pub settings: Settings,
    /// Absolute timer match.
    pub deadline: u64,
    /// Initial input levels.
    pub inputs: Mask,
    /// Request memory latency.
    pub latency: Duration,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            settings: Settings::default(),
            deadline: u64::MAX,
            inputs: Mask::default(),
            latency: Duration::ZERO,
        }
    }
}
/// Faults.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Ignore writes to one request offset.
    Lock(usize),
    /// Block the doorbell.
    DropNotify,
}

/// Emulated request and IPC windows.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    mem: [u32; 17],
    inputs: Mask,
    queued: Option<(Instant, usize, u32)>,
    fault: Option<Injection>,
    armed: bool,
    irq: bool,
    /// Accepted RPM notifications.
    pub requests: u32,
    /// Last wake included the architectural timer.
    pub timed: bool,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Initialize the AP request area.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut mem = [0; 17];
        mem[TIMER_LO.offset / 4] = cfg.deadline as u32;
        mem[TIMER_HI.offset / 4] = (cfg.deadline >> 32) as u32;
        let s = cfg.settings;
        for (r, mask) in [
            (MPM_REG_ENABLE, s.enable),
            (MPM_REG_RISING_EDGE, s.rising),
            (MPM_REG_FALLING_EDGE, s.falling),
            (MPM_REG_POLARITY, s.polarity),
        ] {
            mem[r.offset / 4..r.offset / 4 + WORDS].copy_from_slice(&mask.0);
        }
        Self {
            presence: Presence::new(IPC_BASE + 4),
            cfg,
            mem,
            inputs: cfg.inputs,
            queued: None,
            fault: None,
            armed: false,
            irq: false,
            requests: 0,
            timed: false,
        }
    }
    /// Original values.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject or withdraw a fault.
    pub fn inject(&mut self, f: Option<Injection>) {
        self.fault = f;
    }
    /// Remove both windows.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Deadline visible to RPM.
    pub fn deadline(&self) -> u64 {
        u64::from(self.mem[0]) | (u64::from(self.mem[1]) << 32)
    }
    /// Simulate the GIC EOI and RPM exit. The vMPM latch remains.
    pub fn finish(&mut self) {
        self.armed = false;
        self.irq = false;
    }
    /// Change a single physical input while asleep or awake.
    pub fn input(&mut self, pin: Pin, high: bool) {
        let i = pin.index();
        let old = self.inputs.0[i];
        if high {
            self.inputs.0[i] |= pin.bit();
        } else {
            self.inputs.0[i] &= !pin.bit();
        }
        self.sample(i, old);
    }
    fn sample(&mut self, i: usize, old: u32) {
        if !self.armed {
            return;
        }
        let now = self.inputs.0[i];
        let rising = self.mem[MPM_REG_RISING_EDGE.offset / 4 + i];
        let falling = self.mem[MPM_REG_FALLING_EDGE.offset / 4 + i];
        let polarity = self.mem[MPM_REG_POLARITY.offset / 4 + i];
        let events = (rising & !old & now)
            | (falling & old & !now)
            | (!(rising | falling) & !(now ^ polarity));
        let pending = events & self.mem[MPM_REG_ENABLE.offset / 4 + i];
        self.mem[MPM_REG_STATUS.offset / 4 + i] |= pending;
        self.irq |= pending != 0;
    }
    fn next(&mut self, now: Instant) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        if let Some((at, word, value)) = self.queued
            && at <= now
        {
            self.mem[word] = value;
            self.queued = None;
        }
        let queued = self.queued.map(|q| q.0);
        let deadline = self.deadline();
        if !self.armed || self.timed || deadline == u64::MAX {
            return queued;
        }
        let time =
            (u128::from(deadline) * u128::from(NSEC_PER_SEC)).div_ceil(u128::from(ARCH_TIMER_HZ));
        let Ok(ns) = u64::try_from(time) else {
            return queued;
        };
        let at = Instant::from_nanos(ns);
        if at <= now {
            self.timed = true;
            self.irq = true;
            return queued;
        }
        Some(queued.map_or(at, |next| at.min(next)))
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.mem.get(o / 4).copied().unwrap_or(u32::MAX)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if self.fault == Some(Injection::Lock(o)) {
            return;
        }
        if o == IPC_BASE + IPC_TRIGGER.offset
            && v == MPM_NOTIFY
            && self.fault != Some(Injection::DropNotify)
        {
            self.requests += 1;
            self.armed = true;
            self.timed = false;
            self.irq = false;
            for i in 0..WORDS {
                self.sample(i, self.inputs.0[i]);
            }
        } else if o / 4 < self.mem.len() {
            self.queued = Some((cx.now() + self.cfg.latency, o / 4, v));
        }
        if let Some(at) = self.next(cx.now()) {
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
        self.presence.is_present() && (self.irq)
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.next(cx.now())
    }
}
