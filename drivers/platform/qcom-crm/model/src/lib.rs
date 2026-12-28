//! Resource manager with its clients, channels and arbitration.
//!
//! The model checks the rules the hardware imposes: no software vote while
//! the last one of the same resource is under way, no write to the channel
//! in use. Breaches are kept in [`Model::violations`].
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, time::us};
use qcom_crm::{
    Config,
    regs::{Channel, Irq, common},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Block parameters.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// What the driver gets.
    pub platform: Config,
    /// Resources by kind.
    pub resources: [u8; 3],
    /// Power states of a hardware client.
    pub states: u8,
    /// Time until a vote holds or a channel takes over.
    pub latency: Duration,
}
impl ModelConfig {
    /// Camera block. The counts here and below fill the register layout.
    pub const CAMERA: Self = Self {
        platform: Config::CAMERA,
        resources: [8, 2, 0],
        states: 2,
        latency: us(30),
    };
    /// Display block.
    pub const DISPLAY: Self = Self {
        platform: Config::DISPLAY,
        resources: [0, 1, 6],
        states: 2,
        latency: us(30),
    };
    /// PCIe block.
    pub const PCIE: Self = Self {
        platform: Config::PCIE,
        resources: [2, 0, 6],
        states: 5,
        latency: us(30),
    };
}
/// Device faults.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Votes never complete and channels never switch.
    Mute,
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Event {
    Vote(usize),
    Switch(u8, u32),
}
/// The device.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    mem: BTreeMap<usize, u32>,
    pending: Vec<(Instant, Event)>,
    // Pass-through votes written since the last trigger.
    staged: BTreeMap<usize, u32>,
    fault: Option<Injection>,
    /// Accesses that broke a rule.
    pub violations: Vec<String>,
}
impl Model {
    /// Power-on state with the block enabled by firmware.
    pub fn new(cfg: ModelConfig) -> Self {
        let r = cfg.resources.map(u32::from);
        let at = cfg.platform.common;
        let clients = u32::from(cfg.platform.hardware) << 14 | 2 << 18;
        let one = u32::from(cfg.states) | 2 << 4 | r[0] << 6 | clients | r[2] << 26;
        let mem = BTreeMap::from([
            (at + common::VERSION.offset, 0x0003_0100),
            (at + common::PARAM_1.offset, one),
            (at + common::PARAM_2.offset, r[1] << 26),
            (at + common::ENABLE.offset, 1),
        ]);
        Self {
            presence: Presence::new(at + 0x200),
            cfg,
            mem,
            pending: Vec::new(),
            staged: BTreeMap::new(),
            fault: None,
            violations: Vec::new(),
        }
    }
    /// Set or clear a fault.
    pub fn inject(&mut self, f: Option<Injection>) {
        self.fault = f;
    }
    /// Raw register.
    pub fn register(&self, offset: usize) -> u32 {
        self.mem.get(&offset).copied().unwrap_or(0)
    }
    /// Set a raw register.
    pub fn poke(&mut self, offset: usize, v: u32) {
        self.mem.insert(offset, v);
    }
    /// Lose all votes and settings, as a power collapse does.
    pub fn collapse(&mut self) {
        let common = self.cfg.platform.common;
        self.mem.retain(|o, _| *o >= common);
        self.pending.clear();
        self.staged.clear();
    }
    /// Vote the hardware client gets in a power state, from the channel it
    /// follows. `None` before the first switch.
    pub fn held(&self, client: u8, kind: usize, index: u8, state: u8) -> Option<u32> {
        let l = self.cfg.platform.layout;
        let ch = match self.register(l.channel(client, Channel::Busy).offset) {
            1 => 0,
            2 => 1,
            _ => return None,
        };
        Some(self.register(l.hardware(client, ch, kind, index, state).offset))
    }
    /// Let the hardware client follow the channel it was given. Only
    /// needed where the hardware picks the moment.
    pub fn frame(&mut self, client: u8) {
        let l = self.cfg.platform.layout;
        let v = self.register(l.channel(client, Channel::Update).offset);
        self.mem.insert(l.channel(client, Channel::Busy).offset, v);
    }
    fn run(&mut self, now: Instant) -> Option<Instant> {
        let (done, rest): (Vec<_>, Vec<_>) = self.pending.drain(..).partition(|p| p.0 <= now);
        self.pending = rest;
        for (_, e) in done {
            let (o, v) = match e {
                Event::Vote(status) => (status, 1),
                Event::Switch(c, v) => {
                    (self.cfg.platform.layout.channel(c, Channel::Busy).offset, v)
                }
            };
            self.mem.insert(o, v);
        }
        self.pending.iter().map(|p| p.0).min()
    }
    fn begin(&mut self, cx: &mut Ctx, e: Event) {
        if self.pending.iter().any(|p| p.1 == e) {
            self.violations.push("vote while one is under way".into());
        }
        if self.fault != Some(Injection::Mute) {
            let t = cx.now() + self.cfg.latency;
            self.pending.push((t, e));
            cx.wake_at(t);
        }
    }
    fn hardware(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        let p = self.cfg.platform;
        let l = p.layout;
        for c in 0..p.hardware {
            if o == l.channel(c, Channel::Update).offset && !p.deferred {
                self.begin(cx, Event::Switch(c, v));
            }
            let used = self.register(l.channel(c, Channel::Busy).offset)
                | self.register(l.channel(c, Channel::Update).offset);
            for ch in (0..2).filter(|ch| used >> ch & 1 != 0) {
                for kind in 0..3 {
                    for i in 0..self.cfg.resources[kind] {
                        for s in 0..self.cfg.states {
                            if l.hardware(c, ch, kind, i, s).offset == o {
                                self.violations
                                    .push(format!("client {c} channel {ch} in use"));
                            }
                        }
                    }
                }
            }
        }
    }
    fn software(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        let cfg = self.cfg.platform;
        let (l, me) = (cfg.layout, cfg.software);
        for kind in 0..2 {
            for i in 0..self.cfg.resources[kind] {
                let status = l.irq(me, kind, i, Irq::Status).offset;
                if o == l.software(me, kind, i, 0).offset {
                    if kind == 0 {
                        let at = cfg.levels + l.level + usize::from(i) * l.domain;
                        self.mem.insert(at, v);
                    }
                    if kind == 0 || v >> 31 != 0 {
                        self.begin(cx, Event::Vote(status));
                    }
                }
                if o == l.irq(me, kind, i, Irq::Clear).offset {
                    self.mem.insert(status, 0);
                }
            }
        }
        let status = l.irq(me, 2, 0, Irq::Status).offset;
        if self.cfg.resources[2] == 0 {
            return;
        }
        if o == l.irq(me, 2, 0, Irq::Clear).offset {
            self.mem.insert(status, 0);
        }
        for i in 0..self.cfg.resources[2] {
            if o == l.software(me, 2, i, 0).offset {
                self.staged.insert(o, v);
            }
        }
        if o == l.trigger(me).offset && v == 1 && !self.staged.is_empty() {
            self.staged.clear();
            self.begin(cx, Event::Vote(status));
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        self.run(cx.now());
        self.register(o)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        self.run(cx.now());
        self.hardware(cx, o, v);
        self.mem.insert(o, v);
        self.software(cx, o, v);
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
        self.run(cx.now())
    }
}
