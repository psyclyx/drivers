//! Executable cable mux. The protected word service and clock vote share
//! the local register model so order, timing and ownership are observable.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, Kind, time::us};
use qcom_eud::{Config, regs as r};
use scm::{Mode, Reply, Request, Scm, service};
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};

/// Initial hardware state for a simulated boot.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Local and protected window locations.
    pub config: Config,
    /// Firmware owns the PHY.
    pub active: bool,
    /// SW_ATTACH_DET bit at boot.
    pub attached: bool,
    /// Initial interrupt enables, including unrelated clients.
    pub enabled: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            config: Config::DIRECT,
            active: true,
            attached: true,
            enabled: 3,
        }
    }
}
/// Fault injection. Missing secure service calls use one-based indexing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Normal operation.
    None,
    /// Refuse a particular clock level.
    Clock(bool),
    /// Ignore specified local register writes.
    Ignore(usize),
    /// Reject a protected transaction.
    Deny(usize),
    /// Ignore relinquishment of the protected route.
    Retain,
    /// Disappear before the indicated protected transaction.
    Remove(usize),
}
#[derive(Default)]
struct Power {
    clock: bool,
    checked: bool,
    manager: bool,
}
/// Local registers and mode manager.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    fault: Fault,
    power: Power,
    regs: Box<[u32; r::SIZE / 4]>,
    calls: Vec<Request>,
    votes: Vec<bool>,
    low: Option<Instant>,
    pulse: Option<Duration>,
    violations: usize,
    clears: [usize; 2],
    delays: [Option<u16>; 2],
    enable_delay: bool,
}
impl Model {
    /// Build a synthetic firmware handoff.
    pub fn new(cfg: ModelConfig) -> Self {
        assert!(cfg.config.valid());
        let mut regs = Box::new([0; r::SIZE / 4]);
        regs[cfg.config.mask / 4] = cfg.enabled;
        regs[0x74 / 4] = 0x50;
        regs[0x1014 / 4] = u32::from(cfg.active);
        regs[0x1018 / 4] = u32::from(cfg.attached);
        Self {
            cfg,
            presence: Presence::new(r::SIZE),
            fault: Fault::None,
            power: Power {
                manager: cfg.active,
                checked: cfg.config.check.is_none(),
                clock: !cfg.config.clock,
            },
            regs,
            calls: Vec::new(),
            votes: Vec::new(),
            low: None,
            pulse: None,
            violations: 0,
            clears: [0; 2],
            delays: [None; 2],
            enable_delay: false,
        }
    }
    /// UTMI switch delay, once both of its bytes were written.
    pub fn utmi_delay(&self) -> Option<u16> {
        Some(self.delays[1]? << 8 | self.delays[0]?)
    }
    /// The enable delay counter is on.
    pub const fn enable_delay(&self) -> bool {
        self.enable_delay
    }
    /// Configuration at boot.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Remove local and protected resources.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Set an active fault until replaced.
    pub const fn inject(&mut self, f: Fault) {
        self.fault = f;
    }
    /// All secure calls, including denied requests.
    pub fn calls(&self) -> &[Request] {
        &self.calls
    }
    /// Successful vote sequence.
    pub fn votes(&self) -> &[bool] {
        &self.votes
    }
    /// Register ordering, clock and protocol errors.
    pub const fn violations(&self) -> usize {
        self.violations
    }
    /// Current local mask word.
    pub fn enabled(&self) -> u32 {
        self.regs[self.cfg.config.mask / 4]
    }
    /// Number of completed VBUS and charger acknowledgement pulses.
    pub const fn clears(&self) -> [usize; 2] {
        self.clears
    }
    /// Last observed duration of a software detach.
    pub const fn pulse(&self) -> Option<Duration> {
        self.pulse
    }
    /// True while either word owns the transceiver.
    pub fn reserved(&self) -> bool {
        self.regs[0x1014 / 4] & 1 != 0 || self.cfg.config.manager.is_some() && self.power.manager
    }
    /// Latch individual events or a simultaneous change. A level may be
    /// repeated to model a reasserted event.
    pub fn signal(&mut self, attached: Option<bool>, charging: Option<bool>, safe: bool) {
        for (level, shift, flag) in [(attached, 4, 4), (charging, 6, 8)] {
            if let Some(high) = level {
                self.regs[0x74 / 4] =
                    (self.regs[0x74 / 4] & !(1 << shift)) | (u32::from(high) << shift);
                self.regs[0x44 / 4] |= flag;
            }
        }
        if safe {
            self.regs[0x44 / 4] |= 16;
        }
    }
    /// Additional non-USB interrupt sources.
    pub fn foreign(&mut self, flags: u32) {
        self.regs[0x44 / 4] |= flags & !0x1c;
    }
    /// Is the local bus clock currently accessible?
    pub const fn clocked(&self) -> bool {
        self.power.clock
    }
    /// Apply an actual clock edge.
    pub fn clock(&mut self, enabled: bool) -> bool {
        if self.fault == Fault::Clock(enabled) {
            return false;
        }
        if !self.cfg.config.clock || self.power.clock == enabled {
            self.violations += 1;
            return false;
        }
        self.votes.push(enabled);
        self.power.clock = enabled;
        true
    }
    fn call(&mut self, request: &Request) -> Result<Reply, Kind> {
        self.calls.push(*request);
        let index = self.calls.len();
        if self.fault == Fault::Remove(index) {
            self.vanish();
        }
        if !self.presence.is_present() {
            return Err(Kind::Gone);
        }
        if self.fault == Fault::Deny(index) {
            return Err(Kind::Device);
        }
        if request.mode != Mode::Fast
            || !self.power.clock
            || request.arginfo() != request.count() as u32
        {
            self.violations += 1;
            return Err(Kind::Invalid);
        }
        let addr = Some(request.words()[0]);
        if request.command == service::IO_WRITE && request.count() == 2 {
            let value = request.words()[1];
            if addr == self.cfg.config.check && value == 1 {
                self.power.checked = true;
                return Ok(Reply::default());
            }
            if addr == self.cfg.config.manager
                && value == 0
                && self.power.checked
                && self.regs[0x1014 / 4] == 0
                && self.enabled() & 0x1c == 0
            {
                if self.fault != Fault::Retain {
                    self.power.manager = false;
                }
                return Ok(Reply::default());
            }
        } else if request.command == service::IO_READ
            && request.count() == 1
            && addr == self.cfg.config.manager
            && self.power.checked
        {
            return Ok(Reply([u64::from(self.power.manager), 0, 0]));
        }
        self.violations += 1;
        Err(Kind::Unsupported)
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, offset: usize) -> u32 {
        if !self.power.clock {
            self.violations += 1;
            return u32::MAX;
        }
        if !matches!(offset, 0x44 | 0x74 | 0x1014 | 0x1018) && offset != self.cfg.config.mask {
            self.violations += 1;
        }
        self.regs[offset / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        if !self.power.clock {
            self.violations += 1;
            return;
        }
        if self.fault == Fault::Ignore(offset) {
            return;
        }
        let old = self.regs[offset / 4];
        match offset {
            0x80 | 0x84 => {
                let i = (offset - 0x80) / 4;
                if old == 1 && value == 0 {
                    self.regs[0x44 / 4] &= !(4 << i);
                    self.clears[i] += 1;
                } else if old != 0 || value != 1 {
                    self.violations += 1;
                }
            }
            0x1014 if value == 0 && self.enabled() & 0x1c == 0 => self.regs[0x44 / 4] &= !0x1c,
            0x1018 if old == 1 && value == 0 => self.low = Some(cx.now()),
            0x1018 if old == 0 && value == 1 => {
                if let Some(at) = self.low.take() {
                    let width = cx.now().since(at);
                    if width < us(100) {
                        self.violations += 1;
                    }
                    self.pulse = Some(width);
                }
                self.regs[0x44 / 4] &= !16;
            }
            mask if mask == self.cfg.config.mask && (old ^ value) & !0x1c == 0 => {}
            _ => self.violations += 1,
        }
        self.regs[offset / 4] = value;
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        if let Some(v) = self.presence.guard(o, w) {
            return v;
        }
        self.read_dwords(cx, o, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if !self.presence.accepts(o, w) {
            return;
        }
        match (o, w) {
            (0x1030 | 0x1034, Width::W16) if self.power.clock => {
                // A delay changing under enabled events moves a live switch.
                if v > 0xff || self.enabled() & 0x1c != 0 {
                    self.violations += 1;
                }
                self.delays[(o - 0x1030) / 4] = Some(v as u16);
            }
            (0x118c, Width::W32) if self.power.clock => self.enable_delay = v == 1,
            _ => self.write_dwords(cx, o, w, v),
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.regs[0x44 / 4] & self.enabled() != 0
    }
}
/// Secure firmware transport for this instance.
pub struct Monitor<'a>(pub &'a Sim<Model>);
impl Scm for Monitor<'_> {
    type Error = Kind;
    fn call<H: hw::Hal + ?Sized>(
        &mut self,
        _: &H,
        request: &Request,
    ) -> impl Future<Output = Result<Reply, Kind>> {
        core::future::ready(self.0.with_device(|m, _| m.call(request)))
    }
}
/// Clock callback for this simulated controller.
pub fn clock(s: &Sim<Model>) -> impl AsyncFnMut(bool) -> bool {
    async move |enabled| s.with_device(|m, _| m.clock(enabled))
}
