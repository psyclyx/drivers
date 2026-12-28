//! Virtual SM8850 PCIe root port: wrapper, PHY, core configuration space,
//! translation unit and state manager memory, with a PCI hierarchy from
//! [`pci_model::PciModel`] behind it. Registers answer only while the
//! provider's votes and resets allow it. Everything out of order counts as
//! a violation.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, Mmio, Window, time::us};
use pci::wire::pcie::LinkSpeed;
use pci_model::{FuncId, PciModel, Spec};
use qcom_pcie::{
    Performance, Request, Reset, Resource, Windows,
    regs::{atu as a, dbi as d, elbi as e, parf as p, phy},
};
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Synthetic wrapper base.
pub const PARF: usize = 0;
/// Synthetic PHY base.
pub const PHY: usize = 0x3000;
/// Synthetic state manager base.
pub const MANAGER: usize = 0x5000;
/// Synthetic local bus interface base.
pub const ELBI: usize = 0xc000;
/// Synthetic translation unit base.
pub const ATU: usize = 0xd000;
/// Synthetic configuration aperture base.
pub const ECAM: usize = 0x10_0000;
/// End of the aperture, four buses.
pub const END: usize = ECAM + (4 << 20);

const SECPCI: usize = 0x148;
const PL_16GT: usize = 0x168;
const L1SS: usize = 0x1f0;

/// Independent views of the synthetic address space.
pub fn windows<M: Mmio + Clone>(m: M) -> Windows<Window<M>> {
    Windows {
        parf: Window::new(m.clone(), PARF),
        phy: Window::new(m.clone(), PHY),
        manager: Window::new(m.clone(), MANAGER),
        elbi: Window::new(m.clone(), ELBI),
        atu: Window::new(m.clone(), ATU),
        ecam: Window::new(m, ECAM),
    }
}
/// Provider for this port's votes and resets.
pub fn resources(s: &Sim<PortModel>) -> impl AsyncFnMut(Request) -> bool {
    async move |r| s.with_device(|m, c| m.request(c.now(), r))
}

/// Capability and timing of one port and its partner.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Fastest speed of the port.
    pub port: LinkSpeed,
    /// Fastest speed of the link partner.
    pub partner: LinkSpeed,
    /// Port width.
    pub lanes: u8,
    /// Wrapper revision.
    pub version: u32,
    /// CPU physical aperture base.
    pub ecam: u64,
    /// Minimum PERST# release-to-training interval.
    pub perst: Duration,
    /// PHY calibration time after its last register write.
    pub calibration: Duration,
    /// Training and retraining time.
    pub training: Duration,
    /// Power management response time.
    pub response: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            port: LinkSpeed::Gt16,
            partner: LinkSpeed::Gt8,
            lanes: 2,
            version: 0x13c0,
            ecam: 0x4_0000_0000,
            perst: us(100),
            calibration: us(1500),
            training: us(700),
            response: us(150),
        }
    }
}
/// Injected fault. A refusal happens once.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Reject one request.
    Refuse(Request),
    /// The PHY never becomes ready.
    Phy,
    /// The partner never answers.
    Training,
    /// Retraining never finishes.
    Change,
    /// Retraining ends at the old speed.
    Keep,
    /// The link stays in L1.
    Idle,
    /// The endpoint ignores PME turn-off.
    TurnOff,
}
#[derive(Default)]
struct Timers {
    training: Option<Instant>,
    change: Option<Instant>,
    wake: Option<Instant>,
    l2: Option<Instant>,
}
/// Stateful model. Request history and violations survive power loss.
pub struct PortModel {
    cfg: ModelConfig,
    presence: Presence,
    pci: PciModel,
    regs: BTreeMap<usize, u32>,
    program: BTreeMap<usize, u32>,
    phy: Vec<(usize, u32)>,
    calibrated: Option<Instant>,
    held: u8,
    level: Performance,
    asserted: [bool; 3],
    released: Option<Instant>,
    requests: Vec<Request>,
    fault: Option<Fault>,
    errors: Vec<String>,
    trainings: u32,
    timers: Timers,
}
impl PortModel {
    /// Port with an empty hierarchy, as firmware leaves it: resets
    /// released and no votes.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            presence: Presence::new(END),
            pci: PciModel::new(pci_model::ModelConfig {
                root_bus: 1,
                ..pci_model::ModelConfig::default()
            }),
            regs: BTreeMap::new(),
            program: BTreeMap::new(),
            phy: vec![],
            calibrated: None,
            held: 0,
            level: Performance::Off,
            asserted: [false; 3],
            released: None,
            requests: vec![],
            fault: None,
            errors: vec![],
            trainings: 0,
            timers: Timers::default(),
        };
        m.reset();
        m
    }
    fn reset(&mut self) {
        self.regs.clear();
        self.timers = Timers::default();
        let cap = |id: u32, next: u32| id | (next << 8);
        let port = u32::from(self.cfg.port.code()) | (u32::from(self.cfg.lanes) << 4);
        for (at, value) in [
            (PARF + p::VERSION.offset, self.cfg.version),
            (PARF + p::PHY_CTRL.offset, 1),
            (PARF + p::CONFIG3.offset, 1),
            (PARF + p::STREAM_CONFIG.offset, 1),
            (PARF + p::REQUESTER_HALT.offset, 1),
            (PARF + p::INT2_TYPE.offset, 3 << 25),
            (ECAM, 0x010c_17cb),
            (ECAM + 4, 0x0010_0000),
            (ECAM + 8, 0xff00_0000),
            (ECAM + 0xc, 1 << 16),
            (ECAM + 0x34, 0x40),
            (ECAM + 0x3c, 0x1ff),
            (ECAM + 0x40, cap(0x1, 0x50) | (0x4803 << 16)),
            (ECAM + 0x50, cap(0x5, 0x70) | (0x18a << 16)),
            (ECAM + 0x70, cap(0x10, 0xb0) | (0x42 << 16)),
            (ECAM + 0x7c, port | 0x0040_0c00),
            (ECAM + 0x80, 0),
            (ECAM + 0x94, 1 << 11),
            (ECAM + 0xb0, cap(0x11, 0)),
            (ECAM + 0x100, hw::pci::ext_cap_header(1, 2, SECPCI as u16)),
            (
                ECAM + SECPCI,
                hw::pci::ext_cap_header(0x19, 1, PL_16GT as u16),
            ),
            (
                ECAM + PL_16GT,
                hw::pci::ext_cap_header(0x26, 1, L1SS as u16),
            ),
            (ECAM + L1SS, hw::pci::ext_cap_header(0x1e, 1, 0)),
            (ECAM + L1SS + 4, 0x0028_321f),
            (ECAM + d::GEN3.offset, 1),
        ] {
            self.put(at, value);
        }
    }
    /// Add function 0 to bus 1.
    pub fn attach(&mut self, spec: Spec) -> FuncId {
        self.pci.add(self.pci.root(), 0, 0, spec)
    }
    /// The hierarchy behind the port.
    pub fn downstream(&mut self) -> &mut PciModel {
        &mut self.pci
    }
    /// Arm a fault.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Disarm it.
    pub fn clear(&mut self) {
        self.fault = None;
    }
    /// Remove the port from the bus.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Every request, refused ones included.
    #[must_use]
    pub fn requests(&self) -> &[Request] {
        &self.requests
    }
    /// Things done out of order.
    #[must_use]
    pub fn violations(&self) -> &[String] {
        &self.errors
    }
    /// PHY writes since its last reset.
    #[must_use]
    pub fn phy_writes(&self) -> &[(usize, u32)] {
        &self.phy
    }
    /// A state manager word.
    #[must_use]
    pub fn program(&self, offset: usize) -> u32 {
        self.program.get(&offset).copied().unwrap_or(0)
    }
    /// Times training was enabled.
    #[must_use]
    pub const fn trainings(&self) -> u32 {
        self.trainings
    }
    /// All votes gone and the endpoint in reset.
    #[must_use]
    pub fn idle(&self) -> bool {
        self.held == 0 && self.level == Performance::Off && self.asserted[2]
    }
    /// Current level.
    #[must_use]
    pub const fn level(&self) -> Performance {
        self.level
    }
    fn violate(&mut self, what: impl Into<String>) {
        self.errors.push(what.into());
    }
    fn holds(&self, r: Resource) -> bool {
        self.held & (1 << r as u8) != 0
    }
    /// Apply one request.
    pub fn request(&mut self, now: Instant, r: Request) -> bool {
        self.requests.push(r);
        if self.fault == Some(Fault::Refuse(r)) {
            self.fault = None;
            return false;
        }
        match r {
            Request::Hold(what, on) => {
                if what == Resource::Domain && !on && self.level != Performance::Off {
                    self.violate("PHY domain released under a vote");
                }
                let bit = 1 << what as u8;
                self.held = (self.held & !bit) | (u8::from(on) * bit);
            }
            Request::Reset(line, on) => {
                self.asserted[line as usize] = on;
                match line {
                    Reset::Core if on => self.reset(),
                    Reset::Phy if on => {
                        self.phy.clear();
                        self.calibrated = None;
                    }
                    Reset::Endpoint => {
                        self.released = (!on).then_some(now);
                        if on && self.link_up() {
                            self.drop_link();
                        }
                    }
                    _ => {}
                }
            }
            Request::Performance(to) => {
                if to != Performance::Off && !self.holds(Resource::Domain) {
                    self.violate("vote without the PHY domain");
                }
                if to == Performance::Off {
                    if !self.asserted[2] {
                        self.violate("power removed with the endpoint running");
                    }
                    self.reset();
                }
                if matches!(to, Performance::Handover(_)) && !self.holds(Resource::ClkreqWake) {
                    self.violate("hand-over without a wake source");
                }
                self.level = to;
            }
        }
        true
    }
    fn word(&self, at: usize) -> u32 {
        self.regs.get(&(at & !3)).copied().unwrap_or(0)
    }
    fn put(&mut self, at: usize, value: u32) {
        self.regs.insert(at & !3, value);
    }
    /// Read without a bus cycle, relative to a block base.
    #[must_use]
    pub fn peek(&self, base: usize, offset: usize) -> u32 {
        self.word(base + offset)
    }
    fn state(&self) -> u32 {
        self.word(PARF + p::LTSSM.offset) & 63
    }
    fn set_state(&mut self, code: u32) {
        let at = PARF + p::LTSSM.offset;
        self.put(at, (self.word(at) & !63) | code);
    }
    fn link_up(&self) -> bool {
        self.word(ECAM + 0x80) >> 29 & 1 != 0
    }
    fn drop_link(&mut self) {
        self.set_state(0);
        self.put(ECAM + 0x80, self.word(ECAM + 0x80) & 0xffff);
        self.timers = Timers::default();
    }
    /// Lose the link by surprise.
    pub fn link_down(&mut self) {
        self.drop_link();
        self.raise(p::Events::LINK_DOWN.mask());
    }
    /// Raise wrapper events.
    pub fn raise(&mut self, events: u32) {
        let at = PARF + p::INT_STATUS.offset;
        self.put(at, self.word(at) | events);
    }
    /// Let an idle link enter L1. False if it may not.
    pub fn enter_l1(&mut self) -> bool {
        let refused = self.word(PARF + p::PM_CTRL.offset) & 32 != 0;
        if !self.link_up() || refused || self.word(ECAM + 0x80) & 2 == 0 {
            return false;
        }
        self.set_state(0x14);
        true
    }
    /// Let the port's receiver enter L0s.
    pub fn enter_l0s(&mut self) -> bool {
        if !self.link_up() || self.word(ECAM + 0x80) & 1 == 0 {
            return false;
        }
        self.set_state(0x12);
        true
    }
    /// The stream a request with this ID gets, following the table.
    #[must_use]
    pub fn stream(&self, requester: u16) -> Option<u8> {
        if self.word(PARF + p::STREAM_CONFIG.offset) & 1 != 0 {
            return None;
        }
        let mut at = usize::from(qcom_pcie::wire::hash(requester));
        for _ in 0..256 {
            let e = p::Stream(self.word(PARF + p::STREAM.at(at, 4).offset));
            if e.get(p::Stream::REQUESTER) == u32::from(requester) {
                return Some(e.get(p::Stream::SID) as u8);
            }
            at = match e.get(p::Stream::NEXT) {
                0 => return None,
                n => n as usize,
            };
        }
        None
    }
    fn ready(&self, now: Instant) -> bool {
        self.calibrated.is_some_and(|t| t <= now)
            && self.fault != Some(Fault::Phy)
            && self.word(PARF + p::PHY_CTRL.offset) & 1 == 0
    }
    fn train(&mut self, now: Instant) {
        self.trainings += 1;
        let target = self.word(ECAM + 0xa0) & 15;
        let level = u32::from(self.level.levels()[0]);
        let rested = self
            .released
            .is_some_and(|t| now.since(t) >= self.cfg.perst);
        let checks = [
            (rested, "trained too soon after PERST#"),
            (self.ready(now), "trained with the PHY not ready"),
            (level > target, "trained above the voted level"),
            (
                self.word(PARF + p::DEVICE_TYPE.offset) == 4,
                "trained outside the root complex role",
            ),
            (
                self.word(ECAM + 8) >> 8 == 0x06_0400,
                "trained without the bridge class",
            ),
            (
                self.word(ECAM + d::MISC.offset) & 1 == 0,
                "trained with read-only fields open",
            ),
        ];
        for (ok, what) in checks {
            if !ok {
                self.violate(what);
            }
        }
        self.set_state(2);
        if self.fault != Some(Fault::Training) {
            self.timers.training = Some(now + self.cfg.training);
        }
    }
    fn negotiate(&mut self, bandwidth: bool) {
        let at = ECAM + 0x80;
        let old = self.word(at) >> 16 & 15;
        let target = self.word(ECAM + 0xa0) & 15;
        let speed = if self.fault == Some(Fault::Keep) && bandwidth {
            old
        } else {
            target
                .min(u32::from(self.cfg.partner.code()))
                .min(u32::from(self.cfg.port.code()))
        };
        if u32::from(self.level.levels()[1]) < speed + 1 {
            self.violate("link faster than the voted level");
        }
        let status = speed
            | (u32::from(self.cfg.lanes) << 4)
            | (1 << 12)
            | (1 << 13)
            | (u32::from(bandwidth) << 14);
        self.put(at, (self.word(at) & 0xffff) | (status << 16));
        self.set_state(0x11);
    }
    fn retrain(&mut self, now: Instant) {
        if self.state() != 0x11 {
            self.violate("retrained outside L0");
        }
        if self.word(ECAM + 0x80) & 3 != 0 {
            self.violate("retrained with ASPM on");
        }
        let at = ECAM + 0x80;
        self.put(at, self.word(at) | (1 << 27));
        self.set_state(0xd);
        if self.fault != Some(Fault::Change) {
            self.timers.change = Some(now + self.cfg.training);
        }
    }
    fn accessible(&mut self, off: usize) -> bool {
        if (MANAGER..ELBI).contains(&off) {
            return true;
        }
        let powered = matches!(self.level, Performance::Link(_));
        if !powered || self.asserted[0] || self.asserted[1] {
            self.violate(format!("access to {off:#x} without power"));
            return false;
        }
        true
    }
    fn route(&mut self, off: usize) -> Option<usize> {
        let place = off - ECAM;
        let bus = place >> 20;
        let address = self.cfg.ecam + place as u64;
        let index = bus.min(2) - 1;
        let m = ATU + index * a::STRIDE;
        let first = u64::from(self.word(m + 8)) | (u64::from(self.word(m + 12)) << 32);
        let last = (first & !0xffff_ffff) | u64::from(self.word(m + 16));
        let enabled = a::Control(self.word(m + 4));
        let kind = if bus == 1 { a::CFG0 } else { a::CFG1 };
        if !enabled.is_set(a::Control::ENABLE)
            || !enabled.is_set(a::Control::SHIFT)
            || self.word(m) != kind
            || !(first..=last).contains(&address)
        {
            self.violate(format!("unrouted configuration access to {off:#x}"));
            return None;
        }
        self.link_up().then_some(place)
    }
    /// Is `off` in the root port's own function, or a part of bus 0 that
    /// must stay blocked?
    fn local(&mut self, off: usize) -> bool {
        if off < ECAM + 4096 {
            return true;
        }
        if off < ECAM + (1 << 20) {
            self.violate("access to a function of bus 0 that does not exist");
            return true;
        }
        false
    }
    fn protected(&self, at: usize, old: u32, new: u32) -> u32 {
        let open = self.word(ECAM + d::MISC.offset) & 1 != 0;
        let mask = match at - ECAM {
            0 | 8 | 0x34 | 0x7c | 0x94 | 0xb0 | 0x100..=0x1ef => u32::MAX,
            0x3c => 0xff00,
            0x40..=0x70 if (at - ECAM).is_multiple_of(16) => 0xffff,
            x if x == L1SS || x == L1SS + 4 => u32::MAX,
            _ => 0,
        };
        if open {
            new
        } else {
            (old & mask) | (new & !mask)
        }
    }
}
impl DwordRegs for PortModel {
    fn read_dword(&mut self, c: &mut Ctx, at: usize) -> u32 {
        if (MANAGER..ELBI).contains(&at) {
            return self.program(at - MANAGER);
        }
        if at == PHY + phy::STATUS.offset {
            return u32::from(!self.ready(c.now())) << 7;
        }
        if at == ELBI + e::SYS_STTS.offset {
            return (self.state() << 12) | (u32::from(self.link_up()) << 10);
        }
        self.word(at)
    }
    fn write_dword(&mut self, c: &mut Ctx, at: usize, value: u32) {
        let now = c.now();
        if (MANAGER..ELBI).contains(&at) {
            self.program.insert(at - MANAGER, value);
            return;
        }
        if (PHY..MANAGER).contains(&at) {
            self.phy.push((at - PHY, value));
            self.calibrated = Some(now + self.cfg.calibration);
            c.wake_at(now + self.cfg.calibration);
            return;
        }
        let old = self.word(at);
        if (ECAM..ECAM + 4096).contains(&at) {
            self.put(at, self.protected(at, old, value));
            return;
        }
        match at - PARF {
            x if x == p::INT_CLEAR.offset => {
                let status = PARF + p::INT_STATUS.offset;
                self.put(status, self.word(status) & !value);
            }
            x if x == p::LTSSM.offset => {
                self.put(at, (old & 63) | (value & !63));
                if old & 0x100 == 0 && value & 0x100 != 0 {
                    self.train(now);
                }
            }
            x if x == p::PM_CTRL.offset => {
                self.put(at, value);
                if value & 32 != 0 && self.state() == 0x14 && self.fault != Some(Fault::Idle) {
                    self.timers.wake = Some(now + self.cfg.response);
                }
            }
            x if x == ELBI + e::SYS_CTRL.offset => {
                if value & e::PME_TURN_OFF != 0
                    && self.link_up()
                    && self.fault != Some(Fault::TurnOff)
                {
                    self.timers.l2 = Some(now + self.cfg.response);
                }
            }
            _ => self.put(at, value),
        }
        sim::catch_up(self, c);
    }
}
fn fired(timer: &mut Option<Instant>, now: Instant) -> bool {
    let due = timer.is_some_and(|t| t <= now);
    if due {
        *timer = None;
    }
    due
}
impl Device for PortModel {
    fn mmio_read(&mut self, c: &mut Ctx, off: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(off, width) {
            return v;
        }
        if !self.accessible(off) {
            return width.mask();
        }
        sim::catch_up(self, c);
        if off >= ECAM && !self.local(off) {
            if self.state() == 0x12 {
                self.set_state(0x11);
            }
            return match self.route(off) {
                Some(at) => self.pci.mmio_read(c, at, width),
                None => width.mask(),
            };
        }
        self.read_dwords(c, off, width)
    }
    fn mmio_write(&mut self, c: &mut Ctx, off: usize, width: Width, value: u64) {
        if !self.presence.accepts(off, width) || !self.accessible(off) {
            return;
        }
        sim::catch_up(self, c);
        if off >= ECAM && !self.local(off) {
            if let Some(at) = self.route(off) {
                self.pci.mmio_write(c, at, width, value);
            }
            return;
        }
        let link = ECAM + 0x80;
        // The two halves have different write semantics.
        if off & !3 == link {
            let old = self.word(link);
            match (off - link, width) {
                (0, Width::W16) => {
                    self.put(link, (old & 0xffff_0000) | (value as u32 & 0xffdf));
                    if value & 32 != 0 && self.link_up() {
                        self.retrain(c.now());
                    }
                }
                (2, Width::W16) => {
                    self.put(link, old & !((value as u32 & 0xc000) << 16));
                }
                _ => self.violate("link control and status written together"),
            }
            sim::catch_up(self, c);
            return;
        }
        self.write_dwords(c, off, width, value);
    }
    fn tick(&mut self, c: &mut Ctx) -> Option<Instant> {
        let now = c.now();
        if fired(&mut self.timers.training, now) {
            self.negotiate(false);
        }
        if fired(&mut self.timers.change, now) {
            self.negotiate(true);
        }
        if fired(&mut self.timers.wake, now) {
            self.set_state(0x11);
        }
        if fired(&mut self.timers.l2, now) {
            self.set_state(0x15);
            self.put(PARF + p::PM_STTS1.offset, 3 << 7);
        }
        let t = &self.timers;
        [t.training, t.change, t.wake, t.l2, self.pci.tick(c)]
            .into_iter()
            .flatten()
            .min()
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && self.word(PARF + p::INT_STATUS.offset) & self.word(PARF + p::INT_MASK.offset) != 0
    }
}
