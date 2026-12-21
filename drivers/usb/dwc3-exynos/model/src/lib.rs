//! Exynos9 USB provider model. The complete DWC3 and xHCI models share
//! the aperture, with clock gating and wrapper-specific fault injection.
#![forbid(unsafe_code)]
use dwc3_exynos::{Request, Resource as R, Role, regs as r};
use dwc3_model::Dwc3Model;
use hw::Instant;
use sim::{Ctx, Device, Sim, Width};

/// Synthetic IP parameters.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// Core identity, topology and timing.
    pub core: dwc3_model::ModelConfig,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            core: dwc3_model::ModelConfig {
                snpsid: 0x3331_0000,
                ver_number: 0x3139_302a,
                ..dwc3_model::ModelConfig::default()
            },
        }
    }
}
/// Single operation faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Reject the next matching transition.
    Refuse(R, bool),
    /// Ignore one write at this offset.
    DropWrite(usize),
}

/// Executable controller cluster and its power providers.
pub struct ExynosModel {
    cfg: ModelConfig,
    core: Dwc3Model,
    held: Vec<R>,
    requests: Vec<Request>,
    errors: Vec<&'static str>,
    refuse: Option<(R, bool)>,
    drop_write: Option<usize>,
}
impl ExynosModel {
    /// Construct an unpowered controller.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            core: Dwc3Model::new(cfg.core.clone()),
            cfg,
            held: vec![],
            requests: vec![],
            errors: vec![],
            refuse: None,
            drop_write: None,
        }
    }
    /// Model configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Observe shared registers, bus traffic and core activity.
    #[must_use]
    pub const fn core(&self) -> &Dwc3Model {
        &self.core
    }
    /// Inject child faults and events.
    pub const fn core_mut(&mut self) -> &mut Dwc3Model {
        &mut self.core
    }
    /// Inject a wrapper fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Refuse(r, on) => self.refuse = Some((r, on)),
            Fault::DropWrite(offset) => self.drop_write = Some(offset),
        }
    }
    /// Remove the shared device. The wrapper has no independent bus.
    /// DWC3's `sim::Presence` gates this aperture and forwards removal
    /// to xHCI. Provider releases are still available for teardown.
    pub fn vanish(&mut self) {
        self.core.vanish();
    }
    /// External provider votes.
    #[must_use]
    pub fn held(&self) -> &[R] {
        &self.held
    }
    /// Successful transitions.
    #[must_use]
    pub fn requests(&self) -> &[Request] {
        &self.requests
    }
    /// Hardware access and sequencing violations.
    #[must_use]
    pub fn violations(&self) -> &[&'static str] {
        &self.errors
    }

    fn powered(&self) -> bool {
        [R::Domain, R::Active, R::Clocks, R::Access]
            .iter()
            .all(|r| self.held.contains(r))
    }
    fn susphy(&self) -> (bool, bool) {
        (
            self.core.reg(r::GUSB2PHYCFG.offset) & (1 << 6) != 0,
            self.core.reg(r::GUSB3PIPECTL.offset) & (1 << 17) != 0,
        )
    }
    fn check(&mut self, req: Request) {
        let has = |r| self.held.contains(&r);
        let ok = match (req.resource, req.enable) {
            (R::Active, true) => has(R::Domain),
            (R::Clocks, true) => has(R::Active),
            (R::Access, true) => has(R::Clocks),
            (R::Phy, true) => self.powered(),
            (R::Pipe, _) => {
                self.powered() && has(R::Phy) && (!has(R::Core) || self.susphy() == (false, false))
            }
            (R::Display, true) => has(R::Pipe) && req.route.display.is_some(),
            (R::Core, true) => {
                has(R::Phy) && has(R::Performance) && has(R::Awake) && self.powered()
            }
            (R::Port, true) => has(R::Core) && self.powered(),
            (R::Transport, true) => {
                let host = req.route.usb.is_some_and(|u| u.role == Role::Host);
                let mode = self.core.reg(r::GCTL.offset) >> 12 & 3;
                let auto = self.core.reg(r::GUCTL.offset) & (1 << 14) != 0;
                let incr = self.core.reg(r::GSBUSCFG0.offset) & 1 != 0;
                has(R::Port)
                    && auto
                    && incr != host
                    && if host {
                        mode == 1
                            && self.susphy() == (true, true)
                            && req.host.is_some_and(|h| h.dma_bits == 36)
                    } else {
                        mode == 2 && req.host.is_none()
                    }
            }
            (R::PortOff, true) => has(R::Transport) && req.host.is_some(),
            (R::TransportSleep, true) => has(R::Transport),
            (R::CoreSleep, true) => has(R::TransportSleep),
            (R::Assist, true) => has(R::CoreSleep),
            (R::WakeIrq, true) => has(R::Assist),
            (R::IdleBus, true) => has(R::CoreSleep) && req.route.display.is_none(),
            (R::Clocks, false) => !has(R::Core) || has(R::IdleBus),
            (R::Active, false) => !has(R::Clocks),
            (R::Domain, false) => self.held.len() == 1,
            (R::Phy, false) => !has(R::Core) && !has(R::Pipe) && !has(R::Display),
            (R::Core, false) => !has(R::Port),
            (R::Port, false) => !has(R::Transport),
            (R::Transport, false) => {
                !has(R::TransportSleep) && (req.host.is_none() || self.susphy() == (false, false))
            }
            (R::TransportSleep, false) => !has(R::CoreSleep) && self.powered(),
            (R::Assist, false) => !has(R::WakeIrq) && self.powered(),
            _ => true,
        };
        if !ok {
            self.errors.push("provider order or controller programming");
        }
    }
    /// Service one synchronous provider operation. Useful in an async
    /// callback that also drives concrete children.
    pub fn resource(&mut self, req: Request) -> bool {
        let r = req.resource;
        if self.refuse == Some((r, req.enable)) {
            self.refuse = None;
            return false;
        }
        if self.held.contains(&r) == req.enable {
            self.errors.push("duplicate provider vote");
            return false;
        }
        if !req.abort {
            self.check(req);
        }
        if req.enable {
            self.held.push(r);
        } else {
            self.held.retain(|&x| x != r);
        }
        self.requests.push(req);
        true
    }
}
impl Device for ExynosModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if !self.powered() {
            self.errors.push("read while unpowered");
            return width.mask();
        }
        self.core.mmio_read(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.powered() {
            self.errors.push("write while unpowered");
            return;
        }
        if self.drop_write == Some(offset) {
            self.drop_write = None;
            return;
        }
        self.core.mmio_write(cx, offset, width, value);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if self.powered() {
            self.core.tick(cx)
        } else {
            None
        }
    }
    fn irq_asserted(&self) -> bool {
        self.powered() && self.core.irq_asserted()
    }
}

/// An always-ready provider, subject to injected faults.
pub fn resources(s: &Sim<ExynosModel>) -> impl AsyncFnMut(Request) -> bool {
    async move |req| s.with_device(|m, _| m.resource(req))
}
