//! MSM USB wrapper with provider ordering, gated register access and
//! timed link transitions. [`MsmModel::with_core`] additionally embeds
//! the executable Synopsys device and host model in the same aperture.
#![forbid(unsafe_code)]
use core::time::Duration;
use dwc3_model::Dwc3Model;
use dwc3_msm::{Request, Resource as R, Role, gsi::Layout, regs as r};
use hw::{
    Instant,
    time::{ms, us},
};
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Synthetic hardware timings.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Minimum core reset assertion.
    pub reset: Duration,
    /// Minimum DBM reset assertion.
    pub dbm_reset: Duration,
    /// Minimum PIPE mux hold time before and after selection.
    pub mux: Duration,
    /// Delay from SUSPHY to UTMI L2.
    pub l2: Duration,
    /// A port already in L2 raises no new event when its suspend bits are
    /// written again.
    pub l2_once: bool,
    /// Delay from SUSPHY to PIPE P3.
    pub p3: Duration,
    /// Optional GSI register layout.
    pub gsi: Option<Layout>,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            reset: ms(1),
            dbm_reset: ms(1),
            mux: us(2),
            l2: us(11),
            l2_once: false,
            p3: us(17),
            gsi: None,
        }
    }
}

/// Hardware fault injection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Reject this vote once.
    Refuse(R, bool),
    /// Lose one write to this offset.
    DropWrite(usize),
    /// Hold the UTMI transition.
    StuckL2,
    /// Hold the PIPE transition.
    StuckP3,
    /// Drive the external write-pending indication.
    GsiBusy(bool),
}

/// Single port, optional full DWC3. No register access with the
/// interface or core clock off.
pub struct MsmModel {
    cfg: ModelConfig,
    core: Option<Box<Dwc3Model>>,
    presence: Presence,
    regs: BTreeMap<usize, u32>,
    held: Vec<R>,
    history: Vec<Request>,
    errors: Vec<&'static str>,
    reset: Option<Instant>,
    dbm_reset: Option<Instant>,
    mux: Option<Instant>,
    p3: Option<Instant>,
    l2: Option<Instant>,
    refuse: Option<(R, bool)>,
    drop_write: Option<usize>,
    faults: Vec<Fault>,
}
impl MsmModel {
    /// Lightweight register and resource model.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            core: None,
            presence: Presence::new(r::SIZE),
            regs: BTreeMap::new(),
            held: vec![],
            history: vec![],
            errors: vec![],
            reset: None,
            dbm_reset: None,
            mux: None,
            p3: None,
            l2: None,
            refuse: None,
            drop_write: None,
            faults: vec![],
        }
    }
    /// Emulate core discovery, endpoint commands and host handoff too.
    #[must_use]
    pub fn with_core(cfg: ModelConfig, core: dwc3_model::ModelConfig) -> Self {
        Self {
            core: Some(Box::new(Dwc3Model::new(core))),
            ..Self::new(cfg)
        }
    }
    /// Model parameters.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Embedded core if requested.
    #[must_use]
    pub fn core(&self) -> Option<&Dwc3Model> {
        self.core.as_deref()
    }
    /// Inject bus activity through the embedded core.
    pub fn core_mut(&mut self) -> Option<&mut Dwc3Model> {
        self.core.as_deref_mut()
    }
    /// Surprise removal.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        if let Some(core) = self.core.as_mut() {
            core.vanish();
        }
    }
    /// Persistent faults and single-operation provider failures.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Refuse(r, on) => self.refuse = Some((r, on)),
            Fault::DropWrite(off) => self.drop_write = Some(off),
            Fault::GsiBusy(value) => {
                if let Some(l) = self.cfg.gsi {
                    self.regs
                        .insert(r::QSCRATCH + usize::from(l.status), u32::from(value) << 15);
                }
            }
            _ => self.faults.push(fault),
        }
    }

    /// Remove persistent UTMI/PIPE failures.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }
    /// Current external votes.
    #[must_use]
    pub fn held(&self) -> &[R] {
        &self.held
    }
    /// Completed requests in order.
    #[must_use]
    pub fn requests(&self) -> &[Request] {
        &self.history
    }
    /// Timing, access and power order violations.
    #[must_use]
    pub fn violations(&self) -> &[&'static str] {
        &self.errors
    }
    /// Last wrapper register value, independent of clock gating.
    #[must_use]
    pub fn reg(&self, offset: usize) -> u32 {
        *self.regs.get(&offset).unwrap_or(&0)
    }

    /// Inject one or both P3 edges, a wake, or unrelated W1C status.
    pub fn event(&mut self, bits: u32, u3: bool) {
        *self.regs.entry(r::PWR_EVNT_IRQ_STAT.offset).or_default() |= bits;
        for off in [r::GDBGLTSSM.offset, r::LINK_GDBGLTSSM.offset] {
            self.regs.insert(off, if u3 { 3 << 22 } else { 0 });
        }
    }
    /// Post bytes to an interrupt-masked, one-based GSI slot.
    pub fn post(&mut self, interrupt: u8, bytes: u16) {
        assert!((1..=31).contains(&interrupt));
        let i = usize::from(interrupt - 1);
        let count = r::GEVNTCOUNT.at(i, 16).offset;
        let total = self.reg(count) + u32::from(bytes);
        if total > self.reg(r::GEVNTSIZ.at(i, 16).offset) & 0xffff {
            self.errors.push("GSI event overflow");
        }
        self.regs.insert(count, total);
    }

    fn clocked(&self) -> bool {
        self.held.contains(&R::Iface)
            && self.held.contains(&R::CoreClock)
            && !self.held.contains(&R::CoreReset)
    }

    /// Apply a provider operation. Combined tests may service additional
    /// child controllers in the same request callback.
    pub fn resource(&mut self, now: Instant, req: Request) -> bool {
        let r = req.resource;
        let on = req.enable;
        if self.refuse == Some((r, on)) {
            self.refuse = None;
            return false;
        }
        if self.held.contains(&r) == on {
            self.errors.push("duplicate vote");
            return false;
        }
        if on {
            let required: &[R] = match r {
                R::Bandwidth => &[],
                R::Xo => &[R::Bandwidth],
                R::Gdsc => &[R::Xo],
                R::CoreReset | R::Sleep => &[R::Gdsc],
                R::Iface => &[R::Sleep, R::Xo],
                R::Noc => &[R::Iface],
                R::CoreClock => &[R::Noc, R::Iface],
                R::Utmi => &[R::CoreClock],
                R::BusAggr => &[R::Utmi],
                R::HsPhy | R::SsPhy => &[R::BusAggr],
                R::Dwc3 if req.session.route.super_speed() => &[R::HsPhy, R::SsPhy],
                R::Dwc3 => &[R::HsPhy],
                R::Port if req.session.role == Role::Host => &[R::Dwc3, R::Vbus],
                R::Redriver | R::Vbus | R::Port => &[R::Dwc3],
                R::Transport => &[R::Port],
                R::PowerIrq | R::CoreIrq | R::Latency | R::Quiesced => &[R::Transport],
                R::HsSleep => &[R::Quiesced, R::HsPhy],
                R::SsSleep => &[R::Quiesced, R::SsPhy],
                R::WakeRouting => &[R::HsSleep],
            };
            if required.iter().any(|r| !self.held.contains(r)) {
                self.errors.push("missing prerequisite");
            }
            match r {
                R::CoreReset => {
                    self.reset = Some(now);
                    self.regs.clear();
                    self.p3 = None;
                    self.l2 = None;
                    self.dbm_reset = None;
                    self.mux = None;
                    if let Some(core) = self.core.as_mut() {
                        **core = Dwc3Model::new(core.config().clone());
                    }
                }
                R::WakeRouting if self.clocked() => self.errors.push("wake before clock gating"),
                R::CoreIrq | R::Transport if !self.clocked() => {
                    self.errors.push("child without clocks");
                }
                _ => {}
            }
            self.held.push(r);
        } else {
            if r == R::CoreReset
                && self
                    .reset
                    .take()
                    .is_none_or(|start| now.since(start) < self.cfg.reset)
            {
                self.errors.push("short core reset");
            }
            if r == R::CoreClock && self.dbm_reset.is_some() && self.presence.is_present() {
                self.errors.push("clock gated with DBM in reset");
            }
            if r == R::Iface && self.held.contains(&R::CoreIrq) {
                self.errors.push("unmasked core IRQ");
            }
            if r == R::Transport && self.presence.is_present() && !self.clocked() {
                self.errors.push("transport release with gated clock");
            }
            self.held.retain(|&i| i != r);
        }
        self.history.push(req);
        true
    }

    fn settle(&mut self, now: Instant) {
        if self.p3.is_some_and(|at| now >= at) && !self.faults.contains(&Fault::StuckP3) {
            self.p3 = None;
            self.event(4, true);
        }
        if self.l2.is_some_and(|at| now >= at) && !self.faults.contains(&Fault::StuckL2) {
            self.l2 = None;
            self.regs.insert(r::USB_STS.offset, 0);
            *self.regs.entry(r::PWR_EVNT_IRQ_STAT.offset).or_default() |= 16;
        }
    }

    fn mux_check(&mut self, now: Instant, old: u32, next: u32) {
        if (old ^ next) & 0x100 != 0 && next & 0x100 != 0 {
            self.mux = Some(now);
        }
        if (old ^ next) & 9 != 0 {
            if old & 0x100 == 0 || self.mux.is_none_or(|t| now.since(t) < self.cfg.mux) {
                self.errors.push("early PIPE mux change");
            }
            self.mux = Some(now);
        }
        if (old ^ next) & 0x100 != 0
            && next & 0x100 == 0
            && self.mux.take().is_none_or(|t| now.since(t) < self.cfg.mux)
        {
            self.errors.push("early PIPE ungate");
        }
    }
}

fn core_register(offset: usize) -> bool {
    offset < 0xf_8000
        && !(0xc410..0xc600).contains(&offset)
        && offset != r::GDBGLTSSM.offset
        && offset != r::LINK_GDBGLTSSM.offset
}

impl DwordRegs for MsmModel {
    fn read_dword(&mut self, _: &mut Ctx, offset: usize) -> u32 {
        self.reg(offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        let now = cx.now();
        let old = self.reg(offset);
        let mut next = value;
        if offset == r::PWR_EVNT_IRQ_STAT.offset {
            next = old & !value;
        } else if offset == r::GENERAL_CFG.offset {
            self.mux_check(now, old, value);
        } else if offset == r::GUSB2PHYCFG.offset {
            if value & 0x140 != 0x140 {
                self.l2 = None;
                self.regs.insert(r::USB_STS.offset, r::UTMI_SUSPEND_N);
            } else if !self.cfg.l2_once || old & 0x140 != 0x140 {
                self.l2 = Some(now + self.cfg.l2);
            }
        } else if offset == r::GUSB3PIPECTL.offset {
            if value & (1 << 17) == 0 {
                self.p3 = None;
            } else if old & (1 << 17) == 0 {
                self.p3 = Some(now + self.cfg.p3);
            }
        } else if offset == r::SOFT_RESET.offset {
            if value >> 31 == 1 {
                self.dbm_reset = Some(now);
            } else if old >> 31 == 1
                && self
                    .dbm_reset
                    .take()
                    .is_none_or(|start| now.since(start) < self.cfg.dbm_reset)
            {
                self.errors.push("short DBM reset");
            }
        } else if (0xc410..0xc600).contains(&offset) && offset & 15 == 12 {
            next = old.saturating_sub(value & 0xfffc);
        }
        self.regs.insert(offset, next);
    }
}

impl Device for MsmModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        if !self.clocked() {
            self.errors.push("read with clocks off");
            return width.mask();
        }
        self.settle(cx.now());
        if core_register(offset)
            && let Some(core) = self.core.as_mut()
        {
            return core.mmio_read(cx, offset, width);
        }
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        if !self.clocked() {
            self.errors.push("write with clocks off");
            return;
        }
        if self.drop_write == Some(offset) {
            self.drop_write = None;
            return;
        }
        self.settle(cx.now());
        if core_register(offset)
            && let Some(core) = self.core.as_mut()
        {
            core.mmio_write(cx, offset, width, value);
        }
        self.write_dwords(cx, offset, width, value);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() || !self.clocked() {
            return None;
        }
        self.settle(cx.now());
        let core = self.core.as_mut().and_then(|m| m.tick(cx));
        [core, self.p3, self.l2]
            .into_iter()
            .flatten()
            .filter(|&t| t > cx.now())
            .min()
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (self.held.contains(&R::PowerIrq)
                && self.reg(r::PWR_EVNT_IRQ_MASK.offset) & self.reg(r::PWR_EVNT_IRQ_STAT.offset)
                    != 0
                || self.held.contains(&R::CoreIrq)
                    && self.core.as_ref().is_some_and(|core| core.irq_asserted()))
    }
}

/// Bounded mock provider sharing the simulator's clock.
pub fn resources(sim: &Sim<MsmModel>) -> impl AsyncFnMut(Request) -> bool {
    async move |req| sim.with_device(|m, cx| m.resource(cx.now(), req))
}
