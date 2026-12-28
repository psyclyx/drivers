//! Register, power, queue and firmware model of the fourth-generation Iris
//! core.
//!
//! The model checks every register write, power step, host message and DMA
//! range, answers as the vendor driver expects the firmware to, and moves
//! scripted payloads. It neither runs firmware nor codes video.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::time::Duration;
use hw::{BusAddr, DmaBuffer, Instant, Kind, Reg, time::us};
use qcom_iris::{Clock, Domain, Firmware, Resources, Step, regs as r};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::{BTreeMap, VecDeque};
use vidc_hfi::gen2::Sequence;
use video::Arena;
mod protocol;
mod ring;
mod stream;
pub use stream::{Item, Sample};

/// Hardware identity and scheduling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Wrapper revision.
    pub product: u32,
    /// Fused-off engines.
    pub fuses: u32,
    /// Boot and command latency.
    pub latency: Duration,
    /// Pictures the firmware keeps as references.
    pub references: usize,
    /// Payload bytes copied per input for inspection.
    pub sample: usize,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            product: 0x4000_0000,
            fuses: 0,
            latency: us(20),
            references: 2,
            sample: 256,
        }
    }
}
/// Deliberate device faults.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Faults {
    /// The controller never reports ready.
    pub boot: bool,
    /// Boot status instead of ready.
    pub boot_error: u32,
    /// Ignore the host doorbell.
    pub stall: bool,
    /// Never agree to power collapse.
    pub collapse: bool,
    /// Publish messages without an interrupt.
    pub mute: bool,
    /// Leave out the reply to this command once.
    pub drop: Option<u32>,
    /// Refuse this command once with a session error.
    pub reject: Option<u32>,
    /// Number of low-power requests the interconnect denies.
    pub denials: u32,
    /// The interconnect never enters low power and never resets.
    pub noc: bool,
    /// Keep client buffers when a queue stops.
    pub leak: bool,
}

/// One host packet as the firmware saw it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Seen {
    /// Session number, zero for the core.
    pub session: u32,
    /// Command or property.
    pub code: u32,
    /// Host flags.
    pub flags: u32,
    /// Side of the codec.
    pub port: u32,
    /// Payload type number.
    pub tag: u32,
    /// Payload.
    pub words: Vec<u32>,
}
type Check<T> = Result<T, &'static str>;
// History kept for inspection, so long simulations stay small.
const HISTORY: usize = 4096;

/// Deterministic model of one core.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    regs: BTreeMap<usize, u32>,
    areas: Vec<Arena>,
    // Grants seen through [`Port`]. `None` until the first step.
    power: Option<Grants>,
    authenticated: bool,
    boot: Option<Instant>,
    dispatch: Option<Instant>,
    base: Option<BusAddr>,
    faults: Faults,
    denied: u32,
    initialized: bool,
    sessions: BTreeMap<u32, stream::Stream>,
    scripts: BTreeMap<u32, VecDeque<Item>>,
    seen: VecDeque<Seen>,
    samples: VecDeque<Sample>,
    messages: VecDeque<Vec<u32>>,
    message: u32,
    violation: Option<&'static str>,
    interrupts: u32,
}
#[derive(Default, Debug)]
struct Grants {
    domains: Vec<Domain>,
    clocks: Vec<Clock>,
    bandwidth: u64,
    firmware: bool,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// A core without power.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(0x000f_0000),
            cfg,
            regs: BTreeMap::from([
                (r::VERSION.offset, cfg.product),
                (r::EFUSE.offset, cfg.fuses),
                (r::INTR_MASK.offset, 0x1c),
                (r::CORE_POWER.offset, r::POWERED),
                (r::CORE_CLOCK.offset, 3),
                (r::CODEC_IDLE.offset, 0x7103),
            ]),
            areas: Vec::new(),
            power: None,
            authenticated: false,
            boot: None,
            dispatch: None,
            base: None,
            faults: Faults::default(),
            denied: 0,
            initialized: false,
            sessions: BTreeMap::new(),
            scripts: BTreeMap::new(),
            seen: VecDeque::new(),
            samples: VecDeque::new(),
            messages: VecDeque::new(),
            message: 0,
            violation: None,
            interrupts: 0,
        }
    }
    /// The fixed simulation parameters.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Make a mapping reachable for the core.
    pub fn map(&mut self, d: &impl DmaBuffer) {
        self.areas.push(Arena::of(d).expect("32-bit simulated DMA"));
    }
    /// Simulate device removal.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.boot = None;
        self.dispatch = None;
    }
    /// Replace all fault settings.
    pub fn inject(&mut self, faults: Faults) {
        self.faults = faults;
        self.denied = faults.denials;
    }
    /// Append what one input buffer of a session holds. An input without a
    /// script makes an empty picture.
    pub fn script(&mut self, session: u32, item: Item) {
        self.scripts.entry(session).or_default().push_back(item);
    }
    /// Latest host packets, oldest first.
    pub fn seen(&self) -> impl Iterator<Item = &Seen> {
        self.seen.iter()
    }
    /// Payload of the last packet with this number.
    pub fn last(&self, session: u32, code: u32) -> Option<&[u32]> {
        self.seen
            .iter()
            .rev()
            .find(|s| s.session == session && s.code == code)
            .map(|s| &s.words[..])
    }
    /// Forget the packets seen so far.
    pub fn clear(&mut self) {
        self.seen.clear();
        self.samples.clear();
    }
    /// Payloads the core read, oldest first.
    pub fn samples(&self) -> impl Iterator<Item = &Sample> {
        self.samples.iter()
    }
    /// Work buffers the firmware holds for a session.
    pub fn held(&self, session: u32) -> usize {
        self.sessions.get(&session).map_or(0, |s| s.work.len())
    }
    /// The first protocol, power or DMA error of the host.
    pub const fn violation(&self) -> Option<&'static str> {
        self.violation
    }
    /// Interrupts raised.
    pub const fn interrupts(&self) -> u32 {
        self.interrupts
    }
    /// Nothing is powered or clocked, and no bandwidth is voted for.
    pub fn unpowered(&self) -> bool {
        self.power.as_ref().is_none_or(|p| {
            p.domains.is_empty() && p.clocks.is_empty() && p.bandwidth == 0 && !p.firmware
        })
    }
    /// Current register value.
    pub fn reg(&self, reg: Reg<u32>) -> u32 {
        self.regs.get(&reg.offset).copied().unwrap_or_default()
    }
    /// Change a register behind the back of the driver.
    pub fn set(&mut self, reg: Reg<u32>, value: u32) {
        self.regs.insert(reg.offset, value);
    }
    /// Raise the watchdog with a failure text.
    pub fn watchdog(&mut self, cx: &mut Ctx, text: &[u8]) {
        if let Some(base) = self.base {
            let page = base.offset(ring::SFR);
            let n = text.len().min(4091);
            cx.write(page.offset(4), &text[..n]);
            cx.write(page.offset(4 + n as u64), &[0]);
        }
        self.raise(1 << 3);
        self.dispatch = None;
    }
    fn raise(&mut self, bits: u32) {
        self.set(r::INTR_STATUS, self.reg(r::INTR_STATUS) | bits);
        self.interrupts = self.interrupts.saturating_add(1);
    }
    fn reject(&mut self, why: &'static str) {
        self.violation.get_or_insert(why);
    }
    fn dma(&self, address: u64, len: u32) -> Check<BusAddr> {
        let reachable = self.areas.iter().any(|a| {
            u64::from(a.base()) <= address
                && address
                    .checked_add(len.into())
                    .is_some_and(|end| end <= a.segment().end())
        });
        if address == 0 || len == 0 || !reachable {
            return Err("DMA outside every mapping");
        }
        Ok(BusAddr(address))
    }
    fn rest(&mut self) {
        self.set(r::CTRL_STATUS, self.reg(r::CTRL_STATUS) | r::IDLE);
        self.set(r::CPU_STATUS, r::WFI);
    }

    /// Take one platform step. [`Port`] calls it, and so may any other
    /// provider.
    pub fn observe(&mut self, step: Step) -> Result<(), Kind> {
        if let Err(why) = self.power_step(step) {
            self.reject(why);
            return Err(Kind::Invalid);
        }
        Ok(())
    }
    fn power_step(&mut self, step: Step) -> Check<()> {
        fn toggle<T: PartialEq>(set: &mut Vec<T>, item: T, on: bool) -> Check<()> {
            let held = set.contains(&item);
            match (held, on) {
                (false, true) => set.push(item),
                (true, false) => set.retain(|v| *v != item),
                // A release may be repeated after a failure.
                (false, false) => {}
                (true, true) => return Err("grant taken twice"),
            }
            Ok(())
        }
        let authenticated = self.authenticated;
        let grants = self.power.get_or_insert_default();
        match step {
            Step::Bandwidth(v) => grants.bandwidth = v,
            Step::Domain(d, on) => {
                if on && grants.bandwidth == 0 {
                    return Err("power without a bandwidth vote");
                }
                if on && d != Domain::Controller && !grants.domains.contains(&Domain::Controller) {
                    return Err("codec domain before the controller");
                }
                if !on && d == Domain::Controller && grants.domains.len() > 1 {
                    return Err("controller domain removed first");
                }
                toggle(&mut grants.domains, d, on)?;
            }
            Step::Clock(c, on) => {
                let domain = match c {
                    Clock::ControllerBus | Clock::ControllerFree | Clock::Controller => {
                        Domain::Controller
                    }
                    Clock::Pipe(n) => Domain::Pipe(n),
                    Clock::Apv => Domain::Apv,
                    _ => Domain::Codec,
                };
                if on && !grants.domains.contains(&domain) {
                    return Err("clock without its domain");
                }
                toggle(&mut grants.clocks, c, on)?;
            }
            Step::FirmwareControl(on) => {
                if on && !authenticated {
                    return Err("control given to missing firmware");
                }
                grants.firmware = on;
            }
            Step::Processor(Firmware::Boot) => {
                if authenticated || !grants.clocks.contains(&Clock::Controller) {
                    return Err("firmware loaded twice or without clock");
                }
                self.authenticated = true;
            }
            Step::Processor(Firmware::Shutdown) => {
                grants.firmware = false;
                self.halt();
            }
            Step::Processor(_) if !authenticated => return Err("no firmware loaded"),
            Step::Processor(Firmware::Suspend) => {
                if self.reg(r::CTRL_STATUS) & r::PC_READY == 0 {
                    return Err("suspended without consent");
                }
                self.set(r::CTRL_STATUS, 0);
            }
            Step::Processor(Firmware::Resume) | Step::Rate(_) | Step::Reset(..) => {}
            Step::Cache(on) => {
                if on && !authenticated {
                    return Err("cache without firmware");
                }
            }
        }
        Ok(())
    }
    /// The secure world halted the processor, so all DMA ended.
    pub fn halt(&mut self) {
        self.authenticated = false;
        self.boot = None;
        self.dispatch = None;
        self.base = None;
        self.initialized = false;
        self.sessions.clear();
        self.messages.clear();
        self.set(r::INTR_STATUS, 0);
        self.set(r::CPU_STATUS, 0);
        self.set(r::CTRL_STATUS, 0);
    }
    // Registers answer only with power. The gating word is always on.
    fn reachable(&mut self, offset: usize) {
        let powered = self.power.as_ref().is_none_or(|p| {
            offset == r::NOC_ARCG.offset
                || (p.domains.contains(&Domain::Controller)
                    && p.clocks.contains(&Clock::Controller))
        });
        if !powered {
            self.reject("register access without power");
        }
    }
    fn start(&mut self, cx: &Ctx) -> Check<()> {
        if self.power.is_some() && !self.authenticated {
            return Err("handshake without firmware");
        }
        self.boot = Some(cx.now().saturating_add(self.cfg.latency));
        self.dispatch = None;
        self.set(r::CTRL_STATUS, 0);
        self.set(r::CPU_STATUS, 0);
        self.set(r::INTR_STATUS, 0);
        Ok(())
    }
    fn booted(&mut self, cx: &Ctx) -> Check<()> {
        if self.faults.boot {
            return Ok(());
        }
        if self.faults.boot_error != 0 {
            self.set(r::CTRL_STATUS, self.faults.boot_error);
            return Ok(());
        }
        let (base, fresh) = self.directory(cx)?;
        if fresh {
            self.initialized = false;
            self.sessions.clear();
            self.messages.clear();
        } else if self.base != Some(base) || !self.initialized {
            return Err("queues changed over a resume");
        }
        self.base = Some(base);
        self.set(r::CTRL_STATUS, r::READY);
        self.rest();
        Ok(())
    }
    fn doorbell(&mut self, cx: &Ctx) {
        if self.faults.stall || self.dispatch.is_some() {
            return;
        }
        self.dispatch = Some(cx.now().saturating_add(self.cfg.latency));
        self.set(r::CTRL_STATUS, r::READY);
        self.set(r::CPU_STATUS, 0);
    }
    /// Let the firmware run now, for instance after a script was added.
    pub fn kick(&mut self, cx: &Ctx) {
        self.doorbell(cx);
    }
    /// Report a stream from outside the script, or a wrong one.
    pub fn announce(&mut self, cx: &mut Ctx, session: u32, sequence: Sequence) {
        if let Some(message) = self.change(session, sequence) {
            self.messages.push_back(message);
        }
        self.publish(cx);
    }
    fn low_power(&mut self, control: Reg<u32>, status: Reg<u32>, value: u32) {
        self.set(control, value);
        let answer = if value & 1 == 0 {
            0
        } else if self.faults.noc {
            // Denied for good, neither accepted nor idle.
            2
        } else if self.denied > 0 {
            self.denied -= 1;
            2
        } else {
            1
        };
        self.set(status, answer);
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.reachable(off);
        self.regs.get(&off).copied().unwrap_or_default()
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        self.reachable(off);
        let at = |reg: Reg<u32>| reg.offset == off;
        if at(r::CTRL_INIT) && v == 1 {
            if let Err(why) = self.start(cx) {
                self.reject(why);
            }
        } else if at(r::SOFT_INT) && v == 1 {
            if self.reg(r::SOFT_EN) != 1 {
                self.reject("doorbell before its enable");
            }
            self.doorbell(cx);
        } else if at(r::SOFT_CLR) && v == 1 {
            self.set(r::INTR_STATUS, 0);
        } else if at(r::NOC_RESET_REQ) {
            self.regs.insert(off, v);
            if !self.faults.noc {
                self.set(r::NOC_RESET_ACK, v);
            }
        } else if at(r::CODEC_NOC_LPI) {
            self.low_power(r::CODEC_NOC_LPI, r::CODEC_NOC_LPI_STATUS, v);
        } else if at(r::CPU_NOC_LPI) {
            self.low_power(r::CPU_NOC_LPI, r::CPU_NOC_LPI_STATUS, v);
        } else if at(r::CTL_NOC_LPI) {
            self.low_power(r::CTL_NOC_LPI, r::CTL_NOC_LPI_STATUS, v);
        } else if [
            r::NOC_RESET_SYNC,
            r::QTBL_INFO,
            r::QTBL_ADDR,
            r::SFR_ADDR,
            r::MMAP_ADDR,
            r::UC_REGION_ADDR,
            r::UC_REGION_SIZE,
            r::SOFT_EN,
            r::BRIDGE_RESET,
            r::X2RPMH,
            r::APV_BRIDGE_RESET,
            r::INTR_MASK,
            r::BRIDGE_LPI,
            r::SPARE_0,
            r::CORE_CLOCK,
            r::NOC_ARCG,
        ]
        .into_iter()
        .any(at)
            || r::CANOE_PRESETS.iter().any(|(o, _)| *o as usize == off)
        {
            self.regs.insert(off, v);
        } else {
            self.reject("unexpected register write");
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if let Some(value) = self.presence.guard(off, w) {
            return value;
        }
        self.read_dwords(cx, off, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if self.presence.accepts(off, w) {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        if self.boot.is_some_and(|at| at <= cx.now()) {
            self.boot = None;
            if let Err(why) = self.booted(cx) {
                self.set(r::CTRL_STATUS, 4);
                self.reject(why);
            }
        }
        if self.dispatch.is_some_and(|at| at <= cx.now()) {
            self.dispatch = None;
            match self.process(cx) {
                Ok(()) => self.rest(),
                Err(why) => {
                    self.reject(why);
                    self.watchdog(cx, why.as_bytes());
                }
            }
        }
        [self.boot, self.dispatch].into_iter().flatten().min()
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.reg(r::INTR_STATUS) & !self.reg(r::INTR_MASK) & 0xc != 0
    }
}

/// Power provider that records the steps. A failure strikes after the step
/// took effect.
#[derive(Debug, Default)]
pub struct Power {
    /// Steps in order.
    pub calls: Vec<Step>,
    /// Fail once on this step.
    pub failure: Option<(Step, Kind)>,
    /// Never finish this step.
    pub stall: Option<Step>,
}
impl Resources for Power {
    async fn change(&mut self, step: Step) -> Result<(), Kind> {
        self.calls.push(step);
        if self.stall == Some(step) {
            core::future::pending::<()>().await;
        }
        match self.failure {
            Some((s, e)) if s == step => {
                self.failure = None;
                Err(e)
            }
            _ => Ok(()),
        }
    }
}
/// Provider that also applies each step to the model, which then refuses
/// register access without power.
pub struct Port<'a> {
    /// The powered simulation.
    pub sim: &'a sim::Sim<Model>,
    /// Record of the steps.
    pub power: &'a mut Power,
}
impl Resources for Port<'_> {
    async fn change(&mut self, step: Step) -> Result<(), Kind> {
        let result = self.power.change(step).await;
        self.sim.with_device(|m, _| m.observe(step))?;
        result
    }
}
