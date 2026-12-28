//! Register, power, queue and firmware model of the vision engine.
//!
//! The model checks every register write, power step, host packet and DMA
//! range, and answers as the vendor driver expects the firmware to. It runs
//! no vision function. A frame of the model copies its first input into
//! every output and adds one to each byte. [`payload`] describes how a frame
//! tells it where the buffers are, since the real layouts are not public.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::time::Duration;
use hw::{BusAddr, DmaBuffer, Instant, Kind, Reg, time::us};
use qcom_eva::{Clock, Domain, Firmware, Resources, Step, regs as r};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::{BTreeMap, VecDeque};
use video::Arena;
mod protocol;
mod ring;
use protocol::{Frame, Session};

/// Payload words in front of the buffer descriptions in the frames of the
/// model: position of the first description, their number, and a bit for
/// each one the engine writes.
pub fn payload(outputs: &[bool]) -> Vec<u32> {
    let mask = outputs
        .iter()
        .enumerate()
        .fold(0, |m, (i, w)| m | u32::from(*w) << (i % 32));
    let mut words = vec![PREFIX as u32, outputs.len() as u32, mask, 0x5555_aaaa];
    words.resize(PREFIX + 12 * outputs.len(), 0xdead_beef);
    words
}
/// Position of the first description in a [`payload`].
pub const PREFIX: usize = 4;

/// Hardware identity and scheduling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Interface version of the firmware.
    pub interface: u32,
    /// Boot and command latency.
    pub latency: Duration,
    /// Time for one frame.
    pub frame: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            interface: 0x0302_0100,
            latency: us(20),
            frame: us(100),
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
    /// Refuse this command once with this error.
    pub reject: Option<(u32, u32)>,
    /// Number of low-power requests the interconnect denies.
    pub denials: u32,
    /// The interconnect never enters low power and never resets, and the
    /// engines never idle.
    pub noc: bool,
    /// The engine power switch stays off.
    pub dark: bool,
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
    sessions: BTreeMap<u32, Session>,
    frames: VecDeque<Frame>,
    seen: VecDeque<Vec<u32>>,
    messages: VecDeque<Vec<u32>>,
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
            presence: Presence::new(0x0010_0000),
            cfg,
            regs: BTreeMap::from([
                (r::VERSION.offset, cfg.interface),
                (r::INTR_MASK.offset, 0x6c),
                (r::CORE_IDLE.offset, r::CORE_IDLE_ALL),
                (r::CTL_GDSCR.offset, r::SWITCH_ON),
                (r::CORE_GDSCR.offset, r::SWITCH_ON),
                (r::QOSGEN_A.offset, 5),
                (r::QOSGEN_B.offset, 5),
                (r::QOSGEN_C.offset, 5),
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
            frames: VecDeque::new(),
            seen: VecDeque::new(),
            messages: VecDeque::new(),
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
        self.frames.clear();
    }
    /// Replace all fault settings.
    pub fn inject(&mut self, faults: Faults) {
        self.faults = faults;
        self.denied = faults.denials;
        if faults.noc {
            self.set(r::CORE_IDLE, 0);
        }
    }
    /// Latest host packets, oldest first.
    pub fn seen(&self) -> impl Iterator<Item = &[u32]> {
        self.seen.iter().map(Vec::as_slice)
    }
    /// The last packet of this type.
    pub fn last(&self, code: u32) -> Option<&[u32]> {
        self.seen
            .iter()
            .rev()
            .find(|s| s[1] == code)
            .map(Vec::as_slice)
    }
    /// Sessions the firmware knows.
    pub fn sessions(&self) -> usize {
        self.sessions.len()
    }
    /// Frames not finished yet.
    pub fn queued(&self) -> usize {
        self.frames.len()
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
        self.frames.clear();
    }
    /// Raise interrupt sources.
    pub fn raise(&mut self, bits: u32) {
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
        if self.frames.is_empty() {
            self.set(r::CTRL_STATUS, self.reg(r::CTRL_STATUS) | r::IDLE);
            self.set(r::CPU_STATUS, r::WFI);
        }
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
        let dark = self.faults.dark;
        let grants = self.power.get_or_insert_default();
        match step {
            Step::Bandwidth(v) => grants.bandwidth = v,
            Step::Domain(d, on) => {
                if on && grants.bandwidth == 0 {
                    return Err("power without a bandwidth vote");
                }
                if on && d == Domain::Core && !grants.domains.contains(&Domain::Controller) {
                    return Err("engine domain before the controller");
                }
                if !on && d == Domain::Controller && grants.domains.len() > 1 {
                    return Err("controller domain removed first");
                }
                toggle(&mut grants.domains, d, on)?;
                if d == Domain::Core {
                    self.set(r::CORE_GDSCR, if on && !dark { r::SWITCH_ON } else { 0 });
                } else {
                    self.set(r::CTL_GDSCR, if on { r::SWITCH_ON } else { 0 });
                }
            }
            Step::Clock(c, on) => {
                let domain = match c {
                    Clock::Source | Clock::Core | Clock::CoreFree => Domain::Core,
                    _ => Domain::Controller,
                };
                if on && !grants.domains.contains(&domain) {
                    return Err("clock without its domain");
                }
                toggle(&mut grants.clocks, c, on)?;
                let branch = if on { 0 } else { r::BRANCH_OFF };
                match c {
                    Clock::Core => self.set(r::CORE_CBCR, branch),
                    Clock::Controller => self.set(r::CTL_CBCR, branch),
                    _ => {}
                }
            }
            Step::FirmwareControl(on) => {
                if on && !authenticated {
                    return Err("control given to missing firmware");
                }
                grants.firmware = on;
                // Nobody votes for the domain, so the hardware turns it off.
                if on {
                    self.set(r::CORE_GDSCR, r::SWITCH_AUTO);
                }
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
            Step::Processor(Firmware::Resume) | Step::Rate(_) => {}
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
        self.frames.clear();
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
    /// Let the firmware look at its queue now.
    pub fn kick(&mut self, cx: &Ctx) {
        self.doorbell(cx);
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
            // Only the message source has an acknowledge.
            self.set(r::INTR_STATUS, self.reg(r::INTR_STATUS) & !4);
        } else if at(r::NOC_RESET_REQ) {
            // The upper half selects the bits to change.
            if !self.faults.noc {
                let ack = self.reg(r::NOC_RESET_ACK);
                self.set(r::NOC_RESET_ACK, ack & !(v >> 16) | v & v >> 16);
            }
        } else if at(r::CORE_NOC_LPI) {
            self.low_power(r::CORE_NOC_LPI, r::CORE_NOC_LPI_STATUS, v);
        } else if at(r::CPU_NOC_LPI) {
            self.low_power(r::CPU_NOC_LPI, r::CPU_NOC_LPI_STATUS, v);
        } else if at(r::CTL_NOC_LPI) {
            self.low_power(r::CTL_NOC_LPI, r::CTL_NOC_LPI_STATUS, v);
        } else if [
            r::QOSGEN_A,
            r::QOSGEN_B,
            r::QOSGEN_C,
            r::NIU_DEC_0,
            r::NIU_ENC_0,
            r::NIU_DEC_1,
            r::NIU_ENC_1,
            r::CORE_FAULT_ENABLE,
            r::CORE_ERR_CTL,
            r::CORE_ERR_CLEAR,
            r::RCG_HYSTERESIS,
            r::RCG_WAKEUP,
            r::RCG_FORCE,
            r::RCG_ENABLE,
            r::NOC_RESET_SYNC,
            r::DSP_QTBL_ADDR,
            r::DSP_UC_ADDR,
            r::DSP_UC_SIZE,
            r::QTBL_INFO,
            r::QTBL_ADDR,
            r::SFR_ADDR,
            r::MMAP_ADDR,
            r::UC_REGION_ADDR,
            r::UC_REGION_SIZE,
            r::SOC_VERSION,
            r::SOFT_EN,
            r::BRIDGE_RESET,
            r::X2RPMH,
            r::INTR_MASK,
            r::BRIDGE_LPI,
            r::SPARE_0,
            r::CORE_CLOCK,
            r::CPU_ERR_CTL,
            r::CPU_ERR_CLEAR,
            r::CPU_FAULT_ENABLE,
            r::NOC_ARCG,
            r::CC_SPARE_1,
        ]
        .into_iter()
        .any(at)
            || r::CANOE_QOS.iter().any(|(o, _)| *o as usize == off)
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
            if let Err(why) = self.process(cx) {
                self.reject(why);
                self.watchdog(cx, why.as_bytes());
            }
            self.rest();
        }
        while self.frames.front().is_some_and(|f| f.due <= cx.now()) {
            if let Some(frame) = self.frames.pop_front() {
                self.finish(cx, &frame, 0);
                self.publish(cx);
                self.rest();
            }
        }
        let frame = self.frames.front().map(|f| f.due);
        [self.boot, self.dispatch, frame]
            .into_iter()
            .flatten()
            .min()
    }
    fn irq_asserted(&self) -> bool {
        let status = self.reg(r::INTR_STATUS);
        // The watchdog has a line of its own.
        self.presence.is_present()
            && (status & 8 != 0 || status & !self.reg(r::INTR_MASK) & 0x64 != 0)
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
