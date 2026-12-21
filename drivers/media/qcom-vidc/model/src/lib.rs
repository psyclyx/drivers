//! Register, queue and firmware protocol model for Venus AR50 Lite.
//!
//! This model reads the hardware descriptors, verifies DMA apertures,
//! schedules firmware events, processes commands and copies synthetic
//! payloads. It does not execute firmware or transcode video.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::time::Duration;
use hw::{BusAddr, DmaBuffer, Instant, Kind, Reg, time::us};
use qcom_vidc::{Class, ContextBanks, Firmware, Resources, Step, regs as r};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::{BTreeMap, VecDeque};
use vidc_hfi::{Buffer, MessageId, Opcode, Requirement, Status};
use video::Arena;
mod frame;
mod protocol;
mod ring;
pub use frame::{Picture, Sample};
use protocol::Session;

/// Configurable wrapper identity, scheduling and transfer ceiling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Product register.
    pub product: u32,
    /// Interface register.
    pub interface: u32,
    /// Boot and command dispatch latency.
    pub latency: Duration,
    /// Maximum bytes sampled from each input image and extra plane.
    pub sample: usize,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            product: 0x5000_0001,
            interface: 0x0001_0000,
            latency: us(20),
            sample: 256,
        }
    }
}
/// Controls for deliberate device faults.
#[derive(Debug, Default, Clone, Copy)]
pub struct Faults {
    /// Controller never sets CTRL_STATUS.
    pub boot: bool,
    /// Initialization status returned instead of READY.
    pub boot_error: u32,
    /// Ignore host interrupts.
    pub stall: bool,
    /// Never enter power-collapse ready.
    pub collapse: bool,
    /// Publish responses without asserting the interrupt.
    pub mute: bool,
    /// Drop the next matching acknowledgement.
    pub drop: Option<MessageId>,
    /// Reject the next matching command with this status.
    pub reject: Option<(Opcode, Status)>,
}
/// Observed HFI packet.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Seen {
    /// Packet code.
    pub opcode: Opcode,
    /// Entire packet following the size and code.
    pub fields: Vec<u32>,
}
/// Deterministic model of a single accelerator core.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    regs: BTreeMap<usize, u32>,
    areas: Vec<Mapping>,
    contexts: Option<ContextBanks>,
    authenticated: bool,
    installed: bool,
    boot: Option<Instant>,
    dispatch: Option<Instant>,
    base: Option<BusAddr>,
    faults: Faults,
    sessions: BTreeMap<u32, Session>,
    requests: Vec<Requirement>,
    initialized: bool,
    cache: Option<u32>,
    commands: Vec<Seen>,
    frames: Vec<Sample>,
    plans: BTreeMap<u32, VecDeque<Picture>>,
    messages: VecDeque<Vec<u32>>,
    violation: Option<&'static str>,
    interrupts: u32,
}
struct Mapping {
    window: Arena,
    bus: BusAddr,
    class: Option<Class>,
}
type Check<T> = Result<T, &'static str>;
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Construct with the specified identity and timing.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0x000c_0014),
            regs: BTreeMap::from([
                (r::VERSION.offset, cfg.product),
                (r::VERSION_INFO.offset, cfg.interface),
                (r::INTR_MASK.offset, 0x1c),
            ]),
            areas: Vec::new(),
            contexts: None,
            authenticated: false,
            installed: false,
            boot: None,
            dispatch: None,
            base: None,
            faults: Faults::default(),
            sessions: BTreeMap::new(),
            requests: [
                (Buffer::Persist1, 1),
                (Buffer::Scratch, 2),
                (Buffer::Scratch1, 1),
                (Buffer::Input, 1),
                (Buffer::Output, 1),
                (Buffer::Output2, 1),
            ]
            .map(|(kind, n)| Requirement {
                kind,
                minimum: n,
                host: n,
                actual: n,
                bytes: 4096,
                region: 4096,
                contiguous: false,
                alignment: 4096,
            })
            .to_vec(),
            initialized: false,
            cache: None,
            commands: Vec::new(),
            frames: Vec::new(),
            plans: BTreeMap::new(),
            messages: VecDeque::new(),
            violation: None,
            interrupts: 0,
        }
    }
    /// Read the fixed simulation parameters.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Provide an accessible IOVA range. The model borrows no backing storage.
    pub fn map(&mut self, d: &impl DmaBuffer) {
        self.areas.push(Mapping {
            window: Arena::of(d).expect("32-bit simulated DMA"),
            bus: d.bus_addr(),
            class: None,
        });
    }
    /// Install a simulated context-specific translation. The secure
    /// buffer's bus address may be entirely different from the IOVA.
    pub fn translate(&mut self, window: Arena, bus: BusAddr, class: Class) {
        assert!(bus.0.checked_add(u64::from(window.bytes())).is_some());
        self.areas.push(Mapping {
            window,
            bus,
            class: Some(class),
        });
    }
    /// Require this exact protection request before a cold OX boot.
    pub fn expect_contexts(&mut self, contexts: ContextBanks) {
        self.contexts = Some(contexts);
    }
    /// Observe a successful platform transition. Custom loader
    /// adapters call this after the corresponding secure service.
    pub fn observe(&mut self, step: Step) -> Result<(), Kind> {
        match step {
            Step::Processor(Firmware::Boot) => self.authenticated = true,
            Step::Processor(Firmware::Shutdown) => self.halt(),
            Step::Protect(video)
                if self.authenticated
                    && self.base.is_none()
                    && !self.installed
                    && self.contexts.is_some_and(|v| v.protection() == video) =>
            {
                self.installed = true;
            }
            Step::Protect(_) => return Err(Kind::Invalid),
            _ => {}
        }
        Ok(())
    }
    /// Forget all IOVA registrations after shutdown.
    pub fn unmap_all(&mut self) {
        self.areas.clear();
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
    }
    /// Requirements returned by subsequent configuration requests.
    pub fn requirements(&mut self) -> &mut Vec<Requirement> {
        &mut self.requests
    }
    /// Command history, including properties.
    pub fn commands(&self) -> &[Seen] {
        &self.commands
    }
    /// Discard command history for long simulations.
    pub fn clear_commands(&mut self) {
        self.commands.clear();
    }
    /// Input DMA and tag observations.
    pub fn samples(&self) -> &[Sample] {
        &self.frames
    }
    /// Number of registered scratch and persistent allocations for this session.
    pub fn registrations(&self, id: u32) -> usize {
        self.sessions.get(&id).map_or(0, |s| s.memory.len())
    }
    /// Current subcache handle.
    pub const fn cache(&self) -> Option<u32> {
        self.cache
    }
    /// First model-detected protocol violation.
    pub const fn violation(&self) -> Option<&'static str> {
        self.violation
    }
    /// Total firmware interrupt requests.
    pub const fn interrupts(&self) -> u32 {
        self.interrupts
    }
    /// Inspect a register.
    pub fn reg(&self, reg: Reg<u32>) -> u32 {
        self.get(reg.offset)
    }
    fn get(&self, off: usize) -> u32 {
        self.regs.get(&off).copied().unwrap_or_default()
    }
    fn set(&mut self, reg: Reg<u32>, value: u32) {
        self.regs.insert(reg.offset, value);
    }
    fn dma(&self, addr: u32, len: u32) -> Check<BusAddr> {
        self.payload(addr, len, None)
    }
    fn payload(&self, addr: u32, len: u32, class: Option<Class>) -> Check<BusAddr> {
        let within =
            |a: Arena| a.base() <= addr && u64::from(addr) + u64::from(len) <= a.segment().end();
        if len == 0 || addr == 0 {
            return Err("unmapped DMA");
        }
        if let Some(contexts) = self.contexts {
            let bank = class.map_or(contexts.ordinary(), |c| *contexts.secure().get(c));
            if !self.installed || !within(bank) {
                return Err("DMA outside authorized context");
            }
        } else if class.is_some() {
            return Err("missing protection");
        }
        let mapping = self
            .areas
            .iter()
            .find(|a| within(a.window))
            .ok_or("unmapped DMA")?;
        if mapping.class != class {
            return Err("wrong DMA class");
        }
        Ok(mapping.bus.offset(u64::from(addr - mapping.window.base())))
    }
    fn irq(&mut self, mask: u32) {
        self.set(r::INTR_STATUS, self.reg(r::INTR_STATUS) | mask);
        self.interrupts = self.interrupts.saturating_add(1);
    }
    /// Trigger the watchdog with the given SFR diagnostic.
    pub fn watchdog(&mut self, cx: &mut Ctx, text: &[u8]) {
        if let Some(base) = self.base {
            let addr = base.offset(3 * 1024 * 1024 - 4096 + 4);
            let n = text.len().min(4091);
            cx.write(addr, &text[..n]);
            cx.write(addr.offset(n as u64), &[0]);
        }
        self.irq(1 << 4);
        self.dispatch = None;
    }
    fn reject(&mut self, cx: &mut Ctx, why: &'static str) {
        self.violation.get_or_insert(why);
        self.watchdog(cx, why.as_bytes());
    }
    fn begin(&mut self, cx: &Ctx) {
        self.boot = Some(cx.now().saturating_add(self.cfg.latency));
        self.dispatch = None;
        self.set(r::CTRL_STATUS, 0);
        self.set(r::CPU_STATUS, 0);
        self.set(r::INTR_STATUS, 0);
    }
    fn initialize(&mut self, cx: &Ctx) -> Check<()> {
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
            self.cache = None;
            self.messages.clear();
        } else if self.base != Some(base) || !self.initialized {
            return Err("invalid resumed queues");
        }
        self.base = Some(base);
        self.set(r::CTRL_STATUS, (1 << 30) | 1);
        self.set(r::CPU_STATUS, 1);
        Ok(())
    }
    fn doorbell(&mut self, cx: &Ctx) {
        if self.faults.stall {
            return;
        }
        if self.dispatch.is_none() {
            self.dispatch = Some(cx.now().saturating_add(self.cfg.latency));
            self.set(r::CTRL_STATUS, 1);
            self.set(r::CPU_STATUS, 0);
        }
    }
    fn progress(&mut self, cx: &mut Ctx) -> Check<()> {
        self.process(cx)?;
        self.set(r::CTRL_STATUS, self.reg(r::CTRL_STATUS) | (1 << 30));
        self.set(r::CPU_STATUS, 1);
        Ok(())
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.get(off)
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        match off {
            0x000a_0048 if v == 1 => self.begin(cx),
            0x000a_0150 if v == 1 && self.reg(r::SOFT_EN) == 1 => self.doorbell(cx),
            0x000a_001c if v == 1 => self.set(r::INTR_STATUS, 0),
            0x000a_0050 | 0x000a_0054 | 0x000a_005c | 0x000a_0060 | 0x000a_0064 | 0x000a_0068
            | 0x000a_0148 | 0x000b_0010 => {
                self.regs.insert(off, v);
            }
            _ => self.reject(cx, "unexpected register write"),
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
            if let Err(msg) = self.initialize(cx) {
                self.set(r::CTRL_STATUS, 4);
                self.reject(cx, msg);
            }
        }
        if self.dispatch.is_some_and(|at| at <= cx.now()) {
            self.dispatch = None;
            if let Err(msg) = self.progress(cx) {
                self.reject(cx, msg);
            }
        }
        self.boot.or(self.dispatch)
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.reg(r::INTR_STATUS) & !self.reg(r::INTR_MASK) & 0x14 != 0
    }
}

/// Synchronous power-provider model. Failures occur after applying the step.
#[derive(Debug, Default)]
pub struct Power {
    /// Changes in application order.
    pub calls: Vec<Step>,
    /// Fail once on this operation.
    pub failure: Option<(Step, Kind)>,
    /// Stall during this operation to test cancellation.
    pub stall: Option<Step>,
}
impl Resources for Power {
    async fn change(&mut self, step: Step) -> Result<(), Kind> {
        self.calls.push(step);
        if self.stall == Some(step) {
            core::future::pending::<()>().await;
        }
        if let Some((s, err)) = self.failure
            && s == step
        {
            self.failure = None;
            return Err(err);
        }
        Ok(())
    }
}

/// Couple platform shutdown to the model's DMA scheduler.
pub struct Port<'a> {
    /// Simulation whose controller is being powered.
    pub sim: &'a sim::Sim<Model>,
    /// Platform request ledger.
    pub power: &'a mut Power,
}
impl Resources for Port<'_> {
    async fn change(&mut self, step: Step) -> Result<(), Kind> {
        self.power.change(step).await?;
        self.sim.with_device(|model, _| model.observe(step))
    }
}
impl Model {
    /// Called by a simulated external reset or secure shutdown provider.
    pub fn halt(&mut self) {
        self.authenticated = false;
        self.installed = false;
        self.boot = None;
        self.dispatch = None;
        self.base = None;
        self.initialized = false;
        self.sessions.clear();
        self.messages.clear();
        self.cache = None;
        self.set(r::INTR_STATUS, 0);
        self.set(r::CPU_STATUS, 0);
        self.set(r::CTRL_STATUS, 0);
    }
}
