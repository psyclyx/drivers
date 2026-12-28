//! LPASS SWRM bus simulation. The model schedules individual commands
//! on virtual time and dispatches them to SoundWire peripherals.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, Reg, time::us};
use qcom_swr::{
    Cpu, Version,
    regs::{self, Command, Fifo, Params, Response},
};
use sim::{Ctx, Device, Presence, Width, catch_up, regfile::DwordRegs};
use soundwire::{Bank, Number, wire};
use soundwire_model::{Command as Transfer, Memory, Model as Bus, Peripheral, Target};
use std::collections::{BTreeMap, VecDeque};

/// Optional hardware control window in this synthetic BAR.
pub const GATE: usize = 0x6000;
/// Manager resources and operation latency.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Hardware revision.
    pub revision: u32,
    /// Capability bits.
    pub params: Params,
    /// Active command interface.
    pub cpu: Cpu,
    /// Command execution time.
    pub latency: Duration,
    /// Link startup latency.
    pub startup: Duration,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            revision: Version::V1p6 as u32,
            params: Params(0)
                .with(Params::WR_FIFO_DEPTH, 8)
                .with(Params::RD_FIFO_DEPTH, 8)
                .with(Params::DOUT_PORTS, 4)
                .with(Params::DIN_PORTS, 4)
                .with(Params::DATA_LANES, 2)
                .with(Params::AUTO_ENUM_SLAVES, 6),
            cpu: Cpu::Primary,
            latency: us(10),
            startup: us(50),
        }
    }
}
/// Injected manager behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Refuse clock gate handoff.
    Gate,
    /// Link cannot start.
    Clock,
    /// Write FIFO full.
    Full,
    /// Command never executes.
    Stall,
    /// No read responses.
    Silent,
    /// Queue one stale response before the correct response.
    Stale,
    /// Return only mismatched read tags.
    WrongTag,
    /// Reject commands.
    Nack,
    /// Never signal special command completion.
    Broadcast,
    /// Ignore a requested bank switch.
    Bank,
    /// Enumerator cannot become idle.
    Enumerator,
    /// Automatic enumeration fails.
    Enumerate,
}

#[derive(Copy, Clone)]
struct Job {
    due: Instant,
    cmd: Command,
    read: bool,
}
/// Manager and simulated wire.
pub struct Model<T = Memory> {
    cfg: ModelConfig,
    fault: Option<Fault>,
    presence: Presence,
    registers: BTreeMap<usize, u32>,
    flags: u32,
    gate: u32,
    boot: Option<Instant>,
    bus_reset: Option<Instant>,
    job: Option<Job>,
    link: bool,
    ready: VecDeque<u32>,
    /// Devices, fault controls and control transfer log.
    pub bus: Bus<T>,
    /// Accepted command words, including retries.
    pub commands: Vec<Command>,
    /// Number of SW reset writes.
    pub resets: usize,
    /// Number of command FIFO flushes.
    pub flushes: usize,
    /// Number of bank switches.
    pub switches: usize,
}
impl Model {
    /// Manager with a sparse vendor register model.
    pub fn new(cfg: ModelConfig) -> Self {
        Self::with_bus(cfg, Bus::new(soundwire_model::ModelConfig::default()))
    }
}
impl<T: Target> Model<T> {
    /// Attach an arbitrary SoundWire bus.
    pub fn with_bus(cfg: ModelConfig, bus: Bus<T>) -> Self {
        Self {
            cfg,
            fault: None,
            presence: Presence::new(GATE + 4),
            registers: BTreeMap::new(),
            flags: 0,
            gate: 0xaf,
            boot: None,
            bus_reset: None,
            job: None,
            link: false,
            ready: VecDeque::new(),
            bus,
            commands: Vec::new(),
            resets: 0,
            flushes: 0,
            switches: 0,
        }
    }
    /// Initial hardware resources.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Change fault mode.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Remove both windows.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Connect a numbered device and report it on an active link.
    pub fn attach(&mut self, device: Peripheral<T>) {
        self.bus.attach(device);
        if self.link {
            self.raise(regs::CHANGED | regs::NEW);
        }
    }
    /// Disconnect one device.
    pub fn detach(&mut self, n: Number) -> Option<Peripheral<T>> {
        let old = self.bus.devices.remove(&n);
        if old.is_some() && self.link {
            self.raise(regs::CHANGED);
        }
        old
    }
    /// A peripheral requests wake while automatic clock control has
    /// regained ownership. The hardware control window is optional.
    pub fn request_wake(&mut self) {
        self.gate |= 2;
        self.raise(regs::WAKEUP);
    }
    /// Latch an interrupt.
    pub fn raise(&mut self, bits: u32) {
        self.flags |= bits;
    }
    /// Retained register value.
    pub fn value<R>(&self, reg: Reg<R>) -> u32 {
        self.registers.get(&reg.offset).copied().unwrap_or(0)
    }
    /// State of the link clock.
    pub const fn link(&self) -> bool {
        self.link
    }
    /// Hardware control register.
    pub const fn gate(&self) -> u32 {
        self.gate
    }
    /// Drop the gate and all volatile manager and peripheral port state.
    /// This is not a software reset command. Drive any separately powered
    /// codec's external reset through its own model.
    pub fn power_loss(&mut self) {
        self.gate = 0xaf;
        self.clear();
    }
    fn reset(&mut self) {
        self.resets += 1;
        self.clear();
    }
    fn clear(&mut self) {
        self.flags = 0;
        self.boot = None;
        self.bus_reset = None;
        self.job = None;
        self.link = false;
        self.ready.clear();
        self.registers.clear();
        for node in self.bus.devices.values_mut() {
            node.reset();
        }
    }
    fn second(&self) -> bool {
        self.cfg.cpu == Cpu::Environment
    }
    /// Offsets of the first interface for those of execution environment
    /// one. The first interface itself is not usable on revision 2.x.
    fn alias(&self, o: usize) -> Option<usize> {
        const PAIRS: [(usize, usize); 7] = [
            (0x5000, 0x200),
            (0x5004, 0x210),
            (0x5008, 0x208),
            (0x5020, 0x300),
            (0x5024, 0x304),
            (0x5040, 0x318),
            (0x5050, 0x30c),
        ];
        if !self.second() {
            return (o < 0x4000 || o == GATE).then_some(o);
        }
        if (0x200..0x214).contains(&o) || matches!(o, 0x300 | 0x304 | 0x30c | 0x318..0x338) {
            return None;
        }
        Some(PAIRS.iter().find(|p| p.0 == o).map_or(o, |p| p.1))
    }
    fn enumerated(&self) -> bool {
        self.link && self.value(regs::ENUMERATOR_CFG) & 1 != 0
    }
    fn causes(&self) -> u32 {
        let alert = self.enumerated() && self.bus.status() & 0xaaaa_aaaa != 0;
        self.flags | if alert { regs::PENDING } else { 0 }
    }
    fn start(&mut self, cx: &mut Ctx) {
        if self.fault == Some(Fault::Clock) {
            return;
        }
        let at = cx.now() + self.cfg.startup;
        self.boot = Some(at);
        cx.wake_at(at);
    }
    fn dispatch(&mut self, word: Command, read: bool) {
        if !self.link || self.fault == Some(Fault::Nack) {
            self.raise(regs::CMD_ERROR);
            return;
        }
        let device = word.get(Command::DEVICE) as u8;
        let reg = word.get(Command::REG) as u16;
        let tag = word.get(Command::ID);
        let value = word.get(Command::DATA) as u8;
        if (read && (value != 1 || tag == 15 || device == wire::BROADCAST))
            || (tag == 15 && device != wire::BROADCAST)
        {
            self.raise(regs::CMD_ERROR);
            return;
        }
        let command = Transfer {
            device,
            reg,
            value: (!read).then_some(value),
        };
        let second = self.second();
        if second && device == wire::BROADCAST && self.bus.devices.is_empty() {
            self.raise(regs::IGNORED);
        }
        let Ok(v) = self.bus.command(command) else {
            self.raise(if second {
                regs::IGNORED
            } else {
                regs::CMD_ERROR
            });
            return;
        };
        if read {
            let reply = Response(0)
                .with(Response::ID, tag)
                .with(Response::VALUE, u32::from(v));
            if matches!(self.fault, Some(Fault::Stale | Fault::WrongTag)) {
                self.ready.push_back(reply.0 ^ 0x100);
            }
            if !matches!(self.fault, Some(Fault::Silent | Fault::WrongTag)) {
                self.ready.push_back(reply.0);
            }
            return;
        }
        if tag == 15 {
            if self.fault != Some(Fault::Broadcast) {
                self.raise(self.cfg.cpu.done());
            }
            if reg == wire::CONTROL && value & wire::CLOCK_STOP != 0 {
                self.link = false;
                self.raise(regs::STOP_DONE);
            } else if reg == Bank::Zero.frame() || reg == Bank::One.frame() {
                let bank = if reg == Bank::Zero.frame() {
                    Bank::Zero
                } else {
                    Bank::One
                };
                let expected = self.value(regs::frame(bank));
                if expected & 255 != u32::from(value) {
                    self.raise(regs::CMD_ERROR);
                    return;
                }
                if self.fault != Some(Fault::Bank) {
                    self.registers.insert(regs::MCP_STATUS.offset, bank as u32);
                    self.switches += 1;
                }
            }
        }
    }
    fn read_level(&self) -> u32 {
        let wr = if self.fault == Some(Fault::Full) {
            self.cfg.params.get(Params::WR_FIFO_DEPTH)
        } else {
            u32::from(self.job.is_some())
        };
        Fifo(0)
            .with(Fifo::WR, wr)
            .with(Fifo::RD, self.ready.len() as u32)
            .0
    }
    fn tx(&mut self, cx: &mut Ctx, cmd: Command, read: bool) {
        if self.job.is_some() {
            self.raise(regs::WR_OVERFLOW);
            return;
        }
        self.commands.push(cmd);
        let latency = if self.fault == Some(Fault::Stall) {
            Duration::from_secs(3600)
        } else {
            self.cfg.latency
        };
        let due = cx.now() + latency;
        self.job = Some(Job { due, cmd, read });
        cx.wake_at(due);
    }
}
impl<T: Target> DwordRegs for Model<T> {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        let Some(o) = self.alias(o) else { return 0 };
        if o == regs::EE1_LINK_STATUS.offset {
            return u32::from(self.link);
        }
        if self.second() && o == regs::COMP_STATUS.offset {
            return u32::from(self.bus_reset.is_some_and(|t| cx.now() < t)) << 1;
        }
        if o == GATE {
            return self.gate;
        }
        if o == regs::COMP_HW_VERSION.offset {
            return self.cfg.revision;
        }
        if o == regs::COMP_PARAMS.offset {
            return self.cfg.params.0;
        }
        if o == regs::COMP_STATUS.offset {
            return u32::from(self.link);
        }
        if o == regs::MCP_SLV_STATUS.offset {
            return if self.enumerated() {
                self.bus.status()
            } else {
                0
            };
        }
        if o == regs::INTERRUPT_STATUS.offset {
            return self.causes();
        }
        if o == regs::ENUMERATOR_STATUS.offset {
            return u32::from(self.fault == Some(Fault::Enumerator));
        }
        if o == regs::CMD_FIFO_STATUS.offset || o == regs::CPU1_CMD_FIFO_STATUS.offset {
            return self.read_level();
        }
        if o == regs::CMD_FIFO_RD_FIFO.offset || o == regs::CPU1_CMD_FIFO_RD_FIFO.offset {
            if let Some(v) = self.ready.pop_front() {
                return v;
            }
            self.raise(if self.cfg.cpu == Cpu::Secondary {
                regs::CPU1_RD_UNDERFLOW
            } else {
                regs::RD_UNDERFLOW
            });
            return 0;
        }
        if self.enumerated() && (0x538..0x590).contains(&o) {
            let n = Number::new(((o - 0x530) / 8) as u8).unwrap();
            if let Some(node) = self.bus.devices.get(&n) {
                let id = node.id.raw().unwrap();
                return if o & 4 != 0 {
                    (id >> 32) as u32
                } else {
                    id as u32
                };
            }
        }
        self.registers.get(&o).copied().unwrap_or(0)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        let Some(o) = self.alias(o) else {
            self.raise(regs::CMD_ERROR);
            return;
        };
        if o == GATE {
            if self.fault != Some(Fault::Gate) {
                self.gate = v;
            }
            return;
        }
        if o == regs::INTERRUPT_CLEAR.offset {
            self.flags &= !v;
            return;
        }
        if o == regs::COMP_SW_RESET.offset && v & 1 != 0 {
            self.reset();
            return;
        }
        if o == regs::CMD_FIFO_CMD.offset && v & 1 != 0 {
            self.flushes += 1;
            self.ready.clear();
            self.job = None;
            return;
        }
        self.registers.insert(o, v);
        if o == regs::COMP_CFG.offset {
            if v & 1 != 0 && !self.second() {
                self.start(cx);
            } else if v & 1 == 0 {
                self.link = false;
                self.boot = None;
            }
        }
        if self.second() && o == regs::MCP_BUS_CTRL.offset && v == 1 && self.link {
            self.bus_reset = Some(cx.now() + self.cfg.startup);
            for d in self.bus.devices.values_mut() {
                d.reset();
            }
        }
        if (if self.second() {
            o == regs::EE1_CLK_CTRL.offset && v == 1 && self.value(regs::LINK_MANAGER_EE) == 1
        } else {
            o == regs::MCP_BUS_CTRL.offset && v == 2
        }) && self.value(regs::COMP_CFG) & 1 != 0
        {
            for d in self.bus.devices.values_mut() {
                d.stopped = false;
            }
            self.start(cx);
        }
        if o == regs::ENUMERATOR_CFG.offset && v == 1 && self.link {
            self.raise(regs::CHANGED);
        }
        if o == regs::CMD_FIFO_WR_CMD.offset
            || o == regs::CPU1_CMD_FIFO_WR_CMD.offset
            || o == regs::CMD_FIFO_RD_CMD.offset
            || o == regs::CPU1_CMD_FIFO_RD_CMD.offset
        {
            let cpu1 =
                o == regs::CPU1_CMD_FIFO_WR_CMD.offset || o == regs::CPU1_CMD_FIFO_RD_CMD.offset;
            if cpu1 != (self.cfg.cpu == Cpu::Secondary) {
                self.raise(regs::CMD_ERROR);
                return;
            }
            self.tx(
                cx,
                Command(v),
                o == regs::CMD_FIFO_RD_CMD.offset || o == regs::CPU1_CMD_FIFO_RD_CMD.offset,
            );
        }
    }
}
impl<T: Target> Device for Model<T> {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        if let Some(value) = self.presence.guard(o, w) {
            return value;
        }
        catch_up(self, cx);
        self.read_dwords(cx, o, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            catch_up(self, cx);
            self.write_dwords(cx, o, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if self.boot.is_some_and(|t| cx.now() >= t) {
            self.boot = None;
            self.link = true;
            self.raise(regs::RESET_DONE);
            if self.fault == Some(Fault::Enumerate) {
                self.raise(regs::ENUM_FAILED);
            } else if self.enumerated() && !self.bus.devices.is_empty() {
                self.raise(regs::CHANGED);
            }
        }
        if let Some(job) = self.job
            && job.due <= cx.now()
        {
            self.job = None;
            self.dispatch(job.cmd, job.read);
        }
        self.boot.into_iter().chain(self.job.map(|j| j.due)).min()
    }
    fn irq_asserted(&self) -> bool {
        let mask = self.value(regs::INTERRUPT_EN) | self.value(regs::CPU1_INTERRUPT_EN);
        self.presence.is_present() && self.causes() & mask != 0
    }
}
