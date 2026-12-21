//! Executable PL330 model. Device-side instruction fetches come from
//! the simulated DMA bus. The interpreter decodes instruction bytes,
//! loop counters, fixed or incrementing transfers and event signalling.
#![forbid(unsafe_code)]
mod execute;
use core::time::Duration;
use dma::Peripheral;
use execute::{Engine, Fifo};
use hw::{AmbaId, Instant, Window, time::us};
use pl330::{Extension, regs as r};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Synthetic instruction extension offset.
pub const INSTRUCTION: usize = 0x1000;
/// Synthetic read/write extension pairs, adjacent and eight bytes apart.
pub const DATA: usize = 0x1004;
/// Synthetic mapping size.
pub const SIZE: usize = DATA + 8 * 8;

/// Controller and extension windows in the simulator.
pub fn windows<M: hw::Mmio + Clone>(m: M) -> (Window<M>, Extension<Window<M>>) {
    let data = core::array::from_fn(|i| {
        Some((
            Window::new(m.clone(), DATA + 8 * i),
            Window::new(m.clone(), DATA + 8 * i + 4),
        ))
    });
    (
        Window::new(m.clone(), 0),
        Extension {
            instruction: Window::new(m, INSTRUCTION),
            data,
        },
    )
}
/// Hardware synthesis and timing.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Peripheral ID, including revision.
    pub id: AmbaId,
    /// Component ID.
    pub cell: u32,
    /// CR0 capability word.
    pub config: u32,
    /// CRD capability word.
    pub data: u32,
    /// CR3 event security mask.
    pub events: u32,
    /// CR4 request security mask.
    pub requests: u32,
    /// Debug command busy period.
    pub debug: Duration,
    /// Time per execution slice.
    pub slice: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            id: AmbaId(0x0024_1330),
            cell: hw::amba::AMBA_CID,
            config: 1 | 4 | (7 << 4) | (31 << 12) | (31 << 17),
            data: 3 | (127 << 20),
            events: u32::MAX,
            requests: u32::MAX,
            debug: us(2),
            slice: us(1),
        }
    }
}
/// Fault injection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Hold the debug busy indication.
    DebugBusy,
    /// Leave a channel in killing state.
    KillStuck,
    /// Stop execution while retaining hardware ownership.
    Stall,
    /// Sticky manager fault.
    Manager(u32),
    /// Sticky channel fault.
    Channel(u8, u32),
    /// Stalled fault completion.
    Completing(u8),
    /// Drop one write at the specified byte offset.
    DropWrite(usize),
}

/// PL330 instruction engine, IRQ status and logical FIFOs.
pub struct Pl330Model {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    threads: [Engine; r::CHANNELS],
    fifos: [Fifo; 32],
    busy: Option<Instant>,
    debug_stuck: bool,
    kill_stuck: bool,
    stalled: bool,
    drop_write: Option<usize>,
    errors: Vec<&'static str>,
    executed: u64,
}
impl Pl330Model {
    /// Controller in stopped state.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = vec![0; SIZE / 4];
        for (off, word) in [
            (0xe00, cfg.config),
            (0xe14, cfg.data),
            (0xe0c, cfg.events),
            (0xe10, cfg.requests),
        ] {
            regs[off / 4] = word;
        }
        for i in 0..4 {
            regs[0xfe0 / 4 + i] = (cfg.id.0 >> (i * 8)) & 255;
            regs[0xff0 / 4 + i] = (cfg.cell >> (i * 8)) & 255;
        }
        Self {
            cfg,
            presence: Presence::new(SIZE),
            regs,
            threads: core::array::from_fn(|_| Engine::default()),
            fifos: core::array::from_fn(|_| Fifo::default()),
            busy: None,
            debug_stuck: false,
            kill_stuck: false,
            stalled: false,
            drop_write: None,
            errors: vec![],
            executed: 0,
        }
    }
    /// Model settings.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inject an immediate or persistent fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::DebugBusy => self.debug_stuck = true,
            Fault::KillStuck => self.kill_stuck = true,
            Fault::Stall => self.stalled = true,
            Fault::Manager(kind) => {
                self.regs[0] = 15;
                self.regs[0x30 / 4] = 1;
                self.regs[0x38 / 4] = kind;
            }
            Fault::Channel(ch, kind) => self.fault(ch, kind, 15),
            Fault::Completing(ch) => self.fault(ch, 1, 14),
            Fault::DropWrite(offset) => self.drop_write = Some(offset),
        }
    }
    fn fault(&mut self, ch: u8, kind: u32, state: u32) {
        let i = usize::from(ch);
        self.threads[i].state = state;
        self.regs[0x34 / 4] |= 1 << i;
        self.regs[0x40 / 4 + i] = kind;
    }
    /// Unstick the debug port, execution and pending kills. Faults
    /// remain sticky until a corresponding DMAKILL.
    pub fn clear_faults(&mut self) {
        self.debug_stuck = false;
        self.kill_stuck = false;
        self.stalled = false;
        self.drop_write = None;
        for i in 0..8 {
            match self.threads[i].state {
                8 => self.kill(i),
                14 => self.threads[i].state = 15,
                _ => {}
            }
        }
    }
    /// Simulate losing volatile state while idle.
    pub fn gate_power(&mut self) {
        if self.threads.iter().any(|t| t.state != 0) {
            self.errors.push("power loss with live channels");
        }
        self.regs[..0xe00 / 4].fill(0);
        self.regs[INSTRUCTION / 4..].fill(0);
    }
    /// Connect a fixed FIFO and prefill its receive bytes. Each DMAWFP
    /// needs one [`Self::request`] credit.
    pub fn connect(&mut self, line: u8, p: Peripheral, bytes: &[u8]) {
        let fifo = &mut self.fifos[usize::from(line)];
        *fifo = Fifo::default();
        fifo.peripheral = Some(p);
        fifo.input.extend(bytes);
    }
    /// Additional read data for an attached FIFO.
    pub fn feed(&mut self, line: u8, bytes: &[u8]) {
        self.fifos[usize::from(line)].input.extend(bytes);
    }
    /// Assert a number of requests, each consuming one transfer burst.
    pub fn request(&mut self, line: u8, n: u32) {
        let f = &mut self.fifos[usize::from(line)];
        f.credits = f.credits.saturating_add(n);
    }
    /// Deassert a peripheral's DMA request. Outstanding FIFO contents
    /// stay available, but another burst requires a fresh request.
    pub fn withdraw(&mut self, line: u8) {
        self.fifos[usize::from(line)].credits = 0;
    }
    /// Bytes written to an attached FIFO in bus order.
    #[must_use]
    pub fn output(&self, line: u8) -> &[u8] {
        &self.fifos[usize::from(line)].output
    }
    /// Raise one or more independent or spurious events.
    pub fn signal(&mut self, events: u32) {
        self.regs[0x24 / 4] |= events;
    }
    /// Inspect register state without advancing time.
    #[must_use]
    pub fn reg(&self, offset: usize) -> u32 {
        match offset {
            0x28 => self.regs[0x20 / 4] & self.regs[0x24 / 4],
            0xd00 => u32::from(self.debug_stuck || self.busy.is_some()),
            0x100..=0x13c => {
                let t = &self.threads[(offset - 0x100) / 8];
                if offset & 4 == 0 {
                    t.state | u32::from(t.ns) << 21
                } else {
                    t.pc
                }
            }
            0x400..=0x4fc => {
                let t = &self.threads[(offset - 0x400) / 32];
                match offset & 31 {
                    0 => t.src,
                    4 => t.dst,
                    8 => t.cc,
                    12 => t.loops[0],
                    16 => t.loops[1],
                    _ => 0,
                }
            }
            _ => self.regs[offset / 4],
        }
    }
    /// Instruction count for diagnostics.
    #[must_use]
    pub const fn executed(&self) -> u64 {
        self.executed
    }
    /// Unexpected hardware accesses or requests.
    #[must_use]
    pub fn violations(&self) -> &[&'static str] {
        &self.errors
    }
    fn kill(&mut self, i: usize) {
        self.threads[i] = Engine::default();
        self.regs[0x34 / 4] &= !(1 << i);
        self.regs[0x40 / 4 + i] = 0;
    }
    fn command(&mut self, now: Instant) {
        if self.busy.is_some() || self.debug_stuck {
            self.errors.push("debug instruction while busy");
            return;
        }
        let arg = self.regs[0xd08 / 4];
        let opcode = (arg >> 16) & 255;
        let until = now + self.cfg.debug;
        self.busy = Some(until);
        match opcode {
            0xa0 | 0xa2 => {
                let i = (arg >> 24 & 7) as usize;
                if self.threads[i].state != 0 || arg & 1 != 0 {
                    self.errors.push("invalid DMAGO");
                    return;
                }
                self.threads[i] = Engine {
                    pc: self.regs[0xd0c / 4],
                    state: 1,
                    ns: opcode == 0xa2,
                    due: Some(until),
                    ..Engine::default()
                };
            }
            1 if arg & 1 != 0 => {
                let i = (arg >> 8 & 7) as usize;
                if self.kill_stuck {
                    self.threads[i].state = 8;
                } else {
                    self.kill(i);
                }
            }
            1 => {
                self.regs[0] = 0;
                self.regs[0x30 / 4] = 0;
                self.regs[0x38 / 4] = 0;
            }
            _ => self.errors.push("unknown debug instruction"),
        }
    }
}
impl DwordRegs for Pl330Model {
    fn read_dword(&mut self, _: &mut Ctx, offset: usize) -> u32 {
        self.reg(offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        if self.drop_write == Some(offset) {
            self.drop_write = None;
            return;
        }
        match offset {
            0x20 | 0xd08 | 0xd0c => self.regs[offset / 4] = value,
            0x2c => self.regs[0x24 / 4] &= !value,
            0xd04 if value == 0 => self.command(cx.now()),
            INSTRUCTION.. => self.regs[offset / 4] = value & 15,
            _ => self.errors.push("write to reserved location"),
        }
    }
}
impl Device for Pl330Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        sim::catch_up(self, cx);
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        sim::catch_up(self, cx);
        self.write_dwords(cx, offset, width, value);
        if let Some(t) = self.busy {
            cx.wake_at(t);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        if self.busy.is_some_and(|at| at <= cx.now()) {
            self.busy = None;
        }
        let mut next = self.busy;
        if self.stalled {
            return next;
        }
        for (i, t) in self.threads.iter_mut().enumerate() {
            if !matches!(t.state, 1 | 7) {
                continue;
            }
            if t.due.is_none_or(|time| time <= cx.now()) {
                let upper = [
                    self.regs[INSTRUCTION / 4],
                    self.regs[DATA / 4 + i * 2],
                    self.regs[DATA / 4 + i * 2 + 1],
                ];
                let progress = t.run(
                    cx,
                    upper,
                    &mut self.fifos,
                    &mut self.executed,
                    &mut self.regs[0x24 / 4],
                );
                if let Err(kind) = progress {
                    self.regs[0x34 / 4] |= 1 << i;
                    self.regs[0x40 / 4 + i] = kind;
                    t.state = 15;
                    t.due = None;
                } else {
                    t.due = (t.state == 1).then(|| cx.now() + self.cfg.slice.max(us(1)));
                }
            }
            if let Some(due) = t.due {
                next = Some(next.map_or(due, |v| v.min(due)));
            }
        }
        next
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && (self.reg(0x28) | self.reg(0x30) | self.reg(0x34) != 0)
    }
}
