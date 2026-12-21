//! Register-level Pablo queue. Commands are queued and decoded from
//! MMIO. The C-loader follows DMA pointers independently of the host
//! formatter. An [Engine] consumes the resulting register file.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
use core::time::Duration;
use hw::{BusAddr, DmaBuffer, Instant, Reg, time::us};
use pablo_cmdq::{Masks, regs as r, wire::Addressing};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::VecDeque;
mod loader;

/// Common and IP-local aperture in bytes.
pub const SIZE: usize = 0x1_0000;

/// Device-side configuration.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Revision returned at IP_VERSION.
    pub version: u32,
    /// Shared control version.
    pub common: u32,
    /// Reset service time.
    pub reset: Duration,
    /// Processing time per frame.
    pub frame: Duration,
    /// Physical base seen by the register loader.
    pub register_base: u32,
    /// Loader DMA addressing.
    pub addressing: Addressing,
    /// Additional register required to enable loading.
    pub loader_gate: Option<Reg<u32>>,
    /// Require one explicit FIFO credit per synchronized frame.
    pub manual_input: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x1001_0001,
            common: 0x0100_0000,
            reset: us(4),
            frame: us(40),
            register_base: 0,
            addressing: Addressing::Bits32,
            loader_gate: None,
            manual_input: false,
        }
    }
}

/// Model controls independent of host ownership.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Keep command pop busy.
    Locked,
    /// Keep reset asserted.
    Reset,
    /// Stop completing frames.
    Stall,
    /// Drop writes to a register.
    Discard(Reg<u32>),
    /// Fail the next loader transaction.
    Loader,
    /// Substitute a completion identity once.
    Identity(u16),
    /// Set raw causes immediately.
    Interrupt(Masks),
    /// Add sources to the next frame end.
    Completion(Masks),
    /// Clear outstanding fault injections.
    Recover,
}

/// Decoded hardware command delivered to an IP.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Shot {
    /// Frame identity.
    pub frame: u16,
    /// Enabled interrupt groups.
    pub groups: u8,
    /// Fast readout index.
    pub index: u8,
    /// Number of DMA headers fetched, zero for APB.
    pub headers: u16,
}

/// Read-only view passed to a processor.
pub struct Registers(Vec<u32>);
impl Registers {
    /// A register value after all APB or DMA writes.
    #[must_use]
    pub fn read(&self, reg: Reg<u32>) -> u32 {
        self.0[reg.offset / 4]
    }
    /// Read one image channel pointer from the register file.
    #[must_use]
    pub fn image(&self, base: Reg<u32>, mode: Addressing, plane: u8, slot: u8) -> Option<BusAddr> {
        if plane >= 3 {
            return None;
        }
        self.pointer(base, mode, plane, slot, 0x50)
    }
    /// Read one side-data channel pointer from the register file.
    #[must_use]
    pub fn header(&self, base: Reg<u32>, mode: Addressing, plane: u8, slot: u8) -> Option<BusAddr> {
        if plane >= 2 {
            return None;
        }
        self.pointer(base, mode, plane, slot, 0x110)
    }
    fn pointer(
        &self,
        base: Reg<u32>,
        mode: Addressing,
        plane: u8,
        slot: u8,
        field: usize,
    ) -> Option<BusAddr> {
        if !base.offset.is_multiple_of(4) || slot >= 16 {
            return None;
        }
        let idx = base.offset / 4 + field / 4 + usize::from(plane) * 16 + usize::from(slot);
        let upper = u64::from(*self.0.get(idx)?);
        match mode {
            Addressing::Bits32 => Some(BusAddr(upper)),
            Addressing::Bits36 if slot < 8 => {
                let low = *self.0.get(idx + 8)?;
                (low <= 15).then(|| BusAddr((upper << 4) | u64::from(low)))
            }
            Addressing::Bits36 => None,
        }
    }
    fn set(&mut self, reg: Reg<u32>, v: u32) {
        self.0[reg.offset / 4] = v;
    }
}

/// Processing block coupled to the command queue.
pub trait Engine {
    /// Device reset. Keep external mappings intact.
    fn reset(&mut self) {}
    /// Extra register behavior such as a repeated-address LUT port.
    fn write(&mut self, _register: Reg<u32>, _value: u32) {}
    /// Process one image, returning additional IRQ causes.
    fn execute(&mut self, cx: &mut Ctx, regs: &Registers, shot: Shot) -> Masks;
}

/// Test engine recording IP-local writes including repeated FIFO values.
#[derive(Debug, Default)]
pub struct Recorder {
    /// Writes since reset.
    pub writes: Vec<(Reg<u32>, u32)>,
}
impl Engine for Recorder {
    fn reset(&mut self) {
        self.writes.clear();
    }
    fn write(&mut self, reg: Reg<u32>, value: u32) {
        self.writes.push((reg, value));
    }
    fn execute(&mut self, _cx: &mut Ctx, _regs: &Registers, _shot: Shot) -> Masks {
        Masks::default()
    }
}

#[derive(Default)]
struct Injections {
    locked: bool,
    reset: bool,
    stall: bool,
    discard: Option<Reg<u32>>,
    loader: bool,
    id: Option<u16>,
    completion: Masks,
}

/// Register device containing one processing engine.
pub struct Model<E = Recorder> {
    cfg: ModelConfig,
    presence: Presence,
    regs: Registers,
    engine: E,
    queue: VecDeque<[u32; 3]>,
    reset: Option<Instant>,
    active: Option<(Instant, Shot)>,
    done: Vec<Shot>,
    input: usize,
    loader: Option<(BusAddr, usize)>,
    faults: Injections,
}
impl Model {
    /// Model with a register recorder.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self::with_engine(cfg, Recorder::default())
    }
}
impl<E: Engine> Model<E> {
    /// Begin powered with queues empty.
    #[must_use]
    pub fn with_engine(cfg: ModelConfig, engine: E) -> Self {
        let mut m = Self {
            cfg,
            engine,
            regs: Registers(vec![0; SIZE / 4]),
            presence: Presence::new(SIZE),
            queue: VecDeque::new(),
            reset: None,
            active: None,
            done: Vec::new(),
            input: 0,
            loader: None,
            faults: Injections::default(),
        };
        m.initialize();
        m
    }
    fn initialize(&mut self) {
        self.regs.0.fill(0);
        self.regs.set(r::IP_VERSION, self.cfg.version);
        self.regs.set(r::COMMON_CTRL_VERSION, self.cfg.common);
        self.regs.set(r::IDLENESS_STATUS, 1);
        self.queue.clear();
        self.active = None;
        self.input = 0;
        self.reset = None;
        self.engine.reset();
    }
    /// Configuration at power-on.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Authorize one contiguous image mapping for DMA fetches.
    pub fn map_loader(&mut self, dma: &impl DmaBuffer) {
        self.loader = Some((dma.bus_addr(), dma.len()));
    }
    /// Inspect the processor and its diagnostics.
    #[must_use]
    pub const fn engine(&self) -> &E {
        &self.engine
    }
    /// Configure inputs or register processor-owned DMA regions.
    pub fn engine_mut(&mut self) -> &mut E {
        &mut self.engine
    }
    /// Completed frame history, preserved across resets.
    #[must_use]
    pub fn done(&self) -> &[Shot] {
        &self.done
    }
    /// One external input frame available.
    pub fn input(&mut self) {
        self.input = self.input.saturating_add(1);
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inject a control or frame fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Locked => self.faults.locked = true,
            Fault::Reset => self.faults.reset = true,
            Fault::Stall => self.faults.stall = true,
            Fault::Discard(reg) => self.faults.discard = Some(reg),
            Fault::Loader => self.faults.loader = true,
            Fault::Identity(id) => self.faults.id = Some(id),
            Fault::Completion(bits) => self.faults.completion = bits,
            Fault::Interrupt(bits) => self.raise(bits),
            Fault::Recover => self.faults = Injections::default(),
        }
    }
    fn raise(&mut self, v: Masks) {
        for (reg, bits) in [
            (r::INT_REQ_INT0, v.pipeline),
            (r::INT_REQ_INT1, v.auxiliary),
            (r::CMDQ_INT, u32::from(v.command)),
        ] {
            self.regs.set(reg, self.regs.read(reg) | bits);
        }
    }
    /// Observe a register without advancing time.
    #[must_use]
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        if reg == r::CMDQ_QUEUE_0_INFO {
            return self.queue.len() as u32;
        }
        if reg == r::CMDQ_DEBUG_STATUS && self.faults.locked {
            return 1;
        }
        for raw in [r::INT_REQ_INT0, r::INT_REQ_INT1, r::CMDQ_INT] {
            if reg == raw.at(2, 4) {
                return self.regs.read(raw) & self.regs.read(raw.at(1, 4));
            }
        }
        self.regs.read(reg)
    }
    fn append(&mut self) {
        if self.queue.len() == 16 {
            self.raise(Masks {
                pipeline: r::CMDQ_ERROR,
                command: 4,
                ..Masks::default()
            });
            return;
        }
        self.queue.push_back(
            [r::CMDQ_QUE_CMD_H, r::CMDQ_QUE_CMD_M, r::CMDQ_QUE_CMD_L]
                .map(|reg| self.regs.read(reg)),
        );
    }
    fn begin(&mut self, cx: &mut Ctx, words: [u32; 3]) {
        let [addr, mid, low] = words;
        let shot = Shot {
            frame: (mid >> 16) as u16,
            index: ((low >> 8) & 15) as u8,
            groups: low as u8,
            headers: (mid & 0xfff) as u16,
        };
        let current = (self.regs.read(r::CMDQ_FRAME_ID) >> 16) | (u32::from(shot.frame) << 16);
        self.regs.set(r::CMDQ_FRAME_ID, current);
        let mut flags = r::SETTING_DONE;
        match (mid >> 12) & 15 {
            3 if addr == 0 && shot.headers == 0 => {}
            1 if self.load(cx, addr, shot) => flags |= r::C_LOADER_END,
            mode => {
                self.regs.set(r::CMDQ_ENABLE, 0);
                self.raise(Masks {
                    pipeline: if mode == 1 {
                        r::C_LOADER_ERROR
                    } else {
                        r::CMDQ_ERROR
                    },
                    ..Masks::default()
                });
                return;
            }
        }
        self.regs.set(r::IDLENESS_STATUS, 0);
        if shot.groups & 0x81 != 0 {
            flags |= r::FRAME_START;
        }
        if shot.groups & 0x90 == 0 {
            flags &= !r::SETTING_DONE;
        }
        self.raise(Masks {
            pipeline: flags,
            ..Masks::default()
        });
        self.active = Some((cx.now().saturating_add(self.cfg.frame), shot));
    }
    fn finish(&mut self, cx: &mut Ctx, shot: Shot) {
        let mut events = self.engine.execute(cx, &self.regs, shot);
        let extra = core::mem::take(&mut self.faults.completion);
        events.pipeline |= extra.pipeline;
        events.auxiliary |= extra.auxiliary;
        events.command |= extra.command;
        if shot.groups & 0x82 != 0 {
            events.pipeline |= r::FRAME_END;
        }
        if let Some(id) = self.faults.id.take() {
            let low = self.regs.read(r::CMDQ_FRAME_ID) & 0xffff;
            self.regs.set(r::CMDQ_FRAME_ID, low | (u32::from(id) << 16));
        }
        self.raise(events);
        self.regs.set(
            r::CMDQ_FRAME_COUNTER,
            self.regs.read(r::CMDQ_FRAME_COUNTER).wrapping_add(1),
        );
        self.regs.set(r::IDLENESS_STATUS, 1);
        self.done.push(shot);
        self.active = None;
    }
}
impl<E: Engine> DwordRegs for Model<E> {
    fn read_dword(&mut self, _cx: &mut Ctx, off: usize) -> u32 {
        self.word(Reg::new(off))
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let reg = Reg::new(off);
        if self.faults.discard == Some(reg) {
            return;
        }
        for raw in [r::INT_REQ_INT0, r::INT_REQ_INT1, r::CMDQ_INT] {
            if reg == raw.at(3, 4) {
                self.regs.set(raw, self.regs.read(raw) & !v);
                return;
            }
        }
        if reg == r::SW_RESET && v & 1 != 0 {
            self.reset = Some(cx.now().saturating_add(self.cfg.reset));
        } else if reg == r::CMDQ_ADD_TO_QUEUE_0 && v & 1 != 0 {
            self.append();
            return;
        } else if reg == r::IP_VERSION || reg == r::COMMON_CTRL_VERSION {
            return;
        }
        self.regs.set(reg, v);
        if (0x200..0x300).contains(&off) || off >= 0x1000 {
            self.engine.write(reg, v);
        }
    }
}
impl<E: Engine> Device for Model<E> {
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
        if let Some(at) = self.reset {
            if self.faults.reset {
                return None;
            }
            if at > cx.now() {
                return Some(at);
            }
            self.initialize();
            return None;
        }
        loop {
            if let Some((end, shot)) = self.active {
                if self.faults.stall {
                    return None;
                }
                if end > cx.now() {
                    return Some(end);
                }
                self.finish(cx, shot);
            }
            if self.regs.read(r::CMDQ_ENABLE) & 1 == 0 || self.regs.read(r::CMDQ_LOCK) & 1 != 0 {
                return None;
            }
            if self.cfg.manual_input && self.regs.read(r::IP_USE_CINFIFO_NEW_FRAME_IN) != 0 {
                if self.queue.is_empty() || self.input == 0 {
                    return None;
                }
                self.input -= 1;
            }
            let words = self.queue.pop_front()?;
            self.begin(cx, words);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && [
                r::INT_REQ_INT0_STATUS,
                r::INT_REQ_INT1_STATUS,
                r::CMDQ_INT_STATUS,
            ]
            .iter()
            .any(|&x| self.word(x) != 0)
    }
}
