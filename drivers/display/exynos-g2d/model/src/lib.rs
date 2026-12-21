//! Register-pair DMA and pixel composition model for the G2D job manager.
//!
//! Register command memory with [Model::lists] and each image with
//! [Model::map]. A list is fetched when its job runs. The model validates
//! DMA spans before rendering. AFBC, SBWC, tiled and HDR frames retain
//! the decoded register list and footprints without generating pixels.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod decode;
mod image;
mod render;

use blit_model::Domains;
use core::time::Duration;
use exynos_g2d::{Family, Resources, Vote, regs as r};
use hw::{BusAddr, Diag, DmaBuffer, Instant, Kind, Reg, Sleep, time::us, wait};
pub use image::Span;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use smccc_model::media::Service;

/// Independent simulated monitor window used with [`smccc_model::Conduit`].
pub const MONITOR: usize = 0x1_0000;

fn mask_slot(offset: usize) -> Option<usize> {
    if (0x9004..=0x907c).contains(&offset) && offset & 7 == 4 {
        Some((offset - 0x9004) / 8)
    } else {
        None
    }
}

/// Simulated revision and timings.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Source register layout.
    pub family: Family,
    /// Synthetic version word.
    pub version: u32,
    /// Time for a global reset.
    pub reset: Duration,
    /// Execution time per frame.
    pub frame: Duration,
    /// Maximum number of output pixels rendered in one job.
    pub pixels: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            family: Family::Zuma,
            version: 0x0002_0001,
            reset: us(3),
            frame: us(40),
            pixels: 4 * 1024 * 1024,
        }
    }
}

/// Controllable errors and delivery conditions.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Withhold normal execution until reset.
    Stall(bool),
    /// Do not complete the next global reset.
    Reset(bool),
    /// Suppress IRQ delivery while retaining the pending bitmap.
    Mute(bool),
    /// Omit the bitmap bit for completed jobs.
    LoseCompletion(bool),
    /// Latch pending status bits.
    Interrupt(u32),
    /// Supply an unexpected completion bitmap.
    Completion(u16),
    /// Simulate a power loss without preserved jobs.
    Collapse,
    /// Refuse a monitor operation or lose its acknowledgement.
    Protection(smccc_model::media::Fault),
    /// Ignore a specific control register write, or resume writes.
    Ignore(Option<usize>),
    /// Override the observed job state, for example during handoff.
    State(u8, r::JobState),
    /// Replace the version register.
    Version(u32),
}
#[derive(Default)]
struct Controls {
    stall: bool,
    reset: bool,
    mute: bool,
    lose: bool,
    ignore: Option<usize>,
}

/// One decoded command stream and its validated DMA images.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    /// Hardware job number.
    pub slot: u8,
    /// Scheduling priority.
    pub priority: u8,
    /// Ordered register writes, including padding.
    pub pairs: Vec<(u32, u32)>,
    /// Luma or RGB destination.
    pub target: Span,
    /// Per-layer memory, absent for solid fills.
    pub sources: Vec<Option<Span>>,
    /// Submitted secure layer and writeback mask.
    pub protection: u32,
    /// Pixel results were generated.
    pub rendered: bool,
}
impl Frame {
    /// Last write to a list register.
    pub fn register(&self, offset: u32) -> Option<u32> {
        self.pairs.iter().rev().find(|p| p.0 == offset).map(|p| p.1)
    }
}
#[derive(Debug, Clone, Copy)]
struct Descriptor {
    slot: u8,
    priority: u8,
    address: BusAddr,
    protection: u32,
    count: u32,
}
struct Flight {
    descriptor: Descriptor,
    at: Instant,
}
type Decoded<T> = Result<T, &'static str>;

/// Idle, queued and running hardware, with two disjoint DMA views.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    registers: [u32; 56],
    faults: Controls,
    maps: Domains,
    masks: [u32; 16],
    programmed: u16,
    monitor: Service,
    ready: Vec<Descriptor>,
    flight: Option<Flight>,
    reset: Option<Instant>,
    resets: u64,
    frames: Vec<Frame>,
    errors: Vec<&'static str>,
}
impl Model {
    /// Create an engine in the idle state.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut model = Self {
            cfg,
            presence: Presence::new(0x9100),
            registers: [0; 56],
            faults: Controls::default(),
            maps: Domains::default(),
            masks: [0; 16],
            programmed: 0,
            monitor: Service::new(37, None),
            ready: Vec::new(),
            flight: None,
            reset: None,
            resets: 0,
            frames: Vec::new(),
            errors: Vec::new(),
        };
        model.clear();
        model
    }
    /// Current immutable parameters.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Register one command allocation.
    pub fn lists(&mut self, dma: &impl DmaBuffer) -> blit_model::Result<()> {
        self.maps.map_command(dma)
    }
    /// Register an image mapping from this simulator.
    pub fn map(&mut self, dma: &impl DmaBuffer) -> blit_model::Result<()> {
        self.maps.map(dma, false)
    }
    /// Register a simulator page before handing its lease to a protected
    /// allocator. It cannot also be an ordinary image or command page.
    pub fn map_protected(&mut self, dma: &impl DmaBuffer) -> blit_model::Result<()> {
        self.maps.map(dma, true)
    }
    /// Hardware-side monitor state and observed SMCCC calls.
    pub const fn monitor(&self) -> &Service {
        &self.monitor
    }
    /// Successfully decoded frames in completion order.
    pub fn frames(&self) -> &[Frame] {
        &self.frames
    }
    /// Rejected commands and memory errors.
    pub fn errors(&self) -> &[&'static str] {
        &self.errors
    }
    /// Global reset requests.
    pub const fn resets(&self) -> u64 {
        self.resets
    }
    /// Remove the register aperture.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Current control register or last active image register.
    pub fn reg(&self, reg: Reg<u32>) -> u32 {
        if let Some(slot) = mask_slot(reg.offset) {
            return self.masks[slot];
        }
        self.registers
            .get(reg.offset / 4)
            .copied()
            .or_else(|| self.frames.last()?.register(reg.offset as u32))
            .unwrap_or(0)
    }
    fn put(&mut self, reg: Reg<u32>, value: u32) {
        self.registers[reg.offset / 4] = value;
    }
    fn set(&mut self, reg: Reg<u32>, value: u32) {
        self.put(reg, self.reg(reg) | value);
    }
    fn job(&mut self, slot: u8, value: u32) {
        if slot < 16 {
            self.put(r::JOB_STATE.at(usize::from(slot), 4), value);
        }
    }
    fn clear(&mut self) {
        self.registers.fill(0);
        self.masks.fill(0);
        self.programmed = 0;
        self.put(r::VERSION_INFO, self.cfg.version);
        self.put(r::FIFO_STAT, 1);
        self.put(r::JOB_EMPTYSLOT_NUM, 16);
        self.ready.clear();
        self.flight = None;
        self.reset = None;
    }
    /// Change a fault condition or latch status.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Stall(v) => self.faults.stall = v,
            Fault::Reset(v) => self.faults.reset = v,
            Fault::Mute(v) => self.faults.mute = v,
            Fault::LoseCompletion(v) => self.faults.lose = v,
            Fault::Interrupt(v) => self.set(r::INTC_PEND, v & r::INTERRUPTS),
            Fault::Completion(ids) => self.set(r::JOB_INT_ID, u32::from(ids)),
            Fault::Collapse => self.clear(),
            Fault::Protection(fault) => self.monitor.inject(fault),
            Fault::Ignore(off) => self.faults.ignore = off,
            Fault::State(slot, state) => self.job(slot, state as u32),
            Fault::Version(word) => self.put(r::VERSION_INFO, word),
        }
    }
    fn reject(&mut self, message: &'static str) {
        self.errors.push(message);
        self.set(r::INTC_PEND, 1 << 17);
    }
    fn descriptor(&self) -> Decoded<Descriptor> {
        let header = self.reg(r::JOB_HEADER);
        let slot = (header & 15) as u8;
        let priority = (header >> 4) as u8;
        let address = BusAddr(u64::from(self.reg(r::JOB_BASEADDR)));
        let count = self.reg(r::JOB_SFRNUM);
        if header >= 64
            || self.reg(r::JOB_STATE.at(usize::from(slot), 4)) != 0
            || self.reg(r::JOB_INT_ID) & (1 << slot) != 0
            || self.reset.is_some()
        {
            return Err("occupied job slot");
        }
        if !address.is_aligned(64) || count == 0 || count > 2048 || count & 7 != 0 {
            return Err("invalid command dimensions");
        }
        self.maps
            .commands()
            .range(address.0, u64::from(count) * 8)
            .map_err(|_| "unmapped command list")?;
        let protection = self.masks[usize::from(slot)];
        if (self.programmed & (1 << slot) != 0) != self.monitor.engine()
            || (protection != 0 && !self.monitor.engine())
        {
            return Err("missing secure job grant or slot mask");
        }
        Ok(Descriptor {
            slot,
            priority,
            address,
            protection,
            count,
        })
    }
    fn schedule(&mut self, now: Instant) {
        if self.flight.is_some() || self.reset.is_some() || self.reg(r::INTC_PEND) != 0 {
            return;
        }
        let Some((i, _)) = self
            .ready
            .iter()
            .enumerate()
            .min_by_key(|(_, p)| 3 - p.priority)
        else {
            self.put(r::FIFO_STAT, 1);
            return;
        };
        let descriptor = self.ready.remove(i);
        self.job(descriptor.slot, 3);
        self.flight = Some(Flight {
            descriptor,
            at: now + self.cfg.frame,
        });
    }
    fn push(&mut self, cx: &mut Ctx) {
        match self.descriptor() {
            Ok(d) => {
                self.programmed &= !(1 << d.slot);
                self.put(r::FIFO_STAT, 0);
                self.put(
                    r::JOB_EMPTYSLOT_NUM,
                    self.reg(r::JOB_EMPTYSLOT_NUM).saturating_sub(1),
                );
                self.job(d.slot, 1);
                self.ready.push(d);
                self.schedule(cx.now());
                if let Some(at) = self.next() {
                    cx.wake_at(at);
                }
            }
            Err(e) => self.reject(e),
        }
    }
    fn next(&self) -> Option<Instant> {
        if let Some(at) = self.reset {
            return (!self.faults.reset).then_some(at);
        }
        if self.faults.stall || self.reg(r::INTC_PEND) != 0 {
            return None;
        }
        self.flight.as_ref().map(|f| f.at)
    }
    fn advance(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if let Some(at) = self.reset {
            if !self.faults.reset && at <= cx.now() {
                self.clear();
            }
            return self.next();
        }
        while self.next().is_some_and(|at| at <= cx.now()) {
            let f = self.flight.take()?;
            let d = f.descriptor;
            match decode::execute(
                cx,
                d,
                self.maps.image(false),
                self.maps.image(true),
                self.cfg,
            ) {
                Ok(frame) => {
                    self.frames.push(frame);
                    self.job(d.slot, 0);
                    if !self.faults.lose {
                        self.set(r::JOB_INT_ID, 1 << d.slot);
                    }
                    self.put(r::JOB_EMPTYSLOT_NUM, self.reg(r::JOB_EMPTYSLOT_NUM) + 1);
                    self.schedule(f.at);
                }
                Err(e) => self.reject(e),
            }
        }
        self.next()
    }
}

impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.reg(Reg::new(off))
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, value: u32) {
        if self.faults.ignore == Some(off) {
            return;
        }
        let reg = Reg::new(off);
        if let Some(slot) = mask_slot(off) {
            if self.monitor.engine() && self.reg(r::JOB_STATE.at(slot, 4)) == 0 {
                self.programmed |= 1 << slot;
                self.masks[slot] = value;
            } else {
                self.reject("secure mask without grant or idle slot");
            }
        } else if reg == r::SOFT_RESET && value == 3 {
            self.resets += 1;
            self.put(r::FIFO_STAT, 0);
            self.reset = Some(cx.now() + self.cfg.reset);
            if let Some(at) = self.next() {
                cx.wake_at(at);
            }
        } else if reg == r::JOB_INT_ID || reg == r::INTC_PEND {
            self.put(reg, self.reg(reg) & !value);
        } else if reg == r::JOB_PUSH && value == 1 {
            self.push(cx);
        } else if [r::JOB_HEADER, r::INTEN, r::JOB_BASEADDR, r::JOB_SFRNUM].contains(&reg) {
            self.put(reg, value);
        } else {
            self.reject("unexpected control write");
        }
    }
}
impl smccc_model::Endpoint for Model {
    fn input(&mut self, registers: smccc::Registers) {
        self.monitor.input(registers);
    }
    fn output(&self) -> smccc::Registers {
        self.monitor.output()
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if off == MONITOR + smccc_model::COMPLETE.offset && w == Width::W32 {
            return u64::from(self.monitor.complete());
        }
        if let Some(value) = self.presence.guard(off, w) {
            return value;
        }
        self.read_dwords(cx, off, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if off == MONITOR && w == Width::W32 {
            // The monitor is outside the engine aperture. After removal
            // an independently isolated engine can still be released.
            let idle = !self.presence.is_present()
                || self.reset.is_none() && self.flight.is_none() && self.ready.is_empty();
            self.monitor.enter(v as u32, idle);
        } else if self.presence.accepts(off, w) {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        self.advance(cx)
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && !self.faults.mute
            && (self.reg(r::JOB_INT_ID) != 0 || self.reg(r::INTC_PEND) & self.reg(r::INTEN) != 0)
    }
}

/// Absolute resource provider with delayed or failed acknowledgements.
#[derive(Debug, Default)]
pub struct Power {
    /// Latest requested grant, including interrupted ones.
    pub vote: Vote,
    /// Complete request history.
    pub log: Vec<Vote>,
    /// Time to acknowledge.
    pub delay: Duration,
    /// Fail after applying the next request.
    pub failure: Option<Kind>,
}
impl Resources for Power {
    async fn set<H: Sleep + Diag + ?Sized>(&mut self, h: &H, vote: Vote) -> Result<(), Kind> {
        self.vote = vote;
        self.log.push(vote);
        wait::delay(h, self.delay).await;
        self.failure.take().map_or(Ok(()), Err)
    }
}
