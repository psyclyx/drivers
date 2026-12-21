//! Qualcomm R3 register DMA, writeback and bus model.
//!
//! Map two windows on the same simulator. MDSS starts at zero. VBIF
//! starts at [VBIF_BASE]. Register every simulated allocation with
//! [Model::map] before exposing its address to the driver. Command decoding
//! and address generation consume the MMIO image and command RAM directly.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod engine;
mod render;
use blit_model::Domains;
use core::time::Duration;
use hw::{Diag, DmaBuffer, Instant, Kind, Reg, Sleep, time::us, wait};
use qcom_rotator::{Queue, Resources, Vote, regs as r};
pub use render::{Frame, Transfer};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::{BTreeMap, VecDeque};

/// Synthetic location of the second aperture within the simulator.
pub const VBIF_BASE: usize = 1 << 20;

/// Simulated identity and event timing.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// MDSS major, minor and step.
    pub mdss: u32,
    /// ROTTOP revision.
    pub top: u32,
    /// Time to execute one operation, including a timestamp fill.
    pub frame: Duration,
    /// Delay before XIN halt or resume acknowledgement.
    pub halt: Duration,
    /// Maximum linear pixel iterations for one job.
    pub pixels: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            mdss: 0x5002_0001,
            top: 0x1001_0000,
            frame: us(40),
            halt: us(4),
            pixels: 16 * 1024 * 1024,
        }
    }
}

/// Controllable failure and interrupt sources.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Freeze frame completion until reset.
    Stall(bool),
    /// Keep the previous XIN acknowledgement.
    Halt(bool),
    /// Ignore deassertion of the reset override.
    Reset(bool),
    /// Drop the IRQ edge and latch on subsequent completions.
    Mute(bool),
    /// Force an unexpected power event.
    Collapse,
    /// Set a queue's completion counter.
    Counter(Queue, u16),
    /// Assert register DMA interrupts.
    Interrupt(u32),
    /// Report a core status error.
    Core,
    /// Report UBWC decode and encode faults.
    Compression(u32, u32),
    /// Latch a VBIF error mask.
    Bus(u32),
    /// Ignore writes to a specific simulator offset, or resume writes.
    Ignore(Option<usize>),
}
#[derive(Default)]
struct Controls {
    stall: bool,
    halt: bool,
    reset: bool,
    mute: bool,
    ignore: Option<usize>,
}

#[derive(Debug, Default)]
struct Registers(BTreeMap<usize, u32>);
impl Registers {
    fn get(&self, offset: usize) -> u32 {
        self.0.get(&offset).copied().unwrap_or(0)
    }
    fn put(&mut self, offset: usize, n: u32) {
        self.0.insert(offset, n);
    }
    fn read(&self, r: Reg<u32>) -> u32 {
        self.get(r.offset)
    }
    fn write(&mut self, r: Reg<u32>, n: u32) {
        self.put(r.offset, n);
    }
    fn set(&mut self, r: Reg<u32>, bits: u32) {
        self.write(r, self.read(r) | bits);
    }
    fn clear(&mut self, r: Reg<u32>, bits: u32) {
        self.write(r, self.read(r) & !bits);
    }
}
#[derive(Clone, Copy)]
struct Packet {
    queue: usize,
    descriptor: u32,
    start: usize,
    words: usize,
}
impl Packet {
    const fn external(self) -> bool {
        self.descriptor & (1 << 27) != 0
    }
    const fn interrupt(self) -> u32 {
        let n = self.descriptor >> 30;
        if n == 0 {
            0
        } else {
            1 << ((n - 1) + 8 * self.queue as u32)
        }
    }
}
struct Flight {
    packet: Option<Packet>,
    at: Instant,
}

/// One rotator with two independent priority banks.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    regs: Registers,
    maps: Domains,
    faults: Controls,
    queues: [VecDeque<Packet>; 2],
    flight: Option<Flight>,
    reset_at: Option<Instant>,
    halt_at: Option<Instant>,
    triggered: bool,
    frames: Vec<Frame>,
    descriptors: Vec<(Queue, u32)>,
    errors: Vec<&'static str>,
    resets: u64,
}
impl Model {
    /// Powered, idle engine in the firmware-reset state.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = Registers::default();
        regs.write(r::MDSS_HW_VERSION, cfg.mdss);
        regs.write(r::ROTTOP_HW_VERSION, cfg.top);
        regs.write(r::SSPP_TPG_RGB_MAPPING, 1);
        Self {
            cfg,
            presence: Presence::new(VBIF_BASE + r::VBIF_BYTES),
            regs,
            maps: Domains::default(),
            faults: Controls::default(),
            queues: Default::default(),
            flight: None,
            reset_at: None,
            halt_at: None,
            triggered: false,
            frames: Vec::new(),
            descriptors: Vec::new(),
            errors: Vec::new(),
            resets: 0,
        }
    }
    /// Immutable simulation parameters.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Add an allocation from this simulator to the DMA translation table.
    pub fn map(&mut self, d: &impl DmaBuffer) -> blit_model::Result<()> {
        self.maps.map(d, false)
    }
    /// Register device-only storage. Ordinary images and timestamps
    /// must use disjoint mappings.
    pub fn map_protected(&mut self, d: &impl DmaBuffer) -> blit_model::Result<()> {
        self.maps.map(d, true)
    }
    /// Disconnect both register windows and stop the engine.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Assert the display start signal for an armed external descriptor.
    pub fn flush(&mut self, cx: &mut Ctx) -> bool {
        if !self
            .queues
            .iter()
            .any(|q| q.front().is_some_and(|p| p.external()))
        {
            return false;
        }
        self.triggered = true;
        cx.wake_at(cx.now());
        true
    }
    /// Completed operations, including software timestamp writes.
    pub fn frames(&self) -> &[Frame] {
        &self.frames
    }
    /// Recorded doorbells in submission order.
    pub fn descriptors(&self) -> &[(Queue, u32)] {
        &self.descriptors
    }
    /// Detected protocol and DMA errors.
    pub fn errors(&self) -> &[&'static str] {
        &self.errors
    }
    /// Successful reset releases.
    pub const fn resets(&self) -> u64 {
        self.resets
    }
    /// Observe an MDSS dword without bus effects.
    pub fn mdss(&self, reg: Reg<u32>) -> u32 {
        self.regs.read(reg)
    }
    /// Observe a VBIF dword without bus effects.
    pub fn vbif(&self, reg: Reg<u32>) -> u32 {
        self.regs.get(VBIF_BASE + reg.offset)
    }
    /// Seed simulated parent-owned registers without bus effects.
    pub fn seed(&mut self, offset: usize, value: u32) {
        self.regs.put(offset, value);
    }
    /// Set an injected condition or latch a fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Stall(v) => self.faults.stall = v,
            Fault::Halt(v) => self.faults.halt = v,
            Fault::Reset(v) => self.faults.reset = v,
            Fault::Mute(v) => self.faults.mute = v,
            Fault::Ignore(off) => self.faults.ignore = off,
            Fault::Collapse => {
                self.cancel();
                self.regs.write(r::SSPP_TPG_RGB_MAPPING, 1);
                self.regs.write(r::REGDMA_OP_MODE, 0);
            }
            Fault::Counter(q, n) => self.regs.write(r::ROT_CNTR.at(q as usize, 4), u32::from(n)),
            Fault::Interrupt(bits) => self.regs.set(r::REGDMA_INT_STATUS, bits),
            Fault::Core => self.regs.set(r::ROTTOP_STATUS, 1 << 8),
            Fault::Compression(a, b) => {
                self.regs.write(r::SSPP_UBWC_ERROR_STATUS, a);
                self.regs.write(r::WB_UBWC_ERROR_STATUS, b);
            }
            Fault::Bus(bits) => self.regs.put(VBIF_BASE + r::VBIF_XIN_SRC_ERR.offset, bits),
        }
    }
}

impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.regs.get(off)
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, value: u32) {
        if self.faults.ignore == Some(off) {
            return;
        }
        if off >= VBIF_BASE {
            self.write_bus(cx, off - VBIF_BASE, value);
        } else {
            self.write_core(cx, off, value);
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
        self.advance(cx)
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && ((self.mdss(r::REGDMA_INT_STATUS) & self.mdss(r::REGDMA_INT_EN)) != 0
                || (self.mdss(r::ROTTOP_INTR_STATUS) & self.mdss(r::ROTTOP_INTR_EN)) != 0)
    }
}

/// Clock and interconnect provider with controllable acknowledgement.
#[derive(Debug, Default)]
pub struct Power {
    /// Latest absolute request, including interrupted calls.
    pub vote: Vote,
    /// History of requests.
    pub log: Vec<Vote>,
    /// Acknowledgement latency.
    pub delay: Duration,
    /// Fail the next request after applying it.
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
