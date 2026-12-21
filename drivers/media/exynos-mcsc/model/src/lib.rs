//! Samsung MCSC register model. Decodes the command queue, DMA pointers,
//! filter tables and color controls, then writes the simulated bus.
//! A caller-supplied encoder can fill compressed payloads and headers.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
use blit_model::{Mappings, Sample};
use exynos_mcsc::{Masks, events::Layout, regs};
use hw::{DmaBuffer, Instant, Reg};
use pablo_cmdq_model::{self as q, Engine, Registers, Shot};
use sim::{Ctx, Device, Width};
use std::collections::VecDeque;
mod detail;
mod filter;
mod render;
mod surface;
use filter::Image;
pub use pablo_cmdq_model::Fault;
pub use surface::{Encoder, Encoding};

/// Simulation parameters.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Common queue behavior. Synchronized FIFO input is explicit by default.
    pub queue: q::ModelConfig,
    /// Maximum pixels per input, intermediate or output.
    pub limit: usize,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            queue: q::ModelConfig {
                version: regs::VERSION,
                addressing: pablo_cmdq::wire::Addressing::Bits36,
                loader_gate: Some(regs::LOADER_RDMA),
                manual_input: true,
                ..q::ModelConfig::default()
            },
            limit: 4096 * 3072,
        }
    }
}
/// Model-side diagnosis alongside hardware event latches.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Missing, extra or malformed input stream.
    Stream,
    /// Invalid processing or DMA mode.
    Format,
    /// Invalid crop, step, phase or coefficients.
    Geometry,
    /// DMA outside the declared mappings or conflicting planes.
    Address,
    /// Compressed image without an encoder or a failed encoding.
    Codec,
    /// Exceeded model storage limits.
    Overflow,
    /// Inconsistent hardware flow control.
    Flow,
    /// Missing high-frequency lines or a malformed VOTF reader.
    Detail,
}
/// Model operation result.
pub type Result<T> = core::result::Result<T, Error>;
impl From<blit_model::Error> for Error {
    fn from(_: blit_model::Error) -> Self {
        Self::Address
    }
}
struct Processor {
    cfg: ModelConfig,
    layout: Layout,
    maps: Mappings,
    input: VecDeque<(Image, u32)>,
    encoder: Option<Encoder>,
    error: Option<Error>,
}
impl Engine for Processor {
    fn reset(&mut self) {
        self.input.clear();
        self.error = None;
    }
    fn execute(&mut self, cx: &mut Ctx, registers: &Registers, shot: Shot) -> Masks {
        let mut flags = Masks::default();
        if self.error.is_none() {
            self.error = self.process(cx, registers, shot, &mut flags).err();
        }
        match self.error {
            Some(Error::Codec) => flags.auxiliary |= 1 << 9,
            Some(Error::Detail) => flags.auxiliary |= 1 << 7,
            Some(Error::Flow) => flags.auxiliary |= 1 << 8,
            Some(Error::Overflow) => flags.pipeline |= 1 << 13,
            Some(Error::Stream) => flags.pipeline |= 1 << 16,
            Some(Error::Address | Error::Format | Error::Geometry) => flags.pipeline |= 1 << 15,
            None => (),
        }
        if self.layout == Layout::WithImageReader {
            // Bit one is reserved for the separate image reader.
            // This layout has no HWFC bit. Report a transport error.
            if flags.auxiliary & (1 << 8) != 0 {
                flags.pipeline |= 1 << 27;
                flags.auxiliary &= !(1 << 8);
            }
            flags.auxiliary = (flags.auxiliary & 1) | ((flags.auxiliary & !1) << 1);
        }
        flags
    }
}
/// Device and stream endpoints for the simulated scaler.
pub struct Model(q::Model<Processor>);
impl Model {
    /// Start with an empty FIFO and no registered mappings.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self::with_interrupts(cfg, Layout::V11)
    }
    /// Model the 11.0 data path with a distinct event layout.
    pub fn with_interrupts(cfg: ModelConfig, layout: Layout) -> Self {
        Self(q::Model::with_engine(
            cfg.queue,
            Processor {
                cfg,
                layout,
                maps: Mappings::default(),
                input: VecDeque::new(),
                encoder: None,
                error: None,
            },
        ))
    }
    /// Supply one external 10-bit frame, represented as full-range samples.
    /// Up to eight frames may wait for synchronized commands.
    pub fn feed(&mut self, width: u32, height: u32, pixels: &[Sample]) -> Result<()> {
        self.feed_with_lines(width, height, pixels, 0)
    }

    /// Deliver a live frame with the acknowledged one-line detail tokens.
    /// Hold the live frame externally until the fabric completes delivery.
    /// A partial transfer raises the reader's lost-connection event.
    pub fn feed_with_lines(
        &mut self,
        width: u32,
        height: u32,
        pixels: &[Sample],
        lines: u32,
    ) -> Result<()> {
        let engine = self.0.engine_mut();
        if engine.input.len() >= 8 {
            return Err(Error::Stream);
        }
        let image = Image::new(width, height, pixels, engine.cfg.limit)?;
        engine.input.push_back((image, lines));
        self.0.input();
        Ok(())
    }
    /// Selected event layout.
    #[must_use]
    pub const fn interrupts(&self) -> Layout {
        self.0.engine().layout
    }

    /// Number of queued external rasters.
    #[must_use]
    pub fn queued(&self) -> usize {
        self.0.engine().input.len()
    }
    /// Set or remove the external block compressor.
    pub fn encoder(&mut self, encoder: Option<Encoder>) {
        self.0.engine_mut().encoder = encoder;
    }
    /// Immutable parameters.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.0.engine().cfg
    }
    /// Register one or more image buffers on the simulator bus.
    pub fn map(&mut self, buffers: &[impl DmaBuffer]) -> blit_model::Result<()> {
        for b in buffers {
            self.0.engine_mut().maps.map(b)?;
        }
        Ok(())
    }
    /// Authorize a separate C-loader mapping.
    pub fn map_loader(&mut self, dma: &impl DmaBuffer) {
        self.0.map_loader(dma);
    }
    /// Queue reset, bus and interrupt fault injection.
    pub fn inject(&mut self, fault: Fault) {
        self.0.inject(fault);
    }
    /// Remove the device. All MMIO and IRQ delivery use the single
    /// `sim::Presence` owned by the shared PABLO command queue model.
    pub fn vanish(&mut self) {
        self.0.vanish();
    }
    /// Inspect a register.
    #[must_use]
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        self.0.word(reg)
    }
    /// History of completed queue commands.
    #[must_use]
    pub fn done(&self) -> &[Shot] {
        self.0.done()
    }
    /// Most recent processing failure.
    #[must_use]
    pub const fn error(&self) -> Option<Error> {
        self.0.engine().error
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, width: Width) -> u64 {
        self.0.mmio_read(cx, off, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, width: Width, value: u64) {
        self.0.mmio_write(cx, off, width, value);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.0.tick(cx)
    }
    fn irq_asserted(&self) -> bool {
        self.0.irq_asserted()
    }
}
