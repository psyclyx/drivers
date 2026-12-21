//! Samsung GDC register model. The Pablo queue fetches the live
//! command image, then the processor decodes channel registers and
//! samples the simulated bus. Interpolation is a bilinear reference.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
use blit_model::{Mappings, Sample};
use exynos_gdc::{Masks, Revision, regs};
use hw::{DmaBuffer, Instant, Reg};
use pablo_cmdq_model::{self as q, Engine, Registers, Shot};
use sim::{Ctx, Device, Width};
use std::vec::Vec;

mod render;
mod surface;
pub use pablo_cmdq_model::Fault;

/// Independent device parameters.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Device-side IP revision, bus setup and frame timings.
    pub queue: q::ModelConfig,
    /// Fractional bits assumed in the signed displacement fields for
    /// reference rendering. A calibration can select 0 through 23.
    pub displacement_fraction: u8,
    /// Maximum pixels collected for one output streamed to a peer.
    pub stream_limit: usize,
}
impl ModelConfig {
    /// Set a simulated revision and the corresponding loader hardware.
    #[must_use]
    pub fn new(revision: Revision) -> Self {
        Self {
            queue: q::ModelConfig {
                version: revision as u32,
                addressing: revision.addressing(),
                loader_gate: revision.loader().map(|_| regs::LOADER_RDMA),
                ..q::ModelConfig::default()
            },
            displacement_fraction: 8,
            stream_limit: 4096 * 3072,
        }
    }
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self::new(Revision::V1011)
    }
}

/// Processor diagnostics. Command and loader faults are reported
/// separately by the Pablo queue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Unsupported packing or inconsistent channel configuration.
    Format,
    /// Invalid crop, scale or reconstructed coordinates.
    Geometry,
    /// Misprogrammed pointer, pitch or plane length.
    Address,
    /// Compressed transformation requires an external reference codec.
    Codec,
    /// Frame exceeds the configured stream capture limit.
    Overflow,
}
type Result<T> = core::result::Result<T, Error>;
impl From<blit_model::Error> for Error {
    fn from(_: blit_model::Error) -> Self {
        Self::Address
    }
}

struct Processor {
    cfg: ModelConfig,
    maps: Mappings,
    stream: Vec<Sample>,
    error: Option<Error>,
}
impl Engine for Processor {
    fn reset(&mut self) {
        self.stream.clear();
        self.error = None;
    }
    fn execute(&mut self, cx: &mut Ctx, registers: &Registers, shot: Shot) -> Masks {
        self.stream.clear();
        self.error = self.process(cx, registers, shot).err();
        let mut flags = Masks::default();
        match self.error {
            Some(Error::Codec) => flags.auxiliary = 2,
            Some(Error::Overflow) => flags.pipeline = 1 << 23,
            Some(Error::Address | Error::Format | Error::Geometry) => flags.pipeline = 1 << 15,
            None => (),
        }
        flags
    }
}

/// Queue, channel mappings and most recent reference output.
pub struct Model(q::Model<Processor>);
impl Model {
    /// Construct a device without DMA mappings.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self(q::Model::with_engine(
            cfg.queue,
            Processor {
                cfg,
                maps: Mappings::default(),
                stream: Vec::new(),
                error: None,
            },
        ))
    }
    /// Current model settings.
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
    /// Samples sent through the output FIFO, in row-major order.
    #[must_use]
    pub fn stream(&self) -> &[Sample] {
        &self.0.engine().stream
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
