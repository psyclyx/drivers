//! Register-driven Samsung camera backend.
//!
//! [Model] wraps the common Pablo command-queue and C-loader simulator.
//! Feed a normalized Bayer or YUV frame per live input, map every DMA
//! buffer and collect outgoing YUV frames with [Model::take_output].
//! The transport, register checks and memory layouts are independent of
//! the job encoder. The image processing approximates the algorithms
//! and does not interpret private tuning curves.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use blit_model::{Mappings, Sample};
use exynos_be::{Bank, Block, Layout, Masks, Ram, regs};
use hw::{DmaBuffer, Instant, Reg};
use pablo_cmdq_model::{self as q, Engine, Registers, Shot};
use sim::{Ctx, Device, Width};
use std::collections::VecDeque;

mod decode;
mod lookup;
mod mcfp;
mod rgbp;
mod yuvp;
use decode::Decoder;
pub use decode::Transfer;
pub use pablo_cmdq_model::Fault;

/// One backend processor.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Register set to decode.
    pub block: Block,
    /// Interrupt convention.
    pub interrupts: Layout,
    /// Device identity, reset timing, loader address and delays.
    pub queue: q::ModelConfig,
    /// Per-frame pixel budget to bound host allocations.
    pub limit: usize,
}
impl ModelConfig {
    /// Set the matching version and require FIFO credit for live input.
    #[must_use]
    pub fn new(block: Block) -> Self {
        Self {
            block,
            interrupts: Layout::Samsung,
            queue: q::ModelConfig {
                version: block.version(),
                loader_gate: Some(regs::LOADER),
                manual_input: true,
                ..q::ModelConfig::default()
            },
            limit: 4096 * 3072,
        }
    }
}

/// A malformed transaction or unavailable live frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Invalid plane extent or scaling ratio.
    Geometry,
    /// Unsupported or inconsistent sample layout.
    Packing,
    /// Frame bigger than the model's per-frame budget.
    Overflow,
    /// Outside registered memory or overlapping an active writer.
    Address,
    /// FIFO full, mismatched frame shape or incorrect live routing.
    Stream,
    /// Invalid mixer references, mode or motion grid.
    History,
    /// High-frequency stream mismatch.
    Detail,
    /// Invalid processing controls.
    Register,
}
impl From<blit_model::Error> for Error {
    fn from(error: blit_model::Error) -> Self {
        match error {
            blit_model::Error::Address => Self::Address,
            blit_model::Error::Extent => Self::Geometry,
            blit_model::Error::Format => Self::Packing,
        }
    }
}
/// Model result.
pub type Result<T> = core::result::Result<T, Error>;

/// Output of the primary live FIFO and any associated line credits.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Live {
    /// Command frame ID.
    pub id: u16,
    /// Pixel columns.
    pub width: u32,
    /// Rows.
    pub height: u32,
    /// Row-major Y, Cb, Cr and opaque alpha.
    pub pixels: Vec<Sample>,
    /// Number of complete high-frequency lines written on the virtual link.
    pub detail_lines: u32,
}
enum Input {
    Bayer(Vec<u16>),
    Yuv(Vec<Sample>),
}
type Size = [u32; 2];
type Frames = VecDeque<(Size, Input)>;

fn count([width, height]: Size, limit: usize) -> Result<usize> {
    if !(16..=8192).contains(&width) || !(16..16384).contains(&height) || (width | height) & 1 != 0
    {
        return Err(Error::Geometry);
    }
    let len = (width * height) as usize;
    if len > limit {
        return Err(Error::Overflow);
    }
    Ok(len)
}

struct Processor {
    cfg: ModelConfig,
    maps: Mappings,
    input: Frames,
    output: VecDeque<Live>,
    transfers: Vec<Transfer>,
    error: Option<Error>,
    tables: lookup::Tables,
}

impl Processor {
    fn run(&mut self, cx: &mut Ctx, regs: &Registers, shot: Shot) -> Result<Masks> {
        self.transfers.clear();
        let mut decoder = Decoder {
            regs,
            maps: &self.maps,
            cfg: self.cfg,
            transfers: &mut self.transfers,
        };
        let (input, output) = decoder.fifo()?;
        if output && self.output.len() >= 8 {
            return Err(Error::Stream);
        }
        let live = if input {
            Some(self.input.pop_front().ok_or(Error::Stream)?)
        } else {
            None
        };
        let frame = match self.cfg.block {
            Block::Rgbp => decoder.rgbp(cx, live, shot.frame)?,
            Block::Mcfp => decoder.mcfp(cx, live, shot.frame)?,
            Block::Yuvp => decoder.yuvp(cx, live, shot.frame)?,
        };
        if output {
            self.output.push_back(frame);
        }
        let mut flags = Masks::default();
        if self.cfg.block == Block::Mcfp {
            flags.auxiliary = decoder.mcfp_events();
        }
        Ok(flags)
    }
}

impl Engine for Processor {
    fn reset(&mut self) {
        self.input.clear();
        self.output.clear();
        self.transfers.clear();
        self.tables = lookup::Tables::default();
        self.error = None;
    }
    fn write(&mut self, reg: Reg<u32>, value: u32) {
        if self.error.is_none() {
            self.error = self.tables.write(self.cfg.block, reg, value).err();
        }
    }
    fn execute(&mut self, cx: &mut Ctx, regs: &Registers, shot: Shot) -> Masks {
        if self.error.is_none() {
            match self.run(cx, regs, shot) {
                Ok(events) => return events,
                Err(e) => self.error = Some(e),
            }
        }
        // Synthesize a matching class of enabled pipeline fault and
        // retain the precise register/DMA diagnosis for the test.
        let bit = match self.error {
            Some(Error::Detail) => 27,
            Some(Error::Overflow) => 13,
            Some(Error::Stream) => 16,
            Some(Error::Geometry | Error::Packing) => 15,
            _ => 10,
        };
        Masks {
            pipeline: 1 << bit,
            ..Masks::default()
        }
    }
}

/// Command queue, DMA aperture and image processor in one device.
pub struct Model(q::Model<Processor>);
impl Model {
    /// Construct a device with no live frames or mappings.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self(q::Model::with_engine(
            cfg.queue,
            Processor {
                cfg,
                maps: Mappings::default(),
                input: VecDeque::new(),
                output: VecDeque::new(),
                transfers: Vec::new(),
                error: None,
                tables: lookup::Tables::default(),
            },
        ))
    }
    /// RAM contents through the last initialized word. A prefix update
    /// leaves the rest of a previously initialized table in place.
    #[must_use]
    pub fn lookup(&self, ram: Ram, bank: Bank) -> &[u32] {
        self.0.engine().tables.words(ram, bank)
    }
    /// Immutable wiring and timing.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.0.engine().cfg
    }

    fn enqueue(&mut self, size: Size, len: usize, make: impl FnOnce() -> Input) -> Result<()> {
        let engine = self.0.engine_mut();
        if engine.input.len() >= 8 || count(size, engine.cfg.limit)? != len {
            return Err(Error::Stream);
        }
        engine.input.push_back((size, make()));
        self.0.input();
        Ok(())
    }

    /// Queue one full-scale Bayer mosaic for RGBP.
    pub fn feed_bayer(&mut self, width: u32, height: u32, pixels: &[u16]) -> Result<()> {
        if self.config().block != Block::Rgbp {
            return Err(Error::Stream);
        }
        self.enqueue([width, height], pixels.len(), || {
            Input::Bayer(pixels.to_vec())
        })
    }
    /// Queue one normalized live YUV frame for MCFP or YUVP.
    pub fn feed(&mut self, width: u32, height: u32, pixels: &[Sample]) -> Result<()> {
        if self.config().block == Block::Rgbp {
            return Err(Error::Stream);
        }
        self.enqueue([width, height], pixels.len(), || {
            Input::Yuv(pixels.to_vec())
        })
    }
    /// Drain the next completed live output.
    pub fn take_output(&mut self) -> Option<Live> {
        self.0.engine_mut().output.pop_front()
    }

    /// DMA operations decoded from the most recent frame.
    #[must_use]
    pub fn transfers(&self) -> &[Transfer] {
        &self.0.engine().transfers
    }

    /// Bind image or statistics mappings to the device.
    pub fn map(&mut self, buffers: &[impl DmaBuffer]) -> blit_model::Result<()> {
        for b in buffers {
            self.0.engine_mut().maps.map(b)?;
        }
        Ok(())
    }
    /// Register the C-loader’s DMA mapping.
    pub fn map_loader(&mut self, dma: &impl DmaBuffer) {
        self.0.map_loader(dma);
    }
    /// Inject queue, completion, register or reset failures.
    pub fn inject(&mut self, fault: Fault) {
        self.0.inject(fault);
    }
    /// Remove this aperture through the queue model's presence latch.
    pub fn vanish(&mut self) {
        self.0.vanish();
    }
    /// Inspect one loaded register without side effects.
    #[must_use]
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        self.0.word(reg)
    }
    /// Completed commands in order.
    #[must_use]
    pub fn done(&self) -> &[Shot] {
        self.0.done()
    }
    /// First image-path error since reset.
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
