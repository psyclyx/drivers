//! One typed ISP frame compiled to a common Pablo command.

use crate::{
    Block, Invalid, Lookup, Radial, Result, Sensor, Size, Table,
    dma::{Channels, Resolver, Sizing},
    error::queue,
    mcfp, rgbp, yuvp,
};
use hw::Reg;
use pablo_cmdq::{self as q, Paths, Sink};

/// One job addresses exactly one physical processor.
#[derive(Debug, Clone, Copy)]
pub enum Stage<'a> {
    /// Bayer to live or memory-backed YUV.
    Rgbp(&'a rgbp::Frame),
    /// Current and optional reference frames.
    Mcfp(&'a mcfp::Frame),
    /// Live or memory-backed YUV with optional auxiliary inputs.
    Yuvp(&'a yuvp::Frame),
}
impl Stage<'_> {
    /// Raster entering this processor.
    #[must_use]
    pub const fn size(self) -> Size {
        match self {
            Self::Rgbp(f) => f.source,
            Self::Mcfp(f) => f.size,
            Self::Yuvp(f) => f.size,
        }
    }
    /// Expected IP for this stage.
    #[must_use]
    pub const fn block(self) -> Block {
        match self {
            Self::Rgbp(_) => Block::Rgbp,
            Self::Mcfp(_) => Block::Mcfp,
            Self::Yuvp(_) => Block::Yuvp,
        }
    }
}

/// Frame ID, DMA routing and IP-local calibration. All references are
/// released immediately after successful or failed submission.
#[derive(Debug, Clone, Copy)]
pub struct Job<'a> {
    /// ID shared with the hardware completion event.
    pub id: u16,
    /// Typed processor program.
    pub stage: Stage<'a>,
    /// Sensor sampling geometry. Omit for unity sampling without a crop.
    pub sensor: Option<Sensor>,
    /// Trusted tuning supplied by the caller, in hardware write order.
    pub tables: &'a [Table<'a>],
    /// Ordered RAM writes, after tuning and before the frame starts.
    pub lookups: &'a [Lookup<'a>],
}
impl<'a> Job<'a> {
    /// A single frame with the stage's default bypass settings.
    #[must_use]
    pub const fn new(id: u16, stage: Stage<'a>) -> Self {
        Self {
            id,
            stage,
            sensor: None,
            tables: &[],
            lookups: &[],
        }
    }
    /// Check routes, tuning windows and layout arithmetic. Mappings
    /// and current ownership are checked at submission.
    pub fn loader_bytes(self) -> Result<usize> {
        let command = Command::new(self, &mut Sizing)?;
        q::loader_bytes(&command).map_err(queue)
    }
}

pub(crate) struct Command<'a> {
    job: Job<'a>,
    channels: Channels,
    gates: &'static [Reg<u32>],
    paths: Paths,
    radial: Radial,
    grid: Option<rgbp::Grid>,
}
impl<'a> Command<'a> {
    pub(crate) fn new(job: Job<'a>, plan: &mut impl Resolver) -> Result<Self> {
        for t in job.tables {
            t.check(job.stage.block())?;
        }
        for l in job.lookups {
            l.check(job.stage.block())?;
        }
        let size = job.stage.size();
        let sensor = job.sensor.unwrap_or_else(|| Sensor::native(size));
        let radial = sensor.radial(job.stage.block(), size)?;
        let grid = match job.stage {
            Stage::Rgbp(f) => f.shading.map(|s| s.grid(sensor, size)).transpose()?,
            _ => None,
        };
        let mut channels = Channels::default();
        let (paths, gates) = match job.stage {
            Stage::Rgbp(f) => (f.bind(&mut channels, plan)?, rgbp::GATES),
            Stage::Mcfp(f) => (f.bind(&mut channels, plan)?, mcfp::GATES),
            Stage::Yuvp(f) => (f.bind(&mut channels, plan)?, yuvp::GATES),
        };
        if !channels.valid(gates) {
            return Err(Invalid::Route.into());
        }
        Ok(Self {
            job,
            channels,
            gates,
            paths,
            radial,
            grid,
        })
    }
    pub(crate) const fn frame(&self) -> q::Frame {
        q::Frame {
            id: self.job.id,
            count: 1,
            paths: self.paths,
        }
    }
}

impl q::Program for Command<'_> {
    fn emit(&self, out: &mut impl Sink) -> q::Result<()> {
        match self.job.stage {
            Stage::Rgbp(f) => f.program(out, self.job.tables)?,
            Stage::Mcfp(f) => f.program(out, self.job.tables)?,
            Stage::Yuvp(f) => f.program(out, self.job.tables)?,
        }
        for l in self.job.lookups {
            l.emit(out)?;
        }
        if let Some(grid) = self.grid {
            grid.emit(out)?;
        }
        self.radial.emit(out, self.job.stage.block())?;
        self.channels.emit(out, self.job.stage.block(), self.gates)
    }
}

pub(crate) const fn paths(live_in: bool, live_out: bool) -> Paths {
    Paths {
        input: [live_in, false],
        output: [live_out, false],
        synchronize: live_in,
    }
}

pub(crate) fn fifo(
    out: &mut impl Sink,
    live_in: bool,
    live_out: bool,
    in_config: u32,
    out_config: u32,
    hblank: u32,
) -> q::Result<()> {
    use crate::regs as r;
    out.write(r::INPUT_CONFIG, in_config)?;
    out.write(r::OUTPUT_CONFIG, out_config)?;
    out.consecutive(r::INPUT_VBLANK, &[32, hblank])?;
    out.consecutive(r::OUTPUT_VBLANK, &[32, hblank])?;
    out.write(r::INPUT, u32::from(live_in))?;
    out.write(r::OUTPUT, u32::from(live_out))
}
