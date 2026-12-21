//! Frame validation and register generation. See Samsung GDC
//! `camerapp_hw_gdc_update_param`, including scale, DMA and VOTF.
use crate::{Image, Invalid, Result, Revision, Scale, Target, Warp, error::queue, regs as r};
use blit::{Access, Layout, Plan};
use hw::{BusAddr, DmaBuffer};
use pablo_cmdq::{
    self as q, Program, Sink,
    dma::{self, Channel},
};

/// One frame, borrowing its optional displacement grid only through
/// submission. Pixel memory stays under [blit::Pool] ownership.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Job<'a> {
    /// Frame identity echoed by hardware.
    pub id: u16,
    /// Full input and selected crop.
    pub source: Image,
    /// Consume the DMA input via a preconfigured VOTF service.
    pub virtual_input: bool,
    /// Output route, size and format.
    pub destination: Target,
    /// Displacement and scaling reference.
    pub warp: Warp<'a>,
}
impl<'a> Job<'a> {
    /// A memory-to-memory operation with ordinary DMA reads.
    #[inline]
    #[must_use]
    pub const fn new(id: u16, source: Image, destination: Image, warp: Warp<'a>) -> Self {
        Self {
            id,
            source,
            virtual_input: false,
            destination: Target::Memory(destination),
            warp,
        }
    }
    /// Validate geometry, pitch, compression and correction samples.
    /// Return input and optional writeback storage requirements.
    pub fn layouts(&self, revision: Revision) -> Result<(Layout, Option<Layout>)> {
        let c = Command::new(*self, revision)?;
        Ok((c.source, c.destination))
    }
    /// Exact C-loader allocation for a valid job on a supported revision.
    pub fn loader_bytes(&self, revision: Revision) -> Result<usize> {
        revision
            .loader()
            .ok_or(Invalid::Queue(q::Invalid::Config))?;
        q::loader_bytes(&Command::new(*self, revision)?).map_err(queue)
    }
}
pub(crate) struct Command<'a> {
    revision: Revision,
    job: Job<'a>,
    scale: Scale,
    source: Layout,
    destination: Option<Layout>,
    input: [BusAddr; 4],
    output: [BusAddr; 4],
}
impl<'a> Command<'a> {
    pub(crate) fn new(job: Job<'a>, revision: Revision) -> Result<Self> {
        let scale = Scale::new(revision, &job.source, &job.destination, job.warp)?;
        let layout = |i: Image| i.format.layout(revision, i.width, i.height);
        let source = layout(job.source)?;
        let destination = match job.destination {
            Target::Memory(i) | Target::Virtual(i) => Some(layout(i)?),
            Target::Stream { .. } => None,
        };
        if !matches!(job.warp, Warp::Bypass) {
            job.warp.grid().check()?;
        }
        Ok(Self {
            revision,
            job,
            scale,
            source,
            destination,
            input: [BusAddr(0); 4],
            output: [BusAddr(0); 4],
        })
    }
    #[inline]
    pub(crate) fn bind<D: DmaBuffer, const N: usize>(
        &mut self,
        plan: &mut Plan<'_, D, N, 1>,
    ) -> Result<()> {
        self.input = plan
            .image(self.job.source.storage, self.source, Access::Read)
            .map_err(Invalid::Buffer)?
            .segments
            .map(|s| s.addr);
        if let Some(layout) = self.destination {
            self.output = plan
                .image(self.job.destination.image().storage, layout, Access::Write)
                .map_err(Invalid::Buffer)?
                .segments
                .map(|s| s.addr);
        }
        Ok(())
    }

    fn core(&self, out: &mut impl Sink) -> q::Result<()> {
        let src = self.job.source;
        let dst = self.job.destination.image();
        let a = src.format.pixel;
        let b = dst.format.pixel;
        let bypass = matches!(self.job.warp, Warp::Bypass);
        let packing = u32::from(a.code().vertical() == 2)
            | (a.packing() << 1)
            | (b.packing() << 3)
            | (u32::from(a.mono()) << 5)
            | (u32::from(bypass) << 6);
        out.write(r::YUV_FORMAT, packing)?;
        out.write(
            r::COMPRESSOR,
            src.format.compressor() | (dst.format.compressor() << 8),
        )?;
        out.write(r::CONFIG, 0)?;
        out.write(r::BOUNDARY_OPTION, 1)?;
        out.write(r::GRID_MODE, u32::from(self.job.warp.output()))?;
        let crop = src.crop;
        let pair = |[x, y]: [u32; 2]| x | (y << 16);
        let scale = self.scale;
        out.write(r::INPUT_ORG_SIZE, pair([src.width, src.height]))?;
        out.write(r::INPUT_CROP_SIZE, pair([crop.width(), crop.height()]))?;
        out.write(
            r::INPUT_CROP_START,
            pair([crop.x1.cast_unsigned(), crop.y1.cast_unsigned()]),
        )?;
        out.write(r::OUT_CROP_SIZE, pair([dst.width, dst.height]))?;
        out.write(r::OUT_CROP_START, pair(scale.offset))?;
        out.write(r::SCALE, pair(scale.factors))?;
        out.write(r::SCALE_SHIFTER, scale.shift[0] | (scale.shift[1] << 4))?;
        out.write(r::INV_SCALE, pair(scale.inverse))?;
        out.write(r::OUT_SCALE, pair(scale.step))?;
        out.write(r::INTERPOLATION, 0x23)?;
        let max = if a.packing() == 0 { 255 } else { 1023 };
        out.write(r::LUMA_MINMAX, max << 16)?;
        out.write(r::CHROMA_MINMAX, max << 16)?;
        if self.revision.wide() {
            out.write(
                r::OUTPUT_SELECT,
                if self.destination.is_some() { 1 } else { 6 },
            )?;
        }
        let grid = self.job.warp.grid();
        out.consecutive(r::GRID_DX, grid.horizontal)?;
        out.consecutive(r::GRID_DY, grid.vertical)
    }
    fn pitch(&self, image: Image, layout: Layout, plane: usize) -> [u32; 2] {
        let header = match image.format.compression {
            None => 0, // S10B uses the side address but an implicit pitch.
            Some(c) if self.revision == Revision::V1011 && !c.lossless() => {
                sbwc::header_stride(image.width)
            }
            Some(_) => layout.pitch[plane + 2],
        };
        [layout.pitch[plane], header]
    }
    fn reader(&self, out: &mut impl Sink, uv: bool) -> q::Result<()> {
        let i = self.job.source;
        let f = i.format;
        let p = usize::from(uv);
        let c = Channel::new(
            if uv { r::READ_UV } else { r::READ_Y },
            self.revision.addressing(),
        )?;
        let enabled = !uv || !f.pixel.mono();
        let [pitch, header] = self.pitch(i, self.source, p);
        c.write(out, dma::COMP_CONTROL, f.compression_control())?;
        c.write(out, dma::DATA_FORMAT, f.pixel.code().field())?;
        c.write(out, dma::COMP_LOSSY, f.quality())?;
        c.write(out, dma::WIDTH, i.width)?;
        c.write(
            out,
            dma::HEIGHT,
            if uv {
                i.height / f.pixel.code().vertical()
            } else {
                i.height
            },
        )?;
        c.write(out, dma::IMG_STRIDE, pitch)?;
        c.write(out, dma::HEADER_STRIDE, header)?;
        c.write(
            out,
            dma::VOTF_EN,
            u32::from(self.job.virtual_input && enabled),
        )?;
        c.image(out, 0, 0, self.input[p])?;
        c.header(out, 0, 0, self.input[p + 2])?;
        c.write(out, dma::ENABLE, u32::from(enabled))
    }
    fn writer(&self, out: &mut impl Sink) -> q::Result<()> {
        let c = Channel::new(r::WRITE, self.revision.addressing())?;
        let i = self.job.destination.image();
        let f = i.format;
        let votf = matches!(self.job.destination, Target::Virtual(_));
        c.write(out, dma::DATA_FORMAT, f.pixel.code().field())?;
        c.write(out, dma::MONO_MODE, u32::from(f.pixel.mono()))?;
        c.write(out, dma::COMP_CONTROL, f.compression_control())?;
        c.write(out, dma::COMP_LOSSY, f.quality())?;
        c.write(out, dma::WIDTH, i.width)?;
        c.write(out, dma::HEIGHT, i.height)?;
        for n in 0..2u8 {
            let p = usize::from(n);
            let [pitch, header] = self.destination.map_or([0; 2], |l| self.pitch(i, l, p));
            c.write(out, dma::IMG_STRIDE.at(p, 4), pitch)?;
            c.write(out, dma::HEADER_STRIDE.at(p, 4), header)?;
            c.image(out, n, 0, self.output[p])?;
            c.header(out, n, 0, self.output[p + 2])?;
        }
        c.write(out, dma::VOTF_EN, if votf { 3 } else { 0 })?;
        if self.revision != Revision::V1120 {
            c.write(out, dma::BUSINFO, if votf { 0x40 } else { 0 })?;
        }
        c.write(out, dma::ENABLE, u32::from(self.destination.is_some()))
    }
}
impl Program for Command<'_> {
    fn emit(&self, out: &mut impl Sink) -> q::Result<()> {
        self.core(out)?;
        self.reader(out, false)?;
        self.reader(out, true)?;
        self.writer(out)
    }
}
