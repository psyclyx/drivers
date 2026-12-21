//! Transaction preflight, register programming and DMA publication.
//! Commands are issued by the controller only after this module succeeds.
//! See mfc_core_run.c and mfc_core_cmd.c.

use crate::{
    Command, Features, Feed, Instance, Invalid, Layout, Phase, Request, Result, Route, Setup,
    Stream, Tuning, Unsupported,
    nal::{Entry, PICTURE_TAG},
    params, regs as r,
    session::{Pending, hardware},
    wire,
};
use hw::{Barrier, DmaBuffer, Mmio, Segment};
use video::Memory;
use video::{Codec, Direction, Session, Ticket};

pub(crate) struct Prepared {
    pub(crate) job: Pending,
    pub(crate) packet: Entry,
    layout: Option<Layout>,
}
pub(crate) struct Program<'a, M> {
    pub(crate) features: Features,
    pub(crate) timeout: u32,
    pub(crate) tuning: &'a [Tuning],
    pub(crate) route: Option<&'a Route<M>>,
}

// linux: mfc_core_cmd_open_inst selects the feed and, with the
// corresponding firmware capability, the secure metadata domain.
pub(crate) fn control(feed: Feed, protected: bool, features: Features) -> u32 {
    let route = match feed {
        Feed::Hardware => 1 << 1,
        Feed::Display => 3 << 1,
        Feed::Gdc | Feed::Memory => 0,
    };
    route | params::bit(protected && features.contains(Features::METADATA), 4)
}

impl<D: Memory, const N: usize> Instance<D, N> {
    fn staged_input(&self, t: Ticket, packet: &mut Entry) -> Result<Segment> {
        let frame = self.input.staged(t).map_err(Invalid::Video)?;
        packet.0[PICTURE_TAG] = frame.tag.id;
        Ok(frame.segment)
    }
    fn target(&self, t: Option<Ticket>, offset: u32, surface: crate::Surface) -> Result<Stream> {
        if self.setup.feed().streamed() {
            if t.is_some() || offset != 0 {
                return Err(Invalid::Operation.into());
            }
            return Ok(Stream {
                base: 0,
                size: surface.bytes(),
                offset: 0,
                bytes: 0,
            });
        }
        let frame = self
            .output
            .staged(t.ok_or(Invalid::Buffer)?)
            .map_err(Invalid::Video)?;
        Stream::output(frame.segment, offset)
    }
    fn frame(
        &self,
        job: Pending,
        features: Features,
        changes: Option<&crate::Changes>,
        packet: &mut Entry,
    ) -> Result<()> {
        let layout = self.layout.ok_or(Invalid::State)?;
        match &self.setup {
            Setup::Decode { controls, .. } => {
                let out = job.output.ok_or(Invalid::Buffer)?;
                let slot = self.output.staged(out).map_err(Invalid::Video)?.segment;
                let scratch = Segment::new(self.workspace.iova(), layout.workspace.scratch());
                packet.decoder(
                    *controls,
                    layout.surface,
                    job.stream,
                    Some((out.bit(), slot)),
                    scratch,
                    self.resize,
                )?;
            }
            Setup::Encode(enc) => {
                let input = job
                    .input
                    .map(|t| self.staged_input(t, packet))
                    .transpose()?;
                packet.encoder(
                    enc,
                    layout.surface,
                    input,
                    job.stream.ok_or(Invalid::Buffer)?,
                    changes,
                    features,
                )?;
            }
        }
        Ok(())
    }

    /// Whether the current sequence can submit ordinary pictures through
    /// the 512-byte NAL rings. The caller still checks engine availability,
    /// supplies one complete access unit per queued input and drains any
    /// pending work on a transition to direct mode. See mfc_core_nal_q_check_enable.
    pub fn queue_eligible(&self) -> bool {
        use crate::encoder::{Control, Slices};
        if self.context.is_protected()
            || self.phase != Phase::Streaming
            || self.resize
            || self.direct_only
            || matches!(self.mode().codec, Codec::Av1 | Codec::Bpg)
            || self.setup.feed() != Feed::Memory
        {
            return false;
        }
        match &self.setup {
            Setup::Decode { controls, .. } => !controls.black_bar && !controls.slice,
            Setup::Encode(enc) => {
                !matches!(enc.slices, Slices::Fixed(_))
                    && !matches!(enc.target.control, Control::LimitIntra(_))
                    && !enc.weighted_pass
                    && !enc.adaptive_gop
                    && (!enc.qp_pass || self.encoded.is_some())
            }
        }
    }

    pub(crate) fn prepare(
        &self,
        mut job: Pending,
        request: Request<'_>,
        features: Features,
        queued: Option<u32>,
    ) -> Result<Prepared> {
        let mode = self.mode();
        if queued.is_some() && (job.command != Command::Frame || !self.queue_eligible()) {
            return Err(Unsupported::Direct.into());
        }
        let mut packet = Entry::new(
            mode.decoding(),
            queued.unwrap_or(0),
            u32::from(self.number.unwrap_or(0)),
        );
        let mut layout = None;
        let streaming = self.phase == Phase::Streaming;
        if self.active != 0 && queued.is_none() {
            return Err(Invalid::Busy.into());
        }
        if self.active >= 64 {
            return Err(Invalid::Capacity.into());
        }
        match request {
            Request::Open if self.phase == Phase::Attached => self.setup.check(features)?,
            Request::Parse { input, data } if self.phase == Phase::Open && mode.decoding() => {
                job.input = Some(input);
                job.stream = Some(Stream::input(self.staged_input(input, &mut packet)?, data)?);
            }
            Request::Header { output, offset } if self.phase == Phase::Open && !mode.decoding() => {
                let Setup::Encode(e) = &self.setup else {
                    return Err(Invalid::Operation.into());
                };
                let surface = e.check(features)?;
                job.output = output;
                job.stream = Some(self.target(output, offset, surface)?);
            }
            Request::Init(format) if self.phase == Phase::Parsed => {
                let plan = self.plan(format.unwrap_or_else(|| self.setup.format()), features)?;
                self.check_capacity(plan)?;
                layout = Some(plan);
            }
            Request::Decode {
                input,
                data,
                output,
            } if streaming && mode.decoding() => {
                job.input = Some(input);
                job.output = Some(output);
                job.stream = Some(Stream::input(self.staged_input(input, &mut packet)?, data)?);
                self.frame(job, features, None, &mut packet)?;
            }
            Request::Encode {
                input,
                output,
                offset,
                changes,
            } if streaming && !mode.decoding() => {
                job.input = Some(input);
                job.output = output;
                let surface = self.layout.ok_or(Invalid::State)?.surface;
                job.stream = Some(self.target(output, offset, surface)?);
                self.frame(job, features, changes, &mut packet)?;
            }
            Request::Drain { output, offset }
                if matches!(
                    self.phase,
                    Phase::Streaming | Phase::Draining | Phase::Changing
                ) =>
            {
                job.output = output;
                if !mode.decoding() {
                    let surface = self.layout.ok_or(Invalid::State)?.surface;
                    job.stream = Some(self.target(output, offset, surface)?);
                } else if offset != 0 {
                    return Err(Invalid::Buffer.into());
                }
                self.frame(job, features, None, &mut packet)?;
            }
            Request::Flush
                if mode.decoding()
                    && matches!(
                        self.phase,
                        Phase::Streaming | Phase::Draining | Phase::Drained
                    ) => {}
            Request::Abort if self.phase == Phase::Partial => {}
            Request::Close if self.number.is_some() && self.phase != Phase::Partial => {}
            _ => return Err(Invalid::Operation.into()),
        }
        Ok(Prepared {
            job,
            packet,
            layout,
        })
    }

    pub(crate) fn check_capacity(&self, plan: Layout) -> Result<()> {
        plan.workspace
            .check(self.areas[1].ok_or(Invalid::Buffer)?)?;
        let q = if self.mode().decoding() {
            self.output.state()
        } else {
            self.input.state()
        };
        let slots = if self.mode().decoding() {
            u32::from(self.sequence.ok_or(Invalid::State)?.pictures)
        } else {
            1
        };
        let need = u64::from(plan.surface.bytes()).next_multiple_of(u64::from(q.alignment()))
            * u64::from(slots);
        if need > u64::from(q.arena().bytes()) {
            return Err(Invalid::Buffer.into());
        }
        Ok(())
    }

    fn open(&mut self, m: &impl Mmio, features: Features) -> Result<()> {
        let mode = self.mode();
        let code = u32::from(wire::codec_id(mode)?);
        let bytes = wire::context_bytes(mode)?;
        let clear = features.contains(Features::MEM_CLEAR);
        if !clear {
            self.context
                .mapping_mut()
                .ok_or(Invalid::Security)?
                .zero(0, bytes as usize);
        }
        self.context.clean(0, bytes as usize);
        crate::encoder::patch(
            m,
            r::CODEC_CONTROL,
            0x1e,
            control(self.setup.feed(), self.context.is_protected(), features),
        );
        m.write(r::CODEC_TYPE, code | params::bit(clear, 16));
        m.write(r::CONTEXT_MEM_ADDR, self.context.iova().0 as u32);
        m.write(r::CONTEXT_MEM_SIZE, bytes);
        if let Setup::Decode { controls, .. } = &self.setup {
            m.write(r::D_CRC_CTRL, u32::from(controls.crc));
        }
        Ok(())
    }

    fn header<M: Mmio>(&self, m: &M, cfg: &Program<'_, M>, req: &Prepared) -> Result<()> {
        let s = req.job.stream.ok_or(Invalid::Buffer)?;
        match &self.setup {
            Setup::Decode {
                codec,
                controls,
                format,
            } => {
                m.write(r::D_STREAM_DATA_SIZE, s.bytes);
                m.write(r::D_CPB_BUFFER_ADDR, s.base);
                m.write(r::D_CPB_BUFFER_SIZE, s.size);
                m.write(r::D_CPB_BUFFER_OFFSET, s.offset);
                m.write(r::D_PICTURE_TAG, req.packet.0[PICTURE_TAG]);
                controls.header(m, *codec, cfg.features, *format)?;
            }
            Setup::Encode(e) => {
                m.write(r::E_STREAM_BUFFER_ADDR, s.base);
                m.write(r::E_STREAM_BUFFER_SIZE, s.size);
                m.write(r::E_STREAM_BUFFER_OFFSET, s.offset);
                params::strides(m, e.check(cfg.features)?, Direction::Encode);
                e.program(m, cfg.features, cfg.tuning)?;
                if e.feed != Feed::Memory {
                    cfg.route
                        .ok_or(Invalid::Operation)?
                        .program(e.visible.size.height);
                }
            }
        }
        Ok(())
    }

    fn initialize(&mut self, m: &impl Mmio, layout: Layout, features: Features) -> Result<()> {
        let mode = self.mode();
        let area = self.areas[1].ok_or(Invalid::Buffer)?;
        self.workspace.clean(0, layout.workspace.bytes() as usize);
        if let Setup::Decode {
            codec,
            controls,
            format,
        } = &mut self.setup
        {
            *format = layout.surface.format();
            let seq = self.sequence.ok_or(Invalid::State)?;
            m.write(r::PIXEL_FORMAT, format.pixel.word(features, false)?);
            m.write(r::D_NUM_DPB, N as u32);
            params::strides(m, layout.surface, Direction::Decode);
            m.write(
                r::D_INIT_BUFFER_OPTIONS,
                controls.init(*codec, features, seq, *format),
            );
            if let Some(d) = self.metadata.as_ref() {
                d.clean(0, params::METADATA_BYTES as usize);
                m.write(r::D_METADATA_BUFFER_ADDR, d.iova().0 as u32);
                m.write(r::D_METADATA_BUFFER_SIZE, params::METADATA_BYTES);
            } else {
                m.write(r::D_METADATA_BUFFER_ADDR, 0);
                m.write(r::D_METADATA_BUFFER_SIZE, 0);
            }
        }
        layout.workspace.program(m, area)?;
        self.cache
            .program(m, mode.decoding(), layout.surface.size())?;
        self.layout = Some(layout);
        Ok(())
    }

    pub(crate) fn program<M: Mmio>(
        &mut self,
        m: &M,
        cfg: &Program<'_, M>,
        req: &Prepared,
    ) -> Result<()> {
        if req.job.command == Command::Open {
            return self.open(m, cfg.features);
        }
        let instance = hardware(self.number)?;
        match req.job.command {
            Command::Header => self.header(m, cfg, req)?,
            Command::InitBuffers => {
                self.initialize(m, req.layout.ok_or(Invalid::State)?, cfg.features)?;
            }
            Command::Frame | Command::Last => {
                match &self.setup {
                    Setup::Decode { controls, .. } => {
                        if self.resize {
                            let layout = self.layout.ok_or(Invalid::State)?;
                            self.workspace.clean(0, layout.workspace.bytes() as usize);
                            m.write(r::D_NUM_DPB, N as u32);
                            params::strides(m, layout.surface, Direction::Decode);
                            layout
                                .workspace
                                .program(m, self.areas[1].ok_or(Invalid::Buffer)?)?;
                        }
                        req.packet.direct_decoder(m, controls.slice);
                    }
                    Setup::Encode(enc) => {
                        req.packet.direct_encoder(m, enc, cfg.features);
                        if enc.feed.streamed() && req.job.input.is_some() {
                            cfg.route
                                .ok_or(Invalid::Operation)?
                                .index(m, req.packet.0[PICTURE_TAG]);
                        }
                    }
                }
                m.write(r::TIMEOUT_VALUE, cfg.timeout);
            }
            Command::Abort | Command::FlushPictures | Command::Close => {}
            _ => return Err(Invalid::Operation.into()),
        }
        m.write(r::INSTANCE_ID, instance);
        Ok(())
    }

    #[inline]
    pub(crate) fn publish<B: Barrier + ?Sized>(&mut self, b: &B, p: Pending) -> Result<()> {
        if let Some(t) = p.input {
            self.input.publish(b, t).map_err(Invalid::Video)?;
        }
        if let Some(t) = p.output {
            self.output.publish(b, t).map_err(Invalid::Video)?;
        }
        if let Some(d) = self.metadata.as_ref()
            && self.active == 0
            && matches!(p.command, Command::Frame | Command::Last)
        {
            d.clean(0, params::METADATA_BYTES as usize);
            self.decoded = None;
        }
        self.active += 1;
        Ok(())
    }

    pub(crate) fn cancel<B: Barrier + ?Sized>(&mut self, b: &B, p: Pending) -> Result<()> {
        if let Some(t) = p.input {
            self.input.withdraw(b, t).map_err(Invalid::Video)?;
        }
        if let Some(t) = p.output {
            self.output.withdraw(b, t).map_err(Invalid::Video)?;
        }
        self.active = self.active.checked_sub(1).ok_or(Invalid::Job)?;
        Ok(())
    }
}
