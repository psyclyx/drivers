//! Commands and buffers of a session, host to firmware.
//!
//! linux: `msm_vdec.c`, `msm_venc.c`, `venus_hfi.c`.
use crate::{
    Controller, Id, Instance, Invalid, Operation, Pending, Phase, Result, Setup,
    params::{Decoder, Encoder},
    sizes::Kind,
    transport::Batch,
};
use hw::{Barrier, Diag, DmaBuffer, Mmio};
use vidc_hfi::gen2::{
    self, Buffer, Payload, Port as Wire, RateControl, Request, host,
    id::{buffer_host as bit, command, mode, property as p},
};
use video::{Codec, Ownership, Port, Span, Ticket};

const REPLY: u32 = host::RESPONSE | host::INTERRUPT;
/// Largest number of buffers the host may queue per port,
/// `DEFAULT_MAX_HOST_BUF_COUNT`.
const HOST_MAX: u32 = 64;

/// Change of a running encoder.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Control {
    /// Target in bits per second.
    Bitrate(u32),
    /// Quality from 1 to 100 in constant quality mode.
    Quality(u8),
    /// Make the next picture a sync picture.
    Sync,
}

// Properties whose change stops the decoder, in table order.
// linux: canoe_vdec_psc_avc, _hevc, _vp9, _av1
const fn changes(codec: Codec) -> &'static [u32] {
    match codec {
        Codec::H264 => &[
            p::BITSTREAM_RESOLUTION,
            p::CROP_OFFSETS,
            p::CODED_FRAMES,
            p::FW_MIN_OUTPUT_COUNT,
            p::PIC_ORDER_CNT_TYPE,
            p::PROFILE,
            p::LEVEL,
            p::SIGNAL_COLOR_INFO,
            p::MAX_NUM_REORDER_FRAMES,
        ],
        Codec::Hevc => &[
            p::BITSTREAM_RESOLUTION,
            p::CROP_OFFSETS,
            p::LUMA_CHROMA_BIT_DEPTH,
            p::FW_MIN_OUTPUT_COUNT,
            p::PROFILE,
            p::LEVEL,
            p::TIER,
            p::SIGNAL_COLOR_INFO,
            p::MAX_NUM_REORDER_FRAMES,
        ],
        Codec::Vp9 => &[
            p::BITSTREAM_RESOLUTION,
            p::CROP_OFFSETS,
            p::LUMA_CHROMA_BIT_DEPTH,
            p::FW_MIN_OUTPUT_COUNT,
            p::PROFILE,
            p::LEVEL,
        ],
        _ => &[
            p::BITSTREAM_RESOLUTION,
            p::CROP_OFFSETS,
            p::LUMA_CHROMA_BIT_DEPTH,
            p::FW_MIN_OUTPUT_COUNT,
            p::AV1_FILM_GRAIN_PRESENT,
            p::AV1_SUPER_BLOCK_ENABLED,
            p::PROFILE,
            p::LEVEL,
            p::TIER,
            p::SIGNAL_COLOR_INFO,
        ],
    }
}

// Side of the codec and firmware name of a work buffer.
// linux: hfi_port_from_buffer_type, hfi_buf_type_from_driver
const fn part(kind: Kind, decoding: bool) -> (gen2::Kind, Wire) {
    match kind {
        Kind::Bin => (gen2::Kind::Bin, Wire::Bitstream),
        Kind::Comv => (gen2::Kind::Comv, Wire::Bitstream),
        Kind::NonComv => (gen2::Kind::NonComv, Wire::Bitstream),
        Kind::Line => (gen2::Kind::Line, Wire::Bitstream),
        Kind::Partial => (gen2::Kind::Partial, Wire::Bitstream),
        Kind::Persist => (gen2::Kind::Persist, Wire::None),
        Kind::Dpb if decoding => (gen2::Kind::Dpb, Wire::Raw),
        Kind::Dpb => (gen2::Kind::Dpb, Wire::Bitstream),
        Kind::Arp => (gen2::Kind::Arp, Wire::None),
        Kind::Vpss => (gen2::Kind::Vpss, Wire::Raw),
    }
}
/// Work buffer that a firmware buffer message names.
pub(crate) const fn work_kind(kind: gen2::Kind) -> Option<Kind> {
    Some(match kind {
        gen2::Kind::Bin => Kind::Bin,
        gen2::Kind::Comv => Kind::Comv,
        gen2::Kind::NonComv => Kind::NonComv,
        gen2::Kind::Line => Kind::Line,
        gen2::Kind::Partial => Kind::Partial,
        gen2::Kind::Persist => Kind::Persist,
        gen2::Kind::Dpb => Kind::Dpb,
        gen2::Kind::Arp => Kind::Arp,
        gen2::Kind::Vpss => Kind::Vpss,
        _ => return None,
    })
}

// Messages of one operation. Nothing reaches the firmware, and no session
// state changes, until the whole batch fits.
struct Script<'a, 'b, D, B: ?Sized> {
    batch: Batch<'a, D, B>,
    session: u32,
    port: Wire,
    queued: &'b mut [u32; Kind::ALL.len()],
}
impl<D: DmaBuffer, B: Barrier + ?Sized> Script<'_, '_, D, B> {
    fn on(&mut self, port: Wire, code: u32, payload: Payload<'_>) -> Result<()> {
        self.batch
            .send(self.session, Request::set(code, port, payload))
    }
    fn set(&mut self, code: u32, payload: Payload<'_>) -> Result<()> {
        self.on(self.port, code, payload)
    }
    fn word(&mut self, code: u32, value: u32) -> Result<()> {
        self.set(code, Payload::Word(value))
    }
    fn choice(&mut self, code: u32, value: u32) -> Result<()> {
        self.set(code, Payload::Enum(value))
    }
    fn command(&mut self, code: u32, flags: u32, port: Wire, payload: Payload<'_>) -> Result<()> {
        self.batch
            .send(self.session, Request::command(code, flags, port, payload))
    }
    /// Hand over the buffers of a kind that the firmware does not hold.
    /// linux: `msm_vidc_queue_internal_buffers`.
    fn work<F, const N: usize>(&mut self, i: &Instance<F, N>, kind: Kind) -> Result<()>
    where
        F: DmaBuffer,
    {
        let block = i.plan.part(kind);
        let count = if kind == Kind::Dpb && i.setup.mode().decoding() {
            block.count.min(i.sequence.outputs)
        } else {
            block.count
        };
        let (name, port) = part(kind, i.setup.mode().decoding());
        // linux: msm_vidc_buffer_region
        let bank = if matches!(kind, Kind::Dpb | Kind::Vpss | Kind::Partial) {
            bit::CB_NON_SECURE_PIXEL
        } else {
            bit::CB_NON_SECURE
        };
        for n in 0..count {
            if self.queued[kind as usize] & 1 << n != 0 {
                continue;
            }
            if kind == Kind::Comv && i.setup.mode().decoding() {
                self.word(p::COMV_BUFFER_COUNT, i.plan.vectors)?;
            }
            let address = i.base + block.offset + n * block.step;
            let mut buffer = Buffer::new(name, n, address.into(), block.bytes);
            buffer.flags = bank;
            self.command(
                command::BUFFER,
                host::INTERRUPT,
                port,
                Payload::Buffer(buffer),
            )?;
            self.queued[kind as usize] |= 1 << n;
        }
        Ok(())
    }
    /// Properties and metadata the firmware attaches to the buffers.
    /// Metadata buffers are not used, so those lists stay empty.
    /// linux: `msm_vdec_subscribe_property`, `_subscribe_metadata`,
    /// `_set_delivery_mode_property`, `_set_delivery_mode_metadata`.
    fn attach(&mut self, words: &[u32]) -> Result<()> {
        let port = self.port;
        for (code, words) in [
            (command::SUBSCRIBE_MODE, words),
            (command::SUBSCRIBE_MODE, &[mode::METADATA][..]),
            (command::DELIVERY_MODE, &[mode::PROPERTY][..]),
            (command::DELIVERY_MODE, &[mode::METADATA][..]),
        ] {
            self.command(code, 0, port, Payload::Words(words))?;
        }
        Ok(())
    }
    /// Announce the current settings and ask to be told of any change.
    fn watch(&mut self, codec: Codec, s: &gen2::Sequence) -> Result<()> {
        let codes = changes(codec);
        let mut words = [mode::SETTINGS_CHANGE; 11];
        words[1..=codes.len()].copy_from_slice(codes);
        self.command(
            command::SUBSCRIBE_MODE,
            0,
            self.port,
            Payload::Words(&words[..=codes.len()]),
        )?;
        for code in codes {
            if let Some(value) = s.value(*code) {
                self.set(*code, value)?;
            }
        }
        Ok(())
    }
    fn routing(&mut self, staged: bool, pipes: u32) -> Result<()> {
        self.on(Wire::None, p::STAGE, Payload::Word(1 + u32::from(staged)))?;
        self.on(Wire::None, p::PIPE, Payload::Word(pipes))
    }
}

const PARTS: [Kind; 5] = [
    Kind::Bin,
    Kind::Comv,
    Kind::NonComv,
    Kind::Line,
    Kind::Partial,
];

// Pipeline mode for the announced picture.
// linux: msm_vidc_decide_work_mode_iris4, msm_vidc_decide_work_route_iris4
fn route<F: DmaBuffer, const N: usize>(d: &Decoder, i: &Instance<F, N>) -> Result<(bool, u32)> {
    let v = d.decode(&i.sequence, i.pipes)?;
    let staged = !v.interlaced && !v.shape.below(1280, 720);
    Ok((staged, if v.interlaced { 1 } else { i.pipes.into() }))
}

fn decoder_input<F: DmaBuffer, D: DmaBuffer, B: Barrier + ?Sized, const N: usize>(
    s: &mut Script<'_, '_, D, B>,
    i: &Instance<F, N>,
    d: &Decoder,
) -> Result<Pending> {
    // linux: DEFAULT_VIDEO_CONCEAL_COLOR_BLACK, packed by
    // msm_vidc_set_conceal_color. Both depths share the default.
    const BLACK: u32 = 0x10 | 0x80 << 10 | 0x80 << 20;
    s.word(
        p::DECODE_ORDER_OUTPUT,
        u32::from(d.decode_order || d.thumbnail),
    )?;
    s.word(p::BUFFER_HOST_MAX_COUNT, HOST_MAX)?;
    s.on(Wire::Raw, p::BUFFER_HOST_MAX_COUNT, Payload::Word(HOST_MAX))?;
    s.set(p::CONCEAL_COLOR_8BIT, Payload::Packed(BLACK))?;
    s.set(p::CONCEAL_COLOR_10BIT, Payload::Packed(BLACK))?;
    let (staged, pipes) = route(d, i)?;
    s.routing(staged, pipes)?;
    s.word(p::THUMBNAIL_MODE, d.thumbnail.into())?;
    s.word(p::DEC_START_FROM_RAP_FRAME, 1)?;
    s.word(p::SEQ_CHANGE_AT_SYNC_FRAME, 1)?;
    for kind in PARTS {
        s.work(i, kind)?;
    }
    if !i.announced[Port::Input as usize] {
        s.watch(d.codec, &i.sequence)?;
    }
    s.attach(&[mode::PROPERTY, p::NO_OUTPUT])?;
    s.command(command::START, REPLY, s.port, Payload::None)?;
    let pending = Pending::new(Operation::Start(Port::Input), command::START, s.port);
    // linux: msm_vidc_process_streamon_input
    if i.flow.first || i.flow.change || i.flow.drain {
        s.command(command::PAUSE, REPLY, s.port, Payload::None)?;
        return Ok(pending.and(command::PAUSE, s.port));
    }
    Ok(pending)
}

fn decoder_output<F: DmaBuffer, D: DmaBuffer, B: Barrier + ?Sized, const N: usize>(
    s: &mut Script<'_, '_, D, B>,
    i: &Instance<F, N>,
    d: &Decoder,
) -> Result<Pending> {
    let format = i.format.ok_or(Invalid::State)?;
    let split = d.decode(&i.sequence, i.pipes)?.split;
    s.word(p::OPB_ENABLE, split.into())?;
    s.word(p::COLOR_FORMAT, format.pixel as u32)?;
    if format.pixel.linear() {
        let words = format.pixel.linear_words(format.size)?;
        s.set(p::LINEAR_STRIDE_SCANLINE, Payload::Long(words))?;
    } else if d.codec == Codec::Av1 {
        let words = format.pixel.compressed_words(format.size)?;
        s.set(p::UBWC_STRIDE_SCANLINE, Payload::Words(&words))?;
    }
    if !i.announced[Port::Output as usize] {
        s.watch(d.codec, &i.sequence)?;
    }
    let words = [
        mode::PROPERTY,
        p::WORST_COMPRESSION_RATIO,
        p::WORST_COMPLEXITY_FACTOR,
        p::PICTURE_TYPE,
    ];
    s.attach(&words)?;
    let start = Pending::new(Operation::Start(Port::Output), command::START, s.port);
    let mut pending = start;
    if i.flow.input_held && i.streaming[Port::Input as usize] {
        resume_input(s, i, d)?;
        pending = start.and(command::RESUME, Wire::Bitstream);
    }
    s.command(command::START, REPLY, s.port, Payload::None)?;
    if split {
        s.work(i, Kind::Dpb)?;
    }
    Ok(pending)
}

// The work buffers cover the new settings, so only the pipeline mode and any
// buffer the firmware returned need a refresh.
fn resume_input<F: DmaBuffer, D: DmaBuffer, B: Barrier + ?Sized, const N: usize>(
    s: &mut Script<'_, '_, D, B>,
    i: &Instance<F, N>,
    d: &Decoder,
) -> Result<()> {
    let own = s.port;
    s.port = Wire::Bitstream;
    for kind in PARTS {
        s.work(i, kind)?;
    }
    s.port = own;
    let (staged, pipes) = route(d, i)?;
    s.routing(staged, pipes)?;
    s.command(
        command::RESUME,
        REPLY,
        Wire::Bitstream,
        Payload::Word(cause(i)),
    )
}
// What the firmware waits for, repeated in the resume command.
fn cause<F: DmaBuffer, const N: usize>(i: &Instance<F, N>) -> u32 {
    if i.flow.changed() {
        command::SETTINGS_CHANGE
    } else {
        command::DRAIN
    }
}

fn encoder_input<D: DmaBuffer, B: Barrier + ?Sized>(
    s: &mut Script<'_, '_, D, B>,
    e: &Encoder,
) -> Result<Pending> {
    s.choice(p::COLOR_FORMAT, e.pixel as u32)?;
    let raw = u32::from(e.size.width) << 16 | u32::from(e.size.height);
    s.set(p::RAW_RESOLUTION, Payload::Packed(raw))?;
    s.set(p::CROP_OFFSETS, Payload::Packed64([0, 0]))?;
    if e.pixel.linear() {
        let words = e.pixel.linear_words(e.size)?;
        s.set(p::LINEAR_STRIDE_SCANLINE, Payload::Packed64(words))?;
    }
    s.set(p::SIGNAL_COLOR_INFO, Payload::Packed(e.color.word()))?;
    s.attach(&[mode::PROPERTY, p::NO_OUTPUT])?;
    s.command(command::START, REPLY, s.port, Payload::None)?;
    Ok(Pending::new(
        Operation::Start(Port::Input),
        command::START,
        s.port,
    ))
}

fn encoder_output<F: DmaBuffer, D: DmaBuffer, B: Barrier + ?Sized, const N: usize>(
    s: &mut Script<'_, '_, D, B>,
    i: &Instance<F, N>,
    e: &Encoder,
) -> Result<Pending> {
    let coded = e.coded();
    let size = u32::from(coded.width) << 16 | u32::from(coded.height);
    let crop =
        u32::from(coded.width - e.size.width) << 16 | u32::from(coded.height - e.size.height);
    s.set(p::BITSTREAM_RESOLUTION, Payload::Packed(size))?;
    s.set(p::CROP_OFFSETS, Payload::Packed64([0, crop]))?;
    s.choice(p::PROFILE, e.profile.into())?;
    s.choice(p::LEVEL, e.level.map_or(u32::MAX, u32::from))?;
    if e.codec == Codec::Hevc {
        s.choice(p::TIER, e.high_tier.into())?;
    } else {
        // Every profile but baseline has arithmetic coding, and only the
        // high ones the larger transform.
        s.choice(p::CABAC, u32::from(!matches!(e.profile, 0 | 1)))?;
        s.word(p::TRANSFORM_8X8, u32::from(matches!(e.profile, 4 | 17)))?;
    }
    s.set(p::FRAME_RATE, Payload::Fixed(e.frame_rate()?))?;
    s.choice(p::SEQ_HEADER_MODE, e.header as u32)?;
    s.choice(p::RATE_CONTROL, e.control as u32)?;
    match e.control {
        RateControl::Quality => s.word(p::CONSTANT_QUALITY, e.quality.into())?,
        _ => s.word(p::TOTAL_BITRATE, e.bitrate)?,
    }
    let deep = e.pixel.deep();
    if let Some(q) = e.quantizers {
        s.set(p::QP_PACKED, Payload::Packed(q.word(deep)))?;
    }
    if let Some([low, high]) = e.range {
        s.set(p::MIN_QP_PACKED, Payload::Packed(low.word(deep)))?;
        s.set(p::MAX_QP_PACKED, Payload::Packed(high.word(deep)))?;
    }
    s.word(p::MAX_GOP_FRAMES, e.group())?;
    s.word(p::MAX_B_FRAMES, e.references.bidirectional.into())?;
    s.word(p::LTR_COUNT, e.references.long_term.into())?;
    let enhancement = e.references.enhancement();
    if enhancement != 0 {
        // Sliding window or hierarchical bidirectional.
        let kind = if e.references.bidirectional_layers > 1 {
            3
        } else {
            1
        };
        s.choice(p::LAYER_ENCODING_TYPE, kind)?;
        s.word(p::LAYER_COUNT, enhancement + 1)?;
    }
    s.word(p::TIME_DELTA_BASED_RATE_CONTROL, 1)?;
    s.word(p::BUFFER_HOST_MAX_COUNT, HOST_MAX)?;
    s.on(Wire::Raw, p::BUFFER_HOST_MAX_COUNT, Payload::Word(HOST_MAX))?;
    s.routing(e.staged(), i.pipes.into())?;
    s.choice(p::QUALITY_MODE, if e.thorough() { 1 } else { 2 })?;
    if e.codec == Codec::H264 {
        s.word(p::ENC_RING_BIN_BUF, 0)?;
    }
    for kind in [Kind::Bin, Kind::Comv, Kind::NonComv, Kind::Line, Kind::Dpb] {
        s.work(i, kind)?;
    }
    let words = [mode::PROPERTY, p::PICTURE_TYPE, p::WORST_COMPRESSION_RATIO];
    s.attach(&words)?;
    s.command(command::START, REPLY, s.port, Payload::None)?;
    Ok(Pending::new(
        Operation::Start(Port::Output),
        command::START,
        s.port,
    ))
}

impl<M: Mmio, D: DmaBuffer, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    /// Send the commands of one operation. Its end arrives as
    /// [`crate::Event::Complete`]. [`Self::execute`] does both.
    pub fn issue<B: Barrier + Diag + ?Sized>(
        &mut self,
        h: &B,
        id: Id,
        op: Operation,
    ) -> Result<()> {
        self.running()?;
        let index = self.index(id)?;
        let i = self.instances[index].as_mut().ok_or(Invalid::Session)?;
        if i.pending.is_some() && i.phase != Phase::Failed {
            return Err(Invalid::Busy.into());
        }
        let idle = !i.streaming[0] && !i.streaming[1];
        let ready = match op {
            Operation::Open => i.phase == Phase::Attached,
            Operation::Close => i.phase == Phase::Failed || (i.phase == Phase::Open && idle),
            Operation::Start(port) => i.phase == Phase::Open && !i.streaming[port as usize],
            Operation::Stop(port) => i.phase == Phase::Open && i.streaming[port as usize],
            Operation::Drain => {
                i.phase == Phase::Open
                    && i.streaming[0]
                    && i.streaming[1]
                    && !i.flow.drain
                    && !i.flow.change
            }
            Operation::Resume => {
                i.phase == Phase::Open
                    && i.streaming[0]
                    && i.streaming[1]
                    && (i.flow.changed() || i.flow.drained())
            }
        };
        if !ready {
            return Err(Invalid::State.into());
        }
        if matches!(op, Operation::Start(Port::Output) | Operation::Resume)
            && let Some(refusal) = i.refusal
        {
            return Err(refusal);
        }
        if op == Operation::Start(Port::Output) && i.flow.change && !i.flow.change_last {
            return Err(Invalid::Busy.into());
        }
        let mut queued = i.queued;
        let mut s = Script {
            batch: self.transport.batch(h)?,
            session: id.0,
            port: Wire::None,
            queued: &mut queued,
        };
        let pending = match op {
            Operation::Open => {
                // The firmware knows no session yet, so the header names the
                // core.
                s.batch.send(
                    0,
                    Request::command(
                        command::OPEN,
                        REPLY | host::KEEP,
                        Wire::None,
                        Payload::Word(id.0),
                    ),
                )?;
                s.choice(p::CODEC, i.setup.codec()?)?;
                s.word(p::SECURE, 0)?;
                s.work(i, Kind::Persist)?;
                s.work(i, Kind::Arp)?;
                Pending::new(op, command::OPEN, Wire::None)
            }
            Operation::Close => {
                s.command(
                    command::CLOSE,
                    REPLY | host::KEEP,
                    Wire::None,
                    Payload::None,
                )?;
                Pending::new(op, command::CLOSE, Wire::None)
            }
            Operation::Start(port) => {
                s.port = i.wire(port);
                match (&i.setup, port) {
                    (Setup::Decode(d), Port::Input) => decoder_input(&mut s, i, d)?,
                    (Setup::Decode(d), Port::Output) => decoder_output(&mut s, i, d)?,
                    (Setup::Encode(e), Port::Input) => encoder_input(&mut s, e)?,
                    (Setup::Encode(e), Port::Output) => encoder_output(&mut s, i, e)?,
                }
            }
            Operation::Stop(port) => {
                let port = i.wire(port);
                s.command(command::STOP, REPLY | host::KEEP, port, Payload::None)?;
                Pending::new(op, command::STOP, port)
            }
            Operation::Drain => {
                let port = i.wire(Port::Input);
                s.command(command::DRAIN, REPLY | host::KEEP, port, Payload::None)?;
                Pending::new(op, command::DRAIN, port)
            }
            Operation::Resume => match &i.setup {
                Setup::Decode(d) => {
                    resume_input(&mut s, i, d)?;
                    if d.decode(&i.sequence, i.pipes)?.split {
                        s.port = Wire::Raw;
                        s.work(i, Kind::Dpb)?;
                    }
                    s.command(command::RESUME, REPLY, Wire::Raw, Payload::Word(cause(i)))?;
                    Pending::new(op, command::RESUME, Wire::Bitstream)
                        .and(command::RESUME, Wire::Raw)
                }
                Setup::Encode(_) => {
                    // linux: msm_vidc_process_resume leaves the encoder
                    // output alone.
                    s.command(command::RESUME, REPLY, Wire::Raw, Payload::Word(cause(i)))?;
                    Pending::new(op, command::RESUME, Wire::Raw)
                }
            },
        };
        if op == Operation::Open {
            // The firmware takes the work memory over with the first
            // buffer. Dirty lines must be written back before.
            i.work.sync_for_device(0, i.plan.bytes() as usize);
            h.fence(hw::Fence::DmaWrite);
            i.phase = Phase::Opening;
        }
        s.batch.commit(&self.regs);
        i.queued = queued;
        i.pending = Some(pending);
        match op {
            Operation::Start(port) => {
                i.streaming[port as usize] = true;
                i.announced[port as usize] = true;
                if port == Port::Input {
                    let f = i.flow;
                    i.flow.input_held = f.first || f.change || f.drain;
                } else {
                    i.flow = i.flow.settle();
                }
            }
            Operation::Resume => i.flow = i.flow.settle(),
            Operation::Drain => i.flow.drain = true,
            _ => {}
        }
        Ok(())
    }
    // Session that takes buffers on this port.
    fn feeding(&self, id: Id, port: Port) -> Result<usize> {
        self.running()?;
        let index = self.index(id)?;
        let i = self.instances[index].as_ref().ok_or(Invalid::Session)?;
        if i.phase != Phase::Open || !i.streaming[port as usize] {
            return Err(Invalid::State.into());
        }
        Ok(index)
    }
    /// Give a filled input buffer to the firmware. `data` is the payload
    /// inside it. Set `headers` for a buffer with parameter sets only.
    /// linux: `venus_hfi_queue_buffer`.
    pub fn queue_input<B: Barrier + Diag + ?Sized>(
        &mut self,
        h: &B,
        id: Id,
        ticket: Ticket,
        data: Span,
        headers: bool,
    ) -> Result<()> {
        let index = self.feeding(id, Port::Input)?;
        let i = self.instances[index].as_mut().ok_or(Invalid::Session)?;
        // The firmware would take it as part of the drained stream.
        if i.flow.drain {
            return Err(Invalid::Busy.into());
        }
        let frame = i.input.staged(ticket).map_err(Invalid::Video)?;
        let decoding = i.setup.mode().decoding();
        if data.len == 0
            || !data.fits(frame.segment.len)
            || (!decoding && (frame.segment.len < i.plan.input || data.offset != 0 || headers))
        {
            return Err(Invalid::Video(video::Error::Buffer).into());
        }
        let mut buffer = Buffer::new(
            if decoding {
                gen2::Kind::Bitstream
            } else {
                gen2::Kind::Raw
            },
            ticket.index() as u32,
            frame.segment.addr.0,
            frame.segment.len,
        )
        .payload(data.offset, data.len);
        buffer.timestamp = frame.tag.time_us;
        buffer.flags = if decoding {
            bit::CB_NON_SECURE
        } else {
            bit::CB_NON_SECURE_PIXEL
        };
        if headers {
            buffer.flags |= bit::CODEC_CONFIG;
        }
        let port = i.wire(Port::Input);
        let mut batch = self.transport.batch(h)?;
        batch.send(id.0, enqueue(port, buffer))?;
        i.input.publish(h, ticket).map_err(Invalid::Video)?;
        batch.commit(&self.regs);
        Ok(())
    }
    // Smallest output lease with the current settings.
    fn output_bytes(i: &Instance<D, N>) -> u32 {
        i.format.map_or(i.plan.output, |f| f.bytes)
    }
    /// Give an empty output buffer to the firmware.
    pub fn queue_output<B: Barrier + Diag + ?Sized>(
        &mut self,
        h: &B,
        id: Id,
        ticket: Ticket,
    ) -> Result<()> {
        let index = self.feeding(id, Port::Output)?;
        let i = self.instances[index].as_mut().ok_or(Invalid::Session)?;
        let frame = i.output.staged(ticket).map_err(Invalid::Video)?;
        if frame.segment.len < Self::output_bytes(i) {
            return Err(Invalid::Video(video::Error::Buffer).into());
        }
        let request = enqueue(i.wire(Port::Output), destination(i, &frame, 0));
        let mut batch = self.transport.batch(h)?;
        batch.send(id.0, request)?;
        i.output.publish(h, ticket).map_err(Invalid::Video)?;
        batch.commit(&self.regs);
        Ok(())
    }
    /// Queue a picture again that the client released while the firmware
    /// still predicts from it. The firmware fills it only after the last
    /// use. The old ticket expires.
    /// linux: `HFI_BUF_HOST_FLAG_READONLY` in `get_hfi_buffer`.
    pub fn recycle<B: Barrier + Diag + ?Sized>(
        &mut self,
        h: &B,
        id: Id,
        ticket: Ticket,
    ) -> Result<Ticket> {
        let index = self.feeding(id, Port::Output)?;
        let i = self.instances[index].as_mut().ok_or(Invalid::Session)?;
        let frame = i.output.state().frame(ticket).map_err(Invalid::Video)?;
        if frame.ownership != Ownership::Reference || i.retiring & ticket.bit() != 0 {
            return Err(Invalid::Video(video::Error::Ownership).into());
        }
        if frame.segment.len < Self::output_bytes(i) {
            return Err(Invalid::Video(video::Error::Buffer).into());
        }
        let request = enqueue(i.wire(Port::Output), destination(i, &frame, bit::READONLY));
        let mut batch = self.transport.batch(h)?;
        batch.send(id.0, request)?;
        let ticket = i.output.resubmit(h, ticket).map_err(Invalid::Video)?;
        batch.commit(&self.regs);
        Ok(ticket)
    }
    /// Ask the firmware to give up a released picture for good.
    /// [`crate::Event::Retired`] follows when it is free.
    /// linux: `venus_hfi_release_buffer`.
    pub fn retire<B: Barrier + Diag + ?Sized>(
        &mut self,
        h: &B,
        id: Id,
        ticket: Ticket,
    ) -> Result<()> {
        self.running()?;
        let index = self.index(id)?;
        let i = self.instances[index].as_mut().ok_or(Invalid::Session)?;
        let frame = i.output.state().frame(ticket).map_err(Invalid::Video)?;
        if i.phase != Phase::Open
            || frame.ownership != Ownership::Reference
            || i.retiring & ticket.bit() != 0
        {
            return Err(Invalid::Video(video::Error::Ownership).into());
        }
        let buffer = destination(i, &frame, bit::READONLY | bit::RELEASE);
        let request = Request::command(
            command::BUFFER,
            REPLY,
            i.wire(Port::Output),
            Payload::Buffer(buffer),
        );
        let mut batch = self.transport.batch(h)?;
        batch.send(id.0, request)?;
        i.retiring |= ticket.bit();
        batch.commit(&self.regs);
        Ok(())
    }
    /// Adjust a running encoder.
    pub fn control<B: Barrier + Diag + ?Sized>(
        &mut self,
        h: &B,
        id: Id,
        control: Control,
    ) -> Result<()> {
        let index = self.feeding(id, Port::Output)?;
        let i = self.instances[index].as_ref().ok_or(Invalid::Session)?;
        let Setup::Encode(e) = &i.setup else {
            return Err(Invalid::State.into());
        };
        let stream = e.control != RateControl::Quality;
        let request = match control {
            Control::Bitrate(v) if v != 0 && stream => {
                Request::set(p::TOTAL_BITRATE, Wire::Bitstream, Payload::Word(v))
            }
            Control::Quality(v) if (1..=100).contains(&v) && !stream => Request::set(
                p::CONSTANT_QUALITY,
                Wire::Bitstream,
                Payload::Word(v.into()),
            ),
            // linux: msm_vidc_set_req_sync_frame, `CAP_FLAG_INPUT_PORT`.
            Control::Sync => {
                let headers = e.header == crate::Header::Repeated;
                Request::set(
                    p::REQUEST_SYNC_FRAME,
                    Wire::Raw,
                    Payload::Enum(1 + u32::from(headers)),
                )
            }
            _ => return Err(Invalid::Parameters.into()),
        };
        let mut batch = self.transport.batch(h)?;
        batch.send(id.0, request)?;
        batch.commit(&self.regs);
        Ok(())
    }
}
const fn enqueue(port: Wire, buffer: Buffer) -> Request<'static> {
    Request::command(
        command::BUFFER,
        host::INTERRUPT,
        port,
        Payload::Buffer(buffer),
    )
}
fn destination<F: DmaBuffer, const N: usize>(
    i: &Instance<F, N>,
    frame: &video::Frame,
    flags: u32,
) -> Buffer {
    let (kind, bank) = if i.setup.mode().decoding() {
        (gen2::Kind::Raw, bit::CB_NON_SECURE_PIXEL)
    } else {
        (gen2::Kind::Bitstream, bit::CB_NON_SECURE)
    };
    let mut buffer = Buffer::new(
        kind,
        frame.ticket.index() as u32,
        frame.segment.addr.0,
        frame.segment.len,
    );
    buffer.flags = bank | flags;
    buffer
}
