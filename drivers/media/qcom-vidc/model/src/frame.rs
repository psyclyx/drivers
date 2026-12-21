//! Synthetic bitstreams, frame payloads, asynchronous event generation.
use crate::{Check, Model, protocol::Session};
use sim::Ctx;
use vidc_hfi::{Address, Buffer, EventId, Flags, MessageId as Id, Opcode, Status, property};

/// Input sampled by simulated hardware.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Sample {
    /// Firmware session ID.
    pub session: u32,
    /// Host generation.
    pub tag: u32,
    /// Time carried by the source.
    pub time: u64,
    /// Sample starts at the submitted offset. Always empty for
    /// protected input, whose lease has no CPU mapping.
    pub data: Vec<u8>,
    /// Optional metadata sample.
    pub extra: Vec<u8>,
    /// Offset in bytes.
    pub offset: u32,
    /// Total submitted input length.
    pub filled: u32,
    /// Frame flags.
    pub flags: Flags,
}
/// Result of one scripted frame.
#[derive(Debug, Clone, Default)]
pub struct Picture {
    /// Data to write to the destination.
    pub data: Vec<u8>,
    /// Position of the first written byte.
    pub offset: u32,
    /// Optional metadata to write to the destination.
    pub extra: Vec<u8>,
    /// Output flags. Input EOS is propagated as well.
    pub flags: Flags,
    /// Picture coding type.
    pub picture: u32,
    /// Output completion status.
    pub status: Status,
    /// Defer dispatch until [`Model::deliver`].
    pub hold: bool,
    /// Optional UBWC compression and complexity statistics.
    pub statistics: Option<[u32; 2]>,
}
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct Source {
    tag: u32,
    flags: Flags,
    time: u64,
}
#[derive(Debug, Clone, Copy)]
pub(super) struct Destination {
    stream: u32,
    capacity: u32,
    address: Address,
    metadata: u32,
    tag: u32,
}
#[derive(Debug, Clone, Copy)]
struct Input {
    addr: u32,
    capacity: u32,
    extra: u32,
    metadata: u32,
    filled: u32,
    offset: u32,
    source: Source,
}
fn parse(decoder: bool, args: &[u32]) -> Check<Input> {
    let (hi, lo, flags, capacity, filled, offset, tag, addr, extra, metadata) =
        match (decoder, args) {
            (true, &[hi, lo, f, 0xff, 0xff, offset, n, len, tag, addr, 0, 0]) => {
                (hi, lo, f, n, len, offset, tag, addr, 0, 0)
            }
            (false, &[0, hi, lo, f, 0xff, 0xff, n, len, offset, tag, addr, x, m]) => {
                (hi, lo, f, n, len, offset, tag, addr, x, m)
            }
            _ => return Err("malformed ETB"),
        };
    if offset > capacity
        || filled > capacity - offset
        || tag == 0
        || ((metadata != 0) != Flags(flags).contains(Flags::EXTRA))
    {
        return Err("inconsistent ETB");
    }
    let time = u64::from(hi) << 32 | u64::from(lo);
    Ok(Input {
        addr,
        capacity,
        extra,
        metadata,
        offset,
        filled,
        source: Source {
            tag,
            flags: Flags(flags),
            time,
        },
    })
}
fn fill(sid: u32, s: &Session, src: Source, dst: Destination, out: &Picture) -> Vec<u32> {
    let mut flags = out.flags;
    if !out.extra.is_empty() {
        flags |= Flags::EXTRA;
    }
    if src.flags.contains(Flags::EOS) {
        flags |= Flags::EOS;
    }
    let time = [(src.time >> 32) as u32, src.time as u32];
    let stats = u32::from(out.statistics.is_some());
    let n = out.data.len() as u32;
    let mut body = if s.decoder {
        vec![
            sid,
            dst.stream,
            stats,
            out.status.0,
            time[0],
            time[1],
            flags.0,
            0,
            0,
            0,
            dst.capacity,
            n,
            out.offset,
            s.size[0],
            s.size[1],
            0,
            0,
            src.tag,
            0,
            dst.tag,
            out.picture,
            dst.address.data,
            dst.address.extra,
        ]
    } else {
        vec![
            sid,
            time[0],
            time[1],
            out.status.0,
            flags.0,
            0,
            0,
            stats,
            out.offset,
            dst.capacity,
            n,
            src.tag,
            dst.tag,
            out.picture,
            dst.address.data,
            dst.address.extra,
        ]
    };
    if let Some([ratio, complexity]) = out.statistics {
        body.extend_from_slice(&[1, ratio, complexity]);
    } else {
        body.push(0);
    }
    body
}
impl Model {
    /// Keep the first few private pictures when processing the next output flush.
    pub fn retain(&mut self, sid: u32, count: usize) {
        self.sessions.get_mut(&sid).expect("active session").retire = count;
    }
    /// Complete one retained reference from a previous configuration.
    pub fn retire(&mut self, cx: &mut Ctx, sid: u32) -> bool {
        let Some(s) = self.sessions.get_mut(&sid) else {
            return false;
        };
        let Some(dst) = s.deferred.pop_front() else {
            return false;
        };
        let body = fill(sid, s, Source::default(), dst, &Picture::default());
        self.reply(Id::Fill, &body);
        self.publish(cx);
        true
    }
    pub(super) fn return_private(&mut self, sid: u32, s: &mut Session) {
        while let Some(dst) = s.refs.pop_front() {
            if s.retire != 0 {
                s.retire -= 1;
                s.deferred.push_back(dst);
            } else {
                self.reply(
                    Id::Fill,
                    &fill(sid, s, Source::default(), dst, &Picture::default()),
                );
            }
        }
        s.retire = 0;
    }
    /// Script the next picture for a given stream.
    pub fn picture(&mut self, sid: u32, out: Picture) {
        self.plans.entry(sid).or_default().push_back(out);
    }
    /// Publish the oldest withheld output for a session.
    pub fn deliver(&mut self, cx: &mut Ctx, sid: u32) -> bool {
        let Some(body) = self.sessions.get_mut(&sid).and_then(|s| s.held.pop_front()) else {
            return false;
        };
        self.reply(Id::Fill, &body);
        self.publish(cx);
        true
    }
    /// Release a primary decoder reference after presentation.
    pub fn release(&mut self, cx: &mut Ctx, sid: u32, address: Address, tag: u32) {
        self.reply(
            Id::Event,
            &[
                sid,
                EventId::Reference as u32,
                0,
                0,
                address.data,
                address.extra,
                tag,
            ],
        );
        self.publish(cx);
    }
    /// Sequence notification with geometry, component depth, and DPB count.
    pub fn sequence(
        &mut self,
        cx: &mut Ctx,
        sid: u32,
        size: [u32; 2],
        ten_bit: bool,
        minimum: u32,
        sufficient: bool,
    ) {
        if let Some(s) = self.sessions.get_mut(&sid) {
            s.size = size;
        }
        let reason = if sufficient { 0x0100_0001 } else { 0x0100_0002 };
        let depth = if ten_bit { 0x0002_0002 } else { 0 };
        self.reply(
            Id::Event,
            &[
                sid,
                EventId::Sequence as u32,
                reason,
                3,
                property::PARAM_FRAME_SIZE,
                2,
                size[0],
                size[1],
                property::PARAM_VDEC_PIXEL_BITDEPTH,
                2,
                depth,
                property::PARAM_VDEC_DPB_COUNTS,
                50,
                minimum,
                minimum,
                0,
                minimum,
            ],
        );
        self.publish(cx);
    }
    /// A sufficient-resource event carrying picture structure and color
    /// without repeating the geometry or DPB fields.
    pub fn signal(&mut self, cx: &mut Ctx, sid: u32, progressive: bool, colour: u32) {
        self.reply(
            Id::Event,
            &[
                sid,
                EventId::Sequence as u32,
                0x0100_0001,
                2,
                property::PARAM_VDEC_PIC_STRUCT,
                u32::from(progressive),
                property::PARAM_VDEC_COLOUR_SPACE,
                colour,
            ],
        );
        self.publish(cx);
    }
    /// Whether the decoder is waiting for SESSION_CONTINUE to publish frames.
    pub fn awaiting_continue(&self, sid: u32) -> bool {
        self.sessions.get(&sid).is_some_and(|s| s.awaiting_continue)
    }
    fn sample(&self, cx: &Ctx, address: u32, n: u32) -> Check<Vec<u8>> {
        if n == 0 {
            return Ok(Vec::new());
        }
        let mut data = vec![0; (n as usize).min(self.cfg.sample)];
        cx.read(self.dma(address, n)?, &mut data);
        Ok(data)
    }
    fn empty(&mut self, cx: &Ctx, sid: u32, s: &mut Session, input: Input) -> Check<()> {
        let class = s.class(Buffer::Input)?;
        let base = self.payload(input.addr, input.capacity, class)?;
        let data = if input.filled == 0 {
            Vec::new()
        } else {
            let mut sample = vec![0; self.cfg.sample.min(input.filled as usize)];
            cx.read(base.offset(u64::from(input.offset)), &mut sample);
            if class.is_some() {
                sample.fill(0);
                sample.clear();
            }
            sample
        };
        let extra = self.sample(cx, input.extra, input.metadata)?;
        let source = input.source;
        self.frames.push(Sample {
            session: sid,
            time: source.time,
            tag: source.tag,
            data,
            extra,
            offset: input.offset,
            filled: input.filled,
            flags: source.flags,
        });
        s.sources.push_back(source);
        self.reply(
            Id::Empty,
            &[
                sid,
                0,
                input.offset,
                input.filled,
                source.tag,
                input.addr,
                input.extra,
                source.flags.0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
            ],
        );
        Ok(())
    }
    fn destination(&self, s: &mut Session, args: &[u32]) -> Check<()> {
        let &[stream @ 0..=1, 0, capacity, 0, tag, data, extra, metadata] = args else {
            return Err("malformed FTB");
        };
        self.payload(data, capacity, s.class(Buffer::Output)?)?;
        if metadata != 0 {
            self.dma(extra, metadata)?;
        }
        let private = s.secondary && stream == 0;
        if (tag == 0) != private
            || !s.secondary && stream != 0
            || s.outputs
                .iter()
                .chain(&s.refs)
                .chain(&s.deferred)
                .any(|d| d.address.data == data)
        {
            return Err("invalid FTB identity");
        }
        let dst = Destination {
            stream,
            capacity,
            address: Address { data, extra },
            metadata,
            tag,
        };
        if private {
            s.refs.push_back(dst);
        } else {
            s.outputs.push_back(dst);
        }
        Ok(())
    }
    pub(super) fn frame(
        &mut self,
        cx: &mut Ctx,
        sid: u32,
        s: &mut Session,
        op: Opcode,
        args: &[u32],
    ) -> Check<()> {
        if op == Opcode::Empty {
            self.empty(cx, sid, s, parse(s.decoder, args)?)?;
        } else {
            self.destination(s, args)?;
        }
        if s.awaiting_continue {
            return Ok(());
        }
        self.complete_frames(cx, sid, s)
    }
    pub(super) fn complete_frames(&mut self, cx: &mut Ctx, sid: u32, s: &mut Session) -> Check<()> {
        while !s.sources.is_empty() && !s.outputs.is_empty() && (!s.secondary || !s.refs.is_empty())
        {
            let src = s.sources.pop_front().ok_or("source underflow")?;
            let dst = s.outputs.pop_front().ok_or("destination underflow")?;
            let out = self
                .plans
                .get_mut(&sid)
                .and_then(std::collections::VecDeque::pop_front)
                .unwrap_or_default();
            if out.offset > dst.capacity
                || out.data.len() > (dst.capacity - out.offset) as usize
                || out.extra.len() > dst.metadata as usize
            {
                return Err("script exceeds lease");
            }
            if !out.data.is_empty() {
                cx.write(
                    self.payload(dst.address.data, dst.capacity, s.class(Buffer::Output)?)?
                        .offset(u64::from(out.offset)),
                    &out.data,
                );
            }
            if !out.extra.is_empty() {
                cx.write(self.dma(dst.address.extra, dst.metadata)?, &out.extra);
            }
            if let Some(reference) = s.refs.pop_front() {
                self.reply(
                    Id::Fill,
                    &fill(sid, s, Source::default(), reference, &Picture::default()),
                );
            }
            let message = fill(sid, s, src, dst, &out);
            if out.hold {
                s.held.push_back(message);
            } else {
                self.reply(Id::Fill, &message);
            }
        }
        Ok(())
    }
}
