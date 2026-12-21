//! ASM stream controls and remote DMA.
use super::{
    Answer, BUSY, Ctx, Direction, Header, INVALID, Model, NOT_READY, Response, UNSUPPORTED, addr,
    asm,
    matrix::{self, Mixer},
    service, word, words,
};
use hw::BusAddr;
use q6::{
    asm::{Stream, Transfer},
    pcm,
};
/// Simulated remote stream state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Ready to receive PCM or compressed data.
    Open,
    /// Active.
    Running,
    /// Paused.
    Paused,
    /// Session sleeping.
    Suspended,
    /// Playback rendered.
    Drained,
}

#[derive(Clone, Copy, Debug)]
struct Shared {
    position: BusAddr,
    ring: BusAddr,
    bytes: u32,
    cursor: u32,
    counter: u32,
}
/// DSP-side stream state.
#[derive(Clone, Copy, Debug)]
pub struct Remote {
    /// Playback or capture.
    pub direction: Direction,
    /// Current remote state.
    pub phase: Phase,
    /// Opened as a gapless playback decoder.
    pub gapless: bool,
    /// Leading delay and trailing padding in samples.
    pub trim: [u32; 2],
    /// Media type opened by the host.
    pub media: u32,
    /// Configured aptX sample rate.
    pub aptx_rate: Option<u32>,
    /// HCI order Bluetooth address sent to the aptX decoder.
    pub aptx_address: Option<[u8; 6]>,
    /// Raw AAC program configuration element length in bits.
    pub pce_bits: Option<u16>,
    /// Confirmed PCM media format.
    pub format: Option<pcm::Format>,
    /// Output PCM profile for a memory-to-memory effects path.
    pub encoded: Option<pcm::Format>,
    /// Capture frame descriptors requested.
    pub metadata: bool,
    /// Active bidirectional processing path, if any.
    pub link: Option<asm::Link>,
    /// Render controls and clock readback.
    pub mixer: Mixer,
    shared: Option<Shared>,
}
impl Remote {
    fn open(id: Stream, h: Header, b: &[u8]) -> Response<Self> {
        let mut link = None;
        let (direction, media) = match h.opcode {
            asm::ASM_STREAM_CMD_OPEN_WRITE_V3 | asm::ASM_STREAM_CMD_OPEN_PULL_MODE_WRITE => {
                (Direction::Playback, word(b, 12)?)
            }
            asm::ASM_STREAM_CMD_OPEN_READ_V3 | asm::ASM_STREAM_CMD_OPEN_PUSH_MODE_READ => {
                (Direction::Capture, word(b, 12)?)
            }
            asm::ASM_STREAM_CMD_OPEN_WRITE_COMPRESSED => (Direction::Playback, word(b, 4)?),
            asm::ASM_STREAM_CMD_OPEN_READ_COMPRESSED => (Direction::Capture, 0),
            asm::ASM_STREAM_CMD_OPEN_LOOPBACK_V2
            | asm::ASM_STREAM_CMD_OPEN_TRANSCODE_LOOPBACK
            | asm::ASM_STREAM_CMD_OPEN_READWRITE_V2 => {
                let cfg = matrix::link(id, h.opcode, b)?;
                link = Some(cfg);
                let input = match cfg.bridge {
                    asm::Bridge::Loopback => pcm::Version::V2.id(),
                    asm::Bridge::Transcode(i, ..) | asm::Bridge::Memory(i, ..) => i,
                };
                (Direction::Playback, input)
            }
            _ => return Err(UNSUPPORTED),
        };
        let mut format = None;
        let mut shared = None;
        if matches!(
            h.opcode,
            asm::ASM_STREAM_CMD_OPEN_PULL_MODE_WRITE | asm::ASM_STREAM_CMD_OPEN_PUSH_MODE_READ
        ) {
            let p = Shared {
                position: BusAddr(addr(b, 16)?),
                ring: BusAddr(addr(b, 32)?),
                bytes: word(b, 40)?,
                cursor: 0,
                counter: 0,
            };
            if p.position.0 != addr(b, 76)?
                || p.ring.0 != addr(b, 88)?
                || p.bytes > word(b, 96)?
                || p.bytes == 0
            {
                return Err(INVALID);
            }
            shared = Some(p);
            format = Some(pcm::Format::parse(pcm::Version::V3, &b[56..76]).map_err(|_| INVALID)?);
        }
        Ok(Self {
            direction,
            phase: Phase::Open,
            aptx_rate: None,
            aptx_address: None,
            pce_bits: None,
            gapless: h.opcode == asm::ASM_STREAM_CMD_OPEN_WRITE_V3 && word(b, 0)? & (1 << 31) != 0,
            trim: [0; 2],
            media,
            format,
            encoded: None,
            metadata: (direction == Direction::Capture
                || h.opcode == asm::ASM_STREAM_CMD_OPEN_READWRITE_V2)
                && word(b, 0)? & 16 != 0,
            shared,
            link,
            mixer: Mixer::default(),
        })
    }
    fn aac(&mut self, data: &[u8], capture: bool) -> Response<()> {
        use super::half;
        if capture {
            if data.len() != 16
                || !matches!(word(data, 4)?, 2 | 5 | 29)
                || half(data, 8)? > 3
                || half(data, 10)? > 2
            {
                return Err(INVALID);
            }
            return Ok(());
        }
        let framing = half(data, 0)?;
        if framing > 4 || !matches!(half(data, 2)?, 2 | 5 | 22 | 29) {
            return Err(INVALID);
        }
        let bits = half(data, 6)?;
        let used = usize::from(bits);
        if data.len() != 12 + used.div_ceil(32) * 4
            || (bits != 0 && (framing != 3 || half(data, 4)? != 0))
        {
            return Err(INVALID);
        }
        for bit in used..(data.len() - 12) * 8 {
            if data[12 + bit / 8] & (0x80 >> (bit % 8)) != 0 {
                return Err(INVALID);
            }
        }
        self.pce_bits = Some(bits);
        Ok(())
    }
    fn bluetooth(&mut self, b: &[u8]) -> Response<()> {
        if self.media != asm::codec::APTX
            || self.aptx_rate.is_none()
            || b.len() != 20
            || word(b, 4)? != 12
        {
            return Err(INVALID);
        }
        let lap = word(b, 8)?.to_le_bytes();
        let uap = u8::try_from(word(b, 12)?).map_err(|_| INVALID)?;
        let [e, f] = u16::try_from(word(b, 16)?)
            .map_err(|_| INVALID)?
            .to_le_bytes();
        if lap[3] != 0 {
            return Err(INVALID);
        }
        self.aptx_address = Some([lap[0], lap[1], lap[2], uap, e, f]);
        Ok(())
    }
    fn encoder(&self) -> Option<u32> {
        match self.link.map(|p| p.bridge) {
            Some(asm::Bridge::Memory(_, id, _)) => Some(id),
            _ => None,
        }
    }
    fn update(&mut self, b: &[u8], capture: bool) -> Response<()> {
        if self.encoder().is_none() && capture != (self.direction == Direction::Capture) {
            return Err(INVALID);
        }
        let at = if capture { 12 } else { 0 };
        let size = word(b, at)? as usize;
        let data = b.get(at + 4..).ok_or(INVALID)?;
        if data.len() != size {
            return Err(INVALID);
        }
        if capture && word(b, 4)? as usize != size + 8 {
            return Err(INVALID);
        }
        let (media, dest) = match (capture, self.encoder()) {
            (true, Some(enc)) => (enc, &mut self.encoded),
            _ => (self.media, &mut self.format),
        };
        if let Some(version) = pcm::Version::from_id(media) {
            *dest = Some(pcm::Format::parse(version, data).map_err(|_| INVALID)?);
        } else if media == asm::codec::APTX {
            if capture || data.len() != 4 {
                return Err(INVALID);
            }
            self.aptx_rate = Some(word(data, 0)?);
            self.aptx_address = None;
        } else if media == asm::codec::AAC {
            self.aac(data, capture)?;
        }
        Ok(())
    }
}
impl Model {
    pub(super) fn capture_bytes(&mut self, n: usize) -> Vec<u8> {
        (0..n)
            .map(|_| self.input.pop_front().unwrap_or(0))
            .collect()
    }
    fn transfer(
        &mut self,
        cx: &mut Ctx,
        id: Stream,
        remote: &Remote,
        op: u32,
        b: &[u8],
    ) -> Response<Answer> {
        if remote.gapless && remote.phase == Phase::Drained && op == asm::ASM_DATA_CMD_WRITE_V2 {
            let marker = asm::gapless::Marker::parse(id, b).map_err(|_| INVALID)?;
            self.range(service::ASM, marker.handle.get(), marker.address, 1)?;
            return Ok(Answer::Event(
                asm::ASM_DATA_EVENT_WRITE_DONE_V2,
                b[..16].to_vec(),
            ));
        }
        let t = Transfer::parse(id, op, b).map_err(|_| INVALID)?;
        let block = t.block();
        let r = block.region;
        self.range(service::ASM, block.handle.get(), r.address, r.bytes)?;
        if remote.shared.is_some() || matches!(remote.phase, Phase::Suspended | Phase::Drained) {
            return Err(NOT_READY);
        }
        let address = BusAddr(r.address);
        let (dir, media) = if matches!(t, Transfer::Read(_)) && remote.encoder().is_some() {
            (Direction::Capture, remote.encoded)
        } else {
            (remote.direction, remote.format)
        };
        let frame = media.map_or(1, pcm::Format::frame_bytes);
        match (t, dir) {
            (Transfer::Write(_, boundary), Direction::Playback) => {
                if let asm::Timestamp::Time(t) = boundary.timestamp {
                    self.streams
                        .get_mut(&id.port())
                        .ok_or(INVALID)?
                        .mixer
                        .timestamp = Some(t);
                }

                let mut data = vec![0; r.bytes as usize];
                cx.read(address, &mut data);
                self.output.extend_from_slice(&data);
                let mut done = b[..12].to_vec();
                done.extend_from_slice(&0u32.to_le_bytes());
                Ok(Answer::Event(asm::ASM_DATA_EVENT_WRITE_DONE_V2, done))
            }
            (Transfer::Read(..), Direction::Capture) => {
                let offset = if remote.metadata { 32 } else { 0 };
                let capacity = (r.bytes as usize).checked_sub(offset).ok_or(INVALID)?;
                let bytes = if self.input.is_empty() {
                    capacity
                } else {
                    capacity.min(self.input.len())
                };
                let bytes = bytes / frame * frame;
                if bytes == 0 {
                    return Err(INVALID);
                }
                let ticks = cx.now().as_nanos() / 1000;
                self.streams
                    .get_mut(&id.port())
                    .ok_or(INVALID)?
                    .mixer
                    .timestamp = Some(ticks);
                let stamp = ticks as u32;
                let high = (ticks >> 32) as u32;
                if remote.metadata {
                    cx.write(
                        address,
                        &words(&[
                            offset as u32,
                            bytes as u32,
                            (bytes / frame) as u32,
                            stamp,
                            high,
                            1 << 31,
                        ]),
                    );
                }
                cx.write(address.offset(offset as u64), &self.capture_bytes(bytes));
                let mut done = words(&[0]);
                done.extend_from_slice(&b[..12]);
                let flags = (1 << 31) | (u32::from(remote.metadata) << 30);
                done.extend_from_slice(&words(&[
                    bytes as u32,
                    offset as u32,
                    stamp,
                    high,
                    flags,
                    1,
                    block.sequence,
                ]));
                Ok(Answer::Event(asm::ASM_DATA_EVENT_READ_DONE_V2, done))
            }
            _ => Err(INVALID),
        }
    }
    pub(super) fn stream(&mut self, cx: &mut Ctx, h: Header, b: &[u8]) -> Response<Answer> {
        let port = h.destination.port;
        if port != h.source.port {
            return Err(INVALID);
        }
        let id = Stream::from_port(port).map_err(|_| INVALID)?;
        if matches!(
            h.opcode,
            asm::ASM_STREAM_CMD_OPEN_WRITE_V3
                | asm::ASM_STREAM_CMD_OPEN_READ_V3
                | asm::ASM_STREAM_CMD_OPEN_WRITE_COMPRESSED
                | asm::ASM_STREAM_CMD_OPEN_READ_COMPRESSED
                | asm::ASM_STREAM_CMD_OPEN_PUSH_MODE_READ
                | asm::ASM_STREAM_CMD_OPEN_PULL_MODE_WRITE
                | asm::ASM_STREAM_CMD_OPEN_LOOPBACK_V2
                | asm::ASM_STREAM_CMD_OPEN_TRANSCODE_LOOPBACK
                | asm::ASM_STREAM_CMD_OPEN_READWRITE_V2
        ) {
            if self.streams.contains_key(&port) {
                return Err(BUSY);
            }
            let opened = Remote::open(id, h, b)?;
            if let Some(shared) = opened.shared {
                let levels = b.get(100..).ok_or(INVALID)?;
                if levels.len() != (word(b, 52)? as usize).checked_mul(4).ok_or(INVALID)? {
                    return Err(INVALID);
                }
                let levels = levels
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|b| u32::from_le_bytes(*b))
                    .collect::<Vec<_>>();
                if levels.last().is_some_and(|&n| n >= shared.bytes)
                    || levels.windows(2).any(|pair| pair[0] >= pair[1])
                {
                    return Err(INVALID);
                }
                self.levels.insert(port, levels);
            }
            self.streams.insert(port, opened);
            return Ok(Answer::Basic);
        }
        let now = cx.now().as_nanos() / 1000;
        let remote = self.streams.get_mut(&port).ok_or(NOT_READY)?;
        let loopback = matches!(
            remote.link.map(|l| l.bridge),
            Some(asm::Bridge::Loopback | asm::Bridge::Transcode(..))
        );
        match h.opcode {
            asm::ASM_STREAM_CMD_CLOSE => {
                self.streams.remove(&port);
                self.levels.remove(&port);
            }
            asm::ASM_SESSION_CMD_RUN_V2 => {
                if !loopback
                    && pcm::Version::from_id(remote.media).is_some()
                    && remote.format.is_none()
                {
                    return Err(NOT_READY);
                }
                if remote.encoder().and_then(pcm::Version::from_id).is_some()
                    && remote.encoded.is_none()
                {
                    return Err(NOT_READY);
                }
                remote.mixer.run(b, now)?;
                remote.phase = Phase::Running;
            }
            asm::ASM_SESSION_CMD_PAUSE if remote.phase == Phase::Running => {
                remote.mixer.pause(now);
                remote.phase = Phase::Paused;
            }
            asm::ASM_SESSION_CMD_SUSPEND if remote.phase == Phase::Paused => {
                remote.phase = Phase::Suspended;
            }
            asm::ASM_STREAM_CMD_FLUSH | asm::ASM_STREAM_CMD_FLUSH_READBUFS => {
                remote.mixer.flush();
                remote.phase = Phase::Open;
            }
            asm::sync::SET
                if remote.direction == Direction::Playback && remote.encoder().is_none() =>
            {
                remote.mixer.set(b, remote.phase == Phase::Running)?;
            }
            asm::sync::GET if remote.encoder().is_none() => {
                return remote.mixer.report(b, remote.direction, now);
            }
            asm::ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2 if !loopback => remote.update(b, false)?,
            asm::ASM_STREAM_CMD_SET_ENCDEC_PARAM => {
                if word(b, 0)? == asm::ASM_PARAM_ID_ENCDEC_ENC_CFG_BLK_V2 {
                    remote.update(b, true)?;
                } else if word(b, 0)? == asm::codec::APTX_DECODER_BT_ADDRESS {
                    remote.bluetooth(b)?;
                }
            }
            asm::ASM_DATA_CMD_WRITE_V2 | asm::ASM_DATA_CMD_READ_V2 if !loopback => {
                let copy = *remote;
                return self.transfer(cx, id, &copy, h.opcode, b);
            }
            asm::ASM_DATA_CMD_EOS | asm::ASM_DATA_CMD_EOS_V2 => {
                remote.mixer.pause(now);
                remote.phase = Phase::Drained;
                let event = if h.opcode == asm::ASM_DATA_CMD_EOS {
                    asm::ASM_DATA_EVENT_RENDERED_EOS
                } else {
                    asm::ASM_DATA_EVENT_RENDERED_EOS_V2
                };
                return Ok(Answer::Event(event, Vec::new()));
            }
            0x0001_0d9d => {
                let mut data = words(&[0]);
                data.extend(remote.mixer.time(now).to_le_bytes());
                data.extend(now.to_le_bytes());
                return Ok(Answer::Reply(h.opcode + 1, data));
            }
            0x0001_0d9f => {
                remote.mixer.adjust(addr(b, 0)?.cast_signed())?;
                return Ok(Answer::Reply(
                    h.opcode + 1,
                    words(&[0, word(b, 0)?, word(b, 4)?, 20, 0]),
                ));
            }
            0x0001_0daf => return Ok(Answer::Reply(h.opcode + 1, words(&[0, 500, 0]))),
            0x0001_0d67 | 0x0001_0d68 if remote.direction == Direction::Playback => {
                remote.trim[usize::from(h.opcode == 0x0001_0d68)] = word(b, 0)?;
            }
            0x0001_0bd5 | 0x0001_0bd6 | 0x0001_3218 | 0x0001_0d87 | 0x0001_321e => {}
            _ => return Err(UNSUPPORTED),
        }
        Ok(Answer::Basic)
    }
    /// Watermarks decoded from the currently open shared stream.
    pub fn watermarks(&self, id: Stream) -> Option<&[u32]> {
        self.levels.get(&id.port()).map(Vec::as_slice)
    }
    /// Simulate one transfer and emit the crossed byte watermarks in
    /// order. The previous offset is excluded and the new one included.
    /// Use [`Self::advance`] to simulate a polling-only client.
    pub fn advance_notifying(&mut self, cx: &mut Ctx, id: Stream, n: usize, micros: u64) {
        let ring = self.streams[&id.port()].shared.expect("shared stream");
        let marks = &self.levels[&id.port()];
        let split = marks.partition_point(|&level| level <= ring.cursor);
        let (head, tail) = marks.split_at(split);
        let crossed = tail
            .iter()
            .chain(head)
            .copied()
            .take_while(|&level| {
                let span = if level > ring.cursor {
                    level - ring.cursor
                } else {
                    ring.bytes - (ring.cursor - level)
                };
                span as usize <= n
            })
            .collect::<Vec<_>>();
        self.advance(cx, id, n, micros);
        for level in crossed {
            self.notify(id, asm::ASM_DATA_EVENT_WATERMARK, &level.to_le_bytes());
        }
    }
    /// Emulate one remote data burst and update the shared position
    /// counter. Limit bursts to a single ring revolution.
    pub fn advance(&mut self, cx: &mut Ctx, id: Stream, n: usize, micros: u64) {
        let remote = self.streams[&id.port()];
        assert_eq!(remote.phase, Phase::Running);
        let mut shared = remote.shared.expect("shared stream");
        let [a, b] =
            ipc::spans(shared.bytes as usize, shared.cursor as usize, n).expect("ring spans");
        cx.write_u32_le(shared.position, 0);
        for span in [a, b] {
            if span.is_empty() {
                continue;
            }
            let address = shared.ring.offset(span.start as u64);
            match remote.direction {
                Direction::Playback => {
                    let mut bytes = vec![0; span.len()];
                    cx.read(address, &mut bytes);
                    self.output.extend_from_slice(&bytes);
                }
                Direction::Capture => cx.write(address, &self.capture_bytes(span.len())),
            }
        }
        shared.cursor = ((u64::from(shared.cursor) + n as u64) % u64::from(shared.bytes)) as u32;
        shared.counter = shared.counter.wrapping_add(1).max(1);
        cx.write_u32_le(shared.position.offset(4), shared.cursor);
        cx.write_u64_le(shared.position.offset(8), micros);
        cx.write_u32_le(shared.position, shared.counter);
        self.streams.get_mut(&id.port()).unwrap().shared = Some(shared);
    }
}
