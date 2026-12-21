//! Independent checks for matrix routing commands and a deterministic
//! session clock. Time is in microseconds.
use super::{Answer, Direction, INVALID, Model, Phase, Response, addr, half, word, words};
use q6::{
    asm::{self, Bridge, Link, Stream, sync},
    pcm,
};

pub(super) fn link(stream: Stream, op: u32, b: &[u8]) -> Response<Link> {
    let flags = word(b, 0)?;
    let (bridge, topology, tail) = match op {
        asm::ASM_STREAM_CMD_OPEN_LOOPBACK_V2 if flags == 0 && word(b, 4)? == 0 => {
            (Bridge::Loopback, word(b, 8)?, 12)
        }
        asm::ASM_STREAM_CMD_OPEN_TRANSCODE_LOOPBACK
            if flags & !(1 << 28) == 0 && word(b, 16)? == 0 =>
        {
            (
                Bridge::Transcode(word(b, 4)?, word(b, 8)?, flags != 0),
                word(b, 12)?,
                20,
            )
        }
        asm::ASM_STREAM_CMD_OPEN_READWRITE_V2 if flags & !16 == 0 => (
            Bridge::Memory(word(b, 8)?, word(b, 12)?, flags != 0),
            word(b, 4)?,
            16,
        ),
        _ => return Err(INVALID),
    };
    if b.len() != tail + 4 || half(b, tail + 2)? != 0 {
        return Err(INVALID);
    }
    let link = Link {
        stream,
        bridge,
        topology,
        bits: half(b, tail)?,
    };
    link.check().map_err(|_| INVALID)?;
    Ok(link)
}

/// Mixer state and its stream time base. Smooth adjustment and clock
/// recovery are recorded. No sample-rate conversion is simulated.
#[derive(Clone, Copy, Debug, Default)]
pub struct Mixer {
    /// Lower render-window threshold.
    pub start: Option<i64>,
    /// Upper render-window threshold.
    pub end: Option<i64>,
    /// Use the local clock.
    pub local: bool,
    /// Recover the clock automatically.
    pub recover: bool,
    /// Smooth clock changes enabled.
    pub smooth: bool,
    /// Last explicitly timestamped buffer.
    pub timestamp: Option<u64>,
    base: i64,
    running: Option<u64>,
}
impl Mixer {
    pub(super) fn set(&mut self, b: &[u8], running: bool) -> Response<()> {
        if b.len() != 40 || b[..12] != [0; 12] || word(b, 16)? != 0 || word(b, 20)? != sync::AVSYNC
        {
            return Err(INVALID);
        }
        let id = word(b, 24)?;
        let size = word(b, 28)?;
        if size != word(b, 12)?.checked_sub(12).ok_or(INVALID)? {
            return Err(INVALID);
        }
        let value = addr(b, 32)?;
        match (id, size) {
            (sync::WINDOW_START, 8) => self.start = Some(value.cast_signed()),
            (sync::WINDOW_END, 8) => self.end = Some(value.cast_signed()),
            (sync::RENDER, 4) if value <= 1 => self.local = value != 0,
            (sync::RECOVERY, 4) if value <= 1 => self.recover = value != 0,
            (sync::SMOOTH, 4) if value <= 1 && !running => self.smooth = value != 0,
            _ => return Err(INVALID),
        }
        Ok(())
    }
    pub(super) fn time(self, now: u64) -> i64 {
        let dt = self.running.map_or(0, |start| now.saturating_sub(start));
        self.base.saturating_add_unsigned(dt)
    }
    pub(super) fn run(&mut self, b: &[u8], now: u64) -> Response<()> {
        let t = addr(b, 4)?;
        let when = match (word(b, 0)?, t) {
            (0, 0) => now,
            (1, _) => t,
            (2, _) | (3, 0..=150_000) => now.checked_add(t).ok_or(INVALID)?,
            _ => return Err(INVALID),
        };
        self.running = Some(when);
        Ok(())
    }
    pub(super) fn adjust(&mut self, t: i64) -> Response<()> {
        self.base = self.base.checked_add(t).ok_or(INVALID)?;
        Ok(())
    }
    pub(super) fn pause(&mut self, now: u64) {
        self.base = self.time(now);
        self.running = None;
    }
    pub(super) fn flush(&mut self) {
        self.base = 0;
        self.running = None;
        self.timestamp = None;
    }
    pub(super) fn report(self, b: &[u8], direction: Direction, now: u64) -> Response<Answer> {
        if b.len() != 28
            || b[..12] != [0; 12]
            || word(b, 12)? != u32::from(direction == Direction::Capture)
            || word(b, 16)? != sync::AVSYNC
            || word(b, 20)? != sync::TIME
            || word(b, 24)? != 40
        {
            return Err(INVALID);
        }
        let mut data = words(&[0, sync::AVSYNC, sync::TIME, 28]);
        data.extend(self.time(now).to_le_bytes());
        data.extend(now.to_le_bytes());
        data.extend(self.timestamp.unwrap_or(0).to_le_bytes());
        data.extend((u32::from(self.timestamp.is_some()) << 31).to_le_bytes());
        Ok(Answer::Reply(sync::RESPONSE, data))
    }
}

impl Model {
    /// Move PCM through the simulated capture and playback mixers. An
    /// inactive route, disconnected processor or compressed codec returns
    /// false without consuming input. Time-based playback begins only at
    /// the programmed run instant. Physical effects are outside this model.
    pub fn forward(&mut self, id: Stream, now: hw::Instant, bytes: usize) -> bool {
        let Some(remote) = self.streams.get(&id.port()) else {
            return false;
        };
        let micros = now.as_nanos() / 1000;
        if !self.present.is_present()
            || remote.phase != Phase::Running
            || remote.mixer.running.is_none_or(|when| micros < when)
        {
            return false;
        }
        match remote.link.map(|link| link.bridge) {
            Some(Bridge::Loopback) => {}
            Some(Bridge::Transcode(i, o, _))
                if pcm::Version::from_id(i).is_some() && pcm::Version::from_id(o).is_some() => {}
            _ => return false,
        }
        for matrix in [0, 1] {
            let Some(ids) = self.routes.get(&(matrix, u16::from(id.session()))) else {
                return false;
            };
            if ids.is_empty()
                || ids.iter().any(|id| {
                    self.processors
                        .get(id)
                        .is_none_or(|port| !self.running.contains(port))
                })
            {
                return false;
            }
        }
        let data = self.capture_bytes(bytes);
        self.output.extend(data);
        self.streams
            .get_mut(&id.port())
            .expect("active stream")
            .mixer
            .timestamp = Some(micros);
        true
    }
}
