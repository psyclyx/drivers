//! PCM and compressed ring I/O. linux: aoc_audio_read, aoc_audio_write,
//! aoc_pcm_update_pos. Compute the peer position from local byte counts
//! and coherent ring occupancy, including a partial period after wrap.
use crate::{Buffer, Error, Fault, Invalid, Result, Wait, error::transport};
use hw::{Bound, Diag, Sleep, wait::Paced};
use ipc::{Occupancy, Stream};
/// Direction from the host's perspective.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Write to the downstream ring.
    Playback,
    /// Read from the upstream ring.
    Capture,
}

/// Peer cursor since the last stream reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Progress {
    /// Total bytes consumed or produced.
    pub bytes: u64,
    /// Completed physical frames, or bytes for compressed offload.
    pub frames: u64,
    /// Whole periods elapsed since the previous observation.
    pub periods: u64,
    /// Byte position modulo the PCM buffer.
    pub position: u32,
    /// Period-aligned position in bytes.
    pub aligned: u32,
    /// Free playback or readable capture bytes.
    pub available: usize,
}

impl Progress {
    pub(crate) fn at(
        buffer: Buffer,
        frame: u16,
        previous: u64,
        bytes: u64,
        available: usize,
    ) -> Self {
        let period = u64::from(buffer.period);
        let periods = bytes / period - previous / period;
        let position = (bytes % u64::from(buffer.bytes)) as u32;
        Self {
            bytes,
            frames: bytes / u64::from(frame),
            periods,
            position,
            aligned: position - position % buffer.period,
            available,
        }
    }
}

/// State for one IPC stream. The host binds each call to the matching
/// ring and holds the sole producer or consumer lease, respectively.
pub struct Data {
    boot: ipc::Binding,
    direction: Direction,
    buffer: Buffer,
    frame: u16,
    capacity: usize,
    local: u64,
    peer: u64,
}
const BAD: Error = Error::Device(Fault::Counter);
const COUNT: Error = Error::Invalid(Invalid::Count);
/// Pure producer or consumer cursor calculation. The transport can
/// have a different capacity from the negotiated PCM buffer.
pub fn remote(direction: Direction, local: u64, capacity: usize, o: Occupancy) -> Result<u64> {
    match direction {
        Direction::Playback => {
            let pending = capacity.checked_sub(o.writable).ok_or(BAD)?;
            local.checked_sub(pending as u64).ok_or(BAD)
        }
        Direction::Capture => {
            if o.lost != 0 {
                return Err(Error::Device(Fault::Overrun(o.lost)));
            }
            if o.readable > capacity {
                return Err(BAD);
            }
            local.checked_add(o.readable as u64).ok_or(COUNT)
        }
    }
}
impl Data {
    pub(crate) fn for_owner(mut self, owner: crate::ctrl::Owner) -> Self {
        self.boot = owner.binding();
        self
    }
    fn occupancy<S: Stream + ?Sized>(&mut self, io: &mut S) -> Result<Occupancy> {
        if !self.boot.bind(io.generation()) {
            return Err(Error::Gone);
        }
        io.occupancy().map_err(transport)
    }
    /// Start accounting on an empty, synchronized service ring. Pass
    /// the ring's actual capacity and a frame width of one for offload.
    pub fn new(direction: Direction, buffer: Buffer, frame: u16, capacity: usize) -> Result<Self> {
        if !buffer.valid(frame) || capacity < usize::from(frame) {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        Ok(Self {
            direction,
            boot: ipc::Binding::new(),
            buffer,
            frame,
            capacity,
            local: 0,
            peer: 0,
        })
    }
    /// Bytes transferred by the host.
    pub const fn transferred(&self) -> u64 {
        self.local
    }
    /// Last observed peer position in bytes.
    pub const fn observed(&self) -> u64 {
        self.peer
    }
    /// Reset after a stream stop and ring flush. Reject residual data.
    pub fn reset<S: Stream + ?Sized>(&mut self, io: &mut S) -> Result<()> {
        let o = self.occupancy(io)?;
        let peer = remote(self.direction, 0, self.capacity, o)?;
        if peer != 0 {
            return Err(BAD);
        }
        self.local = 0;
        self.peer = 0;
        Ok(())
    }
    fn cursor(&self, o: Occupancy) -> Result<u64> {
        let p = remote(self.direction, self.local, self.capacity, o)?;
        if p < self.peer {
            return Err(BAD);
        }
        Ok(p)
    }
    /// Queue a byte prefix. Returns zero on backpressure. If a transfer
    /// ends between frames, pass the remaining suffix on the next call.
    pub fn write<S: Stream + ?Sized>(&mut self, io: &mut S, bytes: &[u8]) -> Result<usize> {
        if self.direction != Direction::Playback {
            return Err(Error::Invalid(Invalid::Direction));
        }
        let o = self.occupancy(io)?;
        self.cursor(o)?;
        let n = o.writable;
        let bytes = &bytes[..bytes.len().min(n)];
        if bytes.is_empty() {
            return Ok(0);
        }
        self.local.checked_add(bytes.len() as u64).ok_or(COUNT)?;
        let n = io.try_write(bytes).map_err(transport)?;
        if n > bytes.len() {
            return Err(BAD);
        }
        self.local += n as u64;
        Ok(n)
    }
    /// Consume a byte prefix. Signal a ring overrun before exposing
    /// overwritten data. On overrun discard pending data and reset.
    pub fn read<S: Stream + ?Sized>(&mut self, io: &mut S, bytes: &mut [u8]) -> Result<usize> {
        if self.direction != Direction::Capture {
            return Err(Error::Invalid(Invalid::Direction));
        }
        let o = self.occupancy(io)?;
        self.cursor(o)?;
        let max = bytes.len().min(o.readable);
        if max == 0 {
            return Ok(0);
        }
        let n = io.try_read(&mut bytes[..max]).map_err(transport)?;
        if n > max {
            return Err(BAD);
        }
        self.local += n as u64;
        Ok(n)
    }
    /// Discard one scratch-buffer chunk, including after an overrun.
    /// Use only with input quiesced. Repeat until zero then call `reset`.
    pub fn discard<S: Stream + ?Sized>(&self, io: &mut S, scratch: &mut [u8]) -> Result<usize> {
        if self.direction != Direction::Capture {
            return Err(Error::Invalid(Invalid::Direction));
        }
        if scratch.is_empty() {
            return Err(Error::Invalid(Invalid::Workspace));
        }
        if !self.boot.accepts(io.generation()) {
            return Err(Error::Gone);
        }
        let n = io.try_read(scratch).map_err(transport)?;
        if n > scratch.len() {
            return Err(BAD);
        }
        Ok(n)
    }
    /// Snapshot hardware progress, consuming only period notifications.
    pub fn progress<S: Stream + ?Sized>(&mut self, io: &mut S) -> Result<Progress> {
        let o = self.occupancy(io)?;
        let bytes = self.cursor(o)?;
        let available = match self.direction {
            Direction::Capture => o.readable,
            Direction::Playback => o.writable,
        };
        let progress = Progress::at(self.buffer, self.frame, self.peer, bytes, available);
        self.peer = bytes;
        Ok(progress)
    }
    /// Wait until firmware consumes all queued output. Use while
    /// playback is active. A compressed decoder may still hold frames.
    pub async fn drain<S: Stream + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut S,
        h: &H,
        bound: Bound,
    ) -> Result<()> {
        if self.direction != Direction::Playback {
            return Err(Error::Invalid(Invalid::Direction));
        }
        let mut pace = Paced::start(h, Wait::Drain, bound);
        loop {
            if !self.boot.accepts(io.generation()) {
                return Err(Error::Gone);
            }
            let o = io.occupancy().map_err(transport)?;
            let bytes = self.cursor(o)?;
            if bytes == self.local {
                return pace.ready(Ok(()));
            }
            pace.not_yet(self.local - bytes).await?;
        }
    }
}

/// AoC DisplayPort feed. The remote produces audio which the host
/// forwards to a display transport. linux: aoc_displayport_read.
pub struct DisplayPort {
    data: Data,
    threshold: usize,
    started: bool,
}
impl DisplayPort {
    /// Firmware service directory name.
    pub const SERVICE: &'static str = "audio_displayport";
    /// Require `threshold` bytes before the first transfer. Linux
    /// normally buffers two periods. This must fit the ring.
    pub fn new(data: Data, threshold: usize) -> Result<Self> {
        if data.direction != Direction::Capture {
            return Err(Error::Invalid(Invalid::Direction));
        }
        if threshold < data.buffer.period as usize || threshold > data.capacity {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        Ok(Self {
            data,
            threshold,
            started: false,
        })
    }
    /// Underlying input accounting, for discard and progress reporting.
    pub fn data(&mut self) -> &mut Data {
        &mut self.data
    }
    /// Rearm the startup threshold on a synchronized empty ring.
    pub fn reset<S: Stream + ?Sized>(&mut self, io: &mut S) -> Result<()> {
        self.data.reset(io)?;
        self.started = false;
        Ok(())
    }
    /// Read one display period, filling the destination with silence
    /// during prefill or an underrun. Return the number of valid bytes.
    pub fn period<S: Stream + ?Sized>(&mut self, io: &mut S, dst: &mut [u8]) -> Result<usize> {
        if dst.len() != self.data.buffer.period as usize {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        let o = self.data.occupancy(io)?;
        dst.fill(0);
        self.data.cursor(o)?;
        if o.readable < dst.len() || (!self.started && o.readable < self.threshold) {
            return Ok(0);
        }
        self.started = true;
        let mut done = 0;
        while done < dst.len() {
            let n = self.data.read(io, &mut dst[done..])?;
            if n == 0 {
                break;
            }
            done += n;
        }
        Ok(done)
    }
}
