//! Mapped PCM and compressed audio. Linux aoc_alsa_pcm.c,
//! aoc_alsa_compr.c and aoc_alsa.h.
//!
//! Every tracker belongs to one ring in one firmware epoch. Output
//! publication advertises data already supplied by the host. Input
//! observations never change the firmware's reader. The host remains
//! responsible for mapping rights, sample scheduling and CPU or DMA
//! ownership. Drop trackers and pending windows on stop or reset.
use crate::{
    Buffer, Direction, Error, Fault, Invalid, Progress, Result,
    error::{STATE, transport},
};
use ipc::{
    Cyclic,
    cyclic::{Flow, Snapshot},
};

pub use aoc_command::control::{
    AAUDIO_CAPTURE, AAUDIO_PLAYBACK, OFFLOAD, OFFLOAD_BYTES, OFFLOAD_EOF,
};
const BAD: Error = Error::Device(Fault::Counter);
const COUNT: Error = Error::Invalid(Invalid::Count);

/// A cyclic interval relative to a particular sample of the ring.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[must_use]
pub struct Window {
    seen: Snapshot,
    progress: Progress,
    offset: u32,
    bytes: u32,
    lost: u32,
}
impl Window {
    /// Counter sample before any output publication.
    pub const fn snapshot(self) -> Snapshot {
        self.seen
    }
    /// Position and elapsed periods since the previous completion.
    pub const fn progress(self) -> Progress {
        self.progress
    }
    /// Initial payload offset in the actual service buffer.
    pub const fn offset(self) -> u32 {
        self.offset
    }
    /// Newly available capture bytes, or the exact output interval to
    /// initialize. Decoder priming can be smaller than free space.
    pub const fn bytes(self) -> u32 {
        self.bytes
    }
    /// Capture bytes overwritten since the last completed observation.
    pub const fn lost(self) -> u32 {
        self.lost
    }
    /// Contiguous byte counts from [Self::offset] and then from zero.
    pub fn split(self) -> (usize, usize) {
        let first = self.bytes.min(self.seen.buffer.len - self.offset);
        (first as usize, (self.bytes - first) as usize)
    }
}

/// Sample and account a continuous mapped data path. Use
/// [crate::Playback::mapped] or [crate::Capture::mapped] after prepare.
#[derive(Debug)]
#[must_use]
pub struct Mapped {
    expected: Snapshot,
    buffer: Buffer,
    frame: u16,
    peer: u64,
    prime: Option<u32>,
}
impl Mapped {
    pub(crate) fn new(
        seen: Snapshot,
        direction: Direction,
        buffer: Buffer,
        frame: u16,
        decoder: bool,
    ) -> Result<Self> {
        if !seen.valid() {
            return Err(BAD);
        }
        if !buffer.valid(frame) || buffer.bytes > seen.buffer.len {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        match (direction, seen.flow) {
            (Direction::Playback, Flow::Output) => {}
            (Direction::Capture, Flow::Input) if !decoder => {
                // Require a known physical origin. An old pending count
                // alone cannot reveal how often the producer has lapped.
                if seen.pending() != 0 {
                    return Err(BAD);
                }
            }
            _ => return Err(Error::Invalid(Invalid::Direction)),
        }
        Ok(Self {
            expected: seen,
            buffer,
            frame,
            peer: 0,
            prime: decoder.then_some(buffer.bytes),
        })
    }
    /// Bytes consumed by firmware or produced by the capture source at
    /// the most recent completed observation.
    pub const fn observed(&self) -> u64 {
        self.peer
    }
    /// Full service extent. It can differ from the negotiated PCM size.
    pub const fn segment(&self) -> hw::Segment {
        self.expected.buffer
    }
    fn window(&self, seen: Snapshot) -> Result<Window> {
        if !seen.follows(self.expected) {
            return Err(BAD);
        }
        let delta = seen.remote().wrapping_sub(self.expected.remote());
        let total = self.peer.checked_add(u64::from(delta)).ok_or(COUNT)?;
        let cap = seen.buffer.len;
        let (offset, bytes, available, lost) = match seen.flow {
            Flow::Output => {
                let free = seen.writable().ok_or(BAD)?;
                let bytes = self.prime.map_or(free, |limit| limit.min(free));
                (seen.cursor, bytes, free, 0)
            }
            Flow::Input => {
                let bytes = delta.min(cap);
                let lost = delta - bytes;
                // The consumer never moves. Account for earlier u32
                // counter wraps before reducing by a non-power-of-two ring.
                let size = u64::from(cap);
                let start = (total - u64::from(bytes)) % size;
                let offset = ((u64::from(seen.cursor) + start) % size) as u32;
                (offset, bytes, bytes, lost)
            }
        };
        Ok(Window {
            seen,
            offset,
            bytes,
            lost,
            progress: Progress::at(
                self.buffer,
                self.frame,
                self.peer,
                total,
                available as usize,
            ),
        })
    }
    /// Inspect available work without consuming notifications. Sample
    /// more often than every 2^32 bytes of peer progress.
    pub fn observe(&self, io: &(impl Cyclic + ?Sized)) -> Result<Window> {
        self.window(io.snapshot().map_err(transport)?)
    }
    /// Finish one observation. On output every byte in `window` must
    /// be initialized and available to the service. On capture call
    /// after reading the data. Discard the copy if overrun is reported.
    /// Failure never consumes the observation.
    pub fn complete(&mut self, io: &mut (impl Cyclic + ?Sized), window: Window) -> Result<()> {
        let seen = window.seen;
        if self.window(seen)? != window {
            return Err(STATE);
        }
        let next = match seen.flow {
            Flow::Output => {
                let next = seen.advanced(window.bytes).ok_or(BAD)?;
                io.publish(seen, window.bytes).map_err(transport)?;
                next
            }
            Flow::Input => {
                let current = io.snapshot().map_err(transport)?;
                if !current.follows(seen) {
                    return Err(BAD);
                }
                let lost = current
                    .tx
                    .wrapping_sub(seen.tx)
                    .saturating_sub(seen.buffer.len - window.bytes);
                if lost != 0 {
                    return Err(Error::Device(Fault::Overrun(lost)));
                }
                seen
            }
        };
        self.expected = next;
        self.peer = window.progress.bytes;
        self.prime = None;
        Ok(())
    }
    /// Advance a fully initialized external mapping. Prime PCM output
    /// with the available ring and decoder output with at most the
    /// negotiated buffer. Refill all free bytes on subsequent calls.
    /// Capture returns progress without acknowledging the data.
    pub fn poll(&mut self, io: &mut (impl Cyclic + ?Sized)) -> Result<Window> {
        let window = self.observe(io)?;
        self.complete(io, window)?;
        Ok(window)
    }
}

/// Raw decoder and entrypoint totals for a single source.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Counters {
    /// Entrypoint selector.
    pub source: u8,
    /// Negotiated output sampling rate.
    pub rate_hz: u32,
    /// Decoder frame count.
    pub decoded: u64,
    /// Rendered samples at the firmware's 48 kHz reference rate.
    pub samples: u64,
}
/// Offload positions relative to a pair of initial counters.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Frames {
    /// Decoded PCM frames.
    pub decoded: u64,
    /// PCM frames already rendered, at the negotiated rate.
    pub rendered: u64,
}
impl Counters {
    /// Require monotonic totals from the same source in one session.
    /// Scale only the difference, preserving subsecond precision.
    pub fn since(self, base: Self) -> Result<Frames> {
        if self.source != base.source || self.rate_hz != base.rate_hz || self.rate_hz == 0 {
            return Err(Error::Invalid(Invalid::Decoder));
        }
        let decoded = self.decoded.checked_sub(base.decoded).ok_or(BAD)?;
        let samples = self.samples.checked_sub(base.samples).ok_or(BAD)?;
        let rendered = u128::from(samples) * u128::from(self.rate_hz) / 48_000;
        Ok(Frames {
            decoded,
            rendered: u64::try_from(rendered).map_err(|_| COUNT)?,
        })
    }
}

#[cfg(kani)]
mod proofs;
