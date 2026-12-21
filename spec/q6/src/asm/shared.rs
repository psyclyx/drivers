//! PCM push and pull mode aperture layout.
//! linux: q6asm_open_shared_io, q6asm_set_shared_pos_buff and
//! q6asm_set_shared_circ_buff.
use super::{
    ASM_STREAM_CMD_OPEN_PULL_MODE_WRITE, ASM_STREAM_CMD_OPEN_PUSH_MODE_READ, Performance, Stream,
};
use crate::{
    Command, Direction, Encoded, Error, Reply, Result,
    memory::{Pool, Region},
    pcm,
    wire::{Writer, get32, get64, length32},
};
/// Open a PCM circular buffer and separate position aperture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Shared<'a> {
    /// Session and stream.
    pub stream: Stream,
    /// Host playback or capture.
    pub direction: Direction,
    /// Low-latency mode.
    pub performance: Performance,
    /// Processing topology.
    pub topology: u32,
    /// Interleaved samples.
    pub format: pcm::Format,
    /// Non-overlapping page-aligned position mapping.
    pub position: Region,
    /// Circular data mapping.
    pub ring: Region,
    /// Active circular data in bytes, excluding page padding.
    pub bytes: u32,
    /// Sorted, unique offsets within the active data.
    pub watermarks: &'a [u32],
}

impl Command for Shared<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        self.position.check()?;
        self.ring.check()?;
        self.format.check(pcm::Version::V3)?;
        if self.position.address + u64::from(self.position.bytes) > self.ring.address
            && self.ring.address + u64::from(self.ring.bytes) > self.position.address
        {
            return Err(Error::Address);
        }
        if self.bytes == 0
            || self.bytes > self.ring.bytes
            || !(self.bytes as usize).is_multiple_of(self.format.frame_bytes())
        {
            return Err(Error::Length);
        }
        let code = self.performance.code(self.direction)?;
        if !matches!(code, 1 | 2 | 4) {
            return Err(Error::Format);
        }
        w.u32(code << 29)?;
        w.u16(0)?;
        w.u16(self.format.bits)?;
        w.u32(self.topology)?;
        w.u32(pcm::Version::V3.id())?;
        for (region, size) in [(self.position, None), (self.ring, Some(self.bytes))] {
            w.u64(region.address)?;
            if let Some(size) = size {
                w.u32(size)?;
            }
            w.u16(Pool::Shared as u16)?;
            w.u16(1)?;
            w.u32(0)?;
        }
        w.u32(length32(self.watermarks.len())?)?;
        self.format.write(pcm::Version::V3, &mut w)?;
        for region in [self.position, self.ring] {
            w.u64(region.address)?;
            w.u32(region.bytes)?;
        }
        let mut previous = None;
        for &threshold in self.watermarks {
            if threshold >= self.bytes || previous.is_some_and(|p| p >= threshold) {
                return Err(Error::Field);
            }
            w.u32(threshold)?;
            previous = Some(threshold);
        }
        let op = match self.direction {
            Direction::Playback => ASM_STREAM_CMD_OPEN_PULL_MODE_WRITE,
            Direction::Capture => ASM_STREAM_CMD_OPEN_PUSH_MODE_READ,
        };
        Ok(self.stream.command(op, Reply::Basic, &w))
    }
}
/// DSP circular buffer position snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Position {
    /// Synchronization counter.
    pub counter: u32,
    /// Current byte offset in the ring.
    pub index: u32,
    /// DSP wall clock in microseconds.
    pub micros: u64,
}

impl Position {
    /// Decode a position, returning `None` during remote updates. The
    /// caller must recheck the counter before trusting the snapshot.
    pub fn parse(data: &[u8], bytes: u32) -> Result<Option<Self>> {
        let counter = get32(data, 0)?;
        if counter == 0 {
            return Ok(None);
        }
        let index = get32(data, 4)?;
        let micros = get64(data, 8)?;
        if index >= bytes {
            return Err(Error::Field);
        }
        Ok(Some(Self {
            counter,
            index,
            micros,
        }))
    }
}
