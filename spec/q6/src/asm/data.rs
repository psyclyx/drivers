//! Asynchronous data commands and replies. linux: q6asm_write,
//! q6asm_read_nolock and q6asm_callback.
use super::{
    ASM_DATA_CMD_READ_V2, ASM_DATA_CMD_WRITE_V2, ASM_DATA_EVENT_ENC_SR_CM_CHANGE_NOTIFY,
    ASM_DATA_EVENT_EOS, ASM_DATA_EVENT_READ_DONE_V2, ASM_DATA_EVENT_RENDERED_EOS,
    ASM_DATA_EVENT_RENDERED_EOS_V2, ASM_DATA_EVENT_SR_CM_CHANGE_NOTIFY, ASM_DATA_EVENT_WATERMARK,
    ASM_DATA_EVENT_WRITE_DONE_V2, ASM_SESSION_EVENT_RX_UNDERFLOW, ASM_SESSION_EVENTX_OVERFLOW,
    Stream,
};
use crate::{
    Command, Direction, Encoded, Error, Reply, Result, Service,
    memory::{Handle, Region},
    pcm::Channels,
    wire::{Writer, get16, get32, get64},
};
const VALID: u32 = 1 << 31;
const META: u32 = 1 << 30;
const CONTINUE: u32 = 1 << 29;
const EOF: u32 = 1 << 4;
/// Playback timestamp.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Timestamp {
    /// No timestamp.
    Immediate,
    /// Continue from the last buffer.
    Continue,
    /// Explicit session time in microseconds.
    Time(u64),
}

/// Playback buffer flags.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Boundary {
    /// Presentation time.
    pub timestamp: Timestamp,
    /// Last byte is a frame boundary.
    pub frame: bool,
    /// Last buffer in this stream.
    pub last: bool,
}

impl Boundary {
    /// Continuous audio without explicit frame or time metadata.
    pub const PCM: Self = Self {
        timestamp: Timestamp::Immediate,
        frame: false,
        last: false,
    };
    /// Numeric timestamp and write flags.
    pub const fn fields(self) -> (u64, u32) {
        let (time, mut flags) = match self.timestamp {
            Timestamp::Immediate => (0, 0),
            Timestamp::Continue => (0, CONTINUE),
            Timestamp::Time(t) => (t, VALID),
        };
        if self.frame {
            flags |= EOF;
        }
        if self.last {
            flags |= META;
        }
        (time, flags)
    }
}
/// One DMA transfer within an existing ASM mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Block {
    /// Stream to submit to.
    pub stream: Stream,
    /// ASM mapping.
    pub handle: Handle,
    /// Byte-aligned length at a 32-byte-aligned address.
    pub region: Region,
    /// Sequence number echoed in capture completions.
    pub sequence: u32,
}

/// Submit one shared DMA buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Transfer {
    /// Decode or play data.
    Write(Block, Boundary),
    /// Request encoded or PCM data.
    Read(Block),
}

impl Transfer {
    /// Buffer named in a data command.
    pub const fn block(self) -> Block {
        match self {
            Self::Write(b, _) | Self::Read(b) => b,
        }
    }
    /// Decode the data commands accepted by the ASM service.
    pub fn parse(stream: Stream, op: u32, bytes: &[u8]) -> Result<Self> {
        let address = get64(bytes, 0)?;
        let handle = Handle::new(Service::Asm, get32(bytes, 8)?)?;
        let region = Region {
            address,
            bytes: get32(bytes, 12)?,
        };
        let sequence = get32(bytes, 16)?;
        let b = Block {
            stream,
            handle,
            region,
            sequence,
        };
        b.check()?;
        match op {
            ASM_DATA_CMD_WRITE_V2 => {
                if bytes.len() != 32 {
                    return Err(Error::Length);
                }
                let flags = get32(bytes, 28)?;
                if flags & !(VALID | META | CONTINUE | EOF) != 0 {
                    return Err(Error::Field);
                }
                let timestamp = if flags & VALID != 0 {
                    Timestamp::Time(get64(bytes, 20)?)
                } else if flags & CONTINUE != 0 {
                    Timestamp::Continue
                } else {
                    Timestamp::Immediate
                };
                Ok(Self::Write(
                    b,
                    Boundary {
                        timestamp,
                        frame: flags & EOF != 0,
                        last: flags & META != 0,
                    },
                ))
            }
            ASM_DATA_CMD_READ_V2 if bytes.len() == 20 => Ok(Self::Read(b)),
            ASM_DATA_CMD_READ_V2 => Err(Error::Length),
            _ => Err(Error::Opcode),
        }
    }
}
impl Block {
    /// Check the address, size and handle namespace. The caller
    /// separately checks containment within the original mapping.
    pub fn check(self) -> Result<()> {
        if self.handle.service() != Service::Asm {
            return Err(Error::Handle);
        }
        if !self.region.address.is_multiple_of(32) {
            return Err(Error::Alignment);
        }
        if self.region.bytes == 0
            || self
                .region
                .address
                .checked_add(u64::from(self.region.bytes))
                .is_none()
        {
            return Err(Error::Address);
        }
        Ok(())
    }
}
impl Command for Transfer {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let b = self.block();
        b.check()?;
        let mut w = Writer::new(dst);
        w.u64(b.region.address)?;
        w.u32(b.handle.get())?;
        w.u32(b.region.bytes)?;
        w.u32(b.sequence)?;
        let (op, event) = match *self {
            Self::Write(_, boundary) => {
                let (time, flags) = boundary.fields();
                w.u64(time)?;
                w.u32(flags)?;
                (ASM_DATA_CMD_WRITE_V2, ASM_DATA_EVENT_WRITE_DONE_V2)
            }
            Self::Read(_) => (ASM_DATA_CMD_READ_V2, ASM_DATA_EVENT_READ_DONE_V2),
        };
        Ok(b.stream.command(op, Reply::Event(event), &w))
    }
}
/// Read completion details relative to the submitted address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Metadata {
    /// Offset to the first byte of encoded frames.
    pub offset: u32,
    /// Total encoded or PCM data bytes.
    pub bytes: u32,
    /// First sample timestamp in microseconds.
    pub timestamp: Option<u64>,
    /// Frame metadata precedes the samples.
    pub descriptors: bool,
    /// Number of encoded frames.
    pub frames: u32,
    /// Submitted sequence number.
    pub sequence: u32,
}

impl Metadata {
    /// Validate all data and descriptor ranges before touching memory.
    pub const fn check(self, capacity: u32) -> Result<()> {
        if self.offset > capacity || self.bytes > capacity - self.offset {
            return Err(Error::Length);
        }
        if self.descriptors && self.frames > self.offset / Frame::BYTES as u32 {
            return Err(Error::Length);
        }
        Ok(())
    }
}
/// One encoder metadata descriptor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Frame offset from the submitted address.
    pub offset: u32,
    /// Encoded length.
    pub bytes: u32,
    /// Encoded PCM samples per channel.
    pub samples: u32,
    /// First sample timestamp in microseconds.
    pub timestamp: Option<u64>,
}

impl Frame {
    /// Byte size of an ASM read descriptor.
    pub const BYTES: usize = 24;
    /// Parse a single descriptor and check the frame lies inside the
    /// data range advertised by the completion.
    pub fn parse(meta: Metadata, bytes: &[u8]) -> Result<Self> {
        let offset = get32(bytes, 0)?;
        let n = get32(bytes, 4)?;
        let samples = get32(bytes, 8)?;
        let flags = get32(bytes, 20)?;
        let timestamp = if flags & VALID != 0 {
            Some(get64(bytes, 12)?)
        } else {
            None
        };
        if meta.offset.checked_add(meta.bytes).is_none()
            || !meta.descriptors
            || n == 0
            || samples == 0
            || offset < meta.offset
            || n > meta.bytes
            || offset - meta.offset > meta.bytes - n
        {
            return Err(Error::Length);
        }
        Ok(Self {
            offset,
            bytes: n,
            samples,
            timestamp,
        })
    }
}
/// DSP release of one transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Completion {
    /// Original buffer address.
    pub address: u64,
    /// Original map handle.
    pub handle: Handle,
    /// DSP status.
    pub status: u32,
    /// Capture metadata, absent on playback.
    pub capture: Option<Metadata>,
}

impl Completion {
    /// Check the returned handle, address, direction, sequence and
    /// byte range against the original request. A failed operation
    /// does not establish a valid capture range.
    pub fn check(self, request: Transfer) -> Result<()> {
        let b = request.block();
        b.check()?;
        if self.handle != b.handle {
            return Err(Error::Handle);
        }
        if self.address != b.region.address {
            return Err(Error::Address);
        }
        match (self.capture, request) {
            (None, Transfer::Write(..)) => Ok(()),
            (Some(m), Transfer::Read(_)) => {
                if self.status != 0 {
                    return Ok(());
                }
                if m.sequence != b.sequence {
                    return Err(Error::Field);
                }
                m.check(b.region.bytes)
            }
            _ => Err(Error::Opcode),
        }
    }
}
/// A recognized asynchronous stream notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// DMA buffer returned.
    Done(Completion),
    /// Decoder output drained.
    Rendered,
    /// End of capture.
    End,
    /// Shared buffer crossed a byte watermark.
    Watermark(u32),
    /// The DSP exhausted playback data.
    Underrun,
    /// The capture consumer fell behind.
    Overrun,
    /// Stream format changed.
    Format {
        /// Encoder or decoder.
        direction: Direction,
        /// Sample rate.
        rate: u32,
        /// Channel map.
        channels: Channels,
        /// Capture bit depth. Zero on playback.
        bits: u16,
    },
}
impl Event {
    /// Parse an asynchronous service payload.
    pub fn parse(op: u32, bytes: &[u8]) -> Result<Self> {
        match op {
            ASM_DATA_EVENT_WRITE_DONE_V2 => Ok(Self::Done(Completion {
                address: get64(bytes, 0)?,
                handle: Handle::new(Service::Asm, get32(bytes, 8)?)?,
                status: get32(bytes, 12)?,
                capture: None,
            })),
            ASM_DATA_EVENT_READ_DONE_V2 => {
                let flags = get32(bytes, 32)?;
                let timestamp = if flags & VALID != 0 {
                    Some(get64(bytes, 24)?)
                } else {
                    None
                };
                let metadata = Metadata {
                    offset: get32(bytes, 20)?,
                    bytes: get32(bytes, 16)?,
                    timestamp,
                    descriptors: flags & META != 0,
                    frames: get32(bytes, 36)?,
                    sequence: get32(bytes, 40)?,
                };
                Ok(Self::Done(Completion {
                    address: get64(bytes, 4)?,
                    handle: Handle::new(Service::Asm, get32(bytes, 12)?)?,
                    status: get32(bytes, 0)?,
                    capture: Some(metadata),
                }))
            }
            ASM_DATA_EVENT_RENDERED_EOS | ASM_DATA_EVENT_RENDERED_EOS_V2 => Ok(Self::Rendered),
            ASM_DATA_EVENT_EOS => Ok(Self::End),
            ASM_DATA_EVENT_WATERMARK => Ok(Self::Watermark(get32(bytes, 0)?)),
            ASM_SESSION_EVENT_RX_UNDERFLOW => Ok(Self::Underrun),
            ASM_SESSION_EVENTX_OVERFLOW => Ok(Self::Overrun),
            ASM_DATA_EVENT_SR_CM_CHANGE_NOTIFY | ASM_DATA_EVENT_ENC_SR_CM_CHANGE_NOTIFY => {
                let direction = if op == ASM_DATA_EVENT_SR_CM_CHANGE_NOTIFY {
                    Direction::Playback
                } else {
                    Direction::Capture
                };
                let n = usize::from(get16(bytes, 4)?);
                let map = bytes
                    .get(8..16)
                    .and_then(|x| x.get(..n))
                    .ok_or(Error::Length)?;
                Ok(Self::Format {
                    direction,
                    rate: get32(bytes, 0)?,
                    channels: Channels::new(map)?,
                    bits: get16(bytes, 6)?,
                })
            }
            _ => Err(Error::Opcode),
        }
    }
}
