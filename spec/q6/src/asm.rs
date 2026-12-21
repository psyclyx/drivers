//! Audio stream manager commands, in-band PCM and compressed formats.
//! linux: q6asm.c __q6asm_add_hdr, q6asm_open_write_with_retry,
//! q6asm_open_read_with_retry, q6asm_enc_cfg_blk_pcm_v5 and q6asm_cmd.
use crate::{
    Command, Direction, Encoded, Error, Reply, Result, Service, pcm,
    wire::{Writer, get32, get64, length32},
};
pub mod codec;
mod data;
pub mod gapless;
mod shared;
pub mod sync;
mod volume;
pub use data::{Block, Boundary, Completion, Event, Frame, Metadata, Timestamp, Transfer};
pub use shared::{Position, Shared};
pub use volume::{Curve, Gain, Ramp, Volume};
/// Open a device-to-device PCM loopback.
pub const ASM_STREAM_CMD_OPEN_LOOPBACK_V2: u32 = 0x0001_0d8e;
/// Open a device-to-device transcoder.
pub const ASM_STREAM_CMD_OPEN_TRANSCODE_LOOPBACK: u32 = 0x0001_0dba;
/// Open a memory-to-memory stream.
pub const ASM_STREAM_CMD_OPEN_READWRITE_V2: u32 = 0x0001_0d8d;
/// Open decoder.
pub const ASM_STREAM_CMD_OPEN_WRITE_V3: u32 = 0x0001_0db3;
/// Open encoder.
pub const ASM_STREAM_CMD_OPEN_READ_V3: u32 = 0x0001_0db4;
/// Open compressed playback.
pub const ASM_STREAM_CMD_OPEN_WRITE_COMPRESSED: u32 = 0x0001_0d84;
/// Open compressed capture.
pub const ASM_STREAM_CMD_OPEN_READ_COMPRESSED: u32 = 0x0001_0d95;
/// Open shared playback ring.
pub const ASM_STREAM_CMD_OPEN_PULL_MODE_WRITE: u32 = 0x0001_0dd9;
/// Open shared capture ring.
pub const ASM_STREAM_CMD_OPEN_PUSH_MODE_READ: u32 = 0x0001_0dda;
/// Update decoder media format.
pub const ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2: u32 = 0x0001_0d98;
/// Set encoder or decoder parameter.
pub const ASM_STREAM_CMD_SET_ENCDEC_PARAM: u32 = 0x0001_0c10;
/// Encoder format parameter.
pub const ASM_PARAM_ID_ENCDEC_ENC_CFG_BLK_V2: u32 = 0x0001_0da3;
/// Start or resume.
pub const ASM_SESSION_CMD_RUN_V2: u32 = 0x0001_0daa;
/// Pause.
pub const ASM_SESSION_CMD_PAUSE: u32 = 0x0001_0bd3;
/// Suspend.
pub const ASM_SESSION_CMD_SUSPEND: u32 = 0x0001_0dec;
/// Flush stream.
pub const ASM_STREAM_CMD_FLUSH: u32 = 0x0001_0bce;
/// Flush capture buffers.
pub const ASM_STREAM_CMD_FLUSH_READBUFS: u32 = 0x0001_0c09;
/// Close stream.
pub const ASM_STREAM_CMD_CLOSE: u32 = 0x0001_0bcd;
/// End of stream.
pub const ASM_DATA_CMD_EOS: u32 = 0x0001_0bdb;
/// End of stream v2.
pub const ASM_DATA_CMD_EOS_V2: u32 = 0x0001_2f3c;
/// Rendering complete.
pub const ASM_DATA_EVENT_RENDERED_EOS: u32 = 0x0001_0c1c;
/// Rendering complete v2.
pub const ASM_DATA_EVENT_RENDERED_EOS_V2: u32 = 0x0001_2f3d;
/// End of capture.
pub const ASM_DATA_EVENT_EOS: u32 = 0x0001_0bdd;
/// Submit decoder input.
pub const ASM_DATA_CMD_WRITE_V2: u32 = 0x0001_0dab;
/// Submit encoder output.
pub const ASM_DATA_CMD_READ_V2: u32 = 0x0001_0dac;
/// Decoder has released input.
pub const ASM_DATA_EVENT_WRITE_DONE_V2: u32 = 0x0001_0d99;
/// Encoder has filled output.
pub const ASM_DATA_EVENT_READ_DONE_V2: u32 = 0x0001_0d9a;
/// Shared ring watermark.
pub const ASM_DATA_EVENT_WATERMARK: u32 = 0x0001_0ddb;
/// Decoder rate or layout change.
pub const ASM_DATA_EVENT_SR_CM_CHANGE_NOTIFY: u32 = 0x0001_0c65;
/// Encoder rate or layout change.
pub const ASM_DATA_EVENT_ENC_SR_CM_CHANGE_NOTIFY: u32 = 0x0001_0bde;
/// Playback underrun.
pub const ASM_SESSION_EVENT_RX_UNDERFLOW: u32 = 0x0001_0c17;
/// Capture overrun.
pub const ASM_SESSION_EVENTX_OVERFLOW: u32 = 0x0001_0c18;
/// Bypass stream processing.
pub const ASM_STREAM_POSTPROCOPO_ID_NONE: u32 = 0x0001_0c68;
/// Session and stream fields shared by both APR ports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stream(u16);
impl Stream {
    /// Session IDs are 1 through 15 and stream IDs 1 through 8.
    pub const fn new(session: u8, stream: u8) -> Result<Self> {
        if session == 0 || session > 15 || stream == 0 || stream > 8 {
            return Err(Error::Port);
        }
        Ok(Self(u16::from_be_bytes([session, stream])))
    }
    /// Validate and decode a port.
    pub const fn from_port(port: u16) -> Result<Self> {
        let [session, stream] = port.to_be_bytes();
        Self::new(session, stream)
    }
    /// ASM session ID for device matrix mapping.
    pub const fn session(self) -> u8 {
        (self.0 >> 8) as u8
    }
    /// Stream number.
    pub const fn number(self) -> u8 {
        self.0 as u8
    }
    /// Both source and destination APR port fields.
    pub const fn port(self) -> u16 {
        self.0
    }
    fn command(self, opcode: u32, reply: Reply, w: &Writer<'_>) -> Encoded {
        Encoded::new(Service::Asm, opcode, reply, w.len()).ports(self.0, self.0)
    }
}
/// Stream performance request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Performance {
    /// Normal buffered stream.
    Legacy,
    /// Low latency.
    LowLatency,
    /// Ultra-low latency.
    Ultra,
    /// Low latency without processing.
    Direct,
    /// Ultra-low latency with postprocessing.
    Processed,
}

impl Performance {
    fn code(self, dir: Direction) -> Result<u32> {
        match (self, dir) {
            (Self::Legacy, _) => Ok(0),
            (Self::LowLatency, _) => Ok(1),
            (Self::Ultra, Direction::Playback) => Ok(2),
            (Self::Direct, _) => Ok(3),
            (Self::Processed, Direction::Playback) => Ok(4),
            _ => Err(Error::Format),
        }
    }
}
/// Open a stream on the device matrix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Open {
    /// ASM session and stream.
    pub stream: Stream,
    /// Encoder or decoder.
    pub direction: Direction,
    /// Buffering and processing mode.
    pub performance: Performance,
    /// Processing bit depth.
    pub bits: u16,
    /// Preprocessing or postprocessing topology.
    pub topology: u32,
    /// PCM version or codec media ID.
    pub media: u32,
    /// Gapless playback.
    pub gapless: bool,
    /// Request per-frame metadata on capture.
    pub metadata: bool,
    /// Request absolute timestamps on capture.
    pub absolute: bool,
}

impl Open {
    /// Derive the PCM media ID and processing depth.
    pub const fn pcm(
        stream: Stream,
        direction: Direction,
        performance: Performance,
        topology: u32,
        version: pcm::Version,
        bits: u16,
    ) -> Self {
        Self {
            stream,
            direction,
            performance,
            bits,
            topology,
            media: version.id(),
            gapless: false,
            metadata: false,
            absolute: false,
        }
    }
}
impl Command for Open {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        if !matches!(self.bits, 16 | 24 | 32) {
            return Err(Error::Format);
        }
        let performance = self.performance.code(self.direction)?;
        let op = match self.direction {
            Direction::Playback => {
                if self.metadata || self.absolute {
                    return Err(Error::Field);
                }
                w.u32((performance << 28) | (u32::from(self.gapless) << 31))?;
                w.u16(0)?;
                w.u16(self.bits)?;
                w.u32(self.topology)?;
                w.u32(self.media)?;
                ASM_STREAM_CMD_OPEN_WRITE_V3
            }
            Direction::Capture => {
                if self.gapless {
                    return Err(Error::Field);
                }
                w.u32(
                    (performance << 29)
                        | (u32::from(self.absolute) << 5)
                        | (u32::from(self.metadata) << 4),
                )?;
                w.u32(0)?;
                w.u32(self.topology)?;
                w.u32(self.media)?;
                w.u16(self.bits)?;
                w.u16(0)?;
                ASM_STREAM_CMD_OPEN_READ_V3
            }
        };
        Ok(self.stream.command(op, Reply::Basic, &w))
    }
}
/// Compressed data routing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Passthrough {
    /// Elementary stream.
    Raw,
    /// IEC 61937 stream.
    Iec61937,
    /// Convert frames for passthrough.
    Convert,
    /// Direct stream digital capture.
    Dsd,
}

/// Open a compressed device matrix stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Compressed {
    /// Session and stream.
    pub stream: Stream,
    /// Data flow.
    pub direction: Direction,
    /// Compression mode.
    pub mode: Passthrough,
    /// Playback media format ID or capture frames per buffer.
    pub value: u32,
}

impl Command for Compressed {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        let opcode = match self.direction {
            Direction::Playback => ASM_STREAM_CMD_OPEN_WRITE_COMPRESSED,
            Direction::Capture => ASM_STREAM_CMD_OPEN_READ_COMPRESSED,
        };
        let flags = match (self.mode, self.direction) {
            (Passthrough::Raw, _) => 0,
            (Passthrough::Iec61937, _) => 1,
            (Passthrough::Convert, Direction::Playback) => 8,
            (Passthrough::Dsd, Direction::Capture) => 2,
            _ => return Err(Error::Format),
        };
        w.u32(flags)?;
        w.u32(self.value)?;
        Ok(self.stream.command(opcode, Reply::Basic, &w))
    }
}
/// Codec-specific block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format<'a> {
    /// Signed interleaved PCM.
    Pcm(pcm::Version, pcm::Format),
    /// Encoder or decoder-specific fields.
    Codec(codec::Codec),
    /// Raw AAC decoder format with a following program configuration
    /// element. Set framing to 3 and channel configuration to zero. The
    /// bit count excludes padding. Supply exactly its ceiling in bytes,
    /// most significant bit first. Padding is zeroed by the encoder.
    AacPce(codec::Aac, u16, &'a [u8]),
    /// Codec configuration with no surrounding length fields.
    Encoded(&'a [u8]),
}

impl Format<'_> {
    fn write(self, direction: Direction, w: &mut Writer<'_>) -> Result<()> {
        match self {
            Self::Pcm(v, f) => f.write(v, w),
            Self::Encoded(bytes) => w.bytes(bytes),
            Self::Codec(c) => c.write(direction, w),
            Self::AacPce(a, bits, pce) => a.program(direction, bits, pce, w),
        }
    }
}
/// Update the decoder or configure the capture encoder.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Media<'a> {
    /// Session and stream.
    pub stream: Stream,
    /// Data flow.
    pub direction: Direction,
    /// Encoded block.
    pub format: Format<'a>,
    /// Encoder frames per buffer, zero for playback or unframed PCM.
    pub frames: u32,
}

impl Command for Media<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        let opcode = match self.direction {
            Direction::Playback => {
                if self.frames != 0 {
                    return Err(Error::Field);
                }
                ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2
            }
            Direction::Capture => {
                w.u32(ASM_PARAM_ID_ENCDEC_ENC_CFG_BLK_V2)?;
                w.u32(0)?;
                w.u32(self.frames)?;
                ASM_STREAM_CMD_SET_ENCDEC_PARAM
            }
        };
        let pos = w.len();
        w.u32(0)?;
        self.format.write(self.direction, &mut w)?;
        w.put32(pos, length32(w.len() - pos - 4)?)?;
        if self.direction == Direction::Capture {
            w.put32(4, length32(w.len() - 8)?)?;
        }
        Ok(self.stream.command(opcode, Reply::Basic, &w))
    }
}
/// Session time reference, in microseconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Start {
    /// Start immediately.
    Immediate,
    /// Absolute session time.
    Absolute(u64),
    /// Relative session time.
    Relative(u64),
    /// Delay before starting in microseconds, up to 150 ms.
    Delay(u64),
}

/// Stream lifecycle or timing command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// Start or resume.
    Run(Start),
    /// Pause data flow.
    Pause,
    /// Suspend a paused session.
    Suspend,
    /// Return outstanding buffers.
    Flush,
    /// Return capture buffers.
    FlushRead,
    /// Release the stream.
    Close,
    /// End playback and request rendered EOS v2.
    End,
    /// Request rendered EOS v1.
    EndLegacy,
    /// Subscribe to playback underruns.
    Underruns(bool),
    /// Subscribe to capture overruns.
    Overruns(bool),
    /// Query session and absolute times.
    Time,
    /// Query path delay.
    Delay,
    /// Adjust the session clock in microseconds.
    Adjust(i64),
    /// Remove initial samples.
    TrimStart(u32),
    /// Remove trailing samples.
    TrimEnd(u32),
}

/// One ASM control operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Control {
    /// Session and stream.
    pub stream: Stream,
    /// Command and arguments.
    pub op: Operation,
}

impl Command for Control {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        let mut reply = Reply::Basic;
        let op = match self.op {
            Operation::Run(start) => {
                let (flags, time) = match start {
                    Start::Immediate => (0, 0),
                    Start::Absolute(t) => (1, t),
                    Start::Relative(t) => (2, t),
                    Start::Delay(t) if t <= 150_000 => (3, t),
                    Start::Delay(_) => return Err(Error::Field),
                };
                w.u32(flags)?;
                w.u64(time)?;
                ASM_SESSION_CMD_RUN_V2
            }
            Operation::Pause => ASM_SESSION_CMD_PAUSE,
            Operation::Suspend => ASM_SESSION_CMD_SUSPEND,
            Operation::Flush => ASM_STREAM_CMD_FLUSH,
            Operation::FlushRead => ASM_STREAM_CMD_FLUSH_READBUFS,
            Operation::Close => ASM_STREAM_CMD_CLOSE,
            Operation::End => {
                reply = Reply::Event(ASM_DATA_EVENT_RENDERED_EOS_V2);
                ASM_DATA_CMD_EOS_V2
            }
            Operation::EndLegacy => {
                reply = Reply::Event(ASM_DATA_EVENT_RENDERED_EOS);
                ASM_DATA_CMD_EOS
            }
            Operation::Underruns(enable) => {
                w.u32(u32::from(enable))?;
                0x0001_0bd5
            }
            Operation::Overruns(enable) => {
                w.u32(u32::from(enable))?;
                0x0001_0bd6
            }
            Operation::Time => {
                reply = Reply::Service(0x0001_0d9e);
                0x0001_0d9d
            }
            Operation::Delay => {
                reply = Reply::Service(0x0001_0db0);
                0x0001_0daf
            }
            Operation::Adjust(n) => {
                reply = Reply::Service(0x0001_0da0);
                w.u64(n.cast_unsigned())?;
                0x0001_0d9f
            }
            Operation::TrimStart(n) => {
                w.u32(n)?;
                0x0001_0d67
            }
            Operation::TrimEnd(n) => {
                w.u32(n)?;
                0x0001_0d68
            }
        };
        Ok(self.stream.command(op, reply, &w))
    }
}
/// Timing response values in microseconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Session time, delay or signed adjustment in two's complement.
    pub first: u64,
    /// Absolute time or adjustment command latency.
    pub second: Option<u64>,
}

impl Timing {
    /// Decode the DSP status followed by one or two 64-bit values.
    pub fn parse(op: Operation, payload: &[u8]) -> Result<core::result::Result<Self, u32>> {
        let status = get32(payload, 0)?;
        if status != 0 {
            return Ok(Err(status));
        }
        let first = get64(payload, 4)?;
        let second = match op {
            Operation::Time | Operation::Adjust(_) => Some(get64(payload, 12)?),
            Operation::Delay => None,
            _ => return Err(Error::Opcode),
        };
        Ok(Ok(Self { first, second }))
    }
}

/// Device loopback or memory transcode operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bridge {
    /// Direct device matrix loopback v2.
    Loopback,
    /// Device-to-device decoder and encoder IDs, low latency flag.
    Transcode(u32, u32, bool),
    /// Host decoder and encoder IDs, capture frame metadata.
    Memory(u32, u32, bool),
}

impl Bridge {
    /// PCM loopback. The low latency variant uses the v2 PCM format
    /// on both sides of the transcode command.
    pub const fn pcm(low_latency: bool) -> Self {
        if low_latency {
            Self::Transcode(pcm::Version::V2.id(), pcm::Version::V2.id(), true)
        } else {
            Self::Loopback
        }
    }
    /// Open a transcoder with a PCM v3 sink. Use a PCM v3, AC-3,
    /// E-AC-3 or DTS input. Compressed streams require legacy latency.
    pub const fn decoder(input: u32) -> Self {
        Self::Transcode(input, pcm::Version::V3.id(), false)
    }
    fn check(self) -> Result<()> {
        match self {
            Self::Loopback => Ok(()),
            Self::Transcode(input, output, low) => {
                for id in [input, output] {
                    if !matches!(
                        pcm::Version::from_id(id),
                        Some(pcm::Version::V2 | pcm::Version::V3)
                    ) && (low || !matches!(id, codec::DTS | codec::AC3 | codec::EAC3))
                    {
                        return Err(Error::Format);
                    }
                }
                Ok(())
            }
            Self::Memory(input, output, _) => {
                if input == 0 || output == 0 {
                    return Err(Error::Format);
                }
                Ok(())
            }
        }
    }
}

/// Open a bidirectional processing path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link {
    /// Session and stream.
    pub stream: Stream,
    /// Endpoints and formats.
    pub bridge: Bridge,
    /// Processing topology.
    pub topology: u32,
    /// Processing bit width.
    pub bits: u16,
}

impl Link {
    /// Check dimensions and source/sink constraints. Legacy and v3
    /// firmware advertise 16 and 24 bits. The downstream PCM loopback
    /// extension also supports 32 bits when available.
    pub fn check(self) -> Result<()> {
        if !matches!(self.bits, 16 | 24 | 32) {
            return Err(Error::Format);
        }
        self.bridge.check()
    }
}
impl Command for Link {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        self.check()?;
        let mut w = Writer::new(dst);
        let opcode = match self.bridge {
            Bridge::Loopback => {
                w.zero(8)?;
                w.u32(self.topology)?;
                ASM_STREAM_CMD_OPEN_LOOPBACK_V2
            }
            Bridge::Transcode(input, output, low) => {
                w.u32(u32::from(low) << 28)?;
                w.u32(input)?;
                w.u32(output)?;
                w.u32(self.topology)?;
                w.u32(0)?;
                ASM_STREAM_CMD_OPEN_TRANSCODE_LOOPBACK
            }
            Bridge::Memory(input, output, metadata) => {
                w.u32(u32::from(metadata) << 4)?;
                w.u32(self.topology)?;
                w.u32(input)?;
                w.u32(output)?;
                ASM_STREAM_CMD_OPEN_READWRITE_V2
            }
        };
        w.u16(self.bits)?;
        w.u16(0)?;
        Ok(self.stream.command(opcode, Reply::Basic, &w))
    }
}
