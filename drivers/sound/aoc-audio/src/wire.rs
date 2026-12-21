//! Audio-specific payloads. All multibyte fields are little-endian
//! and packed, including lengths at unaligned offsets. linux:
//! aoc-interface-zuma.h and aoc_alsa_hw.c.
use crate::{Error, Invalid, Result};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Constructed without service traffic.
    Attached,
    /// Changing firmware state.
    Starting,
    /// Format programmed and stream stopped.
    Prepared,
    /// At least one data source active.
    Running,
    /// Compressed playback paused.
    Paused,
    /// Paths released.
    Stopped,
    /// Recover or reset the firmware.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Prepared => Configured,
        Running => Running,
        Paused => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Interleaved PCM representation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sample {
    /// Fixed-point eight-bit.
    I8,
    /// Fixed-point sixteen-bit.
    I16,
    /// Fixed-point 24-bit in a 32-bit container.
    I24,
    /// Fixed-point 32-bit.
    I32,
    /// IEEE single precision.
    F32,
}

impl Sample {
    /// Physical container size, including padding in S24_LE.
    pub const fn container_bits(self) -> u8 {
        match self {
            Self::I8 => 8,
            Self::I16 => 16,
            Self::I24 | Self::I32 | Self::F32 => 32,
        }
    }
}
/// PCM parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Format {
    /// Channel count.
    pub channels: u8,
    /// Sample rate.
    pub rate_hz: u32,
    /// Sample representation.
    pub sample: Sample,
}

const RATES: [u32; 8] = [
    8000, 16_000, 24_000, 32_000, 44_100, 48_000, 96_000, 192_000,
];
/// Decode a firmware sample-rate selector.
pub const fn hertz(index: u8) -> Option<u32> {
    if (index as usize) < RATES.len() {
        Some(RATES[index as usize])
    } else {
        None
    }
}
/// Firmware sample-rate selector.
pub const fn rate(hz: u32) -> Option<u8> {
    let mut i = 0;
    while i < RATES.len() {
        if RATES[i] == hz {
            return Some(i as u8);
        }
        i += 1;
    }
    None
}
impl Format {
    /// Physical frame size carried on a service ring.
    pub const fn frame_bytes(self) -> u16 {
        self.channels as u16 * (self.sample.container_bits() as u16 / 8)
    }
    /// channelMetadataUnpacked. Linux requests full 32-bit capture
    /// width for 24-bit samples.
    pub fn metadata(self, capture: bool) -> Result<[u8; 5]> {
        if self.channels == 0 || (capture && self.channels > 4) {
            return Err(Error::Invalid(Invalid::Format));
        }
        let rate = rate(self.rate_hz).ok_or(Error::Invalid(Invalid::Format))?;
        let bits = match self.sample {
            Sample::I8 => 0,
            Sample::I16 => 1,
            Sample::I24 if !capture => 2,
            _ => 3,
        };
        Ok([
            self.channels,
            bits,
            rate,
            u8::from(self.sample != Sample::F32),
            0,
        ])
    }
}
/// PCM or compressed fragment geometry in bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Buffer {
    /// Buffer size.
    pub bytes: u32,
    /// Notification period or compressed fragment size.
    pub period: u32,
}

impl Buffer {
    /// Require whole periods and physical frames.
    pub const fn valid(self, frame: u16) -> bool {
        frame != 0
            && self.period != 0
            && self.period <= self.bytes
            && self.bytes.is_multiple_of(self.period)
            && self.period.is_multiple_of(frame as u32)
    }
    /// *_SET_PARAMS2 body. Caller validates frame width before use.
    pub fn encode(self, channel: u8) -> [u8; 9] {
        let mut data = [0; 9];
        data[0] = channel;
        data[1..5].copy_from_slice(&self.bytes.to_le_bytes());
        data[5..9].copy_from_slice(&self.period.to_le_bytes());
        data
    }
}
/// Entrypoint modes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// PCM playback.
    Playback = 0,
    /// Voice transmit.
    VoiceTx = 1,
    /// Voice receive.
    VoiceRx = 2,
    /// Haptics PCM.
    Haptics = 3,
    /// Decoder.
    Offload = 4,
    /// Signal generator.
    Signal = 5,
    /// Bluetooth receive.
    BtRx = 6,
    /// Voice over IP.
    Voip = 7,
    /// Hi-Fi.
    HiFi = 8,
    /// In-call screening.
    InCall = 9,
}

/// Output entrypoint descriptor for a ring-backed source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entrypoint {
    /// Service entrypoint.
    pub channel: u8,
    /// Entry mode.
    pub mode: Mode,
    /// PCM metadata.
    pub format: Format,
    /// Notification watermark in firmware units.
    pub watermark: u32,
    /// Playback buffer geometry.
    pub buffer: Buffer,
}

impl Entrypoint {
    /// Linux's default notification watermark.
    pub const WATERMARK: u32 = 48_000;
    /// EP_SETUP. Address and length are zero for service rings.
    pub fn descriptor(self) -> Result<[u8; 20]> {
        let metadata = self.format.metadata(false)?;
        let mut bytes = [0; 20];
        bytes[4..8].copy_from_slice(&self.watermark.to_le_bytes());
        bytes[12..17].copy_from_slice(&metadata);
        bytes[17] = self.channel;
        bytes[18] = 1;
        bytes[19] = self.mode as u8;
        Ok(bytes)
    }
    /// EP_SETUP2.
    pub fn timing(self) -> [u8; 10] {
        let mut bytes = [0; 10];
        bytes[..9].copy_from_slice(&self.buffer.encode(self.channel));
        bytes[9] = self.mode as u8;
        bytes
    }
}
/// Microphone processing index.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Process {
    /// Raw.
    Raw = 0,
    /// Spatial.
    Spatial = 1,
    /// HD microphone.
    Hd = 2,
}

/// AP input processor source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Input {
    /// Modem.
    Modem = 0,
    /// Built-in microphone array.
    Mic = 1,
    /// Bluetooth.
    Bluetooth = 2,
    /// USB.
    Usb = 3,
    /// Eraser.
    Eraser = 4,
}

/// Up to four ordered built-in microphone selectors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pdm {
    /// Physical microphone index in each active slot.
    pub interleave: [Option<u8>; 4],
}

impl Pdm {
    /// PDM enable mask and ordered microphone IDs. Unused slots are 255.
    pub fn encode(self) -> Result<(u8, [u8; 4])> {
        let mut mask = 0;
        let mut order = [255; 4];
        for (i, slot) in self.interleave.into_iter().enumerate() {
            if let Some(n) = slot {
                if n >= 4 || mask & (1 << n) != 0 {
                    return Err(Error::Invalid(Invalid::Microphones));
                }
                mask |= 1 << n;
                order[i] = n;
            }
        }
        Ok((mask, order))
    }
}
/// AP capture format and DSP-side timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CaptureParams {
    /// PCM format.
    pub format: Format,
    /// Microphone interleaving.
    pub pdm: Pdm,
    /// DSP period in milliseconds.
    pub period_ms: u8,
    /// DSP period count.
    pub periods: u8,
    /// Processing path.
    pub process: Process,
}

impl CaptureParams {
    /// MIC_RECORD_AP_SET_PARAMS or ULTRASONIC_AP_SET_PARAMS.
    pub fn encode(self) -> Result<[u8; 14]> {
        if self.period_ms == 0 || self.periods == 0 {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        let (mask, order) = self.pdm.encode()?;
        let meta = self.format.metadata(true)?;
        let mut dst = [0; 14];
        dst[..5].copy_from_slice(&meta);
        dst[5] = mask;
        dst[6] = self.period_ms;
        dst[7] = self.periods;
        dst[8..12].copy_from_slice(&order);
        dst[12] = meta[2];
        dst[13] = self.process as u8;
        Ok(dst)
    }
}
/// Compressed stream format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Codec {
    /// MPEG Layer III.
    Mp3 = 1,
    /// AAC LC.
    AacLc = 2,
    /// AAC HE.
    AacHe = 3,
    /// AAC HE v2.
    AacHe2 = 4,
    /// AAC DAB.
    AacDab = 5,
    /// AAC DAB+.
    AacDabPlus = 6,
    /// Opus.
    Opus = 7,
    /// PCM.
    Pcm = 8,
}

/// Decoder configuration for the compressed ring.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Decoder {
    /// Decoder selector.
    pub codec: Codec,
    /// Codec-specific option bytes.
    pub options: [u8; 14],
    /// Use gapless configuration and metadata.
    pub gapless: bool,
}

impl Decoder {
    /// DECODER_CFG, including a zeroed raw descriptor for ring operation.
    pub fn encode(self, format: Format) -> Result<[u8; 47]> {
        if format.rate_hz == 0 || format.channels == 0 {
            return Err(Error::Invalid(Invalid::Decoder));
        }
        let mut data = [0; 47];
        data[27..31].copy_from_slice(&format.rate_hz.to_le_bytes());
        data[31] = self.codec as u8;
        data[32] = format.channels;
        data[33..47].copy_from_slice(&self.options);
        Ok(data)
    }
}
/// Address of one 32-bit processing parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Parameter {
    /// DSP block selector.
    pub block: u8,
    /// DSP component selector.
    pub component: u8,
    /// Parameter index.
    pub key: u32,
}

impl Parameter {
    /// AUDIO_INPUT/OUTPUT_{GET,SET}_PARAMETER body.
    pub fn encode(self, value: u32) -> [u8; 10] {
        let mut b = [0; 10];
        b[0] = self.block;
        b[1] = self.component;
        b[2..6].copy_from_slice(&self.key.to_le_bytes());
        b[6..10].copy_from_slice(&value.to_le_bytes());
        b
    }
}
