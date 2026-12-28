//! Sample formats and codec descriptions.
//! linux: audioreach_set_compr_media_format, audioreach_pcm_set_media_format.
use crate::{Error, Result, wire::Writer};
/// Interleaved fixed-point samples.
pub const DATA_FORMAT_FIXED_POINT: u32 = 1;
/// Compressed frames without packetizing.
pub const DATA_FORMAT_RAW_COMPRESSED: u32 = 6;
/// PCM format GUID.
pub const MEDIA_FMT_ID_PCM: u32 = 0x0900_1000;
/// AAC format GUID.
pub const MEDIA_FMT_ID_AAC: u32 = 0x0900_1001;
/// FLAC format GUID.
pub const MEDIA_FMT_ID_FLAC: u32 = 0x0900_1004;
/// MP3 format GUID.
pub const MEDIA_FMT_ID_MP3: u32 = 0x0900_1009;
/// Opus format GUID.
pub const MEDIA_FMT_ID_OPUS: u32 = 0x0900_1039;
/// Channel positions.
pub mod channel {
    /// Front left, and the channel of a mono stream.
    pub const FL: u8 = 1;
    /// Front right.
    pub const FR: u8 = 2;
    /// Front centre.
    pub const FC: u8 = 3;
    /// Left surround.
    pub const LS: u8 = 4;
    /// Right surround.
    pub const RS: u8 = 5;
    /// Low frequency.
    pub const LFE: u8 = 6;
    /// Rear centre.
    pub const CS: u8 = 7;
    /// Rear left.
    pub const LB: u8 = 8;
    /// Rear right.
    pub const RB: u8 = 9;
}
/// Position of each interleaved channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channels {
    map: [u8; 8],
    count: u8,
}
impl Channels {
    /// One to eight distinct nonzero positions.
    pub fn new(positions: &[u8]) -> Result<Self> {
        let mut map = [0; 8];
        if positions.is_empty() || positions.len() > map.len() {
            return Err(Error::Format);
        }
        for (i, &p) in positions.iter().enumerate() {
            if p == 0 || positions[..i].contains(&p) {
                return Err(Error::Format);
            }
            map[i] = p;
        }
        Ok(Self {
            map,
            count: positions.len() as u8,
        })
    }
    /// Default map for one, two or four channels.
    /// linux: audioreach_set_default_channel_mapping.
    pub const fn standard(count: u8) -> Result<Self> {
        use channel::{FL, FR, LS, RS};
        let map = match count {
            1 => [FL, 0, 0, 0, 0, 0, 0, 0],
            2 => [FL, FR, 0, 0, 0, 0, 0, 0],
            4 => [FL, FR, LS, RS, 0, 0, 0, 0],
            _ => return Err(Error::Format),
        };
        Ok(Self { map, count })
    }
    /// Number of channels.
    pub const fn count(self) -> u16 {
        self.count as u16
    }
    /// Positions in sample order.
    pub fn positions(&self) -> &[u8] {
        &self.map[..usize::from(self.count)]
    }
}
/// Interleaved little-endian samples, aligned to the low bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pcm {
    /// Frames per second.
    pub rate: u32,
    /// Valid bits, 16, 24 or 32. A 24-bit sample occupies three bytes,
    /// since Linux sends the same value as the container width.
    pub bits: u16,
    /// Channel map.
    pub channels: Channels,
}
impl Pcm {
    /// Check the ranges the kernel offers.
    pub const fn check(self) -> Result<()> {
        if self.rate == 0 || !matches!(self.bits, 16 | 24 | 32) {
            return Err(Error::Format);
        }
        Ok(())
    }
    /// Bytes of one frame.
    pub const fn frame(self) -> u32 {
        self.channels.count as u32 * (self.bits as u32 / 8)
    }
    /// `payload_media_fmt_pcm` with the channel map.
    pub(crate) fn body(self, w: &mut Writer<'_>) -> Result<()> {
        self.check()?;
        w.word(self.rate)?;
        for v in [self.bits, 1, self.bits, self.bits - 1, 1] {
            w.half(v)?;
        }
        w.half(self.channels.count())?;
        w.bytes(self.channels.positions())
    }
    /// `payload_pcm_output_format_cfg`, which has no sample rate.
    pub(crate) fn output(self, w: &mut Writer<'_>, interleaved: bool) -> Result<()> {
        self.check()?;
        for v in [
            self.bits,
            1,
            self.bits,
            self.bits - 1,
            1,
            if interleaved { 1 } else { 2 },
            0,
        ] {
            w.half(v)?;
        }
        w.half(self.channels.count())?;
        w.bytes(self.channels.positions())
    }
}
/// FLAC stream information.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Flac {
    /// Frames per second.
    pub rate: u32,
    /// Channels.
    pub channels: u16,
    /// Bits per sample.
    pub bits: u16,
    /// Smallest and largest block in samples.
    pub block: (u16, u16),
    /// Smallest and largest frame in bytes.
    pub frame: (u32, u32),
}
/// Opus identification header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Opus {
    /// Header version.
    pub version: u8,
    /// Output channels.
    pub channels: u8,
    /// Samples to drop at the start.
    pub skip: u16,
    /// Original sample rate.
    pub rate: u32,
    /// Output gain in Q7.8 dB.
    pub gain: u16,
    /// Channel mapping family.
    pub family: u8,
    /// Total streams.
    pub streams: u8,
    /// Two-channel streams.
    pub coupled: u8,
    /// Channel mapping.
    pub map: [u8; 8],
}
/// Media format of a playback stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    /// Linear PCM.
    Pcm(Pcm),
    /// MPEG layer 3. The DSP reads the rest from the stream.
    Mp3,
    /// Raw AAC with sample rate and channel count.
    Aac(u32, u16),
    /// FLAC.
    Flac(Flac),
    /// Opus packets, each after a 4-byte length.
    Opus(Opus),
}
impl Format {
    /// Decoder module for a placeholder decoder. None for PCM.
    /// linux: q6apm_set_real_module_id.
    pub const fn decoder(&self) -> Option<u32> {
        use crate::param::id;
        match self {
            Self::Pcm(_) => None,
            Self::Mp3 => Some(id::MP3_DECODE),
            Self::Aac(..) => Some(id::AAC_DEC),
            Self::Flac(_) => Some(id::FLAC_DEC),
            Self::Opus(_) => Some(id::OPUS_DEC),
        }
    }
    /// `media_format` header and body of a codec.
    pub(crate) fn compressed(&self, w: &mut Writer<'_>) -> Result<()> {
        let head =
            |w: &mut Writer<'_>, id, bytes| w.words(&[DATA_FORMAT_RAW_COMPRESSED, id, bytes]);
        match *self {
            Self::Pcm(_) => return Err(Error::Format),
            Self::Mp3 => head(w, MEDIA_FMT_ID_MP3, 0)?,
            Self::Aac(rate, channels) => {
                if rate == 0 || channels == 0 {
                    return Err(Error::Format);
                }
                head(w, MEDIA_FMT_ID_AAC, 12)?;
                for v in [0, 5, channels, 0] {
                    w.half(v)?;
                }
                w.word(rate)?;
            }
            Self::Flac(f) => {
                if f.rate == 0 || f.channels == 0 || f.block.0 > f.block.1 || f.frame.0 > f.frame.1
                {
                    return Err(Error::Format);
                }
                head(w, MEDIA_FMT_ID_FLAC, 20)?;
                for v in [f.channels, f.bits, f.block.0, f.block.1] {
                    w.half(v)?;
                }
                w.words(&[f.rate, f.frame.0, f.frame.1])?;
            }
            Self::Opus(o) => {
                if o.channels == 0 || o.streams == 0 || o.coupled > o.streams {
                    return Err(Error::Format);
                }
                head(w, MEDIA_FMT_ID_OPUS, 28)?;
                // Raw packets with a length word, metadata from here.
                w.half(1)?;
                w.half(1)?;
                w.bytes(&[o.version, o.channels])?;
                w.half(o.skip)?;
                w.word(o.rate)?;
                w.half(o.gain)?;
                w.bytes(&[o.family, o.streams, o.coupled])?;
                w.bytes(&o.map)?;
                w.bytes(&[0; 3])?;
            }
        }
        Ok(())
    }
}
