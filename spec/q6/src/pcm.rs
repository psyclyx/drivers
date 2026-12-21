//! PCM layouts shared by the stream and device managers.
//! linux: q6asm_map_channels, q6asm_get_pcm_format_id and
//! msm_pcm_playback_prepare, msm_pcm_capture_prepare.
use crate::{
    Error, Result,
    wire::{Writer, get16, get32},
};
/// Maximum channel count of a v5 PCM or v8 ADM command.
pub const MAX_CHANNELS: usize = 32;
/// Ordered AVS speaker positions. Unused wire entries are zero.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Channels {
    count: u8,
    map: [u8; MAX_CHANNELS],
}
impl Channels {
    /// Create a custom mapping. Position 47 represents an unused
    /// channel. All other positions must be unique and nonzero.
    pub fn new(order: &[u8]) -> Result<Self> {
        if order.is_empty() || order.len() > MAX_CHANNELS {
            return Err(Error::Channel);
        }
        let mut used = 0u64;
        for &id in order {
            if !(1..=63).contains(&id) {
                return Err(Error::Channel);
            }
            if id != 47 {
                let bit = 1u64 << id;
                if used & bit != 0 {
                    return Err(Error::Channel);
                }
                used |= bit;
            }
        }
        let mut map = [0; MAX_CHANNELS];
        map[..order.len()].copy_from_slice(order);
        Ok(Self {
            map,
            count: order.len() as u8,
        })
    }
    /// Linux channel order for standard configurations. Choose rear
    /// surrounds in place of side channels on 4 to 7 channel layouts.
    pub fn standard(n: u8, rear: bool) -> Result<Self> {
        let (ls, rs) = if rear { (8, 9) } else { (4, 5) };
        let mut surround = [1, 2, 3, 6, 8, 9, 4, 5, 20, 21, 25, 26, 13, 14, 15, 16];
        if matches!(n, 10 | 14) {
            surround.swap(2, 3);
        }
        match n {
            1 => Self::new(&[3]),
            2 => Self::new(&[1, 2]),
            3 => Self::new(&[1, 2, 3]),
            4 => Self::new(&[1, 2, ls, rs]),
            5 => Self::new(&[1, 2, 3, ls, rs]),
            6 => Self::new(&[1, 2, 3, 6, ls, rs]),
            7 => Self::new(&[1, 2, 3, 6, ls, rs, 7]),
            8 | 10 | 12 | 14 | 16 => Self::new(&surround[..usize::from(n)]),
            32 => Self::new(&[
                1, 2, 6, 3, 4, 5, 8, 9, 7, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23,
                24, 25, 26, 27, 28, 29, 30, 31, 32,
            ]),
            _ => Err(Error::Channel),
        }
    }
    /// Number of active sample slots.
    pub const fn count(self) -> u8 {
        self.count
    }
    /// Ordered positions without zero padding.
    pub fn order(&self) -> &[u8] {
        &self.map[..usize::from(self.count)]
    }
    pub(crate) fn write(&self, w: &mut Writer<'_>, bytes: usize) -> Result<()> {
        if usize::from(self.count) > bytes || bytes > MAX_CHANNELS {
            return Err(Error::Channel);
        }
        w.bytes(&self.map[..bytes])
    }
}
/// PCM media format block version.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Version {
    /// Legacy fixed-word samples.
    V2,
    /// Explicit sample container size.
    V3,
    /// Endianness and Q format.
    V4,
    /// Up to 32 channels.
    V5,
}

impl Version {
    /// Vendor PCM default for the reported ASM API version.
    pub const fn for_api(api: u32) -> Self {
        if api >= 2 { Self::V5 } else { Self::V4 }
    }
    /// Decoder and encoder media format identifier.
    pub const fn id(self) -> u32 {
        match self {
            Self::V2 => 0x0001_0da5,
            Self::V3 => 0x0001_0ddc,
            Self::V4 => 0x0001_320c,
            Self::V5 => 0x0001_3222,
        }
    }
    /// Recognize a PCM format identifier.
    pub const fn from_id(id: u32) -> Option<Self> {
        match id {
            0x0001_0da5 => Some(Self::V2),
            0x0001_0ddc => Some(Self::V3),
            0x0001_320c => Some(Self::V4),
            0x0001_3222 => Some(Self::V5),
            _ => None,
        }
    }
    /// Size of the media format block excluding command headers.
    pub const fn bytes(self) -> usize {
        match self {
            Self::V2 | Self::V3 => 20,
            Self::V4 => 24,
            Self::V5 => 48,
        }
    }
}
/// Fractional sample bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Mode {
    /// Use the format default.
    Default = 0,
    /// 16-bit signed samples.
    Q15 = 15,
    /// Packed 24-bit samples or 8.24.
    Q23 = 23,
    /// 24-bit or 32-bit samples in a 32-bit word.
    Q31 = 31,
}

/// Interleaved signed integer PCM format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Format {
    /// Ordered channels.
    pub channels: Channels,
    /// Samples per second.
    pub rate: u32,
    /// Significant bits per channel.
    pub bits: u16,
    /// Container bits per channel.
    pub word: u16,
    /// Reverse the byte order of each sample.
    pub big_endian: bool,
    /// Sample alignment.
    pub mode: Mode,
}

impl Format {
    /// Check that every requested field can be represented.
    pub fn check(self, version: Version) -> Result<()> {
        if !matches!((self.bits, self.word), (16, 16) | (24, 24 | 32) | (32, 32))
            || !(2_000..=384_000).contains(&self.rate)
        {
            return Err(Error::Format);
        }
        if version != Version::V5 && self.channels.count() > 8 {
            return Err(Error::Channel);
        }
        if version == Version::V2 && !matches!((self.bits, self.word), (16, 16) | (24, 32)) {
            return Err(Error::Version);
        }
        if matches!(version, Version::V2 | Version::V3)
            && (self.big_endian || self.mode != Mode::Default)
        {
            return Err(Error::Version);
        }
        match self.mode {
            Mode::Default => Ok(()),
            Mode::Q15 if self.bits == 16 => Ok(()),
            Mode::Q23 if self.bits == 24 => Ok(()),
            Mode::Q31 if self.word == 32 => Ok(()),
            _ => Err(Error::Format),
        }
    }
    /// Bytes in one interleaved sample frame, following validation.
    pub const fn frame_bytes(self) -> usize {
        self.channels.count as usize * (self.word as usize / 8)
    }
    pub(crate) fn write(self, v: Version, w: &mut Writer<'_>) -> Result<()> {
        self.check(v)?;
        w.u16(u16::from(self.channels.count))?;
        w.u16(self.bits)?;
        w.u32(self.rate)?;
        w.u16(1)?;
        w.u16(if v == Version::V2 { 0 } else { self.word })?;
        if v != Version::V5 {
            self.channels.write(w, 8)?;
        }
        if matches!(v, Version::V4 | Version::V5) {
            w.u16(u16::from(self.big_endian))?;
            w.u16(self.mode as u16)?;
        }
        if v == Version::V5 {
            self.channels.write(w, 32)?;
        }
        Ok(())
    }
    /// Serialize just the format block.
    pub fn encode(self, v: Version, dst: &mut [u8]) -> Result<usize> {
        let mut w = Writer::new(dst);
        self.write(v, &mut w)?;
        Ok(w.len())
    }
    /// Parse a complete PCM format block, including the version-specific
    /// position of the channel map.
    pub fn parse(v: Version, data: &[u8]) -> Result<Self> {
        if data.len() != v.bytes() {
            return Err(Error::Length);
        }
        let count = usize::from(get16(data, 0)?);
        let bits = get16(data, 2)?;
        let rate = get32(data, 4)?;
        if get16(data, 8)? != 1 {
            return Err(Error::Format);
        }
        let word = get16(data, 10)?;
        let word = if v == Version::V2 {
            if word != 0 {
                return Err(Error::Field);
            }
            if bits == 24 { 32 } else { 16 }
        } else {
            word
        };
        let map = if v == Version::V5 {
            &data[16..48]
        } else {
            &data[12..20]
        };
        let (ch, padding) = map.split_at_checked(count).ok_or(Error::Channel)?;
        let channels = Channels::new(ch)?;
        if padding.iter().any(|&v| v != 0) {
            return Err(Error::Channel);
        }
        let (big_endian, mode) = if matches!(v, Version::V4 | Version::V5) {
            let pos = if v == Version::V4 { 20 } else { 12 };
            let endian = get16(data, pos)?;
            if endian > 1 {
                return Err(Error::Field);
            }
            let mode = match get16(data, pos + 2)? {
                0 => Mode::Default,
                15 => Mode::Q15,
                23 => Mode::Q23,
                31 => Mode::Q31,
                _ => return Err(Error::Format),
            };
            (endian != 0, mode)
        } else {
            (false, Mode::Default)
        };
        let f = Self {
            channels,
            rate,
            bits,
            word,
            big_endian,
            mode,
        };
        f.check(v)?;
        Ok(f)
    }
}
