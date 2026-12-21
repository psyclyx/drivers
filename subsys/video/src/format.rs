//! Device-independent codec session values. Vendor IDs, profiles and
//! memory compression stay with each firmware interface.

use crate::{Error, Result};

/// Elementary stream type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Codec {
    /// H.264 / AVC.
    H264,
    /// Multiview extension to AVC.
    H264Mvc,
    /// H.265 / HEVC.
    Hevc,
    /// H.263.
    H263,
    /// MPEG-2 video.
    Mpeg2,
    /// MPEG-4 Part 2.
    Mpeg4,
    /// Samsung FIMV1 elementary stream.
    Fimv1,
    /// Samsung FIMV2 elementary stream.
    Fimv2,
    /// Samsung FIMV3 elementary stream.
    Fimv3,
    /// Samsung FIMV4 elementary stream.
    Fimv4,
    /// VC-1 advanced profile stream.
    Vc1,
    /// VC-1 with RCV encapsulation.
    Vc1Rcv,
    /// VP8.
    Vp8,
    /// VP9.
    Vp9,
    /// AV1.
    Av1,
    /// HEVC-based still picture.
    Bpg,
}

/// Relationship of raw frames and bitstreams to the queues.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// Compressed input and raw output.
    Decode,
    /// Raw input and compressed output.
    Encode,
}

/// A selected encoder or decoder.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mode {
    /// Elementary stream type.
    pub codec: Codec,
    /// Queue roles.
    pub direction: Direction,
}

impl Mode {
    /// Decode this elementary stream type.
    pub const fn decoder(codec: Codec) -> Self {
        Self {
            codec,
            direction: Direction::Decode,
        }
    }
    /// Encode this elementary stream type.
    pub const fn encoder(codec: Codec) -> Self {
        Self {
            codec,
            direction: Direction::Encode,
        }
    }
    /// Is the output a decoded picture?
    pub const fn decoding(self) -> bool {
        matches!(self.direction, Direction::Decode)
    }
}

/// Dimensions in full-resolution samples.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Size {
    /// Coded or visible width.
    pub width: u16,
    /// Coded or visible height.
    pub height: u16,
}

impl Size {
    /// Check both dimensions before narrowing firmware fields.
    pub fn new(width: u32, height: u32) -> Result<Self> {
        if width == 0 || height == 0 || width > u32::from(u16::MAX) || height > u32::from(u16::MAX)
        {
            return Err(Error::Geometry);
        }
        Ok(Self {
            width: width as u16,
            height: height as u16,
        })
    }
    /// Luma samples. A zero axis is invalid for a codec.
    #[inline]
    pub const fn pixels(self) -> u32 {
        self.width as u32 * self.height as u32
    }
    /// Number of square coding units including any partial right or bottom unit.
    #[inline]
    pub const fn blocks(self, edge: u16) -> Result<u32> {
        if edge == 0 || self.pixels() == 0 {
            return Err(Error::Geometry);
        }
        Ok(self.width.div_ceil(edge) as u32 * self.height.div_ceil(edge) as u32)
    }
    /// Convert firmware margins to a checked rectangle.
    pub const fn crop(self, left: u16, top: u16, right: u16, bottom: u16) -> Result<Crop> {
        let dx = left as u32 + right as u32;
        let dy = top as u32 + bottom as u32;
        if dx >= self.width as u32 || dy >= self.height as u32 {
            return Err(Error::Geometry);
        }
        Ok(Crop {
            left,
            top,
            size: Self {
                width: self.width - dx as u16,
                height: self.height - dy as u16,
            },
        })
    }
}

/// A visible rectangle in luma pixels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Crop {
    /// Left margin.
    pub left: u16,
    /// Top margin.
    pub top: u16,
    /// Visible dimensions.
    pub size: Size,
}
impl Crop {
    /// All pixels.
    pub const fn full(size: Size) -> Self {
        Self {
            left: 0,
            top: 0,
            size,
        }
    }
    /// Check all four edges against the coded picture.
    pub const fn fits(self, coded: Size) -> bool {
        self.size.pixels() != 0
            && self.left as u32 + self.size.width as u32 <= coded.width as u32
            && self.top as u32 + self.size.height as u32 <= coded.height as u32
    }
}

/// Positive rational frame rate, measured in frames per second.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rate {
    frames: u32,
    seconds: u32,
}
impl Rate {
    /// Construct a rate, e.g. 30000 frames in 1001 seconds.
    pub const fn new(frames: u32, seconds: u32) -> Result<Self> {
        if frames == 0 || seconds == 0 {
            return Err(Error::Geometry);
        }
        Ok(Self { frames, seconds })
    }
    /// Numerator in frames.
    pub const fn frames(self) -> u32 {
        self.frames
    }
    /// Denominator in seconds.
    pub const fn seconds(self) -> u32 {
        self.seconds
    }
    /// Frame rate rounded to nearest unit of a fixed-point scale.
    pub const fn scaled(self, scale: u32) -> Result<u32> {
        ratio(self.frames, self.seconds, scale)
    }
    /// Frame duration rounded to nearest clock tick.
    pub const fn period(self, hz: u32) -> Result<u32> {
        ratio(self.seconds, self.frames, hz)
    }
    /// Upper bound on coding units per second for bandwidth voting.
    pub fn units(self, size: Size, edge: u16) -> Result<u64> {
        Ok((u64::from(size.blocks(edge)?) * u64::from(self.frames))
            .div_ceil(u64::from(self.seconds)))
    }
}

// Even u32::MAX squared leaves enough room for half a denominator.
const fn ratio(n: u32, d: u32, scale: u32) -> Result<u32> {
    let result = (n as u64 * scale as u64 + (d / 2) as u64) / d as u64;
    if result == 0 || result > u32::MAX as u64 {
        Err(Error::Geometry)
    } else {
        Ok(result as u32)
    }
}
