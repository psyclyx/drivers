//! Samsung SBWC block geometry for camera, codec and display engines.
//!
//! ## Layers
//!
//! [Format] describes a 32 by 4 block stream. [Plane] sizes payload
//! and optional trailer. [Layout] places one luma plane and one
//! interleaved chroma plane, with either shared or separate mappings.
//!
//! ## Ownership
//!
//! The caller supplies dimensions in samples, explicit row padding and
//! mapped regions. The result describes the bytes owned by each plane.
//! Register order, data access, alignment checks and the device address
//! width remain the responsibility of the consuming engine.
//!
//! ## Integration
//!
//! Select [Layout::video] for the Samsung media API or [Layout::new]
//! for a producer with different row alignment and guard requirements.
//! Compare active byte positions with [Layout::covers] before sharing
//! allocations. The bitstreams themselves stay opaque.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hw::Segment;

#[cfg(kani)]
mod proofs;

/// Invalid geometry, representation or backing storage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Empty image or invalid row alignment.
    Size,
    /// Unsupported compression ratio or reserve.
    Format,
    /// A pitch or plane exceeds 32 bits.
    Overflow,
    /// Region too small or address would wrap.
    Mapping,
}
/// Checked result.
pub type Result<T> = core::result::Result<T, Error>;

/// Sample bit depth.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Depth {
    /// Eight bits.
    Eight,
    /// Ten bits.
    Ten,
}
impl Depth {
    /// Select from the hardware ten-bit flag.
    #[must_use]
    pub const fn from_ten_bit(ten: bool) -> Self {
        if ten { Self::Ten } else { Self::Eight }
    }
}

/// SBWCL v2.7 control and alignment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum V27 {
    /// Quality mode with 32-byte alignment, 96 bytes per block.
    Quality32,
    /// Quality mode with 64-byte alignment, 128 bytes per block.
    Quality64,
    /// Reduced footprint, 64 bytes per block.
    Footprint,
}

/// Payload encoding for one block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Compression {
    /// Lossless with each block padded to a multiple of 32 bytes.
    Lossless32,
    /// Lossless with each block padded to a multiple of 64 bytes.
    Lossless64,
    /// Fixed budget of 64 bytes, eight bits at 50% or ten bits at 40%.
    Bytes64,
    /// Fixed budget of 96 bytes, eight bits at 75% or ten bits at 60%.
    Bytes96,
    /// Ten bits at 80%.
    Bytes128,
    /// SBWCL v2.7 includes metadata for each payload.
    V27(V27),
}
impl Compression {
    /// Whether the compression is lossless.
    #[must_use]
    pub const fn lossless(self) -> bool {
        matches!(self, Self::Lossless32 | Self::Lossless64)
    }
}

/// Logical content of each block. Chroma order is specified by the client.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Format {
    /// Sample depth.
    pub depth: Depth,
    /// Lossless alignment or fixed budget.
    pub compression: Compression,
}
impl Format {
    /// A block stream with per-block metadata.
    #[must_use]
    pub const fn lossless(depth: Depth, align64: bool) -> Self {
        Self {
            depth,
            compression: if align64 {
                Compression::Lossless64
            } else {
                Compression::Lossless32
            },
        }
    }
    /// Fixed-rate SBWCL as a percentage of the unpadded sample size.
    #[inline]
    pub fn lossy(depth: Depth, percent: u8) -> Result<Self> {
        let compression = match (depth, percent) {
            (Depth::Eight, 50) | (Depth::Ten, 40) => Compression::Bytes64,
            (Depth::Eight, 75) | (Depth::Ten, 60) => Compression::Bytes96,
            (Depth::Ten, 80) => Compression::Bytes128,
            _ => return Err(Error::Format),
        };
        Ok(Self { depth, compression })
    }
    /// Bytes occupied per 32 by 4 block in one component plane.
    #[inline]
    pub const fn block(self) -> Result<u32> {
        Ok(match (self.depth, self.compression) {
            (Depth::Eight, Compression::Lossless32 | Compression::Lossless64)
            | (Depth::Ten, Compression::Bytes128)
            | (_, Compression::V27(V27::Quality64)) => 128,
            (Depth::Ten, Compression::Lossless32) => 160,
            (Depth::Ten, Compression::Lossless64) => 192,
            (_, Compression::Bytes64 | Compression::V27(V27::Footprint)) => 64,
            (_, Compression::Bytes96 | Compression::V27(V27::Quality32)) => 96,
            (Depth::Eight, Compression::Bytes128) => return Err(Error::Format),
        })
    }
    /// Payload and metadata pitches. A register may require a header
    /// pitch even in fixed-rate mode. Use [header_stride] in that case.
    #[inline]
    pub fn pitch(self, width: u32) -> Result<Pitch> {
        if width == 0 {
            return Err(Error::Size);
        }
        let payload = width
            .div_ceil(32)
            .checked_mul(self.block()?)
            .ok_or(Error::Overflow)?;
        let header =
            if self.compression.lossless() || matches!(self.compression, Compression::V27(_)) {
                header_stride(width)
            } else {
                0
            };
        Ok(Pitch { payload, header })
    }
}

/// Header bytes for a single block row. Linux `SBWC_HEADER_STRIDE`.
/// Two blocks share a byte. Round partial bytes up before aligning.
#[inline]
#[must_use]
pub const fn header_stride(width: u32) -> u32 {
    width.div_ceil(64).next_multiple_of(16)
}

/// Number of bytes per compressed block row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pitch {
    /// Main stream.
    pub payload: u32,
    /// Side metadata, zero for legacy fixed-rate streams.
    pub header: u32,
}

/// Guard and padding rules independent of the payload encoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Padding {
    /// No payload guards. SBWCL v2.7 still has 64 trailer guard bytes.
    Tight,
    /// Media layout with 64 payload guard bytes and 256/128 extra
    /// header bytes for luma/chroma, respectively.
    Guarded,
    /// Reserve the full padded sixteen-bit linear size plus 256 bytes
    /// for each lossless ten-bit plane. Samsung legacy camera ABI.
    Reserve10,
}

/// Luma or paired chroma component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Component {
    /// Full-resolution Y.
    Luma,
    /// Interleaved UV or VU.
    Chroma,
}

/// Byte extent of one compressed plane.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plane {
    /// Horizontal strides.
    pub pitch: Pitch,
    /// Payload bytes up to the header, including any guard.
    pub payload: u32,
    /// Header allocation including any extra padding.
    pub header: u32,
}
impl Plane {
    /// Describe `rows` block rows. A row spans four component lines.
    #[inline]
    pub fn new(
        format: Format,
        width: u32,
        rows: u32,
        component: Component,
        padding: Padding,
    ) -> Result<Self> {
        if rows == 0 {
            return Err(Error::Size);
        }
        let pitch = format.pitch(width)?;
        let guard = if padding == Padding::Tight { 0 } else { 64 };
        let payload = pitch
            .payload
            .checked_mul(rows)
            .and_then(|v| v.checked_add(guard))
            .ok_or(Error::Overflow)?;
        let mut header = pitch.header.checked_mul(rows).ok_or(Error::Overflow)?;
        if matches!(format.compression, Compression::V27(_)) {
            if padding != Padding::Tight {
                return Err(Error::Format);
            }
            header = header.checked_add(64).ok_or(Error::Overflow)?;
        } else if padding == Padding::Reserve10 {
            if format != Format::lossless(Depth::Ten, false) {
                return Err(Error::Format);
            }
            let reserve = width
                .div_ceil(32)
                .checked_mul(rows)
                .and_then(|v| v.checked_mul(256))
                .and_then(|v| v.checked_add(256))
                .ok_or(Error::Overflow)?;
            header = reserve - payload;
        } else if padding == Padding::Guarded && header != 0 {
            let extra = if component == Component::Luma {
                256
            } else {
                128
            };
            header = header.checked_add(extra).ok_or(Error::Overflow)?;
        }
        payload.checked_add(header).ok_or(Error::Overflow)?;
        Ok(Self {
            pitch,
            payload,
            header,
        })
    }
    /// Consecutive payload and trailer size.
    #[inline]
    pub fn bytes(self) -> Result<u32> {
        self.payload.checked_add(self.header).ok_or(Error::Overflow)
    }
    /// True when this allocation contains an equivalent consumer view.
    /// A shared trailer must begin at the exact same byte offset.
    #[inline]
    #[must_use]
    pub fn covers(self, other: Self) -> bool {
        self.pitch == other.pitch
            && self.payload >= other.payload
            && self.header >= other.header
            && (other.header == 0 || self.payload == other.payload)
    }
    /// Check a single mapping and split it into the two regions.
    #[inline]
    pub fn regions(self, s: Segment) -> Result<Regions> {
        let bytes = self.bytes()?;
        if self.payload == 0 || s.len < bytes || s.addr.0.checked_add(u64::from(bytes)).is_none() {
            return Err(Error::Mapping);
        }
        Ok(Regions {
            payload: Segment::new(s.addr, self.payload),
            header: (self.header != 0)
                .then(|| Segment::new(s.addr.offset(u64::from(self.payload)), self.header)),
        })
    }
}

/// Payload and optional side metadata in a contiguous mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Regions {
    /// Encoded data.
    pub payload: Segment,
    /// Header including extra allocation.
    pub header: Option<Segment>,
}

/// Vertical subsampling of an interleaved chroma plane.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sampling {
    /// Chroma at half height.
    Yuv420,
    /// Chroma at luma height.
    Yuv422,
}

/// Two-plane memory layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// Block encoding.
    pub format: Format,
    /// Stored width in luma samples.
    pub width: u32,
    /// Visible height in luma samples.
    pub height: u32,
    /// Chroma subsampling.
    pub sampling: Sampling,
    /// Component planes in luma, chroma order.
    pub planes: [Plane; 2],
}
impl Layout {
    /// Calculate storage with caller-selected height padding. The line
    /// alignment must be a power of two. Use one for natural block rows.
    #[inline]
    pub fn new(
        format: Format,
        width: u32,
        height: u32,
        sampling: Sampling,
        align: u32,
        padding: Padding,
    ) -> Result<Self> {
        if height == 0 || !align.is_power_of_two() {
            return Err(Error::Size);
        }
        let lines = height
            .checked_next_multiple_of(align)
            .ok_or(Error::Overflow)?;
        let rows = lines.div_ceil(4);
        let crows = if sampling == Sampling::Yuv420 {
            rows.div_ceil(2)
        } else {
            rows
        };
        let y = Plane::new(format, width, rows, Component::Luma, padding)?;
        let c = Plane::new(format, width, crows, Component::Chroma, padding)?;
        Ok(Self {
            format,
            width,
            height,
            sampling,
            planes: [y, c],
        })
    }
    /// Linux `videodev2_exynos_media.h` and `exynos_drm_format.h`.
    /// The 64-byte aligned ten-bit layout uses eight-line padding.
    #[inline]
    pub fn video(format: Format, width: u32, height: u32) -> Result<Self> {
        if matches!(format.compression, Compression::V27(_)) {
            return Self::new(format, width, height, Sampling::Yuv420, 1, Padding::Tight);
        }
        let align = if format == Format::lossless(Depth::Ten, true) {
            8
        } else {
            16
        };
        Self::new(
            format,
            width,
            height,
            Sampling::Yuv420,
            align,
            Padding::Guarded,
        )
    }
    /// Check matching dimensions, encoding and plane boundaries. Color
    /// range, matrix and chroma order remain the caller's responsibility.
    #[inline]
    #[must_use]
    pub fn covers(self, other: Self) -> bool {
        self.width == other.width
            && self.height == other.height
            && self.sampling == other.sampling
            && self.format.depth == other.format.depth
            && self.format.compression.lossless() == other.format.compression.lossless()
            && self.planes[0].covers(other.planes[0])
            && self.planes[1].covers(other.planes[1])
    }
    /// Total bytes in luma followed by chroma.
    #[inline]
    pub fn bytes(self) -> Result<u32> {
        self.planes[0]
            .bytes()?
            .checked_add(self.planes[1].bytes()?)
            .ok_or(Error::Overflow)
    }
    /// Resolve both planes from one device mapping.
    #[inline]
    pub fn packed(self, s: Segment) -> Result<[Regions; 2]> {
        let n = self.planes[0].bytes()?;
        let y = self.planes[0].regions(s)?;
        let c = self.planes[1].regions(Segment::new(s.addr.offset(u64::from(n)), s.len - n))?;
        Ok([y, c])
    }
}
