//! Session settings and the memory they need.
use crate::{
    Invalid, Result, Unsupported,
    sizes::{Decode, Encode, Kind, PICTURES, References, Shape},
};
use venus::{Grid, Layout, Surface, Tile};
use vidc_hfi::gen2::{self, RateControl, Sequence};
use video::{Codec, Crop, Mode, Rate, Size};

/// Picture layout in memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Pixel {
    /// Eight bits, linear.
    Nv12 = 1,
    /// Eight bits, compressed.
    Nv12Ubwc = 2,
    /// Ten bits in sixteen, linear.
    P010 = 3,
    /// Ten bits packed, compressed.
    Tp10Ubwc = 4,
}
impl Pixel {
    /// Layout for a sample depth.
    pub const fn new(linear: bool, deep: bool) -> Self {
        match (linear, deep) {
            (true, false) => Self::Nv12,
            (false, false) => Self::Nv12Ubwc,
            (true, true) => Self::P010,
            (false, true) => Self::Tp10Ubwc,
        }
    }
    /// More than eight bits.
    pub const fn deep(self) -> bool {
        matches!(self, Self::P010 | Self::Tp10Ubwc)
    }
    /// Stored row by row.
    pub const fn linear(self) -> bool {
        matches!(self, Self::Nv12 | Self::P010)
    }
    const fn layout(self) -> Layout {
        match self {
            Self::Nv12 => Layout::Nv12,
            Self::Nv12Ubwc => Layout::Ubwc(Tile::Nv12),
            Self::P010 => Layout::P010,
            Self::Tp10Ubwc => Layout::Ubwc(Tile::Tp10),
        }
    }
    /// Planes of one picture.
    pub fn grid(self, size: Size) -> Result<Grid> {
        Grid::calculate(self.layout(), size.width.into(), size.height.into())
            .map_err(|_| Invalid::Geometry.into())
    }
    /// Bytes to allocate per picture, with room for either field order.
    /// linux: `video_buffer_size`.
    pub fn bytes(self, size: Size) -> Result<u32> {
        Surface::calculate(self.layout(), size.width.into(), size.height.into(), false)
            .map(|s| s.allocation)
            .map_err(|_| Invalid::Geometry.into())
    }
    // Row length in samples and rows of both planes.
    // linux: msm_vdec_set_linear_stride_scanline
    pub(crate) fn linear_words(self, size: Size) -> Result<[u32; 2]> {
        let g = self.grid(size)?;
        let stride = g.pitch[0] / if self.deep() { 2 } else { 1 };
        Ok([stride << 16 | g.rows[0], stride << 16 | (g.rows[0] / 2)])
    }
    // linux: msm_vdec_set_ubwc_stride_scanline
    pub(crate) fn compressed_words(self, size: Size) -> Result<[u32; 4]> {
        let g = self.grid(size)?;
        Ok(core::array::from_fn(|i| g.pitch[i] << 16 | g.rows[i]))
    }
}

/// Decoder settings. The work memory is sized for the largest picture and
/// kept over every resolution change within that limit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Decoder {
    /// Elementary stream.
    pub codec: Codec,
    /// Largest coded picture, in either orientation.
    pub limit: Size,
    /// Largest number of pictures the firmware may ask for.
    pub pictures: u8,
    /// Write rows instead of compressed tiles. This costs a second set of
    /// pictures in work memory.
    pub linear: bool,
    /// Reserve the second set for AV1 film grain too.
    pub film_grain: bool,
    /// Deliver pictures in decode order.
    pub decode_order: bool,
    /// Decode a single picture with as little memory traffic as possible.
    pub thumbnail: bool,
}
impl Decoder {
    /// Compressed output in display order with the usual picture count.
    pub const fn new(codec: Codec, limit: Size) -> Self {
        Self {
            codec,
            limit,
            pictures: 20,
            linear: false,
            film_grain: false,
            decode_order: false,
            thumbnail: false,
        }
    }
    const fn split(&self) -> bool {
        self.linear || (self.film_grain && matches!(self.codec, Codec::Av1))
    }
    /// Smallest input buffer that holds any access unit.
    /// linux: `msm_vidc_decoder_input_size`.
    pub const fn input_bytes(&self) -> u32 {
        const UHD: u32 = 256 * 144;
        let blocks = self.limit.width.div_ceil(16) as u32 * self.limit.height.div_ceil(16) as u32;
        let vp9 = matches!(self.codec, Codec::Vp9);
        // Large pictures compress by at least four, small ones by two.
        let (blocks, divisor) = if blocks > UHD {
            (if vp9 { UHD } else { crate::sizes::BLOCKS }, 4)
        } else {
            (UHD, if vp9 { 1 } else { 2 })
        };
        let mut bytes = blocks * 256 * 3 / 2 / divisor;
        if !matches!(self.codec, Codec::H264) {
            // Ten-bit streams.
            bytes += bytes / 4;
        }
        bytes.next_multiple_of(4096)
    }
    // Properties the host assumes before the first header.
    // linux: msm_vdec_subscribe_input_port_settings_change
    pub(crate) const fn initial(&self) -> Sequence {
        Sequence {
            width: self.limit.width,
            height: self.limit.height,
            crop: gen2::Crop {
                left: 0,
                top: 0,
                right: 0,
                bottom: 0,
            },
            luma: 8,
            chroma: 8,
            coded_frames: 1,
            outputs: Decode::initial(self.codec),
            order: 0,
            profile: 0,
            level: 0,
            tier: 0,
            color: Color::UNKNOWN.word(),
            reorder: 0,
            film_grain: 0,
            super_block: 0,
        }
    }
    pub(crate) const fn decode(&self, s: &Sequence, pipes: u8) -> Result<Decode> {
        let shape = match Shape::new(
            Size {
                width: s.width,
                height: s.height,
            },
            pipes,
        ) {
            Ok(shape) => shape,
            Err(e) => return Err(e),
        };
        Decode {
            codec: self.codec,
            shape,
            interlaced: matches!(self.codec, Codec::H264) && s.coded_frames & 1 == 0,
            output: s.outputs,
            deep: s.luma > 8,
            split: self.linear || (matches!(self.codec, Codec::Av1) && s.film_grain != 0),
        }
        .check()
    }
}

/// Colour description, `HFI_PROP_SIGNAL_COLOR_INFO`. The numbers are those
/// of ITU-T H.273.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Color {
    /// Primaries, transfer function and matrix, if the stream states them.
    pub description: Option<[u8; 3]>,
    /// Samples use all code values.
    pub full_range: bool,
}
impl Color {
    /// Nothing is known about the stream.
    pub const UNKNOWN: Self = Self {
        description: None,
        full_range: false,
    };
    /// linux: `msm_vidc_get_color_info` layout in `hfi_property.h`.
    pub const fn word(self) -> u32 {
        // Unspecified video format.
        const FORMAT: u32 = 5 << 26;
        // The reserved matrix number of `msm_vidc_internal.h`.
        const RESERVED: u32 = 3;
        let full = (self.full_range as u32) << 25;
        match self.description {
            None if self.full_range => RESERVED | full | FORMAT | 1 << 29,
            None => RESERVED | FORMAT,
            Some([primaries, transfer, matrix]) => {
                matrix as u32
                    | (transfer as u32) << 8
                    | (primaries as u32) << 16
                    | 1 << 24
                    | full
                    | FORMAT
                    | 1 << 29
            }
        }
    }
}

/// Quantizers for I, P and B pictures, zero to 51.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Quantizers {
    /// Intra pictures.
    pub i: u8,
    /// Predicted pictures.
    pub p: u8,
    /// Bidirectional pictures.
    pub b: u8,
}
impl Quantizers {
    const fn valid(self) -> bool {
        self.i <= 51 && self.p <= 51 && self.b <= 51
    }
    /// All three enabled. Ten-bit streams count from twelve below zero.
    /// linux: `msm_vidc_set_frame_qp`.
    pub(crate) const fn word(self, deep: bool) -> u32 {
        let offset = if deep { 12 } else { 0 };
        (self.i as u32 + offset)
            | (self.p as u32 + offset) << 8
            | (self.b as u32 + offset) << 16
            | 7 << 24
    }
}
/// Where the encoder puts the parameter sets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Header {
    /// In a buffer of their own.
    Separate = 1,
    /// In front of the first picture.
    Joined = 2,
    /// In front of every sync picture.
    Repeated = 4,
}

/// Encoder settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Encoder {
    /// H.264 or HEVC.
    pub codec: Codec,
    /// Source and visible picture size.
    pub size: Size,
    /// Source layout. Ten bits need HEVC.
    pub pixel: Pixel,
    /// Nominal frame rate.
    pub rate: Rate,
    /// Bitstream policy.
    pub control: RateControl,
    /// Target in bits per second. Ignored for constant quality.
    pub bitrate: u32,
    /// Quality from 1 to 100 for [`RateControl::Quality`].
    pub quality: u8,
    /// Fixed quantizers, required for [`RateControl::Off`].
    pub quantizers: Option<Quantizers>,
    /// Bounds the rate control must respect.
    pub range: Option<[Quantizers; 2]>,
    /// Pictures between two intra pictures.
    pub gop: u32,
    /// Prediction structure.
    pub references: References,
    /// Colour description.
    pub color: Color,
    /// Profile number, `enum hfi_h264_profile_type` or
    /// `enum hfi_h265_profile_type`.
    pub profile: u8,
    /// Level number, or `None` to let the firmware choose.
    pub level: Option<u8>,
    /// HEVC high tier.
    pub high_tier: bool,
    /// Parameter sets.
    pub header: Header,
    /// Trade compression for one frame less delay.
    pub low_latency: bool,
}
impl Encoder {
    /// Variable rate, one intra picture per two seconds at the usual rates.
    pub const fn new(codec: Codec, size: Size, pixel: Pixel, rate: Rate, bitrate: u32) -> Self {
        Self {
            codec,
            size,
            pixel,
            rate,
            control: RateControl::Variable,
            bitrate,
            quality: 90,
            quantizers: None,
            range: None,
            gop: 59,
            references: References {
                bidirectional: 0,
                long_term: 0,
                forward_layers: 0,
                bidirectional_layers: 0,
            },
            color: Color::UNKNOWN,
            // High for H.264, Main or Main 10 for HEVC.
            profile: if matches!(codec, Codec::H264) {
                4
            } else if pixel.deep() {
                2
            } else {
                0
            },
            level: None,
            high_tier: false,
            header: Header::Separate,
            low_latency: false,
        }
    }
    /// Coded size in whole blocks.
    /// linux: `msm_venc_s_fmt_output`.
    pub const fn coded(&self) -> Size {
        let edge = if matches!(self.codec, Codec::Hevc) {
            32
        } else {
            16
        };
        Size {
            width: self.size.width.next_multiple_of(edge),
            height: self.size.height.next_multiple_of(edge),
        }
    }
    pub(crate) const fn frame_rate(&self) -> Result<u32> {
        match self.rate.scaled(1 << 16) {
            // The platform table allows 1 to 480 frames per second.
            Ok(v) if v >= 1 << 16 && v <= 480 << 16 => Ok(v),
            _ => Err(crate::Error::Invalid(Invalid::Parameters)),
        }
    }
    /// Pictures between two intra pictures, rounded to whole
    /// sets of temporal layers.
    /// linux: `msm_vidc_adjust_gop_size`.
    pub(crate) const fn group(&self) -> u32 {
        let enhancement = self.references.enhancement();
        if enhancement == 0 {
            return self.gop;
        }
        let sub = 1 << enhancement;
        let groups = (self.gop + sub / 2) / sub;
        if groups == 0 { sub } else { groups * sub }
    }
    /// linux: `msm_vidc_decide_work_mode_iris4`.
    pub(crate) const fn staged(&self) -> bool {
        let Ok(shape) = Shape::new(self.size, 1) else {
            return true;
        };
        if matches!(self.control, RateControl::Lossless) || self.gop == 0 {
            return true;
        }
        !self.low_latency || shape.exceeds(4096, 2160)
    }
    /// The slower, better mode is possible.
    /// linux: `msm_vidc_decide_quality_mode_iris4`.
    pub(crate) fn thorough(&self) -> bool {
        if matches!(self.control, RateControl::Lossless) || self.gop == 0 {
            return true;
        }
        self.size.blocks(16).is_ok_and(|n| n <= 8160)
            && self.rate.units(self.size, 16).is_ok_and(|n| n <= 489_600)
    }
    fn encode(&self, pipes: u8) -> Result<Encode> {
        let min = if self.codec == Codec::H264 { 128 } else { 96 };
        if self.size.width < min || self.size.height < min {
            return Err(Invalid::Geometry.into());
        }
        let quality = self.control != RateControl::Quality
            || (self.codec == Codec::Hevc && (1..=100).contains(&self.quality));
        let fixed = self.control != RateControl::Off || self.quantizers.is_some();
        let bounds = self.range.is_none_or(|[low, high]| {
            low.valid() && high.valid() && low.i <= high.i && low.p <= high.p && low.b <= high.b
        });
        if !quality
            || !fixed
            || !bounds
            || self.quantizers.is_some_and(|q| !q.valid())
            || self.bitrate == 0
            || self.gop > i32::MAX as u32
            || self.references.bidirectional != self.references.expected()
        {
            return Err(Invalid::Parameters.into());
        }
        self.frame_rate()?;
        Encode {
            codec: self.codec,
            shape: Shape::new(self.coded(), pipes)?,
            rate: self.control,
            staged: self.staged(),
            deep: self.pixel.deep(),
            scaled: false,
            references: self.references,
        }
        .check()
    }
}

/// Direction and settings of one session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Setup {
    /// Bitstream to pictures.
    Decode(Decoder),
    /// Pictures to bitstream.
    Encode(Encoder),
}
impl Setup {
    /// Direction and codec.
    pub const fn mode(&self) -> Mode {
        match self {
            Self::Decode(d) => Mode::decoder(d.codec),
            Self::Encode(e) => Mode::encoder(e.codec),
        }
    }
    /// Check the settings and size the work memory.
    pub fn plan(&self, pipes: u8) -> Result<Plan> {
        match self {
            Self::Decode(d) => Plan::decoder(d, pipes),
            Self::Encode(e) => Plan::encoder(e, pipes),
        }
    }
    pub(crate) const fn codec(&self) -> Result<u32> {
        Ok(match (self, self.mode().codec) {
            (Self::Decode(_), Codec::H264) => 1,
            (Self::Encode(_), Codec::H264) => 2,
            (Self::Decode(_), Codec::Hevc) => 3,
            (Self::Encode(_), Codec::Hevc) => 4,
            (Self::Decode(_), Codec::Vp9) => 5,
            (Self::Decode(_), Codec::Av1) => 7,
            _ => return Err(crate::Error::Unsupported(Unsupported::Codec)),
        })
    }
}

/// Buffers of one kind inside the work memory.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Part {
    /// Offset of the first buffer.
    pub offset: u32,
    /// Bytes per buffer.
    pub bytes: u32,
    /// Distance between two buffers.
    pub step: u32,
    /// Number of buffers.
    pub count: u32,
}
/// Layout of the work memory, which only the device touches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    parts: [Part; Kind::ALL.len()],
    total: u32,
    /// Sets of motion vectors the firmware may use.
    pub vectors: u32,
    /// Smallest input buffer.
    pub input: u32,
    /// Output buffer that fits every picture within the limit.
    pub output: u32,
}
impl Plan {
    /// Alignment of the work memory and of each buffer in it.
    pub const ALIGN: u32 = 4096;
    /// Bytes of work memory to provide.
    pub const fn bytes(&self) -> u32 {
        self.total
    }
    /// Buffers of one kind.
    pub const fn part(&self, kind: Kind) -> Part {
        self.parts[kind as usize]
    }
    pub(crate) fn build(size: impl Fn(Kind) -> Result<(u32, u32)>) -> Result<Self> {
        let mut plan = Self {
            parts: [Part::default(); Kind::ALL.len()],
            total: 0,
            vectors: 0,
            input: 0,
            output: 0,
        };
        for kind in Kind::ALL {
            let (bytes, count) = size(kind)?;
            if bytes == 0 {
                continue;
            }
            let step = bytes
                .checked_next_multiple_of(Self::ALIGN)
                .ok_or(Invalid::Workspace)?;
            plan.parts[kind as usize] = Part {
                offset: plan.total,
                bytes,
                step,
                count,
            };
            plan.total = step
                .checked_mul(count)
                .and_then(|n| n.checked_add(plan.total))
                .ok_or(Invalid::Workspace)?;
        }
        Ok(plan)
    }
    fn decoder(d: &Decoder, pipes: u8) -> Result<Self> {
        if d.pictures == 0 || u32::from(d.pictures) > PICTURES {
            return Err(Invalid::Capacity.into());
        }
        if d.codec == Codec::Vp9 && (d.limit.width > 4096 || d.limit.height > 4096) {
            return Err(Invalid::Geometry.into());
        }
        let shapes = [
            Shape::new(d.limit, pipes)?,
            Shape::new(
                Size {
                    width: d.limit.height,
                    height: d.limit.width,
                },
                pipes,
            )?,
        ];
        // The stream may turn out to be of either depth and orientation.
        let depths = [false, d.codec != Codec::H264];
        let one = Decode {
            codec: d.codec,
            shape: shapes[0],
            interlaced: false,
            output: d.pictures.into(),
            deep: false,
            split: d.split(),
        }
        .check()?;
        let vectors = one.vectors();
        let mut plan = Self::build(|kind| {
            let mut bytes = 0;
            for shape in shapes {
                for deep in depths {
                    let v = Decode { shape, deep, ..one };
                    bytes = bytes.max(match kind {
                        Kind::Comv => v.vector_bytes(vectors),
                        _ => v.bytes(kind)?,
                    });
                }
            }
            Ok((bytes, one.count(kind)?))
        })?;
        plan.vectors = vectors;
        plan.input = d.input_bytes();
        for size in [
            d.limit,
            Size {
                width: d.limit.height,
                height: d.limit.width,
            },
        ] {
            for deep in depths {
                plan.output = plan.output.max(Pixel::new(d.linear, deep).bytes(size)?);
            }
        }
        Ok(plan)
    }
    fn encoder(e: &Encoder, pipes: u8) -> Result<Self> {
        let sized = e.encode(pipes)?;
        let mut plan = Self::build(|kind| Ok((sized.bytes(kind)?, sized.count(kind)?)))?;
        plan.input = e.pixel.bytes(e.size)?;
        plan.output = sized.bitstream()?;
        Ok(plan)
    }
    /// The work memory suffices for a decoder shape.
    pub(crate) fn admits(&self, d: Decode) -> Result<()> {
        for kind in Kind::ALL {
            let bytes = match kind {
                Kind::Comv => d.vector_bytes(self.vectors),
                _ => d.bytes(kind)?,
            };
            let part = self.part(kind);
            if bytes > part.bytes || (kind == Kind::Dpb && bytes != 0 && d.output > part.count) {
                return Err(Invalid::Workspace.into());
            }
        }
        if d.output > self.vectors {
            return Err(Invalid::Workspace.into());
        }
        Ok(())
    }
}

/// Visible rectangle of a reported sequence.
pub(crate) fn visible(s: &Sequence) -> Result<Crop> {
    Size {
        width: s.width,
        height: s.height,
    }
    .crop(s.crop.left, s.crop.top, s.crop.right, s.crop.bottom)
    .map_err(|_| Invalid::Geometry.into())
}
