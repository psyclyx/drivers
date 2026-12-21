//! MFC encoder sequence parameters and per-picture changes.
//!
//! Based on mfc_core_enc_param.c, mfc_enc_ctrl.c and mfc_regs.h.
//! All dimensions are in pixels, rates in bits per second unless
//! explicitly labeled otherwise. Queue entries and direct submissions
//! share the field encoders in this module.

use crate::{
    Features, Format, Invalid, Minimum, Result, Surface,
    params::{Color, StaticHdr, Tuning, bit, need, pair},
    regs as r,
};
use hw::{Mmio, Reg};
use video::{Codec, Crop, Direction, Rate, Size};

/// Rate-control algorithm.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Control {
    /// Fixed per-picture quantizers.
    #[default]
    Quantizers,
    /// Constant bitrate, fixed reaction coefficient.
    Constant,
    /// Variable bitrate.
    Variable,
    /// Constant bitrate with a cap on the intra picture ratio.
    LimitIntra(u8),
}

/// Rate model and buffer behavior.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Target {
    /// Reaction mode.
    pub control: Control,
    /// Target bits per second.
    pub bitrate: u32,
    /// Macroblock rate control.
    pub blocks: bool,
    /// Two-bit perceptual mode.
    pub perceptual: u8,
    /// Use the minimum quality mode when supported.
    pub minimum_quality: bool,
    /// Enable frame-drop control.
    pub drop: bool,
    /// Enable per-frame configuration QP when rate control is off.
    pub dynamic_qp: bool,
    /// Policy for frame skipping.
    pub skip: Skip,
}

/// Skip mode in E_ENC_OPTIONS.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Skip {
    /// Keep pictures.
    #[default]
    None,
    /// Skip according to a level limit.
    Level,
    /// Skip according to a virtual buffer size.
    Buffer(u8),
}

impl Target {
    fn check(self, features: Features) -> Result<()> {
        let fixed = self.control == Control::Quantizers;
        if !fixed && self.bitrate == 0
            || self.perceptual > 3
            || !self.blocks && self.perceptual != 0
            || ((!fixed || self.blocks) && self.dynamic_qp)
            || self.skip == Skip::Buffer(0)
        {
            return Err(Invalid::Parameters.into());
        }
        if self.minimum_quality {
            need(features, Features::MIN_QUALITY)?;
        }
        Ok(())
    }

    /// Pack E_RC_MODE.
    pub const fn mode(self) -> u32 {
        let rate = match self.control {
            Control::Quantizers | Control::Constant => 0,
            Control::Variable => 2,
            Control::LimitIntra(ratio) => 3 | ((ratio as u32) << 8),
        };
        rate | ((self.perceptual as u32) << 4) | bit(self.minimum_quality, 7)
    }

    fn config(self, features: Features) -> u32 {
        bit(self.blocks, 8)
            | bit(self.control != Control::Quantizers, 9)
            | bit(self.drop, 10)
            | bit(self.dynamic_qp, 11)
            | bit(features.contains(Features::TIME_DELTA), 20)
    }
}

/// One picture class in a quantizer table. HEVC can use signed values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Qp {
    /// Fixed or initial quantizer.
    pub value: i16,
    /// Minimum allowed by the rate controller.
    pub min: i16,
    /// Maximum allowed by the rate controller.
    pub max: i16,
}

fn qp_limits(codec: Codec) -> (i16, i16) {
    match codec {
        Codec::Vp8 => (0, 127),
        Codec::Vp9 => (1, 255),
        Codec::H263 | Codec::Mpeg4 => (1, 31),
        Codec::Hevc | Codec::Bpg => (-12, 51),
        _ => (0, 51),
    }
}

impl Qp {
    /// Default range for the codec and a mid-range quantizer.
    pub fn new(codec: Codec) -> Self {
        let (min, max) = qp_limits(codec);
        Self {
            min,
            max,
            value: i16::midpoint(min, max),
        }
    }
    fn bounds(self, codec: Codec) -> Result<u32> {
        let (min, max) = qp_limits(codec);
        if self.min < min
            || self.max > max
            || !(self.min..=self.max).contains(&self.value)
            || self.max < 0
        {
            return Err(Invalid::Parameters.into());
        }
        Ok(u32::from(self.min.to_le_bytes()[0]) | u32::from(self.max.to_le_bytes()[0]) << 8)
    }
}

/// Intra period and B-picture structure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gop {
    /// Number of frames or anchor periods, zero for no periodic I pictures.
    pub period: u32,
    /// Measure the period in units of B+1 frames.
    pub anchors: bool,
    /// B pictures per group (0–3).
    pub b: u8,
}

impl Gop {
    /// Split a 30-bit intra period across E_GOP_CONFIG and E_GOP_CONFIG2.
    pub fn words(self, hierarchical: bool) -> Result<[u32; 2]> {
        if self.b > 3 || hierarchical && self.anchors {
            return Err(Invalid::Parameters.into());
        }
        let frames = if self.anchors {
            self.period
                .checked_mul(u32::from(self.b) + 1)
                .ok_or(Invalid::Overflow)?
        } else {
            self.period
        };
        if frames >= 1 << 30 {
            return Err(Invalid::Parameters.into());
        }
        Ok([
            (frames & 0xffff) | u32::from(self.b) << 16 | bit(!hierarchical, 19),
            frames >> 16,
        ])
    }
}

/// Hardware slice-size constraints.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Slices {
    /// One slice per picture.
    #[default]
    None,
    /// Maximum macroblocks.
    Blocks(u32),
    /// Maximum rows of macroblocks.
    Rows(u16),
    /// Maximum number of bits.
    Bits(u32),
    /// Fixed size in bits.
    Fixed(u32),
}
impl Slices {
    /// Return slice mode, macroblocks and bits in SFR order.
    pub fn words(self, size: Size) -> Result<[u32; 3]> {
        let v = match self {
            Self::None => return Ok([0; 3]),
            Self::Blocks(n) => [1, n, 0],
            Self::Rows(n) => [1, u32::from(n) * u32::from(size.width).div_ceil(16), 0],
            Self::Bits(n) => [6, 0, n],
            Self::Fixed(n) => [7, 0, n],
        };
        if (v[1] | v[2]) == 0 || v[1] > size.blocks(16).map_err(Invalid::Video)? {
            return Err(Invalid::Parameters.into());
        }
        Ok(v)
    }
}

/// Temporal scalability parameters. Slots are ordered base to enhancement.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Layers {
    /// Number of active layers, up to 3 for VP8/9 and 7 for AVC/HEVC.
    pub count: u8,
    /// Enable hierarchical references up to this layer count.
    pub maximum: Option<u8>,
    /// Use hierarchical P pictures.
    pub predictive: bool,
    /// Per-layer quantizers.
    pub qp: Option<[u8; 7]>,
    /// Per-layer target bitrates.
    pub bitrate: Option<[u32; 7]>,
    /// AVC base priority. Each additional layer adds one.
    pub priority: Option<u8>,
}

impl Layers {
    /// Compose E_NUM_T_LAYER. The VP codecs always use three physical layers.
    pub fn word(self, codec: Codec) -> Result<u32> {
        let vp = matches!(codec, Codec::Vp8 | Codec::Vp9);
        let limit = if vp {
            3
        } else if matches!(codec, Codec::H264 | Codec::Hevc) {
            7
        } else {
            0
        };
        let maximum = self.maximum.unwrap_or(self.count);
        if maximum > limit
            || maximum < self.count
            || vp && (self.predictive || self.maximum.is_some())
            || self.count == 0 && self != Self::default()
            || self
                .priority
                .is_some_and(|p| codec != Codec::H264 || u16::from(p) + u16::from(self.count) > 64)
        {
            return Err(Invalid::Parameters.into());
        }
        let max = if vp { 3 } else { maximum };
        Ok(u32::from(self.count)
            | bit(self.predictive, 3)
            | u32::from(max) << 4
            | bit(self.maximum.is_some(), 7)
            | bit(self.bitrate.is_some(), 8))
    }

    pub(crate) fn priority(self) -> [u32; 2] {
        let mut result = [0; 2];
        if let Some(base) = self.priority {
            for i in 0..usize::from(self.count.min(7)) {
                result[i / 5] |= (u32::from(base) + i as u32) << (6 * (i % 5));
            }
        }
        result
    }
}

/// Motion search bounds and search centers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Motion {
    /// Two-bit search algorithm. Mode 2 allows explicit search centers.
    pub mode: u8,
    /// Horizontal and vertical search range, zero preserves the tuned value.
    pub range: [u16; 2],
    /// Horizontal then vertical offsets, each with list 0 and list 1.
    pub centers: [[i8; 2]; 2],
}

impl Motion {
    fn words(self, features: Features) -> Result<[u32; 2]> {
        if self.mode > 3
            || self.range.iter().any(|&v| v > 0x3fff)
            || self.mode != 2 && self.centers != [[0; 2]; 2]
        {
            return Err(Invalid::Parameters.into());
        }
        if self.mode != 0 {
            need(features, Features::MV_SEARCH)?;
        }
        Ok(core::array::from_fn(|i| {
            pair(
                self.range[i],
                u16::from_le_bytes(self.centers[i].map(i8::cast_unsigned)),
            )
        }))
    }
}

/// Flexible macroblock ordering for AVC.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Map {
    /// One slice group.
    #[default]
    None,
    /// Interleaved groups with run lengths in macroblocks.
    Interleaved {
        /// Number of active groups.
        groups: u8,
        /// First `groups` positive lengths, one per group.
        runs: [u32; 4],
    },
    /// Scattered groups.
    Scattered(u8),
    /// Raster or wipe scan, two groups.
    Scan {
        /// Select wipe scan.
        wipe: bool,
        /// Slice group change direction.
        reverse: bool,
        /// Number of map units per change.
        rate: u32,
    },
}
impl Map {
    fn words(self) -> Result<[u32; 8]> {
        let mut v = [0; 8];
        match self {
            Self::None => {}
            Self::Interleaved { groups, runs } if (2..=4).contains(&groups) => {
                v[1] = u32::from(groups) - 1;
                for i in 0..usize::from(groups) {
                    v[4 + i] = runs[i].checked_sub(1).ok_or(Invalid::Parameters)?;
                }
            }
            Self::Scattered(n) if (2..=4).contains(&n) => {
                v[0] = 1;
                v[1] = u32::from(n) - 1;
            }
            Self::Scan {
                wipe,
                reverse,
                rate,
            } if rate != 0 => {
                v[0] = 4 + u32::from(wipe);
                v[1] = 1;
                v[2] = u32::from(reverse);
                v[3] = rate - 1;
            }
            _ => return Err(Invalid::Parameters.into()),
        }
        Ok(v)
    }
}

/// AVC-specific options. Profile IDs use MFC numbering.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Avc {
    /// 0 baseline, 1 main, 2 high, 3 constrained baseline, 5 constrained high.
    pub profile: u8,
    /// Ten times the level, e.g. 41.
    pub level: u8,
    /// Use arithmetic entropy coding.
    pub cabac: bool,
    /// Enable 8×8 intra and inter transforms.
    pub transform: bool,
    /// Deblocking mode (0–2).
    pub filter: u8,
    /// Alpha and beta filter offsets.
    pub offsets: [i8; 2],
    /// Encode fields.
    pub interlaced: bool,
    /// Open GOP refresh period.
    pub refresh: Option<u16>,
    /// Extended sample aspect ratio, width to height.
    pub aspect: Option<Size>,
    /// Flexible macroblock ordering.
    pub groups: Map,
    /// Arbitrary slice order.
    pub order: Option<[u32; 8]>,
    /// Two-bit weighted prediction mode.
    pub weighted: u8,
    /// Number of long-term reference frames (0–5).
    pub long_term: u8,
    /// Write video usability information.
    pub vui: bool,
    /// Frame packing SEI arrangement (3–6) and frame 0 indicator.
    pub packing: Option<(u8, bool)>,
}

/// High Efficiency Video Coding options. Profile is derived from the input.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Hevc {
    /// Ten times the target level.
    pub level: u8,
    /// Use high tier.
    pub high_tier: bool,
    /// Use 4:2:2 10-bit intra profile.
    pub intra_422: bool,
    /// Maximum partition depth, two bits.
    pub depth: u8,
    /// Two-bit refresh type.
    pub refresh_type: u8,
    /// Refresh period.
    pub refresh_period: u16,
    /// Use a fixed intra period.
    pub constant_intra: bool,
    /// Enable lossless coding units.
    pub lossless: bool,
    /// Enable wavefront processing.
    pub wavefront: bool,
    /// Disable deblocking.
    pub filter_off: bool,
    /// Apply filtering across boundaries.
    pub across: bool,
    /// Beta and Tc filter offsets divided by two.
    pub offsets: [i8; 2],
    /// Two-bit store and use indices for long-term references.
    pub long_term: Option<[u8; 2]>,
    /// General P and B coding.
    pub general_pb: bool,
    /// Write temporal IDs.
    pub temporal_id: bool,
    /// Strong intra smoothing.
    pub smooth: bool,
    /// Disable intra partition splitting.
    pub no_split: bool,
    /// Disable temporal motion vector prediction.
    pub no_temporal_mv: bool,
    /// Maximum number of motion vector merge candidates.
    pub merge: u8,
    /// Omit start codes.
    pub no_start_code: bool,
    /// Weighted prediction.
    pub weighted: bool,
    /// HEVC content light level and mastering display data.
    pub hdr: Option<StaticHdr>,
}

/// Common VP8 and VP9 reference and filter controls.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Vp {
    /// VP8 version or VP9 level.
    pub version: u8,
    /// Select golden frame.
    pub golden: bool,
    /// Golden frame refresh period.
    pub refresh: u16,
    /// Disable intra 4×4 mode (VP8) or intra PU splitting (VP9).
    pub no_split: bool,
    /// Do not insert an IVF header.
    pub no_ivf: bool,
    /// VP8 partition count or VP9 maximum partition depth.
    pub partitions: u8,
    /// VP8 filter sharpness.
    pub sharpness: u8,
    /// VP8 filter level.
    pub filter: u8,
}

/// MFC encoder families.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Coding {
    /// ISO/IEC 14496-10.
    Avc(Avc),
    /// ISO/IEC 23008-2.
    Hevc(Hevc),
    /// WebM VP8.
    Vp8(Vp),
    /// WebM VP9.
    Vp9(Vp),
    /// ISO/IEC 14496-2.
    Mpeg4 {
        /// Select Advanced Simple Profile.
        advanced: bool,
        /// Target level.
        level: u8,
    },
    /// ITU-T H.263.
    H263,
    /// HEVC still picture.
    Bpg {
        /// Bytes reserved for thumbnail and EXIF extensions.
        extensions: u32,
    },
}

impl Coding {
    /// Codec selected by these parameters.
    pub const fn codec(self) -> Codec {
        match self {
            Self::Avc(_) => Codec::H264,
            Self::Hevc(_) => Codec::Hevc,
            Self::Vp8(_) => Codec::Vp8,
            Self::Vp9(_) => Codec::Vp9,
            Self::Mpeg4 { .. } => Codec::Mpeg4,
            Self::H263 => Codec::H263,
            Self::Bpg { .. } => Codec::Bpg,
        }
    }
}

/// Encoder synchronization mode. External interfaces must be set up
/// and held for the whole job by the embedding.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Feed {
    /// Memory input and output.
    #[default]
    Memory,
    /// Frame flow control with downstream transport mux.
    Hardware,
    /// Streaming from a display block through vOTF.
    Display,
    /// Streaming from a geometric distortion correction block.
    Gdc,
}

/// Sequence parameters, immutable from header to drain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Encoder {
    /// Codec-specific tools.
    pub coding: Coding,
    /// Uncropped input surface dimensions.
    pub coded: Size,
    /// Region to encode.
    pub visible: Crop,
    /// Source surface layout.
    pub format: Format,
    /// Frame rate.
    pub rate: Rate,
    /// Bitrate and quantizer controls.
    pub target: Target,
    /// I, P and B quantizer tables.
    pub qp: [Qp; 3],
    /// Intra period.
    pub gop: Gop,
    /// Scalable video coding.
    pub layers: Layers,
    /// Maximal slice lengths.
    pub slices: Slices,
    /// Motion estimation settings.
    pub motion: Motion,
    /// Color description.
    pub color: Option<Color>,
    /// Without firmware CSC, select BT.709 for RGB conversion.
    pub rgb_709: bool,
    /// Padding constants Y, Cb, Cr.
    pub padding: Option<[u8; 3]>,
    /// Cb and Cr quantizer offsets.
    pub chroma_qp: [i8; 2],
    /// Intra-refresh macroblocks.
    pub refresh: u32,
    /// Use two references for P pictures.
    pub two_references: bool,
    /// Allow sub-GOP switching.
    pub sub_gop: bool,
    /// Join sequence header to the first frame.
    pub joined: bool,
    /// Prepend parameter sets to refresh pictures.
    pub prepend: bool,
    /// Disable firmware parallelism.
    pub serial: bool,
    /// Use compressed reconstruction pictures.
    pub compressed: bool,
    /// Two-pass weighted prediction.
    pub weighted_pass: bool,
    /// Adaptive GOP structure.
    pub adaptive_gop: bool,
    /// Two-pass QP estimation.
    pub qp_pass: bool,
    /// Synchronization with connected video blocks.
    pub feed: Feed,
}

impl Encoder {
    /// One reference, constant quantizers, no B frames or timing overrides.
    pub fn new(coding: Coding, size: Size, format: Format, rate: Rate) -> Self {
        Self {
            coding,
            coded: size,
            visible: Crop::full(size),
            format,
            rate,
            target: Target::default(),
            qp: [Qp::new(coding.codec()); 3],
            gop: Gop {
                period: 30,
                anchors: false,
                b: 0,
            },
            layers: Layers::default(),
            slices: Slices::None,
            motion: Motion::default(),
            color: None,
            rgb_709: false,
            padding: None,
            chroma_qp: [0; 2],
            refresh: 0,
            two_references: false,
            sub_gop: false,
            joined: false,
            prepend: false,
            serial: false,
            compressed: false,
            weighted_pass: false,
            adaptive_gop: false,
            qp_pass: false,
            feed: Feed::Memory,
        }
    }

    /// Check the complete sequence without touching hardware.
    pub fn check(&self, features: Features) -> Result<Surface> {
        let mode = self.coding.codec();
        let p = self.format.pixel;
        if !self.visible.fits(self.coded)
            || self.visible.top >= 1 << 14
            || self.visible.left >= 1 << 14
            || (p.ten_bit() || p.is_422()) && !matches!(mode, Codec::Hevc | Codec::Vp9 | Codec::Bpg)
        {
            return Err(Invalid::Geometry.into());
        }
        if p.rgb_bytes() == 0
            && (!self.visible.left.is_multiple_of(2)
                || !p.is_422() && !self.visible.top.is_multiple_of(2))
        {
            return Err(Invalid::Geometry.into());
        }
        let surface = Surface::new(
            self.coded,
            self.format,
            Direction::Encode,
            Minimum::default(),
        )?;
        self.target.check(features)?;
        if self.refresh > self.visible.size.blocks(16).map_err(Invalid::Video)?
            || self.chroma_qp.iter().any(|c| !(-12..=12).contains(c))
            || self.gop.b != 0 && !matches!(mode, Codec::H264 | Codec::Hevc | Codec::Mpeg4)
            || (!matches!(mode, Codec::H264 | Codec::Hevc)
                && (self.sub_gop
                    || self.prepend
                    || self.chroma_qp != [0; 2]
                    || matches!(self.target.control, Control::LimitIntra(_))))
        {
            return Err(Invalid::Parameters.into());
        }
        if self.sub_gop {
            need(features, Features::SUB_GOP)?;
        }
        if self.two_references
            && (self.visible.size.pixels() >= 7680 * 4320
                || self.visible.size.pixels() >= 3840 * 2160
                    && u64::from(self.rate.frames()) > 45 * u64::from(self.rate.seconds()))
        {
            return Err(Invalid::Parameters.into());
        }
        match self.coding {
            Coding::Avc(v) => {
                v.groups.words()?;
                if !matches!(v.profile, 0 | 1 | 2 | 3 | 5)
                    || v.filter > 2
                    || v.long_term > 5
                    || v.weighted > 3
                    || v.interlaced && !self.visible.size.height.is_multiple_of(2)
                    || v.aspect.is_some_and(|s| s.pixels() == 0)
                    || v.packing.is_some_and(|(arr, _)| !(3..=6).contains(&arr))
                    || v.offsets.iter().any(|n| !(-6..=6).contains(n))
                {
                    return Err(Invalid::Parameters.into());
                }
            }
            Coding::Hevc(v) => {
                if v.depth > 3
                    || v.refresh_type > 3
                    || v.merge > 7
                    || v.intra_422 && !p.is_422()
                    || v.offsets.iter().any(|n| !(-6..=6).contains(n))
                    || v.long_term
                        .is_some_and(|slots| slots[0] > 3 || slots[1] > 3)
                {
                    return Err(Invalid::Parameters.into());
                }
                if let Some(h) = v.hdr {
                    need(features, Features::STATIC_HDR_ENC)?;
                    if !p.ten_bit() || h.min_luminance > h.max_luminance {
                        return Err(Invalid::Parameters.into());
                    }
                }
            }
            Coding::Vp8(v)
                if v.version > 3
                    || v.filter > 63
                    || v.sharpness > 7
                    || !matches!(v.partitions, 0 | 1 | 2 | 4 | 8) =>
            {
                return Err(Invalid::Parameters.into());
            }
            Coding::Vp9(v) if v.sharpness != 0 || v.filter != 0 || v.partitions > 1 => {
                return Err(Invalid::Parameters.into());
            }
            _ => {}
        }
        self.basics(features)?;
        Ok(surface)
    }

    /// MFC profile, level, tier and bit depths. Profile promotion at 8K
    /// and automatic 4:2:2 profile selection follow the encoder ABI.
    pub fn profile(&self) -> u32 {
        let p = self.format.pixel;
        let depth = if p.ten_bit() { 2 << 17 | 2 << 20 } else { 0 };
        let (profile, level, tier) = match self.coding {
            Coding::Avc(v) => {
                let promote = self.large_avc() && matches!(v.profile, 0 | 3);
                (
                    if promote { 2 } else { u32::from(v.profile) },
                    v.level,
                    false,
                )
            }
            Coding::Hevc(v) => {
                let id = if p.is_422() {
                    if v.intra_422 { 2 } else { 4 }
                } else if p.ten_bit() {
                    3
                } else {
                    0
                };
                (id, v.level, v.high_tier)
            }
            Coding::Vp8(v) => (u32::from(v.version), 0, false),
            Coding::Vp9(v) => (
                u32::from(p.is_422()) | bit(p.ten_bit(), 1),
                v.version,
                false,
            ),
            Coding::Mpeg4 { advanced, level } => (u32::from(advanced), level, false),
            Coding::H263 => (0, 0, false),
            Coding::Bpg { .. } => (u32::from(p.is_422()), 0, false),
        };
        profile | u32::from(level) << 8 | bit(tier, 16) | depth
    }
    fn large_avc(&self) -> bool {
        let s = self.visible.size;
        u32::from(s.width).div_ceil(16) * u32::from(s.height).div_ceil(16) > 36864
    }
    fn basics(&self, features: Features) -> Result<Basics> {
        let p = self.format.pixel;
        let rgb = p.rgb_bytes() != 0;
        let mut pixel = p.word(features, self.compressed)?;
        let fw = features.contains(Features::RGB_CSC);
        if rgb {
            pixel |= bit(self.color.is_some_and(|c| c.full), 8)
                | if fw { 3 << 6 } else { bit(self.rgb_709, 6) };
        } else if self.rgb_709 {
            return Err(Invalid::Parameters.into());
        }
        let codec = self.coding.codec();
        let vp9 = codec == Codec::Vp9;
        let signal = if rgb && !fw {
            1 << 31 | bit(!vp9, 24)
        } else if let Some(c) = self.color {
            need(features, Features::COLOR_ENC)?;
            c.word(vp9, rgb)?
        } else {
            0
        };
        let (skip, vbv) = match self.target.skip {
            Skip::None => (0, 0),
            Skip::Level => (1, 0),
            Skip::Buffer(n) => (2, u32::from(n)),
        };
        let options = skip
            | bit(self.joined, 2)
            | bit(self.refresh != 0, 4)
            | bit(self.feed.streamed(), 6)
            | p.options(self.compressed)
            | bit(self.serial, 18)
            | u32::from(self.motion.mode) << 22
            | bit(self.feed == Feed::Gdc, 26);
        let padding = self
            .padding
            .map_or(0, |[y, u, v]| u32::from_le_bytes([y, u, v, 0x80]));
        Ok(Basics {
            pixel,
            signal,
            vbv,
            options,
            padding,
            motion: self.motion.words(features)?,
            layers: self.layers.word(codec)?,
            gop: self.gop.words(self.layers.count != 0)?,
            slices: self.slices.words(self.visible.size)?,
            rate: frame_rate(codec, self.rate)?,
            qp: quantizers(codec, self.qp, self.qp[0].value)?,
        })
    }

    pub(crate) fn program(
        &self,
        m: &impl Mmio,
        features: Features,
        tuning: &[Tuning],
    ) -> Result<()> {
        let w = self.basics(features)?;
        let avc_map = if let Coding::Avc(v) = self.coding {
            v.groups.words()?
        } else {
            [0; 8]
        };
        for reg in [
            r::E_FRAME_INSERTION,
            r::E_ROI_BUFFER_ADDR,
            r::E_PARAM_CHANGE,
            r::E_PICTURE_TAG,
            r::E_METADATA_BUFFER_ADDR,
            r::E_METADATA_BUFFER_SIZE,
        ] {
            m.write(reg, 0);
        }
        for t in tuning {
            m.write(t.reg, t.value);
        }
        let crop = self.visible;
        let fields = matches!(
            self.coding,
            Coding::Avc(Avc {
                interlaced: true,
                ..
            })
        );
        m.write(r::E_CROPPED_FRAME_WIDTH, u32::from(crop.size.width));
        m.write(
            r::E_CROPPED_FRAME_HEIGHT,
            u32::from(crop.size.height) >> u32::from(fields),
        );
        m.write(r::E_FRAME_CROP_OFFSET, pair(crop.left, crop.top));
        write_words(m, r::E_MSLICE_MODE, &w.slices);
        m.write(r::E_IR_SIZE, self.refresh);
        m.write(r::PIXEL_FORMAT, w.pixel);
        patch(m, r::E_ENC_OPTIONS, 0x07c4_03d7, w.options);
        for i in 0..2 {
            let mask = if self.motion.range[i] == 0 { 0 } else { 0x3fff }
                | if self.motion.mode == 2 {
                    0xffff_0000
                } else {
                    0
                };
            if mask != 0 {
                patch(m, r::E_MV_HOR_RANGE.at(i, 4), mask, w.motion[i]);
            }
        }
        m.write(r::E_PADDING_CTRL, w.padding);
        patch(
            m,
            r::E_RC_CONFIG,
            0x0010_0fff,
            self.target.config(features) | w.qp[2] & 0xff,
        );
        m.write(r::E_RC_FRAME_RATE, w.rate);
        m.write(r::E_RC_BIT_RATE, self.target.bitrate);
        patch(m, r::E_RC_MODE, 0xffb3, self.target.mode());
        patch(
            m,
            r::E_HIGH_QUALITY_MODE,
            0x51,
            bit(self.weighted_pass, 0) | bit(self.adaptive_gop, 4) | bit(self.qp_pass, 6),
        );
        patch(m, r::E_VBV_BUFFER_SIZE, 0xff, w.vbv);
        m.write(r::E_VIDEO_SIGNAL_TYPE, w.signal);
        patch(m, r::E_GOP_CONFIG, 0xb_ffff, w.gop[0]);
        patch(m, r::E_GOP_CONFIG2, 0x3fff, w.gop[1]);
        m.write(r::E_PICTURE_PROFILE, self.profile());
        patch(m, r::E_RC_QP_BOUND, 0xffff, w.qp[0]);
        m.write(r::E_RC_QP_BOUND_PB, w.qp[1]);
        m.write(r::E_FIXED_PICTURE_QP, w.qp[2]);
        if matches!(
            self.coding,
            Coding::Avc(_) | Coding::Hevc(_) | Coding::Vp8(_) | Coding::Vp9(_)
        ) {
            patch(m, r::E_NUM_T_LAYER, 0x1ff, w.layers);
            let qp = self.layers.qp.unwrap_or([0; 7]).map(u32::from);
            let br = self.layers.bitrate.unwrap_or([0; 7]);
            write_words(m, r::E_HIERARCHICAL_QP_LAYER0, &qp);
            write_words(m, r::E_HIERARCHICAL_BIT_RATE_LAYER0, &br);
        }
        match self.coding {
            Coding::Avc(v) => self.avc(m, v, &avc_map),
            Coding::Hevc(v) => self.hevc(m, v),
            Coding::Vp8(v) => self.vp(m, v, false),
            Coding::Vp9(v) => self.vp(m, v, true),
            Coding::Mpeg4 { .. } => {
                m.write(r::E_MPEG4_OPTIONS, 0);
                m.write(r::E_MPEG4_HEC_PERIOD, 0);
            }
            Coding::H263 => {}
            Coding::Bpg { extensions } => m.write(r::E_BPG_EXTENSION_DATA_SIZE, extensions),
        }
        Ok(())
    }

    fn chroma(&self) -> u32 {
        let [cb, cr] = self.chroma_qp.map(|v| u32::from(v.cast_unsigned()) & 31);
        cb | cr << 5
    }
    fn avc(&self, m: &impl Mmio, v: Avc, map: &[u32; 8]) {
        let options = bit(v.cabac || self.large_avc(), 0)
            | u32::from(v.filter) << 1
            | bit(v.interlaced, 3)
            | bit(v.refresh.is_some(), 4)
            | bit(v.aspect.is_some(), 5)
            | bit(v.order.is_some(), 6)
            | bit(self.two_references, 7)
            | bit(self.layers.qp.is_some(), 8)
            | u32::from(v.weighted) << 9
            | bit(v.transform, 12)
            | bit(v.transform, 13)
            | bit(v.packing.is_some(), 25)
            | bit(self.prepend || self.feed.streamed(), 29)
            | bit(v.vui, 30);
        patch(m, r::E_H264_OPTIONS, 0x6200_77ff, options);
        patch(
            m,
            r::E_H264_OPTIONS_2,
            0x387,
            bit(v.long_term > 0, 2)
                | u32::from(v.long_term.saturating_sub(2)) << 7
                | bit(self.sub_gop, 9),
        );
        for (i, &n) in v.offsets.iter().enumerate() {
            patch(
                m,
                r::E_H264_LF_ALPHA_OFFSET.at(i, 4),
                31,
                u32::from(n.cast_unsigned()) & 31,
            );
        }
        patch(m, r::E_H264_CHROMA_QP_OFFSET, 0x3ff, self.chroma());
        m.write(r::E_ASPECT_RATIO, if v.aspect.is_some() { 255 } else { 0 });
        m.write(
            r::E_EXTENDED_SAR,
            v.aspect.map_or(0, |s| pair(s.height, s.width)),
        );
        patch(
            m,
            r::E_H264_REFRESH_PERIOD,
            0xffff,
            u32::from(v.refresh.unwrap_or(0)),
        );
        write_words(m, r::E_H264_HD_SVC_EXTENSION_0, &self.layers.priority());
        write_words(m, r::E_H264_FMO_SLICE_GRP_MAP_TYPE, map);
        write_words(m, r::E_H264_ASO_SLICE_ORDER_0, &v.order.unwrap_or([0; 8]));
        m.write(
            r::E_H264_FRAME_PACKING_SEI_INFO,
            v.packing
                .map_or(0, |(kind, first)| u32::from(kind - 3) | bit(first, 2)),
        );
    }
    fn hevc(&self, m: &impl Mmio, v: Hevc) {
        let options = u32::from(v.depth)
            | bit(self.two_references, 2)
            | u32::from(v.refresh_type) << 3
            | bit(v.constant_intra, 5)
            | bit(v.lossless, 6)
            | bit(v.wavefront, 7)
            | bit(v.filter_off, 8)
            | bit(v.across, 9)
            | bit(v.long_term.is_some(), 10)
            | bit(self.layers.qp.is_some(), 11)
            | bit(v.general_pb, 13)
            | bit(v.temporal_id, 14)
            | bit(v.smooth, 15)
            | bit(v.no_split, 16)
            | bit(v.no_temporal_mv, 17)
            | u32::from(v.merge) << 18
            | bit(v.no_start_code, 23)
            | bit(self.prepend || self.feed.streamed(), 26)
            | bit(v.weighted, 28);
        patch(m, r::E_HEVC_OPTIONS, 0x549f_efff, options);
        patch(
            m,
            r::E_HEVC_REFRESH_PERIOD,
            0xffff,
            u32::from(v.refresh_period),
        );
        let filter = if v.filter_off {
            [0; 2]
        } else {
            v.offsets.map(|v| i32::from(v).cast_unsigned())
        };
        write_words(m, r::E_HEVC_LF_BETA_OFFSET_DIV2, &filter);
        m.write(
            r::E_HEVC_NAL_CONTROL,
            v.long_term
                .map_or(0, |[a, b]| u32::from(a) | u32::from(b) << 2),
        );
        patch(m, r::E_HEVC_CHROMA_QP_OFFSET, 0x3ff, self.chroma());
        patch(m, r::E_RC_ROI_CTRL, 1, 0);
        patch(
            m,
            r::E_HEVC_OPTIONS_2,
            0x81,
            bit(self.sub_gop, 7) | bit(v.hdr.is_some(), 0),
        );
        if let Some(h) = v.hdr {
            write_words(m, r::E_CONTENT_LIGHT_LEVEL_INFO_SEI, &h.words());
        }
    }
    fn vp(&self, m: &impl Mmio, v: Vp, vp9: bool) {
        let common =
            bit(self.two_references, 0) | bit(self.layers.qp.is_some(), 11) | bit(v.no_ivf, 12);
        let golden = bit(v.golden, 0) | u32::from(v.refresh) << 1;
        if vp9 {
            patch(
                m,
                r::E_VP9_OPTION,
                0x180b,
                common | bit(v.no_split, 1) | u32::from(v.partitions) << 3,
            );
            patch(m, r::E_VP9_GOLDEN_FRAME_OPTION, 0x1_ffff, golden);
        } else {
            patch(
                m,
                r::E_VP8_OPTION,
                0x1c79,
                common | bit(v.no_split, 10) | u32::from(v.partitions & !1) << 3,
            );
            patch(m, r::E_VP8_GOLDEN_FRAME_OPTION, 0x1_ffff, golden);
            m.write(
                r::E_VP8_FILTER_OPTION,
                u32::from(v.sharpness) | u32::from(v.filter) << 8,
            );
        }
    }
}

struct Basics {
    pixel: u32,
    signal: u32,
    vbv: u32,
    options: u32,
    padding: u32,
    motion: [u32; 2],
    layers: u32,
    gop: [u32; 2],
    slices: [u32; 3],
    rate: u32,
    qp: [u32; 3],
}

/// E_RC_FRAME_RATE packs a clock resolution and a truncated period.
/// H.263 uses 255 ticks per second, all others use 10 kHz.
pub fn frame_rate(codec: Codec, rate: Rate) -> Result<u32> {
    let resolution = if codec == Codec::H263 { 255u16 } else { 10_000 };
    let delta = u64::from(resolution) * u64::from(rate.seconds()) / u64::from(rate.frames());
    if delta == 0 || delta > 0xffff {
        return Err(Invalid::Parameters.into());
    }
    Ok(pair(delta as u16, resolution))
}

pub(crate) fn quantizers(codec: Codec, q: [Qp; 3], dynamic: i16) -> Result<[u32; 3]> {
    let (min, max) = qp_limits(codec);
    if !(min..=max).contains(&dynamic) {
        return Err(Invalid::Parameters.into());
    }
    let has_b = matches!(codec, Codec::H264 | Codec::Mpeg4 | Codec::Hevc | Codec::Bpg);
    let intra = q[0].bounds(codec)?;
    let predictive = q[1].bounds(codec)?;
    let b = if has_b { q[2].bounds(codec)? } else { 0 };
    let fixed = u32::from_le_bytes([
        q[0].value.to_le_bytes()[0],
        q[1].value.to_le_bytes()[0],
        if has_b {
            q[2].value.to_le_bytes()[0]
        } else {
            0
        },
        dynamic.to_le_bytes()[0],
    ]);
    Ok([intra, predictive | b << 16, fixed])
}

pub(crate) fn patch(m: &impl Mmio, reg: Reg<u32>, mask: u32, value: u32) {
    debug_assert_eq!(mask & value, value);
    m.modify(reg, |v| (v & !mask) | value);
}
pub(crate) fn write_words(m: &impl Mmio, base: Reg<u32>, words: &[u32]) {
    for (i, &v) in words.iter().enumerate() {
        m.write(base.at(i, 4), v);
    }
}

impl Feed {
    /// Output goes to a hardware transport mux instead of a memory ticket.
    pub const fn streamed(self) -> bool {
        matches!(self, Self::Hardware | Self::Display)
    }
}
