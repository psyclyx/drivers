//! Per-stream workload, coding tools and decoder feedback.
//! Linux `mfc_core_qos.c::__mfc_qos_get_weighted_mb` applies integer
//! percentage divisors in a defined order. Weights and memory profiles
//! belong to the platform and are never inferred from an IP version.

use super::{Measurement, history::milli};
use crate::{
    Changes, Coding, Decoded, Encoder, Instance, Invalid, Kind, Pixel, Result, Sequence, Setup,
    encoder::Control,
};
use video::{Codec, Memory, Mode, Rate, Size};

hw::flags! {
    /// Coding tools used by the firmware's throughput model.
    pub struct Tools(u16){
        /// Encoder B pictures, including hierarchical B coding.
        B_FRAMES=0,"b_frames";
        /// Encoder has at least two references per P picture.
        TWO_REFS=1,"two_refs";
        /// HEVC generalized P/B mode.
        GPB=2,"gpb";
        /// Decoder saw at least four tiles.
        TILES=3,"tiles";
        /// MBAFF pictures on an AVC stream.
        MBAFF=4,"mbaff";
        /// Decoder saw a B picture with a 64-sample coding unit.
        SUPER64=5,"super64";
        /// Reconstructed pictures use SBWC.
        COMPRESSED_REFS=6,"compressed_refs";
        /// Bitstream or raw source contains ten-bit samples.
        TEN_BIT=7,"ten_bit";
        /// Source chroma has full vertical resolution.
        YUV422=8,"422";
    }
}

/// Percentage divisors. Values below 100 increase effective load.
/// Distinct factors are applied sequentially with truncation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Weights {
    /// AVC, HEVC and BPG.
    pub h26x: u32,
    /// VP8, VP9 and AV1.
    pub vpx: u32,
    /// Legacy codec families.
    pub other: u32,
    /// Planar picture with separate chroma planes.
    pub planar: u32,
    /// Ten-bit components.
    pub ten_bit: u32,
    /// 4:2:2 subsampling.
    pub yuv422: u32,
    /// Encoder B pictures.
    pub b_frames: u32,
    /// Multiple references per P picture.
    pub references: u32,
    /// HEVC generalized P/B.
    pub gpb: u32,
    /// Multi-tile decoder streams.
    pub tiles: u32,
    /// Split samples on HEVC large-unit B pictures.
    pub super64: u32,
    /// AVC MBAFF decoder streams.
    pub mbaff: u32,
}
impl Weights {
    /// Raw macroblock counts with no calibration.
    pub const UNIT: Self = Self {
        h26x: 100,
        vpx: 100,
        other: 100,
        planar: 100,
        ten_bit: 100,
        yuv422: 100,
        b_frames: 100,
        references: 100,
        gpb: 100,
        tiles: 100,
        super64: 100,
        mbaff: 100,
    };
    pub(super) fn valid(self) -> bool {
        ![
            self.h26x,
            self.vpx,
            self.other,
            self.planar,
            self.ten_bit,
            self.yuv422,
            self.b_frames,
            self.references,
            self.gpb,
            self.tiles,
            self.super64,
            self.mbaff,
        ]
        .contains(&0)
    }
    /// Calibrated blocks per second for one workload. Supply the raw
    /// block rate before the common firmware overhead correction.
    pub fn weighted(self, stream: Workload, raw: u64) -> Result<u64> {
        let mut factor = 1000u64;
        let mut apply = |v: u32| {
            if v == 0 {
                return Err(Invalid::Qos);
            }
            factor = factor * 100 / u64::from(v);
            Ok(())
        };
        let flags = stream.tools;
        let codec = stream.mode.codec;
        let decode = stream.mode.decoding();
        let planar = decode && stream.pixel.planes() == 3;
        let hevc = matches!(codec, Codec::Hevc | Codec::Bpg);
        match codec {
            Codec::H264 | Codec::H264Mvc | Codec::Hevc | Codec::Bpg => apply(self.h26x)?,
            Codec::Vp8 | Codec::Vp9 | Codec::Av1 => apply(self.vpx)?,
            _ => apply(self.other)?,
        }
        if planar
            && matches!(
                codec,
                Codec::H264
                    | Codec::H264Mvc
                    | Codec::Hevc
                    | Codec::Bpg
                    | Codec::Vp8
                    | Codec::Vp9
                    | Codec::Av1
            )
        {
            apply(self.planar)?;
        } else if hevc || matches!(codec, Codec::Vp9 | Codec::Av1) {
            if flags.contains(Tools::YUV422) {
                apply(self.yuv422)?;
            } else if flags.contains(Tools::TEN_BIT) {
                let split =
                    hevc && decode && stream.pixel.split() && flags.contains(Tools::SUPER64);
                apply(if split { self.super64 } else { self.ten_bit })?;
            }
        }
        if decode {
            if flags.contains(Tools::TILES) {
                apply(self.tiles)?;
            }
            if flags.contains(Tools::MBAFF) {
                apply(self.mbaff)?;
            }
        } else if flags.contains(Tools::B_FRAMES) {
            apply(self.b_frames)?;
        } else if flags.contains(Tools::TWO_REFS)
            && matches!(codec, Codec::H264 | Codec::Hevc | Codec::Vp8 | Codec::Vp9)
        {
            apply(self.references)?;
        } else if flags.contains(Tools::GPB) && codec == Codec::Hevc {
            apply(self.gpb)?;
        }
        if factor == 0 {
            return Err(Invalid::Qos.into());
        }
        u64::try_from(u128::from(raw) * u128::from(factor) / 1000)
            .map_err(|_| Invalid::Overflow.into())
    }
}

/// Active stream at one instant, including any dynamic controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Workload {
    /// Direction and bitstream family.
    pub mode: Mode,
    /// Visible picture, excluding alignment and padding.
    pub size: Size,
    /// Raw port layout.
    pub pixel: Pixel,
    /// Current coding and memory characteristics.
    pub tools: Tools,
    /// Effective rate in thousandths of a frame per second.
    pub milli_fps: u64,
    /// Target or measured coded Kibit/s.
    pub kibps: u64,
    /// Apply the measured packet scaling for low-throughput codecs.
    pub measured: bool,
}

impl Workload {
    /// Build a provisional decoder vote before header parsing.
    pub fn decoder(codec: Codec, visible: Size, pixel: Pixel, nominal: Rate) -> Result<Self> {
        let mut tools = Tools::NONE;
        if pixel.ten_bit() {
            tools = tools.with(Tools::TEN_BIT);
        }
        if pixel.is_422() {
            tools = tools.with(Tools::YUV422);
        }
        Ok(Self {
            mode: Mode::decoder(codec),
            size: visible,
            pixel,
            tools,
            milli_fps: u64::from(milli(nominal)?),
            kibps: 0,
            measured: false,
        })
    }
    /// Encoder settings from the submitted configuration. Hierarchical
    /// B coding follows `mfc_core_enc_param.c:mfc_core_get_enc_bframe`.
    pub fn encoder(e: &Encoder) -> Result<Self> {
        let codec = e.coding.codec();
        let mut load = Self::decoder(codec, e.visible.size, e.format.pixel, e.rate)?;
        load.mode = Mode::encoder(codec);
        load.kibps = u64::from(e.target.bitrate / 1024);
        load.set_bframes(e, e.layers.count);
        if e.two_references {
            load.tools = load.tools.with(Tools::TWO_REFS);
        }
        if matches!(e.coding,Coding::Hevc(v) if v.general_pb) {
            load.tools = load.tools.with(Tools::GPB);
        }
        if e.compressed {
            load.tools = load.tools.with(Tools::COMPRESSED_REFS);
        }
        Ok(load)
    }
    fn set_bframes(&mut self, e: &Encoder, layers: u8) {
        self.tools = self.tools.without(Tools::B_FRAMES);
        if e.gop.b != 0
            || matches!(e.coding.codec(), Codec::H264 | Codec::Hevc)
                && layers >= 2
                && !e.layers.predictive
        {
            self.tools = self.tools.with(Tools::B_FRAMES);
        }
    }
    /// Model persistent effects of a picture's encoder controls using
    /// the original encoder settings. Plan against a copy before
    /// submission and keep it only if the command was accepted. This
    /// checks rate and layer inputs used for QoS. The command path
    /// remains responsible for validating the complete control set.
    pub fn changed(mut self, e: &Encoder, changes: &Changes) -> Result<Self> {
        if self.mode != Mode::encoder(e.coding.codec())
            || self.size != e.visible.size
            || self.pixel != e.format.pixel
        {
            return Err(Invalid::Operation.into());
        }
        if let Some(rate) = changes.rate {
            self.milli_fps = u64::from(milli(rate)?);
        }
        if let Some(bitrate) = changes.bitrate {
            if bitrate == 0 || e.target.control == Control::Quantizers {
                return Err(Invalid::Parameters.into());
            }
            self.kibps = u64::from(bitrate / 1024);
            self.measured = false;
        }
        if let Some((count, _)) = changes.layers {
            if count == 0 || count > e.layers.maximum.unwrap_or(e.layers.count) {
                return Err(Invalid::Parameters.into());
            }
            self.set_bframes(e, count);
        }
        Ok(self)
    }
    /// Incorporate the parsed decoder sequence after a start or a
    /// resolution change. Picture-history flags are reset.
    pub fn sequence(&mut self, seq: Sequence, pixel: Pixel) -> Result<()> {
        if !self.mode.decoding() {
            return Err(Invalid::Operation.into());
        }
        if !seq.visible.fits(seq.coded) {
            return Err(Invalid::Geometry.into());
        }
        self.size = seq.visible.size;
        self.pixel = pixel;
        self.tools = Tools::NONE;
        if seq.luma_bits > 8 || seq.chroma_bits > 8 {
            self.tools = self.tools.with(Tools::TEN_BIT);
        }
        if seq.chroma == 2 {
            self.tools = self.tools.with(Tools::YUV422);
        }
        Ok(())
    }
    /// Learn picture complexity from one completed decoder report.
    /// Linux `mfc_core_isr.c` reads the decoded status. The NAL queue
    /// path in `mfc_core_nal_q.c` uses display status for the tile count.
    pub fn observe(&mut self, frame: &Decoded) -> Result<()> {
        if !self.mode.decoding() {
            return Err(Invalid::Operation.into());
        }
        let status = if frame.cycles.is_some() {
            frame.display.status
        } else {
            frame.decoded.status
        };
        if (status >> 15) & 15 >= 4 {
            self.tools = self.tools.with(Tools::TILES);
        }
        if self.tools.contains(Tools::TEN_BIT)
            && frame.hevc & 3 >= 2
            && frame.decoded.picture() == Some(Kind::B)
        {
            self.tools = self.tools.with(Tools::SUPER64);
        }
        if frame.mbaff(self.mode.codec) {
            self.tools = self.tools.with(Tools::MBAFF);
        }
        Ok(())
    }
    /// Replace configured rates with measured packet and PTS history.
    pub fn update(&mut self, rates: Measurement) {
        self.milli_fps = rates.milli_fps;
        self.kibps = rates.kibps;
        self.measured = true;
    }
    /// Actual macroblocks per second, prior to weighting. The vendor
    /// calculates whole fps before multiplication.
    pub fn blocks(self) -> Result<u64> {
        let blocks = self.size.blocks(16).map_err(Invalid::Video)?;
        if blocks == 0 {
            return Err(Invalid::Geometry.into());
        }
        u64::from(blocks)
            .checked_mul(self.milli_fps / 1000)
            .ok_or(Invalid::Overflow.into())
    }
    pub(super) const fn high_performance(self) -> bool {
        matches!(self.mode.codec, Codec::H264 | Codec::H264Mvc | Codec::Hevc)
    }
}

impl<D: Memory, const N: usize> Instance<D, N> {
    /// Initialize an independent workload. For decode the header must
    /// be parsed. For encode the configured frame rate is used.
    pub fn workload(&self, decoder_rate: Rate) -> Result<Workload> {
        match self.setup() {
            Setup::Encode(e) => Workload::encoder(e),
            Setup::Decode { codec, format, .. } => {
                let seq = self.sequence().ok_or(Invalid::State)?;
                let mut load =
                    Workload::decoder(*codec, seq.visible.size, format.pixel, decoder_rate)?;
                load.sequence(seq, format.pixel)?;
                if let Some(frame) = self.decoded() {
                    load.observe(frame)?;
                }
                Ok(load)
            }
        }
    }
}
