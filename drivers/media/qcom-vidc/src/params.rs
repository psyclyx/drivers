//! AR50 Lite stream and buffer constraints from `msm_vidc_platform.c`,
//! `msm_vidc_buffer_calculations.c` and the VIDC encoder and decoder.
//!
//! Geometry is limited to the single-pipe video profiles. Host-provided
//! layouts are checked independently of the firmware buffer reply.
use crate::{Encoder, Invalid, Result, Unsupported};
use venus::{Grid, Layout, Surface, Tile};
use vidc_hfi::{Buffer, Color, Domain, property as p};
use video::{Codec, Mode, Rate, Size};

/// Supported raw surfaces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pixel {
    /// Venus NV12, 512-byte stride alignment.
    Nv12,
    /// Venus NV12, 128-byte stride alignment for encoder input.
    Nv12Narrow,
    /// CrCb instead of CbCr.
    Nv21,
    /// Linear 10-bit semiplanar.
    P010,
    /// Compressed 8-bit semiplanar.
    Nv12Ubwc,
    /// Compressed packed 10-bit semiplanar.
    Tp10Ubwc,
    /// Compressed RGBA encoder input.
    RgbaUbwc,
}
impl Pixel {
    /// Firmware surface ID.
    pub const fn color(self) -> Color {
        match self {
            Self::Nv12 | Self::Nv12Narrow => Color::Nv12,
            Self::Nv21 => Color::Nv21,
            Self::P010 => Color::P010,
            Self::Nv12Ubwc => Color::Nv12Ubwc,
            Self::Tp10Ubwc => Color::Tp10Ubwc,
            Self::RgbaUbwc => Color::RgbaUbwc,
        }
    }
    /// Memory layout.
    pub const fn layout(self) -> Layout {
        match self {
            Self::Nv12 | Self::Nv21 => Layout::Nv12Wide,
            Self::Nv12Narrow => Layout::Nv12,
            Self::P010 => Layout::P010,
            Self::Nv12Ubwc => Layout::Ubwc(Tile::Nv12),
            Self::Tp10Ubwc => Layout::Ubwc(Tile::Tp10),
            Self::RgbaUbwc => Layout::Ubwc(Tile::Rgb32),
        }
    }
    /// Storage carries ten-bit component samples.
    pub const fn ten_bit(self) -> bool {
        matches!(self, Self::P010 | Self::Tp10Ubwc)
    }
    /// Corresponding primary reference surface for a secondary decoder output.
    pub const fn reference(self) -> Self {
        if self.ten_bit() {
            Self::Tp10Ubwc
        } else {
            Self::Nv12Ubwc
        }
    }
    /// Checked progressive or interlaced storage.
    pub fn surface(self, size: Size, interlaced: bool) -> Result<Surface> {
        Surface::calculate(
            self.layout(),
            size.width.into(),
            size.height.into(),
            interlaced,
        )
        .map_err(|_| Invalid::Geometry.into())
    }
    fn constraints(self, kind: Buffer) -> Result<Option<[u32; 10]>> {
        let (limit, y, uv) = match self {
            Self::Nv12 if kind == Buffer::Input => (16384, 512, 256),
            Self::Nv12 | Self::Nv21 => (8192, 512, 256),
            Self::Nv12Narrow => (8192, 128, 32),
            Self::P010 => (8192, 256, 256),
            _ => return Ok(None),
        };
        let g = Grid::calculate(self.layout(), 1, 1).map_err(|_| Invalid::Geometry)?;
        Ok(Some([
            kind as u32,
            2,
            g.pitch[0],
            limit,
            g.rows[0],
            y,
            g.pitch[1],
            limit,
            g.rows[1],
            uv,
        ]))
    }
}

/// HFI profile and level. Both may be zero to request automatic selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Profile {
    /// Profile bit.
    pub profile: u32,
    /// Level bit, with HEVC tier in the top nibble.
    pub level: u32,
}
/// AVC, HEVC and VP9 controls.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Decoder {
    /// Return pictures in decode order.
    pub decode_order: bool,
    /// Decode sync pictures only.
    pub thumbnail: bool,
    /// Defer sequence changes to random access points.
    pub sync_changes: bool,
    /// Packed 8-bit and 10-bit concealment colors.
    pub conceal: Option<[u32; 2]>,
    /// Optional override cap for the compressed input allocation hint. Zero uses the full AR50 estimate.
    pub input_limit: u32,
}
hw::flags! {
    /// Optional metadata requests. The caller supplies or consumes [`vidc_hfi::extra`] records.
    pub struct Metadata(u32) {
        /// Decoded timestamp.
        TIMESTAMP=0,"TIMESTAMP";
        /// Unregistered SEI or stream user data.
        USER_DATA=1,"USER_DATA";
        /// Decoded field organization.
        INTERLACE=2,"INTERLACE";
        /// VUI or VP9 color information.
        DISPLAY=3,"DISPLAY";
        /// HEVC mastering display and content light.
        HDR=4,"HDR";
        /// Frame quantization.
        FRAME_QP=5,"FRAME_QP";
        /// Encoder long-term references.
        LTR=6,"LTR";
        /// Encoder regions of interest.
        ROI=7,"ROI";
        /// HEVC encoder dynamic metadata.
        HDR10_PLUS=8,"HDR10_PLUS";
        /// Encoder input crop.
        CROP=9,"CROP";
        /// Decoder recovery point.
        RECOVERY=10,"RECOVERY";
        /// Decoded frame crop and geometry.
        OUTPUT_CROP=11,"OUTPUT_CROP";
        /// Sample aspect ratio.
        ASPECT=12,"ASPECT";
        /// Decoded frame rate.
        FRAME_RATE=13,"FRAME_RATE";
        /// Pan-scan windows.
        PAN_SCAN=14,"PAN_SCAN";
        /// Stereoscopic frame arrangement.
        STEREO=15,"STEREO";
        /// HEVC or VP9 decoder HDR histogram.
        HISTOGRAM=16,"HISTOGRAM";
        /// Decoder concealment count.
        CONCEALED=17,"CONCEALED";
        /// Decoded frame and header bit counts.
        FRAME_BITS=18,"FRAME_BITS";
        /// Decoder UBWC compression statistics.
        COMPRESSION=19,"COMPRESSION";
        /// Encoder input analysis from a caller-provided CVP producer.
        CVP=20,"CVP";
    }
}
/// One ordinary video session. Device-specific clock tables and security policy are separate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Setup {
    /// Elementary stream type.
    pub codec: Codec,
    /// Direction-specific controls.
    pub settings: Settings,
    /// Input dimensions.
    pub size: Size,
    /// Decoder destination or encoder source.
    pub pixel: Pixel,
    /// Negotiated profile and level.
    pub profile: Profile,
    /// Frames per second.
    pub rate: Rate,
    /// Higher operating rate for capacity planning.
    pub operating: Option<Rate>,
    /// Configured input count.
    pub input_count: u8,
    /// Configured destination count.
    pub output_count: u8,
    /// Real-time scheduling preference.
    pub realtime: bool,
    /// Force low-latency work mode.
    pub low_latency: bool,
    /// Additional per-frame metadata.
    pub metadata: Metadata,
    /// Minimum metadata plane bytes per input and output slot.
    pub extra_bytes: [u32; 2],
}

/// Direction and controls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Settings {
    /// Elementary stream input.
    Decode(Decoder),
    /// Raw picture input.
    Encode(Encoder),
}
impl Profile {
    /// H.264 High profile at level 4.1.
    pub const AVC_HIGH_41: Self = Self {
        profile: 4,
        level: 0x1000,
    };
    /// HEVC main tier at level 4.1.
    pub const HEVC_MAIN_41: Self = Self {
        profile: 1,
        level: 0x1000_0040,
    };
    /// HEVC main 10 profile, main tier at level 4.1.
    pub const HEVC_MAIN10_41: Self = Self {
        profile: 2,
        level: 0x1000_0040,
    };
    fn check(self, codec: Codec, ten: bool) -> Result<()> {
        let tier = self.level >> 28;
        let level = self.level & 0x0fff_ffff;
        if level != 0 && !level.is_power_of_two() {
            return Err(Invalid::Parameters.into());
        }
        let ok = match codec {
            Codec::H264 => {
                !ten && tier == 0
                    && matches!(self.profile, 0 | 1 | 2 | 4 | 0x20 | 0x40)
                    && level <= 0x4000
            }
            Codec::Hevc => {
                tier <= 2
                    && (self.profile == 0 || self.profile == if ten { 2 } else { 1 })
                    && level <= 0x80
            }
            Codec::Vp9 => {
                tier == 0
                    && (self.profile == 0 || self.profile == if ten { 4 } else { 1 })
                    && level <= 0x100
            }
            _ => false,
        };
        if !ok {
            return Err(Invalid::Parameters.into());
        }
        Ok(())
    }
}
impl Metadata {
    const INPUT: Self = Self::ROI
        .with(Self::HDR10_PLUS)
        .with(Self::CROP)
        .with(Self::CVP);
    /// Core decoder records enabled by Linux msm_vdec_set_extradata.
    /// Select individual records directly to request a smaller set.
    pub const fn decoder(codec: Codec) -> Self {
        let base = Self::OUTPUT_CROP
            .with(Self::INTERLACE)
            .with(Self::DISPLAY)
            .with(Self::CONCEALED);
        match codec {
            Codec::Hevc => base
                .with(Self::HISTOGRAM)
                .with(Self::HDR)
                .with(Self::USER_DATA),
            Codec::Vp9 => base.with(Self::HISTOGRAM),
            _ => base,
        }
    }
    /// Advanced decoder metadata, including timing and aspect records.
    pub const ADVANCED: Self = Self::USER_DATA
        .with(Self::TIMESTAMP)
        .with(Self::STEREO)
        .with(Self::FRAME_RATE)
        .with(Self::PAN_SCAN)
        .with(Self::RECOVERY)
        .with(Self::ASPECT)
        .with(Self::FRAME_QP);
    /// Input metadata enabled.
    pub const fn input(self) -> bool {
        self.intersects(Self::INPUT)
    }
    /// Output metadata enabled.
    pub const fn output(self) -> bool {
        !self.without(Self::INPUT).is_empty()
    }
    fn check(self, decode: bool, codec: Codec) -> Result<()> {
        let allowed = if decode {
            Self::decoder(codec) | Self::ADVANCED | Self::FRAME_BITS | Self::COMPRESSION
        } else {
            let common = Self::LTR | Self::FRAME_QP | Self::INPUT;
            if codec == Codec::Hevc {
                common
            } else {
                common.without(Self::HDR10_PLUS)
            }
        };
        if !allowed.contains(self) {
            return Err(Invalid::Metadata.into());
        }
        Ok(())
    }
    fn program(
        self,
        decode: bool,
        codec: Codec,
        put: &mut impl FnMut(u32, &[u32]) -> Result<()>,
    ) -> Result<()> {
        let display = if codec == Codec::Vp9 {
            p::PARAM_VDEC_VPX_COLORSPACE_EXTRADATA
        } else {
            p::PARAM_VUI_DISPLAY_INFO_EXTRADATA
        };
        let qp = if decode {
            p::PARAM_VDEC_FRAME_QP_EXTRADATA
        } else {
            p::PARAM_VENC_FRAME_QP_EXTRADATA
        };
        for (flag, key) in [
            (Self::TIMESTAMP, p::PARAM_VDEC_TIMESTAMP_EXTRADATA),
            (Self::USER_DATA, p::PARAM_VDEC_STREAM_USERDATA_EXTRADATA),
            (Self::INTERLACE, p::PARAM_VDEC_INTERLACE_VIDEO_EXTRADATA),
            (Self::DISPLAY, display),
            (Self::HDR, p::PARAM_VDEC_MASTER_DISP_COL_SEI_EXTRADATA),
            (Self::HDR, p::PARAM_VDEC_CLL_SEI_EXTRADATA),
            (Self::FRAME_QP, qp),
            (Self::HISTOGRAM, p::PARAM_VDEC_HDR10_HIST_EXTRADATA),
            (Self::CONCEALED, p::PARAM_VDEC_NUM_CONCEALED_MB),
            (Self::STEREO, p::PARAM_S3D_FRAME_PACKING_EXTRADATA),
            (Self::FRAME_RATE, p::PARAM_VDEC_FRAME_RATE_EXTRADATA),
            (Self::PAN_SCAN, p::PARAM_VDEC_PANSCAN_WNDW_EXTRADATA),
            (Self::FRAME_BITS, p::PARAM_VDEC_FRAME_BITS_INFO_EXTRADATA),
            (Self::COMPRESSION, p::PARAM_VDEC_UBWC_CR_STAT_INFO_EXTRADATA),
            (Self::CVP, p::PARAM_VENC_CVP_METADATA_EXTRADATA),
            (Self::LTR, p::PARAM_VENC_LTR_INFO),
            (Self::ROI, p::PARAM_VENC_ROI_QP_EXTRADATA),
            (Self::HDR10_PLUS, p::PARAM_VENC_HDR10PLUS_METADATA_EXTRADATA),
            (Self::RECOVERY, p::PARAM_VDEC_RECOVERY_POINT_SEI_EXTRADATA),
        ] {
            if self.contains(flag) {
                put(key, &[1, key])?;
            }
        }
        for (flag, index) in [
            (Self::CROP, p::INPUT_CROP),
            (Self::OUTPUT_CROP, vidc_hfi::extra::OUTPUT_CROP),
            (Self::ASPECT, vidc_hfi::extra::ASPECT_RATIO),
        ] {
            if self.contains(flag) {
                put(p::PARAM_INDEX_EXTRADATA, &[1, index])?;
            }
        }
        Ok(())
    }
}

impl Setup {
    /// Decoder defaults with firmware-selected profile.
    pub const fn decoder(codec: Codec, size: Size, pixel: Pixel, rate: Rate) -> Self {
        Self {
            codec,
            size,
            pixel,
            rate,
            operating: None,
            input_count: 4,
            output_count: if matches!(codec, Codec::Vp9) { 9 } else { 4 },
            profile: Profile {
                profile: 0,
                level: 0,
            },
            realtime: true,
            low_latency: false,
            settings: Settings::Decode(Decoder {
                thumbnail: false,
                decode_order: false,
                sync_changes: false,
                conceal: None,
                input_limit: 0,
            }),
            metadata: Metadata::NONE,
            extra_bytes: [0; 2],
        }
    }
    /// Encoder defaults with AVC or HEVC level 4.1 and main tier.
    pub const fn encoder(codec: Codec, size: Size, pixel: Pixel, rate: Rate, bitrate: u32) -> Self {
        let profile = if matches!(codec, Codec::Hevc) {
            if pixel.ten_bit() {
                Profile::HEVC_MAIN10_41
            } else {
                Profile::HEVC_MAIN_41
            }
        } else {
            Profile::AVC_HIGH_41
        };
        Self {
            settings: Settings::Encode(Encoder::new(bitrate)),
            profile,
            output_count: 4,
            ..Self::decoder(codec, size, pixel, rate)
        }
    }
    /// Video subsystem description.
    pub const fn mode(self) -> Mode {
        match self.settings {
            Settings::Decode(_) => Mode::decoder(self.codec),
            Settings::Encode(_) => Mode::encoder(self.codec),
        }
    }
    /// Direction on the wire.
    pub const fn domain(self) -> Domain {
        if self.mode().decoding() {
            Domain::Decoder
        } else {
            Domain::Encoder
        }
    }
    /// HFI codec identifier.
    pub const fn wire_codec(self) -> Result<vidc_hfi::Codec> {
        match self.codec {
            Codec::H264 => Ok(vidc_hfi::Codec::H264),
            Codec::Hevc => Ok(vidc_hfi::Codec::Hevc),
            Codec::Vp9 if self.mode().decoding() => Ok(vidc_hfi::Codec::Vp9),
            _ => Err(crate::Error::Unsupported(Unsupported::Codec)),
        }
    }
    /// Active client output queue. Linear decoder pictures use the
    /// second stream, leaving compressed references on the first stream.
    pub const fn output(self) -> Buffer {
        if self.secondary() {
            Buffer::Output2
        } else {
            Buffer::Output
        }
    }
    /// Whether the firmware uses a separate reference surface pool.
    pub const fn secondary(self) -> bool {
        self.mode().decoding() && matches!(self.pixel, Pixel::Nv12 | Pixel::P010)
    }
    /// Output dimensions after any encoder transform.
    pub const fn destination(self) -> Size {
        if let Settings::Encode(e) = self.settings
            && e.rotation.swaps()
        {
            return Size {
                width: self.size.height,
                height: self.size.width,
            };
        }
        self.size
    }
    /// Operating rate, falling back to nominal stream rate.
    pub fn operating_rate(self) -> Rate {
        self.operating.unwrap_or(self.rate)
    }
    /// Hardware work mode selected by `decide_work_mode_ar50_lt`.
    pub const fn work_mode(self) -> u32 {
        if self.low_latency {
            return 1;
        }
        match self.settings {
            Settings::Decode(_)
                if matches!(self.codec, Codec::H264 | Codec::Hevc)
                    && self.size.pixels() <= 1280 * 720 =>
            {
                1
            }
            Settings::Encode(e) if e.control.realtime() => 1,
            _ => 2,
        }
    }
    /// Minimum input and output counts before firmware negotiation.
    pub const fn minimum_counts(self) -> [u8; 2] {
        if let Settings::Decode(d) = self.settings
            && d.thumbnail
        {
            return [
                1,
                if matches!(self.codec, Codec::Vp9) {
                    8
                } else {
                    1
                },
            ];
        }
        [
            4,
            if matches!(self.codec, Codec::Vp9) {
                9
            } else {
                4
            },
        ]
    }
    /// Validate codec capability, rate, counts and direction-specific properties.
    pub fn check(self) -> Result<()> {
        self.wire_codec()?;
        let decode = self.mode().decoding();
        let min = if decode { 96 } else { 128 };
        let size = self.size;
        let mb = size.blocks(16).map_err(Invalid::Video)?;
        if !(min..=1920).contains(&size.width)
            || !(min..=1920).contains(&size.height)
            || !decode && (size.width | size.height) & 1 != 0
            || mb > 8160
        {
            return Err(Invalid::Geometry.into());
        }
        let active = self.operating_rate();
        if self.rate.frames() < self.rate.seconds()
            || u64::from(active.frames()) * u64::from(self.rate.seconds())
                < u64::from(self.rate.frames()) * u64::from(active.seconds())
            || u64::from(active.frames()) > 120 * u64::from(active.seconds())
            || self
                .operating_rate()
                .units(size, 16)
                .map_err(Invalid::Video)?
                > 489_600
        {
            return Err(Invalid::Rate.into());
        }
        if decode
            && !matches!(
                self.pixel,
                Pixel::Nv12 | Pixel::P010 | Pixel::Nv12Ubwc | Pixel::Tp10Ubwc
            )
            || self.pixel.ten_bit() && self.codec == Codec::H264
        {
            return Err(Unsupported::Format.into());
        }
        let [min_in, min_out] = self.minimum_counts();
        if !(min_in..=50).contains(&self.input_count)
            || !(min_out..=50).contains(&self.output_count)
        {
            return Err(Invalid::Capacity.into());
        }
        self.profile.check(self.codec, self.pixel.ten_bit())?;
        self.metadata.check(decode, self.codec)?;
        if decode && self.extra_bytes[0] != 0 {
            return Err(Invalid::Metadata.into());
        }
        if let Settings::Encode(e) = self.settings {
            e.check(self)?;
        }
        Ok(())
    }
    /// Linux AR50 Lite estimate for one input and output allocation
    /// before applying larger firmware-reported sizes.
    pub fn capacities(self) -> Result<[u32; 2]> {
        self.check()?;
        let image = self.pixel.surface(self.size, false)?.allocation;
        match self.settings {
            Settings::Decode(d) => {
                let mb = self.size.blocks(16).map_err(Invalid::Video)?;
                let mut n = 8160 * 384 * if mb < 3600 { 2 } else { 1 };
                if d.input_limit != 0 {
                    n = n.min(d.input_limit);
                }
                Ok([n.next_multiple_of(4096), image])
            }
            Settings::Encode(e) => Ok([image, e.output_bytes(self.destination())]),
        }
    }
    /// Visit all property values in programming order. A reconfiguration
    /// changes only output selection, geometry and destination counts.
    pub fn properties(
        self,
        refresh: bool,
        put: impl FnMut(u32, &[u32]) -> Result<()>,
    ) -> Result<()> {
        self.stream_properties(refresh, 0, false, put)
    }
    pub(crate) fn stream_properties(
        self,
        refresh: bool,
        dpb: u32,
        protected: bool,
        mut put: impl FnMut(u32, &[u32]) -> Result<()>,
    ) -> Result<()> {
        self.check()?;
        if dpb > 50 {
            return Err(crate::Fault::Requirements.into());
        }
        if refresh && !self.mode().decoding() {
            return Err(Invalid::State.into());
        }
        let w = u32::from(self.size.width);
        let h = u32::from(self.size.height);
        let [min_in, min_out] = self.minimum_counts().map(u32::from);
        if !refresh {
            put(p::PARAM_FRAME_SIZE, &[1, w, h])?;
            if let Settings::Encode(_) = self.settings {
                let s = self.destination();
                put(p::PARAM_FRAME_SIZE, &[2, s.width.into(), s.height.into()])?;
                put(
                    p::CONFIG_FRAME_RATE,
                    &[2, self.rate.scaled(65536).map_err(Invalid::Video)?],
                )?;
                // Linux msm_venc_set_properties sets secure mode before color.
                put(p::PARAM_SECURE_SESSION, &[protected.into()])?;
                self.color(Buffer::Input, &mut put)?;
            }
            put(
                p::PARAM_BUFFER_COUNT_ACTUAL,
                &[1, self.input_count.into(), min_in],
            )?;
            put(
                p::PARAM_PROFILE_LEVEL_CURRENT,
                &[self.profile.profile, self.profile.level],
            )?;
            put(p::CONFIG_REALTIME, &[self.realtime.into()])?;
            if let Some(rate) = self.operating {
                put(
                    p::CONFIG_OPERATING_RATE,
                    &[rate.scaled(65536).map_err(Invalid::Video)?],
                )?;
            }
            match self.settings {
                Settings::Encode(e) => e.program(self, &mut put)?,
                Settings::Decode(d) => {
                    put(
                        p::PARAM_VDEC_OUTPUT_ORDER,
                        &[if d.decode_order {
                            0x0100_0002
                        } else {
                            0x0100_0001
                        }],
                    )?;
                    put(p::PARAM_VDEC_THUMBNAIL_MODE, &[d.thumbnail.into()])?;
                    // Linux msm_vdec_set_properties sets secure mode
                    // after sync-frame mode and before extra records.
                    put(p::PARAM_SECURE_SESSION, &[protected.into()])?;
                    if let Some(colors) = d.conceal {
                        put(p::PARAM_VDEC_CONCEAL_COLOR, &colors)?;
                    }
                    if self.codec != Codec::Vp9 {
                        put(p::PARAM_VDEC_SEQCHNG_AT_SYNCFRM, &[d.sync_changes.into()])?;
                    }
                }
            }
            self.metadata
                .program(self.mode().decoding(), self.codec, &mut put)?;
            if self.metadata.contains(Metadata::CVP)
                && let Settings::Encode(e) = self.settings
            {
                let ratio = e.cvp.map_or(Ok(1 << 16), crate::Cvp::skip_ratio)?;
                put(p::CONFIG_CVP_SKIP_RATIO, &[ratio])?;
            }
            put(p::PARAM_WORK_MODE, &[self.work_mode()])?;
            if !self.mode().decoding() && self.work_mode() == 1 {
                put(p::PARAM_VENC_LOW_LATENCY_MODE, &[1])?;
            }
        }
        let out = self.output() as u32;
        if self.mode().decoding() {
            self.color(self.output(), &mut put)?;
            if self.secondary() {
                put(
                    p::PARAM_UNCOMPRESSED_FORMAT_SELECT,
                    &[2, self.pixel.reference().color() as u32],
                )?;
            }
            put(p::PARAM_VDEC_MULTI_STREAM, &[out, 1])?;
            put(
                p::PARAM_VDEC_MULTI_STREAM,
                &[if self.secondary() { 2 } else { 3 }, 0],
            )?;
            if self.secondary() {
                put(p::PARAM_FRAME_SIZE, &[3, w, h])?;
                let refs = min_out.max(dpb);
                put(p::PARAM_BUFFER_COUNT_ACTUAL, &[2, refs, refs])?;
            }
        }
        // Also with split outputs, as msm_vdec.c set_output_buffer_counts
        // has it. SM4350 refuses a smaller one for either.
        put(
            p::PARAM_BUFFER_COUNT_ACTUAL,
            &[out, self.output_count.into(), min_out.max(dpb)],
        )
    }
    fn color(self, kind: Buffer, put: &mut impl FnMut(u32, &[u32]) -> Result<()>) -> Result<()> {
        put(
            p::PARAM_UNCOMPRESSED_FORMAT_SELECT,
            &[kind as u32, self.pixel.color() as u32],
        )?;
        if let Some(body) = self.pixel.constraints(kind)? {
            put(p::PARAM_UNCOMPRESSED_PLANE_ACTUAL_CONSTRAINTS_INFO, &body)?;
        }
        Ok(())
    }
}
