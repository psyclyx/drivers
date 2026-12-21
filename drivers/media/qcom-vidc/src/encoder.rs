//! Encoder property payloads. References are `msm_venc.c` and
//! `vidc_hfi_helper.h`. Quantizers occupy consecutive bytes of one
//! dword and all-layer properties use the 0xff layer selector.
use crate::{Invalid, Result, Setup};
use vidc_hfi::property as p;
use video::{Codec, Rate, Size};

/// Bitrate control mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Control {
    /// Fixed quantizers.
    Off = 0x100_0001,
    /// Variable bitrate and variable rate.
    VariableVfr = 0x100_0002,
    /// Variable bitrate, constant frame rate.
    Variable = 0x100_0003,
    /// Constant bitrate, variable frame rate.
    ConstantVfr = 0x100_0004,
    /// Constant bitrate and frame rate.
    Constant = 0x100_0005,
    /// Maximum bitrate, constant frame rate.
    Maximum = 0x100_0006,
    /// Maximum bitrate, variable rate.
    MaximumVfr = 0x100_0007,
    /// Constant quality.
    Quality = 0x100_0008,
}
impl Control {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x100_0001 => Self::Off,
            0x100_0002 => Self::VariableVfr,
            0x100_0003 => Self::Variable,
            0x100_0004 => Self::ConstantVfr,
            0x100_0005 => Self::Constant,
            0x100_0006 => Self::Maximum,
            0x100_0007 => Self::MaximumVfr,
            0x100_0008 => Self::Quality,
            _ => return None,
        })
    }
    /// Linux AR50 single-pass low-delay mode.
    pub const fn realtime(self) -> bool {
        matches!(self, Self::Off | Self::ConstantVfr | Self::Constant)
    }
}

/// Input orientation correction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Rotation {
    /// Unrotated.
    None = 0x1,
    /// Quarter turn clockwise.
    Right = 0x2,
    /// Half turn.
    Half = 0x3,
    /// Quarter turn counterclockwise.
    Left = 0x4,
}
impl Rotation {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x1 => Self::None,
            0x2 => Self::Right,
            0x3 => Self::Half,
            0x4 => Self::Left,
            _ => return None,
        })
    }
    /// Exchange coded axes.
    pub const fn swaps(self) -> bool {
        matches!(self, Self::Right | Self::Left)
    }
}

/// NAL unit delimiting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Nal {
    /// Start codes.
    AnnexB = 0x1,
    /// One unit per destination.
    One = 0x2,
    /// One-byte length prefix.
    Length8 = 0x4,
    /// Two-byte length prefix.
    Length16 = 0x8,
    /// Four-byte length prefix.
    Length32 = 0x10,
}
impl Nal {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x1 => Self::AnnexB,
            0x2 => Self::One,
            0x4 => Self::Length8,
            0x8 => Self::Length16,
            0x10 => Self::Length32,
            _ => return None,
        })
    }
}

/// HFI quantizer set.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Quantizers {
    /// Intra.
    pub i: u8,
    /// Predicted.
    pub p: u8,
    /// Bidirectional.
    pub b: u8,
}

impl Quantizers {
    /// Pack I/P/B values, rejecting out-of-range quantizers.
    pub const fn pack(self) -> Option<u32> {
        if self.i > 51 || self.p > 51 || self.b > 51 {
            return None;
        }
        Some(self.i as u32 | ((self.p as u32) << 8) | ((self.b as u32) << 16))
    }
    const fn le(self, other: Self) -> bool {
        self.i <= other.i && self.p <= other.p && self.b <= other.b
    }
    pub(crate) fn payload(self) -> Result<[u32; 6]> {
        Ok([self.pack().ok_or(Invalid::Parameters)?, 0xff, 7, 0, 0, 0])
    }
}
/// Maximum slice size.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Slice {
    /// Macroblocks.
    Blocks(u32),
    /// Bytes.
    Bytes(u32),
}
/// In-loop filter controls.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Deblock {
    /// Enable the filter.
    pub enable: bool,
    /// Permit filtering across slice boundaries.
    pub cross_slice: bool,
    /// Signed alpha offset.
    pub alpha: i8,
    /// Signed beta offset.
    pub beta: i8,
}

/// VUI color and video signal information.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Signal {
    /// Video format.
    pub format: u8,
    /// Full sample range.
    pub full: bool,
    /// Color primaries.
    pub primaries: u8,
    /// Transfer characteristics.
    pub transfer: u8,
    /// Matrix coefficients.
    pub matrix: u8,
}

/// Capture rate and rate of externally computed vision metadata.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cvp {
    /// Source capture rate.
    pub capture: Rate,
    /// Analysis result rate.
    pub analysis: Rate,
}
impl Cvp {
    /// Firmware Q16 skip ratio. Match the two-decimal intermediate in
    /// Linux msm_comm_set_cvp_skip_ratio using full-width products.
    pub fn skip_ratio(self) -> Result<u32> {
        let n = u128::from(self.capture.frames()) * u128::from(self.analysis.seconds());
        let d = u128::from(self.analysis.frames()) * u128::from(self.capture.seconds());
        let ratio = ((n * 100 / d) << 16) / 100;
        if ratio == 0 || ratio > u128::from(u32::MAX) {
            return Err(Invalid::Rate.into());
        }
        Ok(ratio as u32)
    }
}
/// H.264 or HEVC controls. Optional groups are omitted unless selected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Encoder {
    /// Target bits per second and power estimate.
    pub bitrate: u32,
    /// Rate-control mode.
    pub control: Control,
    /// Predicted pictures per GOP.
    pub p_frames: u16,
    /// Bidirectional frames per prediction interval.
    pub b_frames: u8,
    /// Random access period in intra pictures.
    pub idr_period: u16,
    /// AVC CABAC instead of CAVLC.
    pub cabac: bool,
    /// AVC high-profile 8×8 transform.
    pub transform8: bool,
    /// Prepend headers on sync frames.
    pub repeat_headers: bool,
    /// Insert access unit delimiters.
    pub access_units: bool,
    /// Emit VUI timing.
    pub timing: bool,
    /// NAL delimiter.
    pub nal: Nal,
    /// Frame QP override.
    pub qp: Option<Quantizers>,
    /// Lower and upper QP limits.
    pub range: Option<[Quantizers; 2]>,
    /// Multi-slice control.
    pub slice: Option<Slice>,
    /// Random intra-refresh macroblocks per frame.
    pub refresh: u16,
    /// Deblocking mode and offsets.
    pub deblock: Option<Deblock>,
    /// Long-term reference count.
    pub long_term: u8,
    /// Hierarchical P enhancement layers.
    pub layers: u8,
    /// Pre-encode rotation.
    pub rotation: Rotation,
    /// Horizontal flip.
    pub mirror_x: bool,
    /// Vertical flip.
    pub mirror_y: bool,
    /// VUI signal and color description.
    pub signal: Option<Signal>,
    /// Power-saving encoder mode.
    pub low_power: bool,
    /// Quality parameter in constant-quality mode.
    pub quality: u8,
    /// Optional external CVP sampling ratio. A missing ratio means one result per picture.
    pub cvp: Option<Cvp>,
}

impl Encoder {
    /// Default 30-picture GOP, variable bitrate and Annex B framing.
    pub const fn new(bitrate: u32) -> Self {
        Self {
            bitrate,
            control: Control::Variable,
            p_frames: 29,
            b_frames: 0,
            idr_period: 1,
            cabac: true,
            transform8: false,
            repeat_headers: true,
            access_units: false,
            timing: false,
            nal: Nal::AnnexB,
            qp: None,
            range: None,
            slice: None,
            refresh: 0,
            deblock: None,
            long_term: 0,
            layers: 0,
            rotation: Rotation::None,
            mirror_x: false,
            mirror_y: false,
            signal: None,
            low_power: false,
            quality: 80,
            cvp: None,
        }
    }
    pub(crate) fn check(self, s: Setup) -> Result<()> {
        let mb = s.size.blocks(16).map_err(Invalid::Video)?;
        if !(1..=60_000_000).contains(&self.bitrate)
            || self.long_term > 4
            || self.layers > 6
            || self.idr_period == 0
            || self.b_frames > 1
            || self.b_frames != 0 && (self.layers != 0 || self.long_term != 0 || s.work_mode() == 1)
            || u32::from(self.refresh) > mb
            || self.control == Control::Quality
                && (s.codec != Codec::Hevc || !(1..=100).contains(&self.quality))
            || self.control == Control::Off && self.qp.is_none()
            || self.signal.is_some_and(|v| v.format > 7)
        {
            return Err(Invalid::Parameters.into());
        }
        if s.codec == Codec::H264
            && (matches!(s.profile.profile, 1 | 0x20) && (self.cabac || self.b_frames != 0)
                || self.transform8 && !matches!(s.profile.profile, 0 | 4 | 0x40))
            || s.codec != Codec::H264 && self.transform8
        {
            return Err(Invalid::Parameters.into());
        }
        if self.p_frames == 0
            && self.b_frames == 0
            && u64::from(s.rate.frames()) > 60 * u64::from(s.rate.seconds())
        {
            return Err(Invalid::Rate.into());
        }
        if let Some(cvp) = self.cvp {
            if !s.metadata.contains(crate::Metadata::CVP) {
                return Err(Invalid::Metadata.into());
            }
            cvp.skip_ratio()?;
        }
        if let Some(qp) = self.qp {
            qp.pack().ok_or(Invalid::Parameters)?;
        }
        if let Some([lo, hi]) = self.range
            && (!lo.le(hi)
                || hi.pack().is_none()
                || self.qp.is_some_and(|q| !lo.le(q) || !q.le(hi)))
        {
            return Err(Invalid::Parameters.into());
        }
        if let Some(d) = self.deblock
            && (!(-6..=6).contains(&d.alpha) || !(-6..=6).contains(&d.beta))
        {
            return Err(Invalid::Parameters.into());
        }
        if let Some(slice) = self.slice {
            let width = if s.codec == Codec::H264 { 192 } else { 384 };
            if s.destination().width < width || !self.control.realtime() {
                return Err(Invalid::Parameters.into());
            }
            let valid = match slice {
                Slice::Blocks(n) => n >= mb.div_ceil(10) && n <= mb,
                Slice::Bytes(n) => {
                    n != 0
                        && (self.control == Control::Off
                            || u128::from(n) * 80 * u128::from(s.rate.frames())
                                >= u128::from(self.bitrate) * u128::from(s.rate.seconds()))
                }
            };
            if !valid || u64::from(s.rate.frames()) > 60 * u64::from(s.rate.seconds()) {
                return Err(Invalid::Parameters.into());
            }
        }
        Ok(())
    }
    // msm_vidc_calculate_enc_output_frame_size, with AR50 handling.
    pub(crate) fn output_bytes(self, size: Size) -> u32 {
        let width = u32::from(size.width).next_multiple_of(32);
        let height = u32::from(size.height).next_multiple_of(32);
        let mut bytes = width * height * 3;
        if self.control != Control::Quality {
            if width * height / 256 > 690 {
                bytes /= 4;
            }
            if self.control == Control::Off {
                bytes *= 2;
            }
        }
        bytes.next_multiple_of(4096)
    }
    pub(crate) fn program(
        self,
        s: Setup,
        put: &mut impl FnMut(u32, &[u32]) -> Result<()>,
    ) -> Result<()> {
        put(p::PARAM_VENC_RATE_CONTROL, &[self.control as u32])?;
        if self.control == Control::Quality {
            put(
                p::CONFIG_HEIC_FRAME_QUALITY,
                &[self.quality.into(), 0, 0, 0],
            )?;
            put(p::CONFIG_HEIC_GRID_ENABLE, &[0])?;
        } else {
            put(p::CONFIG_VENC_TARGET_BITRATE, &[self.bitrate, 0xff])?;
        }
        put(p::CONFIG_VENC_IDR_PERIOD, &[self.idr_period.into()])?;
        put(
            p::CONFIG_VENC_INTRA_PERIOD,
            &[self.p_frames.into(), self.b_frames.into()],
        )?;
        if self.b_frames != 0 {
            put(p::PARAM_VENC_ADAPTIVE_B, &[1])?;
        }
        if let Some([lo, hi]) = self.range {
            let min = lo.pack().ok_or(Invalid::Parameters)?;
            let max = hi.pack().ok_or(Invalid::Parameters)?;
            put(
                p::PARAM_VENC_SESSION_QP_RANGE,
                &[min, 0xff, 0, 0, 0, 0, max, 0xff, 0, 0, 0, 0, 0, 0, 0, 0],
            )?;
        }
        if let Some(q) = self.qp {
            put(p::CONFIG_VENC_FRAME_QP, &q.payload()?)?;
        }
        if s.codec == Codec::H264 {
            put(
                p::PARAM_VENC_H264_ENTROPY_CONTROL,
                &[if self.cabac { 2 } else { 1 }, 3],
            )?;
            if self.transform8 {
                put(p::PARAM_VENC_H264_8X8_TRANSFORM, &[1])?;
            }
        }
        if let Some(slice) = self.slice {
            let value = match slice {
                Slice::Blocks(n) => [2, n],
                Slice::Bytes(n) => [3, n],
            };
            put(p::PARAM_VENC_MULTI_SLICE_CONTROL, &value)?;
        }
        if self.refresh > 0 {
            put(p::PARAM_VENC_INTRA_REFRESH, &[5, self.refresh.into()])?;
        }
        if let Some(d) = self.deblock {
            let mode = if !d.enable {
                1
            } else if d.cross_slice {
                3
            } else {
                2
            };
            put(
                p::PARAM_VENC_H264_DEBLOCK_CONTROL,
                &[
                    mode,
                    i32::from(d.alpha).cast_unsigned(),
                    i32::from(d.beta).cast_unsigned(),
                ],
            )?;
        }
        put(
            p::CONFIG_VENC_SYNC_FRAME_SEQUENCE_HEADER,
            &[self.repeat_headers.into()],
        )?;
        put(p::PARAM_VENC_GENERATE_AUDNAL, &[self.access_units.into()])?;
        put(p::PARAM_NAL_STREAM_FORMAT_SELECT, &[self.nal as u32])?;
        if self.long_term > 0 {
            put(p::PARAM_VENC_LTRMODE, &[1, self.long_term.into(), 1])?;
        }
        if self.layers > 0 {
            put(
                p::PARAM_VENC_HIER_P_MAX_NUM_ENH_LAYER,
                &[self.layers.into()],
            )?;
            put(p::CONFIG_VENC_HIER_P_ENH_LAYER, &[self.layers.into()])?;
        }
        if self.timing {
            put(
                p::PARAM_VENC_VUI_TIMING_INFO,
                &[
                    1,
                    u32::from(!matches!(
                        self.control,
                        Control::VariableVfr | Control::ConstantVfr | Control::MaximumVfr
                    )),
                    s.rate.scaled(1_000_000).map_err(Invalid::Video)?,
                ],
            )?;
        }
        if let Some(v) = self.signal {
            put(
                p::PARAM_VENC_VIDEO_SIGNAL_INFO,
                &[
                    1,
                    v.format.into(),
                    v.full.into(),
                    1,
                    v.primaries.into(),
                    v.transfer.into(),
                    v.matrix.into(),
                ],
            )?;
        }
        if self.rotation != Rotation::None || self.mirror_x || self.mirror_y {
            let flip = (u32::from(self.mirror_x) << 1) | (u32::from(self.mirror_y) << 2);
            put(p::PARAM_VPE_ROTATION, &[self.rotation as u32, flip.max(1)])?;
        }
        if self.low_power {
            put(p::CONFIG_VENC_PERF_MODE, &[2])?;
        }
        Ok(())
    }
}
