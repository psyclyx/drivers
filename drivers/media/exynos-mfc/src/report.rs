//! Sequence and picture reports. Both completion paths use the same
//! frame field interpretation. See mfc_core_isr.c, mfc_core_reg_api.h
//! and DecoderOutputStr / EncoderOutputStr in mfc_data_struct.h.

use crate::{
    Color, Decoder, Encoder, Fault, Features, HdrPlus, Minimum, Result, SbwcLimits, Sequence,
    StaticHdr,
    nal::{Entry, decoded as d, encoded as e},
    regs as r,
};
use hw::{Mmio, Reg};
use video::{Codec, Crop, Size};

fn read<const N: usize>(m: &impl Mmio, base: Reg<u32>) -> [u32; N] {
    core::array::from_fn(|i| m.read(base.at(i, 4)))
}
fn get<const N: usize>(w: &[u32], at: usize) -> [u32; N] {
    core::array::from_fn(|i| w[at + i])
}
fn crop(size: Size, x: u32, y: u32) -> Result<Crop> {
    size.crop(x as u16, y as u16, (x >> 16) as u16, (y >> 16) as u16)
        .map_err(|_| Fault::Sequence.into())
}
fn count(n: u32, maximum: u8) -> Result<u8> {
    if n > u32::from(maximum) {
        return Err(Fault::Sequence.into());
    }
    Ok(n as u8)
}
const fn mbaff(codec: Codec, h264: u32) -> bool {
    matches!(codec, Codec::H264 | Codec::H264Mvc) && h264 & (1 << 9) != 0
}

impl Sequence {
    /// DPB capacity including forward scheduling slack. Allocation is
    /// allowed with fewer slots down to the firmware minimum.
    pub fn recommended(self, codec: Codec) -> u8 {
        let extra = if matches!(codec, Codec::Av1)
            || matches!(codec, Codec::Vp9) && self.coded.pixels() < 4096 * 2176
        {
            7
        } else {
            5
        };
        self.pictures.saturating_add(extra).min(r::DPB_COUNT)
    }

    pub(crate) fn decoder(
        m: &impl Mmio,
        codec: Codec,
        external: Option<Size>,
        features: Features,
        limits: SbwcLimits,
    ) -> Result<(Self, bool)> {
        let coded = if let Some(size) = external {
            size
        } else {
            Size::new(
                m.read(r::D_DISPLAY_FRAME_WIDTH),
                m.read(r::D_DISPLAY_FRAME_HEIGHT),
            )
            .map_err(|_| Fault::Sequence)?
        };
        let visible = crop(
            coded,
            m.read(r::D_DISPLAY_CROP_INFO1),
            m.read(r::D_DISPLAY_CROP_INFO2),
        )?;
        let profile = m.read(r::D_DECODED_PICTURE_PROFILE);
        let wide = matches!(codec, Codec::Hevc | Codec::Bpg | Codec::Vp9 | Codec::Av1);
        let pictures = count(m.read(r::D_MIN_NUM_DPB), r::DPB_COUNT)?;
        if pictures == 0 {
            return Err(Fault::Sequence.into());
        }
        let display = m.read(r::D_DISPLAY_STATUS);
        let interlaced = display & 8 != 0 || mbaff(codec, m.read(r::D_H264_INFO));
        let mut sequence = Self {
            coded,
            visible,
            pictures,
            vectors: count(m.read(r::D_MIN_NUM_MV), r::MV_COUNT)?,
            scratch: m.read(r::D_MIN_SCRATCH_BUFFER_SIZE),
            minimum: Minimum {
                data: read(m, r::D_MIN_FIRST_PLANE_DPB_SIZE),
                auxiliary: read(m, r::D_MIN_FIRST_PLANE_2BIT_DPB_SIZE),
            },
            profile: (profile & 31) as u8,
            luma_bits: if wide {
                8 + ((profile >> 16) & 7) as u8
            } else {
                8
            },
            chroma_bits: if wide {
                8 + ((profile >> 19) & 7) as u8
            } else {
                8
            },
            chroma: (m.read(r::D_CHROMA_FORMAT) & 3) as u8,
            compressed: display & (1 << 19) != 0,
        };
        if sequence.compressed {
            let ten_bit = sequence.luma_bits > 8 || sequence.chroma_bits > 8;
            let description =
                if ten_bit && limits.exclude_hdr10 && features.contains(Features::COLOR_DEC) {
                    Color::decode(m.read(r::D_VIDEO_SIGNAL_TYPE), false)
                } else {
                    None
                };
            if !limits.allows(coded, ten_bit, description) {
                // Linux mfc_dec_calc_dpb_size ignores the obsolete
                // compressed layout's minima when sbwc_disabled is set.
                sequence.compressed = false;
                sequence.minimum = Minimum::default();
            }
        }
        Ok((sequence, interlaced))
    }

    pub(crate) fn encoder(m: &impl Mmio, enc: &Encoder) -> Result<Self> {
        let pictures = count(m.read(r::E_NUM_DPB), r::RECON_COUNT)?;
        if pictures == 0 {
            return Err(Fault::Sequence.into());
        }
        let bits = if enc.format.pixel.ten_bit() { 10 } else { 8 };
        Ok(Self {
            coded: enc.coded,
            visible: enc.visible,
            pictures,
            vectors: 0,
            scratch: m.read(r::E_MIN_SCRATCH_BUFFER_SIZE),
            minimum: Minimum {
                data: [
                    m.read(r::E_MIN_LUMA_DPB_SIZE),
                    m.read(r::E_MIN_CHROMA_DPB_SIZE),
                    0,
                ],
                auxiliary: [0; 2],
            },
            profile: (enc.profile() & 63) as u8,
            luma_bits: bits,
            chroma_bits: bits,
            chroma: if enc.format.pixel.is_422() { 2 } else { 1 },
            compressed: enc.compressed,
        })
    }
}
/// Decoder display queue transition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Display {
    /// Decode a picture for a later display.
    Decode = 0,
    /// Decode and display. The displayed picture can be an earlier one.
    Both = 1,
    /// Display without consuming the submitted access unit.
    Display = 2,
    /// All delayed pictures drained.
    Empty = 3,
}
impl Display {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::Decode,
            1 => Self::Both,
            2 => Self::Display,
            3 => Self::Empty,
            _ => return None,
        })
    }
}

/// Picture coding type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Kind {
    /// No coded picture.
    NotCoded = 0,
    /// Intra.
    I = 1,
    /// Predictive.
    P = 2,
    /// Bidirectionally predictive.
    B = 3,
    /// Skipped by rate control.
    Skipped = 4,
}
impl Kind {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::NotCoded,
            1 => Self::I,
            2 => Self::P,
            3 => Self::B,
            4 => Self::Skipped,
            _ => return None,
        })
    }
}

/// NAL engine timing counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Cycles {
    /// Hardware cycle count.
    pub hardware: u32,
    /// Firmware processing cycles.
    pub processing: u32,
}

/// Encoder output statistics, with byte counts checked by the controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Encoded {
    /// Returned input picture tag.
    pub tag: u32,
    /// Completed raw source plane addresses. Zero when the codec delays the frame.
    pub source: [u32; 3],
    /// Destination address from the submitted descriptor.
    pub stream: u32,
    /// Byte offset of the coded data.
    pub offset: u32,
    /// Number of bytes written.
    pub bytes: u32,
    /// Raw slice type, including the firmware reorder sentinel.
    pub kind: u32,
    /// NAL_DONE_INFO.
    pub info: u32,
    /// Internal reconstruction luma and chroma addresses.
    pub reference: [u32; 2],
    /// Total encoded pictures.
    pub count: u32,
    /// Number of skipped macroblocks.
    pub skipped: u32,
    /// Number of intra macroblocks.
    pub intra: u32,
    /// Number of zero motion vector macroblocks.
    pub zero_mv: u32,
    /// Queue performance counters.
    pub cycles: Option<Cycles>,
}

impl Encoded {
    /// Slice type when the firmware has a coded or explicitly skipped picture.
    pub const fn picture(self) -> Option<Kind> {
        Kind::from_raw(self.kind & 15)
    }
    /// Instantaneous decoder refresh flag.
    pub const fn idr(self) -> bool {
        self.info & (1 << 20) != 0
    }
    /// Compression error bits.
    pub const fn compression_error(self) -> u8 {
        ((self.info >> 7) & 3) as u8
    }
    /// Mean quantizer if firmware provides it.
    pub const fn qp(self, features: Features) -> Option<u8> {
        if features.contains(Features::AVERAGE_QP) {
            Some((self.info >> 12) as u8)
        } else {
            None
        }
    }
    pub(crate) fn direct(m: &impl Mmio) -> Self {
        Self {
            tag: m.read(r::E_RET_PICTURE_TAG),
            source: read(m, r::E_ENCODED_SOURCE_FIRST_ADDR),
            stream: m.read(r::E_STREAM_BUFFER_ADDR),
            offset: m.read(r::E_STREAM_BUFFER_OFFSET),
            bytes: m.read(r::E_STREAM_SIZE),
            kind: m.read(r::E_SLICE_TYPE),
            info: m.read(r::E_NAL_DONE_INFO),
            reference: read(m, r::E_RECON_LUMA_DPB_ADDR),
            count: m.read(r::E_PICTURE_COUNT),
            skipped: m.read(r::E_SUM_SKIP_MB),
            intra: m.read(r::E_SUM_INTRA_MB),
            zero_mv: m.read(r::E_SUM_ZERO_MV_MB),
            cycles: None,
        }
    }
    /// Interpret a queued response after matching its header.
    #[inline]
    pub fn queued(entry: &Entry) -> Self {
        let w = &entry.0;
        Self {
            tag: w[e::PICTURE_TAG],
            source: get(w, e::ENCODED_FRAME_ADDR),
            stream: w[e::STREAM_BUFFER_ADDR],
            offset: w[e::STREAM_BUFFER_OFFSET],
            bytes: w[e::STREAM_SIZE],
            kind: w[e::SLICE_TYPE],
            info: w[e::NAL_DONE_INFO],
            reference: get(w, e::RECON_LUMA_DPB_ADDR),
            count: w[e::ENC_CNT],
            skipped: w[e::SUM_SKIP_MB],
            intra: w[e::SUM_INTRA_MB],
            zero_mv: w[e::SUM_ZERO_MV_MB],
            cycles: Some(Cycles {
                hardware: w[e::MFC_HW_CYCLE],
                processing: w[e::MFC_PROCESSING_CYCLE],
            }),
        }
    }
}

/// Decoder display or decode result. The display status selects valid entries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Picture {
    /// Coded width.
    pub width: u32,
    /// Coded height.
    pub height: u32,
    /// Display or decode status.
    pub status: u32,
    /// Y, Cb and Cr plane addresses.
    pub addresses: [u32; 3],
    /// Raw frame type.
    pub kind: u32,
    /// Horizontal and vertical crop fields.
    pub margins: [u32; 2],
    /// Raw profile, display delay and bit-depth fields.
    pub profile: u32,
    /// Three main and two auxiliary frame CRCs when enabled.
    pub crc: [u32; 5],
    /// Recovery point SEI field.
    pub recovery: u32,
}

impl Picture {
    /// Return the visible rectangle if the dimensions and crop are valid.
    pub fn visible(self) -> Result<Crop> {
        let s = Size::new(self.width, self.height).map_err(|_| Fault::Sequence)?;
        crop(s, self.margins[0], self.margins[1])
    }
    /// Display or decode frame type.
    pub const fn picture(self) -> Option<Kind> {
        Kind::from_raw(self.kind & 7)
    }
    /// Interlaced frame.
    pub const fn interlaced(self) -> bool {
        self.status & 8 != 0
    }
    /// Frame is linear in a session that allows SBWC.
    pub const fn uncompressed(self) -> bool {
        self.status & (1 << 21) != 0
    }
    fn direct(m: &impl Mmio, display: bool, crc: bool) -> Self {
        let (base, crc_reg, aux, recovery) = if display {
            (
                r::D_DISPLAY_FRAME_WIDTH,
                r::D_DISPLAY_FIRST_PLANE_CRC,
                r::D_DISPLAY_FIRST_PLANE_2BIT_CRC,
                r::D_DISPLAY_RECOVERY_SEI_INFO,
            )
        } else {
            (
                r::D_DECODED_FRAME_WIDTH,
                r::D_DECODED_FIRST_PLANE_CRC,
                r::D_DECODED_FIRST_PLANE_2BIT_CRC,
                r::D_DECODED_RECOVERY_SEI_INFO,
            )
        };
        let mut p = Self::from_words(&read::<10>(m, base), 0);
        if crc {
            p.crc[..3].copy_from_slice(&read::<3>(m, crc_reg));
            p.crc[3..].copy_from_slice(&read::<2>(m, aux));
        }
        p.recovery = m.read(recovery);
        p
    }
    fn from_words(w: &[u32], at: usize) -> Self {
        Self {
            width: w[at],
            height: w[at + 1],
            status: w[at + 2],
            addresses: get(w, at + 3),
            kind: w[at + 6],
            margins: get(w, at + 7),
            profile: w[at + 9],
            crc: [0; 5],
            recovery: 0,
        }
    }
}

/// Decoder output with queue-independent display and reference state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Decoded {
    /// Frame returned to the consumer, if any.
    pub display: Picture,
    /// Frame just decoded, if any.
    pub decoded: Picture,
    /// Reference picture mask.
    pub used: u64,
    /// Number of compressed bytes consumed.
    pub consumed: u32,
    /// Top and bottom field tags.
    pub tags: [u32; 2],
    /// Top and bottom picture timestamps in firmware units.
    pub times: [u32; 2],
    /// Aspect ratio and extended display aspect ratio.
    pub aspect: [u32; 2],
    /// Chroma format and VP9 color space fields.
    pub chroma: u32,
    /// Video signal type.
    pub signal: u32,
    /// Availability bits for frame packing, light, mastering data, HDR10+ and grain.
    pub sei: u32,
    /// Frame-packing arrangement, SEI info and grid position.
    pub packing: [u32; 3],
    /// Content light and mastering display fields when SEI indicates availability.
    pub light: StaticHdr,
    /// Single-window HDR10+ register payload.
    pub dynamic: [u32; 30],
    /// Raw SEI DMA address and length.
    pub metadata: Option<(u32, u32)>,
    /// AVC picture information.
    pub h264: u32,
    /// HEVC picture information.
    pub hevc: u32,
    /// VP9 picture information.
    pub vp9: u32,
    /// AV1 picture information.
    pub av1: u32,
    /// Raw AV1 grain synthesis parameters, direct commands only.
    pub grain: Option<[u32; 44]>,
    /// Detected active area origin and size, direct commands only.
    pub bars: Option<[u32; 2]>,
    /// Queue performance counters.
    pub cycles: Option<Cycles>,
}

impl Decoded {
    /// Display and decode scheduling decision.
    pub fn transition(&self) -> Result<Display> {
        Display::from_raw(self.display.status & 7)
            .ok_or_else(|| Fault::Reply(self.display.status).into())
    }
    /// Resolution change requiring drain and a new sequence.
    pub const fn resolution_change(&self) -> bool {
        self.display.status & 0x30 != 0
    }
    /// DPB or scratch change within the same sequence.
    pub const fn layout_change(&self) -> bool {
        self.display.status & 0x600 != 0
    }
    /// Last displayed picture.
    pub const fn last(&self) -> bool {
        self.display.status & (1 << 11) != 0
    }
    /// Updated crop information.
    pub const fn crop_changed(&self) -> bool {
        self.display.status & (1 << 23) != 0
    }
    /// HEVC picture output flag.
    pub const fn output(&self) -> bool {
        self.hevc & (1 << 11) != 0
    }
    /// Macroblock-adaptive frame/field coding in an AVC sequence.
    pub const fn mbaff(&self, codec: Codec) -> bool {
        mbaff(codec, self.h264)
    }
    /// AVC temporal layer identifier.
    pub const fn temporal_id(&self) -> u8 {
        ((self.h264 >> 6) & 7) as u8
    }
    /// Decode the color description, when available.
    pub const fn color(&self, codec: Codec) -> Option<Color> {
        if matches!(codec, Codec::Vp9) {
            Color::decode(self.chroma, true)
        } else {
            Color::decode(self.signal, false)
        }
    }
    /// Checked black-bar detection rectangle, if reported for this picture.
    pub fn content(&self) -> Result<Option<Crop>> {
        let Some([origin, extent]) = self.bars else {
            return Ok(None);
        };
        let pic =
            Size::new(self.display.width, self.display.height).map_err(|_| Fault::Metadata)?;
        let region = Crop {
            left: origin as u16,
            top: (origin >> 16) as u16,
            size: Size::new(extent & 0xffff, extent >> 16).map_err(|_| Fault::Metadata)?,
        };
        if !region.fits(pic) {
            return Err(Fault::Metadata.into());
        }
        Ok(Some(region))
    }

    /// Interpret direct AV1 grain synthesis fields when firmware populated them.
    pub fn film_grain(&self) -> Result<Option<crate::FilmGrain>> {
        self.grain
            .as_ref()
            .map(crate::FilmGrain::decode)
            .transpose()
    }

    /// Decode the single-window ST 2094-40 data if firmware provided it.
    pub fn hdr(&self) -> Result<Option<HdrPlus>> {
        if self.sei & 8 == 0 {
            return Ok(None);
        }
        HdrPlus::decode(&self.dynamic).map(Some)
    }

    pub(crate) fn direct(m: &impl Mmio, codec: Codec, cfg: Decoder, features: Features) -> Self {
        let display = Picture::direct(m, true, cfg.crc);
        let decoded = Picture::direct(m, false, cfg.crc);
        let mut sei = m.read(r::D_SEI_AVAIL);
        if !features.contains(Features::STATIC_HDR_DEC) {
            sei &= !6;
        }
        if !features.contains(Features::DYNAMIC_HDR) || cfg.raw_hdr {
            sei &= !8;
        }
        if !features.contains(Features::FILM_GRAIN) || codec != Codec::Av1 {
            sei &= !16;
        }
        let metadata = (cfg.raw_hdr && m.read(r::METADATA_STATUS) & 8 != 0).then(|| {
            (
                m.read(r::D_METADATA_ADDR_SEI_NAL),
                m.read(r::D_METADATA_SIZE_SEI_NAL),
            )
        });
        let mut light = [0; 7];
        if sei & 2 != 0 {
            light[0] = m.read(r::D_CONTENT_LIGHT_LEVEL_INFO_SEI);
        }
        if sei & 4 != 0 {
            light[1..3].copy_from_slice(&read::<2>(m, r::D_MASTERING_DISPLAY_COLOUR_VOLUME_SEI_0));
            light[3..].copy_from_slice(&read::<4>(m, r::D_MASTERING_DISPLAY_COLOUR_VOLUME_SEI_2));
        }
        Self {
            display,
            decoded,
            used: u64::from(m.read(r::D_USED_DPB_FLAG_LOWER))
                | u64::from(m.read(r::D_USED_DPB_FLAG_UPPER)) << 32,
            consumed: m.read(r::D_DECODED_NAL_SIZE),
            tags: read(m, r::D_RET_PICTURE_TAG_TOP),
            times: read(m, r::D_RET_PICTURE_TIME_TOP),
            aspect: read(m, r::D_DISPLAY_ASPECT_RATIO),
            chroma: m.read(r::D_CHROMA_FORMAT),
            signal: if features.contains(Features::COLOR_DEC) {
                m.read(r::D_VIDEO_SIGNAL_TYPE)
            } else {
                0
            },
            sei,
            packing: if sei & 1 != 0 {
                read(m, r::D_FRAME_PACK_ARRGMENT_ID)
            } else {
                [0; 3]
            },
            light: StaticHdr::from_words(light),
            dynamic: if sei & 8 != 0 {
                read(m, r::D_ST_2094_40_SEI_0)
            } else {
                [0; 30]
            },
            metadata,
            h264: m.read(r::D_H264_INFO),
            hevc: m.read(r::D_HEVC_INFO),
            vp9: m.read(r::D_VP9_INFO),
            av1: if codec == Codec::Av1 {
                m.read(r::D_AV1_INFO)
            } else {
                0
            },
            grain: (sei & 16 != 0).then(|| read(m, r::D_FILM_GRAIN_0)),
            bars: (cfg.black_bar && (display.status >> 13) & 3 == 1)
                .then(|| read(m, r::D_BLACK_BAR_START_POS)),
            cycles: None,
        }
    }

    /// Interpret a queue record after matching its header.
    #[inline]
    pub fn queued(entry: &Entry) -> Self {
        let w = &entry.0;
        let mut display = Picture::from_words(w, d::DISPLAY_FRAME_WIDTH);
        display.crc = get(w, d::DISPLAY_FIRST_CRC);
        display.recovery = w[d::DISPLAY_RECOVERY_SEI_INFO];
        let mut decoded = Picture::from_words(w, d::DECODED_FRAME_WIDTH);
        decoded.crc = get(w, d::DECODED_FIRST_CRC);
        decoded.recovery = w[d::DECODED_RECOVERY_SEI_INFO];
        Self {
            display,
            decoded,
            used: u64::from(w[d::USED_DPB_FLAG_LOWER]) | u64::from(w[d::USED_DPB_FLAG_UPPER]) << 32,
            consumed: w[d::DECODED_NAL_SIZE],
            tags: [w[d::PICTURE_TAG_TOP], w[d::PICTURE_TAG_BOT]],
            times: [w[d::PICTURE_TIME_TOP], w[d::PICTURE_TIME_BOT]],
            aspect: get(w, d::DISPLAY_ASPECT_RATIO),
            chroma: w[d::CHROMA_FORMAT],
            signal: w[d::VIDEO_SIGNAL_TYPE],
            sei: w[d::SEI_AVAIL],
            packing: get(w, d::FRAME_PACK_ARRANGEMENT_ID),
            light: StaticHdr::from_words(get(w, d::CONTENT_LIGHT_LEVEL_INFO_SEI)),
            dynamic: get(w, d::ST_2094_40_SEI),
            metadata: (w[d::METADATA_STATUS] & 8 != 0)
                .then_some((w[d::METADATA_ADDR_SEI_MB], w[d::METADATA_SIZE_SEI_MB])),
            h264: w[d::H264_INFO],
            hevc: w[d::HEVC_INFO],
            vp9: w[d::VP9_INFO],
            av1: 0,
            grain: None,
            bars: None,
            cycles: Some(Cycles {
                hardware: w[d::MFC_HW_CYCLE],
                processing: w[d::MFC_PROCESSING_CYCLE],
            }),
        }
    }
}
