//! Sequence controls common to MFC command and NAL interfaces.
//!
//! See mfc_core_cmd.c, mfc_core_reg_api.c and mfc_regs.h.
use crate::{Features, Format, Invalid, Result, Sequence, Surface, Unsupported, regs as r};
use hw::{Mmio, Reg};
use video::{Codec, Direction, Size};

/// One 1 KiB raw HDR10+ slot for each firmware DPB.
pub const METADATA_BYTES: u32 = 64 * 1024;

pub(crate) const fn bit(v: bool, shift: u8) -> u32 {
    (v as u32) << shift
}
pub(crate) const fn pair(low: u16, high: u16) -> u32 {
    low as u32 | ((high as u32) << 16)
}
pub(crate) fn need(features: Features, required: Features) -> Result<()> {
    if !features.contains(required) {
        return Err(Unsupported::Features(required.without(features).0).into());
    }
    Ok(())
}

/// A single validated encoder sequence default, applied before typed controls.
/// Address-bearing words, doorbells and result registers are never allowed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tuning {
    /// Controller-local register.
    pub reg: Reg<u32>,
    /// Value supplied by the integration.
    pub value: u32,
}

impl Tuning {
    /// Check the whitelist from mfc_regs.h. A sequence accepts up to 100
    /// defaults, as in mfc_core_enc_param.c.
    pub fn check(list: &[Self]) -> Result<()> {
        if list.len() > 100 {
            return Err(Invalid::Capacity.into());
        }
        for t in list {
            let offset = t.reg.offset;
            // Rate control and codec tools only. In particular, no ROI,
            // SEI, DPB, scratch, stream or plane addresses.
            let range = |a: Reg<u32>, b: Reg<u32>| (a.offset..=b.offset).contains(&offset);
            if !offset.is_multiple_of(4)
                || !(range(r::E_VBV_BUFFER_SIZE, r::E_MV_VER_RANGE)
                    || range(r::E_HIGH_QUALITY_MODE, r::E_SAO_WEIGHT1)
                    || range(r::E_BIT_COUNT_ENABLE, r::E_MIN_BIT_COUNT)
                    || range(r::E_MPEG4_OPTIONS, r::E_MPEG4_HEC_PERIOD)
                    || range(r::E_BPG_OPTIONS, r::E_BPG_CHROMA_QP_OFFSET)
                    || range(r::E_H264_OPTIONS, r::E_H264_REFRESH_PERIOD)
                    || range(r::E_MVC_FRAME_QP_VIEW1, r::E_MVC_RC_MODE_VIEW1)
                    || range(r::E_VP9_OPTION, r::E_VP9_GOLDEN_FRAME_OPTION)
                    || range(r::E_VP8_OPTION, r::E_VP8_GOLDEN_FRAME_OPTION)
                    || range(r::E_HEVC_OPTIONS, r::E_HEVC_LF_TC_OFFSET_DIV2)
                    || [
                        r::E_RC_ROI_CTRL,
                        r::E_MVC_INTER_VIEW_PREDICTION_ON,
                        r::E_HEVC_OPTIONS_2,
                        r::E_H264_CHROMA_QP_OFFSET,
                        r::E_WEIGHT_FOR_WEIGHTED_PREDICTION,
                        r::E_ENC_OPTIONS,
                    ]
                    .contains(&t.reg))
            {
                return Err(Invalid::Control(offset as u32).into());
            }
        }
        Ok(())
    }
}

/// SLC allocation for loop-filter output.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Allocation {
    /// Bypass the cache for reconstructed pictures.
    #[default]
    None,
    /// Allocate all reconstructed picture lines.
    Full,
    /// Allocate the top fraction of each picture (height divided by
    /// this nonzero value, rounded up to a 64-line boundary).
    Partial(u8),
}

/// MFC-side SLC hint fields. Enable only with a live caller-owned SLC
/// partition and the matching signal routing. See __mfc_set_slc_option.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Cache {
    /// Cache internal data streams.
    pub internal: bool,
    /// Cache reference reads.
    pub references: bool,
    /// Allocation for loop-filter writes.
    pub pictures: Allocation,
    /// Apply to luma output.
    pub luma: bool,
    /// Apply to chroma output.
    pub chroma: bool,
}
impl Cache {
    /// Compute the two banks of read and write allocation fields followed
    /// by the horizontal and vertical partial-allocation boundaries.
    pub fn words(self, size: Size) -> Result<[u32; 6]> {
        let full = if self.internal {
            [4, 6, 7, 8, 9, 13]
                .into_iter()
                .fold(0u32, |v, i| v | (1 << (2 * i)))
        } else {
            0
        };
        let (rd0, rd1) = if self.references {
            (full | 0x55, 0x5555)
        } else {
            (full, 0)
        };
        let (attr, x, y) = match self.pictures {
            Allocation::None if self.luma || self.chroma => return Err(Invalid::Parameters.into()),
            Allocation::None => (0, 0, 0),
            _ if !(self.luma || self.chroma) => return Err(Invalid::Parameters.into()),
            Allocation::Full => (1, 0, 0),
            Allocation::Partial(0) => return Err(Invalid::Parameters.into()),
            Allocation::Partial(divisor) => {
                let width = u32::from(size.width).next_multiple_of(64);
                let height = (u32::from(size.height).next_multiple_of(64) / u32::from(divisor))
                    .next_multiple_of(64);
                if width == 0 || width > 0xffff || height == 0 || height > 0xffff {
                    return Err(Invalid::Geometry.into());
                }
                (2, width << 16, height)
            }
        };
        let wr0 = full | if self.chroma { attr << 20 } else { 0 };
        let wr1 = if self.luma { attr << 6 } else { 0 };
        Ok([rd0, wr0, rd1, wr1, x, y])
    }

    pub(crate) fn program(self, m: &impl Mmio, decode: bool, size: Size) -> Result<()> {
        let (start, positions) = if decode {
            (r::D_AXI_RD_ATTR0_SLC, r::D_LF_PIXEL_POSX_SLC)
        } else {
            (r::E_AXI_RD_ATTR0_SLC, r::E_LF_PIXEL_POSX_SLC)
        };
        let words = self.words(size)?;
        for (i, &v) in words[..4].iter().enumerate() {
            m.write(start.at(i, 4), v);
        }
        for (i, &v) in words[4..].iter().enumerate() {
            m.write(positions.at(i, 4), v);
        }
        Ok(())
    }
}

/// Signal range, matrix and transfer function from VUI or VP9.
/// VP9 carries a five-bit color space in `primaries`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Color {
    /// Full range sample values.
    pub full: bool,
    /// H.273 primaries index or VP9 color space.
    pub primaries: u8,
    /// H.273 transfer characteristics.
    pub transfer: u8,
    /// H.273 matrix coefficients.
    pub matrix: u8,
}

impl Color {
    /// Pack E_VIDEO_SIGNAL_TYPE. RGB range is in PIXEL_FORMAT.
    pub fn word(self, vp9: bool, rgb: bool) -> Result<u32> {
        let range = (1 << 31) | bit(!rgb && self.full, 25);
        if vp9 {
            if self.primaries > 31 {
                return Err(Invalid::Parameters.into());
            }
            return Ok(range | u32::from(self.primaries) << 26);
        }
        let desc = if self.primaries != 0 && self.transfer != 0 && self.matrix != 3 {
            1 << 24
                | u32::from(self.primaries) << 16
                | u32::from(self.transfer) << 8
                | u32::from(self.matrix)
        } else {
            0
        };
        Ok(range | desc)
    }

    /// Unpack D_VIDEO_SIGNAL_TYPE, or D_CHROMA_FORMAT for VP9.
    pub const fn decode(word: u32, vp9: bool) -> Option<Self> {
        if vp9 {
            let space = ((word >> 4) & 15) as u8;
            if space == 0 {
                return None;
            }
            return Some(Self {
                full: word & 8 != 0,
                primaries: space,
                transfer: 0,
                matrix: 0,
            });
        }
        if word & (1 << 29) == 0 {
            return None;
        }
        let description = word & (1 << 24) != 0;
        Some(Self {
            full: word & (1 << 25) != 0,
            primaries: if description { (word >> 16) as u8 } else { 0 },
            transfer: if description { (word >> 8) as u8 } else { 0 },
            matrix: if description { word as u8 } else { 0 },
        })
    }
}

/// Static HDR supplementary information in the MFC coordinate order.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StaticHdr {
    /// Maximum content light level.
    pub max_content: u16,
    /// Maximum frame-average light level.
    pub max_average: u16,
    /// Maximum display mastering luminance.
    pub max_luminance: u32,
    /// Minimum display mastering luminance.
    pub min_luminance: u32,
    /// White point coordinates as a packed word.
    pub white: u32,
    /// Three packed primary coordinates, in stream order.
    pub primaries: [u32; 3],
}

impl StaticHdr {
    /// Light level followed by six mastering-display words.
    pub const fn words(self) -> [u32; 7] {
        [
            pair(self.max_average, self.max_content),
            self.max_luminance,
            self.min_luminance,
            self.white,
            self.primaries[0],
            self.primaries[1],
            self.primaries[2],
        ]
    }

    /// Parse the output fields of the same format.
    pub const fn from_words(w: [u32; 7]) -> Self {
        Self {
            max_content: (w[0] >> 16) as u16,
            max_average: w[0] as u16,
            max_luminance: w[1],
            min_luminance: w[2],
            white: w[3],
            primaries: [w[4], w[5], w[6]],
        }
    }
}

/// Additional decoder restrictions from the IP integration. The default
/// leaves the firmware compression decision unchanged. See
/// `mfc_core_isr.c` and `IS_HDR10` in `mfc_common.h`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SbwcLimits {
    /// Largest accepted coded dimensions, inclusive. Cropping has no effect.
    pub maximum: Option<Size>,
    /// Exclude ten-bit HDR10 sequences when firmware reports a color
    /// description. Requires the `COLOR_DEC` feature for that report.
    pub exclude_hdr10: bool,
}

impl SbwcLimits {
    /// Whether this integration permits a compressed stream that firmware
    /// already accepted. Pass the decoded VUI description, when available.
    pub fn allows(self, coded: Size, ten_bit: bool, description: Option<Color>) -> bool {
        if self
            .maximum
            .is_some_and(|m| coded.width > m.width || coded.height > m.height)
        {
            return false;
        }
        // Linux IS_HDR10 includes the SMPTE 170M transfer code in the
        // exclusion, along with SMPTE ST 2084 and HLG.
        !(self.exclude_hdr10
            && ten_bit
            && matches!(
                description,
                Some(Color {
                    primaries: 9,
                    transfer: 6 | 16 | 18,
                    matrix: 9 | 10,
                    ..
                })
            ))
    }
}

/// Optional decoder functions. Hardware always uses dynamic DPB selection.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Decoder {
    /// Externally supplied frame size for FIMV1 only. Other codecs
    /// obtain their dimensions from the bitstream header.
    pub fimv_size: Option<Size>,
    /// Override the display delay, 0–31 pictures.
    pub delay: Option<u8>,
    /// Decode only instantaneous refresh pictures.
    pub idr: bool,
    /// Return pictures in decoding order.
    pub decoding_order: bool,
    /// Disable parallel firmware execution.
    pub serial: bool,
    /// Use the reinitialization path for frame packing changes.
    pub sei: bool,
    /// Collect full HDR10+ SEI data in the metadata DMA buffer.
    pub raw_hdr: bool,
    /// Request frame checksums.
    pub crc: bool,
    /// Allow 10 to 8 bit conversion.
    pub dither: bool,
    /// Enable the MPEG-4 post-filter.
    pub loop_filter: bool,
    /// Request black bar detection.
    pub black_bar: bool,
    /// Enable the slice interface.
    pub slice: bool,
}
impl Decoder {
    /// Check codec restrictions and feature requirements.
    pub fn check(self, codec: Codec, features: Features) -> Result<()> {
        if self.fimv_size.is_some() != (codec == Codec::Fimv1)
            || self.fimv_size.is_some_and(|s| s.pixels() == 0)
        {
            return Err(Invalid::Geometry.into());
        }
        if self.delay.is_some_and(|d| d > 31) || self.loop_filter && codec != Codec::Mpeg4 {
            return Err(Invalid::Parameters.into());
        }
        if self.black_bar {
            need(features, Features::BLACK_BAR)?;
        }
        if self.raw_hdr {
            need(features, Features::FULL_HDR | Features::METADATA)?;
        }
        if codec == Codec::Av1 {
            need(features, Features::AV1)?;
        }
        crate::wire::codec_id(video::Mode::decoder(codec))?;
        Ok(())
    }

    /// Flags for sequence parsing and special parsing on a resolution change.
    pub fn options(self, codec: Codec) -> u32 {
        bit(self.delay.is_some(), 3)
            | bit(self.idr, 6)
            | bit(codec == Codec::Vc1Rcv, 7)
            | (4 << 8)
            | bit(self.serial, 12)
            | (1 << 13)
            | (1 << 15)
            | bit(self.decoding_order, 17)
    }

    /// Init-buffer fields once firmware reports the sequence.
    pub fn init(self, codec: Codec, features: Features, seq: Sequence, format: Format) -> u32 {
        let stride = if codec == Codec::Vp9 && features.contains(Features::VP9_STRIDE) {
            2
        } else {
            u32::from(seq.luma_bits == 10 && !format.pixel.words() && !format.pixel.sbwc())
        };
        bit(self.loop_filter, 1)
            | (1 << 3)
            | bit(
                matches!(
                    codec,
                    Codec::Mpeg4 | Codec::Vc1 | Codec::Vc1Rcv | Codec::Vp9
                ),
                4,
            )
            | bit(self.dither, 6)
            | stride << 7
    }

    pub(crate) fn header(
        self,
        m: &impl Mmio,
        codec: Codec,
        features: Features,
        format: Format,
    ) -> Result<()> {
        self.check(codec, features)?;
        format.check(Direction::Decode)?;
        if let Some(size) = self.fimv_size {
            m.write(r::D_SET_FRAME_WIDTH, u32::from(size.width));
            m.write(r::D_SET_FRAME_HEIGHT, u32::from(size.height));
        }
        m.write(r::PIXEL_FORMAT, format.pixel.word(features, false)?);
        let sei = bit(self.sei, 1)
            | if features.contains(Features::STATIC_HDR_DEC) {
                0x34
            } else {
                0
            }
            | bit(!self.raw_hdr && features.contains(Features::DYNAMIC_HDR), 6)
            | bit(
                codec == Codec::Av1 && features.contains(Features::FILM_GRAIN),
                7,
            );
        m.write(r::D_DISPLAY_DELAY, u32::from(self.delay.unwrap_or(0)));
        m.write(r::D_DEC_OPTIONS, self.options(codec));
        m.write(r::D_FORCE_PIXEL_VAL, 0x0802_0000);
        m.write(r::D_SEI_ENABLE, sei);
        m.write(r::METADATA_ENABLE, bit(self.raw_hdr, 3));
        m.write(r::D_CRC_CTRL, u32::from(self.crc));
        m.write(r::DBG_INFO_ENABLE, bit(self.crc && format.pixel.sbwc(), 1));
        Ok(())
    }
}

pub(crate) fn strides(m: &impl Mmio, s: Surface, direction: Direction) {
    for (i, p) in s.all().iter().enumerate() {
        if direction == Direction::Decode {
            m.write(r::D_FIRST_PLANE_DPB_STRIDE_SIZE.at(i, 4), p.stride);
            m.write(r::D_FIRST_PLANE_DPB_SIZE.at(i, 4), p.bytes);
            if i < 2 {
                m.write(r::D_FIRST_PLANE_2BIT_DPB_STRIDE_SIZE.at(i, 4), p.aux_stride);
                m.write(r::D_FIRST_PLANE_2BIT_DPB_SIZE.at(i, 4), p.aux_bytes);
            }
        } else {
            m.write(r::E_SOURCE_FIRST_STRIDE.at(i, 4), p.stride);
            if i < 2 {
                m.write(r::E_SOURCE_FIRST_2BIT_STRIDE.at(i, 4), p.aux_stride);
            }
        }
    }
}
