//! Firmware network abstraction layer (NAL) queue wire format.
//!
//! mfc_data_struct.h and mfc_core_nal_q.c. Offsets are 32-bit words,
//! counting from the marker. The unused film-grain extension does not
//! fit the 512-byte NAL entry. AV1 sessions use the direct interface.
use crate::{Invalid, Result};
use hw::bytes::ByteSource;

/// Physical slots in each firmware ring.
pub const SLOTS: u32 = 128;
/// Size of one NAL record in bytes.
pub const ENTRY: usize = 512;
/// Mapping length including the firmware overfetch guard.
pub const BUFFER: usize = (SLOTS as usize + 1) * ENTRY;
/// Number of bytes advertised in each ring size register.
pub const SIZE: u32 = SLOTS * ENTRY as u32;
/// Decoder start code.
pub const DECODER: u32 = 0xaaaa_aaaa;
/// Encoder start code.
pub const ENCODER: u32 = 0xbbbb_bbbb;
/// Start code, both directions.
pub const START_CODE: usize = 0;
/// Cumulative input count before publication.
pub const COMMAND_ID: usize = 1;
/// Opaque firmware session identifier.
pub const INSTANCE_ID: usize = 2;
/// Client tag in the request.
pub const PICTURE_TAG: usize = 3;
/// Error and warning fields in the response.
pub const ERROR_CODE: usize = 3;

/// One little-endian record expressed in host words.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Entry(pub [u32; ENTRY / 4]);
impl Entry {
    /// Build a zero-padded header for either direction.
    pub fn new(decode: bool, command: u32, instance: u32) -> Self {
        let mut w = [0; ENTRY / 4];
        w[START_CODE] = if decode { DECODER } else { ENCODER };
        w[COMMAND_ID] = command;
        w[INSTANCE_ID] = instance;
        Self(w)
    }
    /// Decode one record, checking the entire byte interval first.
    #[inline]
    pub fn read(src: &(impl ByteSource + ?Sized), offset: usize) -> Result<Self> {
        if offset > src.len() || src.len() - offset < ENTRY {
            return Err(Invalid::Ring.into());
        }
        Ok(Self(core::array::from_fn(|i| src.u32_at(offset + i * 4))))
    }
    /// Serialize one record in firmware byte order.
    #[inline]
    pub fn bytes(&self) -> [u8; ENTRY] {
        let mut b = [0; ENTRY];
        for (slot, &word) in b.as_chunks_mut::<4>().0.iter_mut().zip(&self.0) {
            slot.copy_from_slice(&word.to_le_bytes());
        }
        b
    }
    /// Check marker, cumulative command count and hardware instance.
    #[inline]
    pub const fn matches(&self, decode: bool, command: u32, instance: u32) -> bool {
        self.0[START_CODE] == if decode { DECODER } else { ENCODER }
            && self.0[COMMAND_ID] == command
            && self.0[INSTANCE_ID] == instance
    }
}

/// Decoder input word offsets.
pub mod decode {
    /// Words used for this record.
    pub const WORDS: usize = 28;
    /// CPB buffer address.
    pub const CPB_BUFFER_ADDR: usize = 4;
    /// CPB buffer size.
    pub const CPB_BUFFER_SIZE: usize = 5;
    /// CPB buffer offset.
    pub const CPB_BUFFER_OFFSET: usize = 6;
    /// Stream data size.
    pub const STREAM_DATA_SIZE: usize = 7;
    /// Available DPB flag upper.
    pub const AVAILABLE_DPB_FLAG_UPPER: usize = 8;
    /// Available DPB flag lower.
    pub const AVAILABLE_DPB_FLAG_LOWER: usize = 9;
    /// Dynamic DPB flag upper.
    pub const DYNAMIC_DPB_FLAG_UPPER: usize = 10;
    /// Dynamic DPB flag lower.
    pub const DYNAMIC_DPB_FLAG_LOWER: usize = 11;
    /// Frame address (3 words).
    pub const FRAME_ADDR: usize = 12;
    /// Frame size (3 words).
    pub const FRAME_SIZE: usize = 15;
    /// NAL start options.
    pub const NAL_START_OPTIONS: usize = 18;
    /// Frame stride size (3 words).
    pub const FRAME_STRIDE_SIZE: usize = 19;
    /// Frame 2-bit size (2 words).
    pub const FRAME_2BIT_SIZE: usize = 22;
    /// Frame 2-bit stride size (2 words).
    pub const FRAME_2BIT_STRIDE_SIZE: usize = 24;
    /// Scratch buffer address.
    pub const SCRATCH_BUF_ADDR: usize = 26;
    /// Scratch buffer size.
    pub const SCRATCH_BUF_SIZE: usize = 27;
}

/// Encoder input word offsets.
pub mod encode {
    /// Words used for this record.
    pub const WORDS: usize = 89;
    /// Frame address (3 words).
    pub const FRAME_ADDR: usize = 4;
    /// Stream buffer address.
    pub const STREAM_BUFFER_ADDR: usize = 7;
    /// Stream buffer size.
    pub const STREAM_BUFFER_SIZE: usize = 8;
    /// Stream buffer offset.
    pub const STREAM_BUFFER_OFFSET: usize = 9;
    /// RC ROI ctrl.
    pub const RC_ROI_CTRL: usize = 10;
    /// ROI buffer address.
    pub const ROI_BUFFER_ADDR: usize = 11;
    /// Param change.
    pub const PARAM_CHANGE: usize = 12;
    /// Ir size.
    pub const IR_SIZE: usize = 13;
    /// GOP config.
    pub const GOP_CONFIG: usize = 14;
    /// RC frame rate.
    pub const RC_FRAME_RATE: usize = 15;
    /// RC bit rate.
    pub const RC_BIT_RATE: usize = 16;
    /// Mslice mode.
    pub const MSLICE_MODE: usize = 17;
    /// Mslice size MB.
    pub const MSLICE_SIZE_MB: usize = 18;
    /// Mslice size bits.
    pub const MSLICE_SIZE_BITS: usize = 19;
    /// Frame insertion.
    pub const FRAME_INSERTION: usize = 20;
    /// Hierarchical bit rate layer (7 words).
    pub const HIERARCHICAL_BIT_RATE_LAYER: usize = 21;
    /// H264 refresh period.
    pub const H264_REFRESH_PERIOD: usize = 28;
    /// HEVC refresh period.
    pub const HEVC_REFRESH_PERIOD: usize = 29;
    /// RC QP bound.
    pub const RC_QP_BOUND: usize = 30;
    /// RC QP bound pb.
    pub const RC_QP_BOUND_PB: usize = 31;
    /// Fixed picture QP.
    pub const FIXED_PICTURE_QP: usize = 32;
    /// Picture profile.
    pub const PICTURE_PROFILE: usize = 33;
    /// Bit count enable.
    pub const BIT_COUNT_ENABLE: usize = 34;
    /// Max bit count.
    pub const MAX_BIT_COUNT: usize = 35;
    /// Min bit count.
    pub const MIN_BIT_COUNT: usize = 36;
    /// Num t layer.
    pub const NUM_T_LAYER: usize = 37;
    /// H264 NAL control.
    pub const H264_NAL_CONTROL: usize = 38;
    /// HEVC NAL control.
    pub const HEVC_NAL_CONTROL: usize = 39;
    /// Vp8 NAL control.
    pub const VP8_NAL_CONTROL: usize = 40;
    /// VP9 NAL control.
    pub const VP9_NAL_CONTROL: usize = 41;
    /// H264 HD SVC extension0.
    pub const H264_HD_SVC_EXTENSION0: usize = 42;
    /// H264 HD SVC extension1.
    pub const H264_HD_SVC_EXTENSION1: usize = 43;
    /// GOP config2.
    pub const GOP_CONFIG2: usize = 44;
    /// Frame 2-bit address (2 words).
    pub const FRAME_2BIT_ADDR: usize = 45;
    /// Weight.
    pub const WEIGHT: usize = 47;
    /// Ext ctb QP address.
    pub const EXT_CTB_QP_ADDR: usize = 48;
    /// Weight upper.
    pub const WEIGHT_UPPER: usize = 49;
    /// RC mode.
    pub const RC_MODE: usize = 50;
    /// St 2094 40 SEI (30 words).
    pub const ST_2094_40_SEI: usize = 51;
    /// Source plane stride (3 words).
    pub const SOURCE_PLANE_STRIDE: usize = 81;
    /// Source plane 2-bit stride (2 words).
    pub const SOURCE_PLANE_2BIT_STRIDE: usize = 84;
    /// MV hor range.
    pub const MV_HOR_RANGE: usize = 86;
    /// MV ver range.
    pub const MV_VER_RANGE: usize = 87;
    /// Time stamp delta.
    pub const TIME_STAMP_DELTA: usize = 88;
}

/// Decoder output word offsets.
pub mod decoded {
    /// Words used for this record.
    pub const WORDS: usize = 113;
    /// Picture tag top.
    pub const PICTURE_TAG_TOP: usize = 4;
    /// Picture time top.
    pub const PICTURE_TIME_TOP: usize = 5;
    /// Display frame width.
    pub const DISPLAY_FRAME_WIDTH: usize = 6;
    /// Display frame height.
    pub const DISPLAY_FRAME_HEIGHT: usize = 7;
    /// Display status.
    pub const DISPLAY_STATUS: usize = 8;
    /// Display address (3 words).
    pub const DISPLAY_ADDR: usize = 9;
    /// Display frame type.
    pub const DISPLAY_FRAME_TYPE: usize = 12;
    /// Display crop info1.
    pub const DISPLAY_CROP_INFO1: usize = 13;
    /// Display crop info2.
    pub const DISPLAY_CROP_INFO2: usize = 14;
    /// Display picture profile.
    pub const DISPLAY_PICTURE_PROFILE: usize = 15;
    /// Display aspect ratio.
    pub const DISPLAY_ASPECT_RATIO: usize = 16;
    /// Display extended ar.
    pub const DISPLAY_EXTENDED_AR: usize = 17;
    /// Decoded NAL size.
    pub const DECODED_NAL_SIZE: usize = 18;
    /// Used DPB flag upper.
    pub const USED_DPB_FLAG_UPPER: usize = 19;
    /// Used DPB flag lower.
    pub const USED_DPB_FLAG_LOWER: usize = 20;
    /// SEI avail.
    pub const SEI_AVAIL: usize = 21;
    /// Frame pack arrangement id.
    pub const FRAME_PACK_ARRANGEMENT_ID: usize = 22;
    /// Frame pack SEI info.
    pub const FRAME_PACK_SEI_INFO: usize = 23;
    /// Frame pack grid pos.
    pub const FRAME_PACK_GRID_POS: usize = 24;
    /// Display recovery SEI info.
    pub const DISPLAY_RECOVERY_SEI_INFO: usize = 25;
    /// H264 info.
    pub const H264_INFO: usize = 26;
    /// Display first CRC.
    pub const DISPLAY_FIRST_CRC: usize = 27;
    /// Display second CRC.
    pub const DISPLAY_SECOND_CRC: usize = 28;
    /// Display third CRC.
    pub const DISPLAY_THIRD_CRC: usize = 29;
    /// Display first 2-bit CRC.
    pub const DISPLAY_FIRST_2BIT_CRC: usize = 30;
    /// Display second 2-bit CRC.
    pub const DISPLAY_SECOND_2BIT_CRC: usize = 31;
    /// Decoded frame width.
    pub const DECODED_FRAME_WIDTH: usize = 32;
    /// Decoded frame height.
    pub const DECODED_FRAME_HEIGHT: usize = 33;
    /// Decoded status.
    pub const DECODED_STATUS: usize = 34;
    /// Decoded address (3 words).
    pub const DECODED_ADDR: usize = 35;
    /// Decoded frame type.
    pub const DECODED_FRAME_TYPE: usize = 38;
    /// Decoded crop info1.
    pub const DECODED_CROP_INFO1: usize = 39;
    /// Decoded crop info2.
    pub const DECODED_CROP_INFO2: usize = 40;
    /// Decoded picture profile.
    pub const DECODED_PICTURE_PROFILE: usize = 41;
    /// Decoded recovery SEI info.
    pub const DECODED_RECOVERY_SEI_INFO: usize = 42;
    /// Decoded first CRC.
    pub const DECODED_FIRST_CRC: usize = 43;
    /// Decoded second CRC.
    pub const DECODED_SECOND_CRC: usize = 44;
    /// Decoded third CRC.
    pub const DECODED_THIRD_CRC: usize = 45;
    /// Decoded first 2-bit CRC.
    pub const DECODED_FIRST_2BIT_CRC: usize = 46;
    /// Decoded second 2-bit CRC.
    pub const DECODED_SECOND_2BIT_CRC: usize = 47;
    /// Picture tag bot.
    pub const PICTURE_TAG_BOT: usize = 48;
    /// Picture time bot.
    pub const PICTURE_TIME_BOT: usize = 49;
    /// Chroma format.
    pub const CHROMA_FORMAT: usize = 50;
    /// MPEG4 info.
    pub const MPEG4_INFO: usize = 51;
    /// HEVC info.
    pub const HEVC_INFO: usize = 52;
    /// VC1 info.
    pub const VC1_INFO: usize = 53;
    /// Video signal type.
    pub const VIDEO_SIGNAL_TYPE: usize = 54;
    /// Content light level info SEI.
    pub const CONTENT_LIGHT_LEVEL_INFO_SEI: usize = 55;
    /// Mastering display colour volume SEI 0.
    pub const MASTERING_DISPLAY_COLOUR_VOLUME_SEI_0: usize = 56;
    /// Mastering display colour volume SEI 1.
    pub const MASTERING_DISPLAY_COLOUR_VOLUME_SEI_1: usize = 57;
    /// Mastering display colour volume SEI 2.
    pub const MASTERING_DISPLAY_COLOUR_VOLUME_SEI_2: usize = 58;
    /// Mastering display colour volume SEI 3.
    pub const MASTERING_DISPLAY_COLOUR_VOLUME_SEI_3: usize = 59;
    /// Mastering display colour volume SEI 4.
    pub const MASTERING_DISPLAY_COLOUR_VOLUME_SEI_4: usize = 60;
    /// Mastering display colour volume SEI 5.
    pub const MASTERING_DISPLAY_COLOUR_VOLUME_SEI_5: usize = 61;
    /// First plane DPB size.
    pub const FIRST_PLANE_DPB_SIZE: usize = 62;
    /// Second plane DPB size.
    pub const SECOND_PLANE_DPB_SIZE: usize = 63;
    /// St 2094 40 SEI (30 words).
    pub const ST_2094_40_SEI: usize = 64;
    /// VP9 info.
    pub const VP9_INFO: usize = 94;
    /// MFC hw cycle.
    pub const MFC_HW_CYCLE: usize = 95;
    /// MFC processing cycle.
    pub const MFC_PROCESSING_CYCLE: usize = 96;
    /// DPB stride size (3 words).
    pub const DPB_STRIDE_SIZE: usize = 97;
    /// DPB 2-bit stride size (2 words).
    pub const DPB_2BIT_STRIDE_SIZE: usize = 100;
    /// Metadata status.
    pub const METADATA_STATUS: usize = 102;
    /// Metadata address concealed MB.
    pub const METADATA_ADDR_CONCEALED_MB: usize = 103;
    /// Metadata size concealed MB.
    pub const METADATA_SIZE_CONCEALED_MB: usize = 104;
    /// Metadata address VC1 MB.
    pub const METADATA_ADDR_VC1_MB: usize = 105;
    /// Metadata size VC1 MB.
    pub const METADATA_SIZE_VC1_MB: usize = 106;
    /// Metadata address SEI MB.
    pub const METADATA_ADDR_SEI_MB: usize = 107;
    /// Metadata size SEI MB.
    pub const METADATA_SIZE_SEI_MB: usize = 108;
    /// Metadata address VUI MB.
    pub const METADATA_ADDR_VUI_MB: usize = 109;
    /// Metadata size VUI MB.
    pub const METADATA_SIZE_VUI_MB: usize = 110;
    /// Metadata address MVC MB.
    pub const METADATA_ADDR_MVC_MB: usize = 111;
    /// Metadata size MVC MB.
    pub const METADATA_SIZE_MVC_MB: usize = 112;
}

/// Encoder output word offsets.
pub mod encoded {
    /// Words used for this record.
    pub const WORDS: usize = 21;
    /// Picture tag.
    pub const PICTURE_TAG: usize = 4;
    /// Encoded frame address (3 words).
    pub const ENCODED_FRAME_ADDR: usize = 5;
    /// Stream buffer address.
    pub const STREAM_BUFFER_ADDR: usize = 8;
    /// Stream buffer offset.
    pub const STREAM_BUFFER_OFFSET: usize = 9;
    /// Stream size.
    pub const STREAM_SIZE: usize = 10;
    /// Slice type.
    pub const SLICE_TYPE: usize = 11;
    /// NAL done info.
    pub const NAL_DONE_INFO: usize = 12;
    /// Recon luma DPB address.
    pub const RECON_LUMA_DPB_ADDR: usize = 13;
    /// Recon chroma DPB address.
    pub const RECON_CHROMA_DPB_ADDR: usize = 14;
    /// Enc cnt.
    pub const ENC_CNT: usize = 15;
    /// MFC hw cycle.
    pub const MFC_HW_CYCLE: usize = 16;
    /// MFC processing cycle.
    pub const MFC_PROCESSING_CYCLE: usize = 17;
    /// Sum skip MB.
    pub const SUM_SKIP_MB: usize = 18;
    /// Sum intra MB.
    pub const SUM_INTRA_MB: usize = 19;
    /// Sum zero MV MB.
    pub const SUM_ZERO_MV_MB: usize = 20;
}
