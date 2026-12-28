//! Numbers of commands, properties, errors and notices.
#![allow(missing_docs)]

/// `HFI_CMD_*`.
pub mod command {
    pub const INIT: u32 = 0x0100_0001;
    pub const POWER_COLLAPSE: u32 = 0x0100_0002;
    pub const OPEN: u32 = 0x0100_0003;
    pub const CLOSE: u32 = 0x0100_0004;
    pub const START: u32 = 0x0100_0005;
    pub const STOP: u32 = 0x0100_0006;
    pub const DRAIN: u32 = 0x0100_0007;
    pub const RESUME: u32 = 0x0100_0008;
    pub const BUFFER: u32 = 0x0100_0009;
    pub const DELIVERY_MODE: u32 = 0x0100_000a;
    pub const SUBSCRIBE_MODE: u32 = 0x0100_000b;
    pub const SETTINGS_CHANGE: u32 = 0x0100_000c;
    pub const PAUSE: u32 = 0x0100_0011;
}
/// First word of a subscription, `HFI_MODE_*`.
pub mod mode {
    pub const SETTINGS_CHANGE: u32 = 1;
    pub const PROPERTY: u32 = 2;
    pub const METADATA: u32 = 4;
    pub const DYNAMIC_METADATA: u32 = 5;
}
/// `HFI_PROP_*`.
pub mod property {
    pub const IMAGE_VERSION: u32 = 0x0300_0001;
    pub const INTRA_FRAME_POWER_COLLAPSE: u32 = 0x0300_0002;
    pub const UBWC_MAX_CHANNELS: u32 = 0x0300_0003;
    pub const UBWC_MAL_LENGTH: u32 = 0x0300_0004;
    pub const UBWC_HBB: u32 = 0x0300_0005;
    pub const UBWC_BANK_SWZL_LEVEL1: u32 = 0x0300_0006;
    pub const UBWC_BANK_SWZL_LEVEL2: u32 = 0x0300_0007;
    pub const UBWC_BANK_SWZL_LEVEL3: u32 = 0x0300_0008;
    pub const UBWC_BANK_SPREADING: u32 = 0x0300_0009;
    pub const DEBUG_CONFIG: u32 = 0x0300_000a;
    pub const DEBUG_LOG_LEVEL: u32 = 0x0300_000b;
    pub const CODEC: u32 = 0x0300_0100;
    pub const COLOR_FORMAT: u32 = 0x0300_0101;
    pub const SECURE: u32 = 0x0300_0102;
    pub const BITSTREAM_RESOLUTION: u32 = 0x0300_0103;
    pub const LINEAR_STRIDE_SCANLINE: u32 = 0x0300_0104;
    pub const CROP_OFFSETS: u32 = 0x0300_0105;
    pub const SESSION_PRIORITY: u32 = 0x0300_0106;
    pub const PROFILE: u32 = 0x0300_0107;
    pub const LEVEL: u32 = 0x0300_0108;
    pub const TIER: u32 = 0x0300_0109;
    pub const STAGE: u32 = 0x0300_010a;
    pub const PIPE: u32 = 0x0300_010b;
    pub const FRAME_RATE: u32 = 0x0300_010c;
    pub const CONCEAL_COLOR_8BIT: u32 = 0x0300_010d;
    pub const CONCEAL_COLOR_10BIT: u32 = 0x0300_010e;
    pub const LUMA_CHROMA_BIT_DEPTH: u32 = 0x0300_010f;
    pub const CODED_FRAMES: u32 = 0x0300_0120;
    pub const CABAC: u32 = 0x0300_0121;
    pub const TRANSFORM_8X8: u32 = 0x0300_0122;
    pub const BUFFER_HOST_MAX_COUNT: u32 = 0x0300_0123;
    pub const FW_MIN_OUTPUT_COUNT: u32 = 0x0300_0124;
    pub const MAX_NUM_REORDER_FRAMES: u32 = 0x0300_0127;
    pub const PIC_ORDER_CNT_TYPE: u32 = 0x0300_0128;
    pub const DEBLOCKING_MODE: u32 = 0x0300_0129;
    pub const RATE_CONTROL: u32 = 0x0300_012a;
    pub const TIME_DELTA_BASED_RATE_CONTROL: u32 = 0x0300_012b;
    pub const CONTENT_ADAPTIVE_CODING: u32 = 0x0300_012c;
    pub const BITRATE_BOOST: u32 = 0x0300_012d;
    pub const QP_PACKED: u32 = 0x0300_012e;
    pub const MIN_QP_PACKED: u32 = 0x0300_012f;
    pub const MAX_QP_PACKED: u32 = 0x0300_0130;
    pub const MULTI_SLICE_MB_COUNT: u32 = 0x0300_0132;
    pub const MULTI_SLICE_BYTES_COUNT: u32 = 0x0300_0133;
    pub const LTR_COUNT: u32 = 0x0300_0134;
    pub const LTR_MARK: u32 = 0x0300_0135;
    pub const LTR_USE: u32 = 0x0300_0136;
    pub const LAYER_ENCODING_TYPE: u32 = 0x0300_0138;
    pub const LAYER_COUNT: u32 = 0x0300_0139;
    pub const TOTAL_BITRATE: u32 = 0x0300_013b;
    pub const CONSTANT_QUALITY: u32 = 0x0300_0143;
    pub const REQUEST_SYNC_FRAME: u32 = 0x0300_0145;
    pub const MAX_GOP_FRAMES: u32 = 0x0300_0146;
    pub const MAX_B_FRAMES: u32 = 0x0300_0147;
    pub const QUALITY_MODE: u32 = 0x0300_0148;
    pub const SEQ_HEADER_MODE: u32 = 0x0300_0149;
    pub const ROTATION: u32 = 0x0300_014b;
    pub const FLIP: u32 = 0x0300_014c;
    pub const AUD: u32 = 0x0300_0151;
    pub const SIGNAL_COLOR_INFO: u32 = 0x0300_0155;
    pub const DECODE_ORDER_OUTPUT: u32 = 0x0300_015b;
    pub const PICTURE_TYPE: u32 = 0x0300_0162;
    pub const DEC_START_FROM_RAP_FRAME: u32 = 0x0300_0169;
    pub const NO_OUTPUT: u32 = 0x0300_016a;
    pub const BUFFER_MARK: u32 = 0x0300_016c;
    pub const THUMBNAIL_MODE: u32 = 0x0300_0172;
    pub const WORST_COMPRESSION_RATIO: u32 = 0x0300_0174;
    pub const WORST_COMPLEXITY_FACTOR: u32 = 0x0300_0175;
    pub const VBV_DELAY: u32 = 0x0300_0176;
    pub const SEQ_CHANGE_AT_SYNC_FRAME: u32 = 0x0300_0177;
    pub const RAW_RESOLUTION: u32 = 0x0300_0178;
    pub const DPB_LIST: u32 = 0x0300_017a;
    pub const TOTAL_PEAK_BITRATE: u32 = 0x0300_017c;
    pub const AV1_FILM_GRAIN_PRESENT: u32 = 0x0300_0180;
    pub const AV1_SUPER_BLOCK_ENABLED: u32 = 0x0300_0181;
    pub const SUBFRAME_INPUT: u32 = 0x0300_0183;
    pub const OPB_ENABLE: u32 = 0x0300_0184;
    pub const AV1_TILE_ROWS_COLUMNS: u32 = 0x0300_0187;
    pub const UBWC_STRIDE_SCANLINE: u32 = 0x0300_0190;
    pub const COMV_BUFFER_COUNT: u32 = 0x0300_0193;
    pub const DISABLE_VUI_TIMING_INFO: u32 = 0x0300_0194;
    pub const AV1_UNIFORM_TILE_SPACING: u32 = 0x0300_0197;
    pub const ENC_RING_BIN_BUF: u32 = 0x0300_019c;
}
/// `HFI_ERROR_*` that end one session.
pub mod session_error {
    pub const UNKNOWN: u32 = 0x0400_0001;
    pub const MAX_SESSIONS: u32 = 0x0400_0002;
    pub const FATAL: u32 = 0x0400_0003;
    pub const INVALID_STATE: u32 = 0x0400_0004;
    pub const INSUFFICIENT_RESOURCES: u32 = 0x0400_0005;
    pub const BUFFER_NOT_SET: u32 = 0x0400_0006;
}
/// `HFI_SYSTEM_ERROR_*` that end every session.
pub mod system_error {
    pub const WATCHDOG: u32 = 0x0500_0001;
    pub const NOC: u32 = 0x0500_0002;
    pub const FATAL: u32 = 0x0500_0003;
}
/// `HFI_INFORMATION_*` notices.
pub mod information {
    pub const UNSUPPORTED: u32 = 0x0600_0001;
    pub const DATA_CORRUPT: u32 = 0x0600_0002;
    pub const NEGATIVE_TIMESTAMP: u32 = 0x0600_0003;
    pub const BUFFER_OVERFLOW: u32 = 0x0600_0004;
    pub const VCODEC_RESET: u32 = 0x0600_0005;
    pub const DRAIN_LAST: u32 = 0x0600_0006;
    pub const PSC_LAST: u32 = 0x0600_0007;
}
/// `HFI_BUF_HOST_FLAG*`.
pub mod buffer_host {
    pub const RELEASE: u32 = 1;
    pub const READONLY: u32 = 0x10;
    pub const CODEC_CONFIG: u32 = 0x100;
    pub const CB_NON_SECURE: u32 = 0x200;
    pub const CB_SECURE_PIXEL: u32 = 0x400;
    pub const CB_SECURE_BITSTREAM: u32 = 0x800;
    pub const CB_SECURE_NON_PIXEL: u32 = 0x1000;
    pub const CB_NON_SECURE_PIXEL: u32 = 0x2000;
}
/// `HFI_BUF_FW_FLAG*`.
pub mod buffer_firmware {
    pub const RELEASE_DONE: u32 = 1;
    pub const READONLY: u32 = 0x10;
    pub const CODEC_CONFIG: u32 = 0x100;
    pub const LAST: u32 = 0x1000_0000;
    pub const PSC_LAST: u32 = 0x2000_0000;
}
/// `HFI_PIC_TYPE` bits.
pub mod picture {
    pub const IDR: u32 = 1;
    pub const P: u32 = 2;
    pub const B: u32 = 4;
    pub const I: u32 = 8;
    pub const CRA: u32 = 0x10;
    pub const BLA: u32 = 0x20;
    pub const NO_SHOW: u32 = 0x40;
}
