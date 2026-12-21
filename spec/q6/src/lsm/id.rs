//! Standard LSM modules and parameters. Custom graphs can use their own IDs.
/// `LSM_MODULE_ID_VOICE_WAKEUP`.
pub const WAKEUP: u32 = 0x0001_2c00;
/// `LSM_PARAM_ID_ENDPOINT_DETECT_THRESHOLD`.
pub const ENDPOINT: u32 = 0x0001_2c01;
/// `LSM_PARAM_ID_OPERATION_MODE`.
pub const MODE: u32 = 0x0001_2c02;
/// `LSM_PARAM_ID_GAIN`.
pub const GAIN: u32 = 0x0001_2c03;
/// `LSM_PARAM_ID_CONNECT_TO_PORT`.
pub const PORT: u32 = 0x0001_2c04;
/// `LSM_PARAM_ID_MIN_CONFIDENCE_LEVELS`.
pub const CONFIDENCE: u32 = 0x0001_2c07;
/// `LSM_MODULE_ID_LAB`.
pub const LAB: u32 = 0x0001_2c08;
/// `LSM_PARAM_ID_LAB_ENABLE`.
pub const LAB_ENABLE: u32 = 0x0001_2c09;
/// `LSM_PARAM_ID_LAB_CONFIG`.
pub const LAB_CONFIG: u32 = 0x0001_2c0a;
/// `LSM_MODULE_ID_FRAMEWORK`.
pub const FRAMEWORK: u32 = 0x0001_2c0e;
/// `LSM_PARAM_ID_SWMAD_CFG`.
pub const SWMAD_CONFIG: u32 = 0x0001_2c18;
/// `LSM_PARAM_ID_SWMAD_MODEL`.
pub const SWMAD_MODEL: u32 = 0x0001_2c19;
/// `LSM_PARAM_ID_SWMAD_ENABLE`.
pub const SWMAD_ENABLE: u32 = 0x0001_2c1a;
/// `LSM_PARAM_ID_POLLING_ENABLE`.
pub const POLLING: u32 = 0x0001_2c1b;
/// `LSM_PARAM_ID_MEDIA_FMT`.
pub const MEDIA: u32 = 0x0001_2c1e;
/// `LSM_PARAM_ID_FWK_MODE_CONFIG`.
pub const FRAMEWORK_MODE: u32 = 0x0001_2c27;
/// `LSM_PARAM_ID_MEDIA_FMT_V2`.
pub const MEDIA_V2: u32 = 0x0001_2c32;
/// `LSM_PARAM_ID_LAB_OUTPUT_CHANNEL_CONFIG`.
pub const LAB_CHANNELS: u32 = 0x0001_2c2d;
/// Connection via the ADM matrix.
pub const ADM_PORT: u16 = 0xadcb;
