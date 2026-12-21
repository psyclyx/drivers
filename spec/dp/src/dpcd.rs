//! DisplayPort Configuration Data (DPCD) byte offsets.
//! linux: `include/drm/display/drm_dp.h`.

/// Receiver capability block, beginning with the revision.
pub const REV: u32 = 0x000;
/// Extension capability block, beginning with the revision.
pub const EXT_REV: u32 = 0x2200;
/// Length of each receiver capability block.
pub const CAP_SIZE: usize = 15;
/// Downstream port information.
pub const DOWNSTREAM_PORT_0: u32 = 0x080;
/// Display Stream Compression support.
pub const DSC_SUPPORT: u32 = 0x060;
/// Forward error correction support.
pub const FEC_CAPABILITY: u32 = 0x090;
/// Link rate, followed by lane count and enhanced framing.
pub const LINK_BW_SET: u32 = 0x100;
/// Training pattern selection and scrambling.
pub const TRAINING_PATTERN_SET: u32 = 0x102;
/// Per-lane drive settings.
pub const TRAINING_LANE0_SET: u32 = 0x103;
/// Spread spectrum control.
pub const DOWNSPREAD_CTRL: u32 = 0x107;
/// Select 8b/10b coding with bit 0.
pub const MAIN_LINK_CHANNEL_CODING_SET: u32 = 0x108;
/// Set bit 0 when ready to enable FEC.
pub const FEC_CONFIGURATION: u32 = 0x120;
/// Sink count and CP_READY.
pub const SINK_COUNT: u32 = 0x200;
/// Sink service request IRQ bits.
pub const DEVICE_SERVICE_IRQ_VECTOR: u32 = 0x201;
/// Six-byte link status block.
pub const LANE0_1_STATUS: u32 = 0x202;
/// Automated compliance test request.
pub const TEST_REQUEST: u32 = 0x218;
/// Requested link rate for training tests.
pub const TEST_LINK_RATE: u32 = 0x219;
/// Requested lane count for training tests.
pub const TEST_LANE_COUNT: u32 = 0x220;
/// PHY test pattern.
pub const PHY_TEST_PATTERN: u32 = 0x248;
/// Custom 80-bit test pattern.
pub const TEST_80BIT_CUSTOM_PATTERN: u32 = 0x250;
/// Acknowledge or reject a test request.
pub const TEST_RESPONSE: u32 = 0x260;
/// Checksum of the last block in an EDID read test.
pub const TEST_EDID_CHECKSUM: u32 = 0x261;
/// FEC decoder events.
pub const FEC_STATUS: u32 = 0x280;
/// Sink power state.
pub const SET_POWER: u32 = 0x600;
/// Sink count in the extended status block.
pub const SINK_COUNT_ESI: u32 = 0x2002;
/// Device service request vector in the extended status block.
pub const DEVICE_SERVICE_IRQ_VECTOR_ESI0: u32 = 0x2003;
/// Extended six-byte link status block.
pub const LANE0_1_STATUS_ESI: u32 = 0x200c;
/// Decode the split seven-bit sink count field.
#[must_use]
pub const fn sink_count(reg: u8) -> u8 {
    (reg & 63) | ((reg >> 1) & 0x40)
}
