//! The SM8850 phone's figures.
//! linux: device tree node qcom,canoe-mmrm of the OnePlus 15, and
//! mmrm_internal.c common_pt_throttle_clients_data_canoe.
use crate::{
    Domain::{Camera, Display, Video, Vision},
    current::{CORNERS, Corner},
};
/// Controller that generates a clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Domain {
    /// Camera clock controller.
    Camera,
    /// Computer vision clock controller.
    Vision,
    /// Display clock controller.
    Display,
    /// Video clock controller.
    Video,
}
/// Power figures of one clock's load at the nominal corner and top rate, in
/// milliwatts as 16.16 fixed point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Row {
    /// Clock controller.
    pub domain: Domain,
    /// Binding number of the root clock in that controller.
    pub id: u16,
    /// Dynamic power of one block.
    pub dynamic: u32,
    /// Leakage of one block.
    pub leakage: u32,
    /// Most blocks that run from the clock.
    pub blocks: u8,
}
/// Everything a chip and board fix.
#[derive(Debug)]
pub struct Platform {
    /// Current in milliamperes that has to stay out of reach.
    pub limit: u32,
    /// Rail corners from `LOW_SVS_D1` to `TURBO_L1`.
    pub corners: [Corner; CORNERS],
    /// Accounted clocks.
    pub rows: &'static [Row],
    /// Rows that can be slowed down for others, first choice first.
    pub yields: &'static [u8],
}
const fn row(domain: Domain, id: u16, dynamic: u32, leakage: u32, blocks: u8) -> Row {
    Row {
        domain,
        id,
        dynamic,
        leakage,
        blocks,
    }
}
const fn corner(volt: u32, dynamic: u32, leakage: u32) -> Corner {
    Corner {
        volt,
        dynamic,
        leakage,
    }
}
/// OnePlus 15.
pub static CANOE: Platform = Platform {
    limit: 10_000,
    corners: [
        corner(0x8b44, 0x8a3e, 0x9_8000),
        corner(0x926f, 0x999a, 0xa_947b),
        corner(0xa0c5, 0xbd71, 0xc_f852),
        corner(0xaf1b, 0xe148, 0xf_b852),
        corner(0xba5f, 0x1_0290, 0x12_2b86),
        corner(0xc49c, 0x1_2148, 0x14_a8f6),
        corner(0xcccd, 0x1_3ae2, 0x16_dc29),
        corner(0xdb23, 0x1_6e15, 0x1b_4290),
        corner(0xdb23, 0x1_6e15, 0x1b_4290),
    ],
    rows: &[
        row(Camera, 8, 0x2a_2e15, 0x1_51ec, 1), // CAM_CC_CAMNOC_RT_AXI_CLK_SRC
        row(Camera, 38, 0x11_cf5d, 0xd99a, 3),  // CAM_CC_CSID_CLK_SRC
        row(Camera, 52, 0x3_199a, 0x4ccd, 1),   // CAM_CC_ICP_0_CLK_SRC
        row(Camera, 55, 0x3_199a, 0x4ccd, 1),   // CAM_CC_ICP_1_CLK_SRC
        row(Camera, 58, 0x5_570b, 0x29bb, 2),   // CAM_CC_IFE_LITE_CLK_SRC
        row(Camera, 64, 0x257_0000, 0x5_70a4, 1), // CAM_CC_IPE_NPS_CLK_SRC
        row(Camera, 69, 0x8_6b86, 0x4290, 2),   // CAM_CC_JPEG_CLK_SRC
        row(Camera, 73, 0x420_0000, 0x6_851f, 1), // CAM_CC_OFE_CLK_SRC
        row(Camera, 103, 0x1a5_147b, 0x3_a8f6, 3), // CAM_CC_TFE_0_CLK_SRC
        row(Camera, 108, 0x1a5_147b, 0x3_a8f6, 3), // CAM_CC_TFE_1_CLK_SRC
        row(Camera, 113, 0x1a5_147b, 0x3_a8f6, 3), // CAM_CC_TFE_2_CLK_SRC
        row(Camera, 48, 0x8000, 0x199a, 1),     // CAM_CC_FAST_AHB_CLK_SRC
        row(Camera, 100, 0xe667, 0x2e15, 1),    // CAM_CC_SLOW_AHB_CLK_SRC
        row(Camera, 15, 0x0, 0x290, 1),         // CAM_CC_CCI_0_CLK_SRC
        row(Camera, 17, 0x0, 0x290, 1),         // CAM_CC_CCI_1_CLK_SRC
        row(Camera, 19, 0x0, 0x290, 1),         // CAM_CC_CCI_2_CLK_SRC
        row(Camera, 24, 0x199a, 0x290, 1),      // CAM_CC_CRE_CLK_SRC
        row(Camera, 26, 0x199a, 0x0, 1),        // CAM_CC_CSI0PHYTIMER_CLK_SRC
        row(Camera, 28, 0x199a, 0x0, 1),        // CAM_CC_CSI1PHYTIMER_CLK_SRC
        row(Camera, 30, 0x199a, 0x0, 1),        // CAM_CC_CSI2PHYTIMER_CLK_SRC
        row(Camera, 32, 0x199a, 0x0, 1),        // CAM_CC_CSI3PHYTIMER_CLK_SRC
        row(Camera, 34, 0x199a, 0x0, 1),        // CAM_CC_CSI4PHYTIMER_CLK_SRC
        row(Camera, 36, 0x199a, 0x0, 1),        // CAM_CC_CSI5PHYTIMER_CLK_SRC
        row(Camera, 21, 0x4ccd, 0x8290, 6),     // CAM_CC_CPHY_RX_CLK_SRC
        row(Camera, 61, 0xc_85e4, 0x1021, 2),   // CAM_CC_IFE_LITE_CSID_CLK_SRC
        row(Video, 3, 0x10_947b, 0x6b44, 1),    // VIDEO_CC_MVS0_CLK_SRC
        row(Video, 11, 0x199a, 0x0, 1),         // VIDEO_CC_MVS0A_CLK_SRC
        row(Video, 14, 0x199a, 0x0, 1),         // VIDEO_CC_MVS0B_CLK_SRC
        row(Video, 17, 0x1a2_c084, 0xc_2bc7, 1), // VIDEO_CC_MVS0C_CLK_SRC
        row(Vision, 3, 0x2c2_87af, 0x7_fc6b, 1), // EVA_CC_MVS0_CLK_SRC
        row(Display, 68, 0x176_8f5d, 0x5_6419, 1), // DISP_CC_MDSS_MDP_CLK_SRC
    ],
    yields: &[30, 25, 5, 29, 7],
};
