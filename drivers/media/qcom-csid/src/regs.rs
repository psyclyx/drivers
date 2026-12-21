//! Relative offsets of TFE CSID 530, Linux `cam_tfe_csid530.h`.
//! The first path bank belongs to IPP. RDI indices follow in order.
use crate::Path;
use hw::Reg;

hw::regs! {
    /// Packet decoder and forwarding paths.
    pub map CSID {
        /// Hardware revision.
        HW_VERSION: u32 = 0x000, unordered;
        /// Top configuration.
        CFG0: u32 = 0x004, unordered;
        /// Top control.
        CTRL: u32 = 0x008, unordered;
        /// Register and logic reset.
        RST_STROBES: u32 = 0x010, unordered;
        /// Debug routing.
        TEST_BUS_CTRL: u32 = 0x014, unordered;
        /// CSI-2 receiver IRQ status.
        RX_IRQ_STATUS: u32 = 0x020, unordered;
        /// CSI-2 receiver IRQ mask.
        RX_IRQ_MASK: u32 = 0x024, unordered;
        /// CSI-2 receiver IRQ clear.
        RX_IRQ_CLEAR: u32 = 0x028, unordered;
        /// CSI-2 receiver IRQ set.
        RX_IRQ_SET: u32 = 0x02c, unordered;
        /// IPP and three RDI IRQ status.
        PATH_IRQ_STATUS: u32 = 0x030, array(4,0x10), unordered;
        /// IPP and three RDI IRQ mask.
        PATH_IRQ_MASK: u32 = 0x034, array(4,0x10), unordered;
        /// IPP and three RDI IRQ clear.
        PATH_IRQ_CLEAR: u32 = 0x038, array(4,0x10), unordered;
        /// IPP and three RDI IRQ set.
        PATH_IRQ_SET: u32 = 0x03c, array(4,0x10), unordered;
        /// Top IRQ status.
        TOP_IRQ_STATUS: u32 = 0x070, unordered;
        /// Top IRQ mask.
        TOP_IRQ_MASK: u32 = 0x074, unordered;
        /// Top IRQ clear.
        TOP_IRQ_CLEAR: u32 = 0x078, unordered;
        /// Top IRQ set.
        TOP_IRQ_SET: u32 = 0x07c, unordered;
        /// Global commit for IRQ clears.
        IRQ_CMD: u32 = 0x080, unordered;
        /// Lane count, order, PHY and mode.
        RX_CFG0: u32 = 0x100, unordered;
        /// Packet protection and MISR.
        RX_CFG1: u32 = 0x104, unordered;
        /// Capture filters.
        RX_CAPTURE_CTRL: u32 = 0x108, unordered;
        /// Rearm packet capture slots.
        RX_RST_STROBES: u32 = 0x110, unordered;
        /// Unmapped long packet header.
        RX_UNMAPPED: u32 = 0x120, array(2,4), unordered;
        /// Short packet header and ECC.
        RX_SHORT: u32 = 0x128, array(2,4), unordered;
        /// Long packet header, ECC and CRC.
        RX_LONG: u32 = 0x130, array(3,4), unordered;
        /// Captured C-PHY packet header.
        RX_CPHY: u32 = 0x13c, unordered;
        /// Packet count.
        RX_TOTAL: u32 = 0x160, unordered;
        /// ECC statistics.
        RX_ECC: u32 = 0x164, unordered;
        /// CRC mismatch count.
        RX_CRC: u32 = 0x168, unordered;
        /// Format, channel, capture and enable.
        PATH_CFG0: u32 = 0x200, array(4,0x100), unordered;
        /// Timestamp source.
        PATH_CFG1: u32 = 0x204, array(4,0x100), unordered;
        /// Halt mode and restart.
        PATH_CTRL: u32 = 0x208, array(4,0x100), unordered;
        /// First and last horizontal coordinates.
        IPP_HCROP: u32 = 0x21c, unordered;
        /// First and last vertical coordinates.
        IPP_VCROP: u32 = 0x220, unordered;
        /// Path-specific reset.
        PATH_RST_STROBES: u32 = 0x240, array(4,0x100), unordered;
        /// IPP halt status.
        IPP_STATUS: u32 = 0x254, unordered;
        /// IPP signature.
        IPP_MISR: u32 = 0x258, unordered;
        /// Timestamp for SOF (lo word).
        PATH_SOF_LO: u32 = 0x290, array(4,0x100), unordered;
        /// Timestamp for SOF (hi word).
        PATH_SOF_HI: u32 = 0x294, array(4,0x100), unordered;
        /// Timestamp for PREV_SOF (lo word).
        PATH_PREV_SOF_LO: u32 = 0x298, array(4,0x100), unordered;
        /// Timestamp for PREV_SOF (hi word).
        PATH_PREV_SOF_HI: u32 = 0x29c, array(4,0x100), unordered;
        /// Timestamp for EOF (lo word).
        PATH_EOF_LO: u32 = 0x2a0, array(4,0x100), unordered;
        /// Timestamp for EOF (hi word).
        PATH_EOF_HI: u32 = 0x2a4, array(4,0x100), unordered;
        /// Timestamp for PREV_EOF (lo word).
        PATH_PREV_EOF_LO: u32 = 0x2a8, array(4,0x100), unordered;
        /// Timestamp for PREV_EOF (hi word).
        PATH_PREV_EOF_HI: u32 = 0x2ac, array(4,0x100), unordered;
        /// IPP overflow controls.
        IPP_RECOVERY: u32 = 0x2d0, array(3,4), unordered;
        /// RDI halt status.
        RDI_STATUS: u32 = 0x350, array(3,0x100), unordered;
        /// First RDI signature.
        RDI_MISR0: u32 = 0x354, array(3,0x100), unordered;
        /// Second RDI signature.
        RDI_MISR1: u32 = 0x358, array(3,0x100), unordered;
        /// RDI overflow control 0.
        RDI_RECOVERY0: u32 = 0x3b0, array(3,0x100), unordered;
        /// RDI overflow control 1.
        RDI_RECOVERY1: u32 = 0x3b4, array(3,0x100), unordered;
        /// RDI overflow control 2.
        RDI_RECOVERY2: u32 = 0x3b8, array(3,0x100), unordered;
        /// Ping byte count.
        RDI_BYTES_PING: u32 = 0x3e0, array(3,0x100), unordered;
        /// Pong byte count.
        RDI_BYTES_PONG: u32 = 0x3e4, array(3,0x100), unordered;
    }
}

/// Revision selected by `cam_tfe_csid530.c`.
pub const V530: u32 = 0x5003_0000;
/// All receiver IRQ latches on this revision.
pub const RX_ALL: u32 = 0x0fff_ffff;
/// All path IRQ latches, including RDI CCIF in bit 18.
pub const PATH_ALL: u32 = 0x7_ffff;
/// Logic reset retaining software configuration.
pub const RESET_LOGIC: u32 = 0x1e;
/// Configuration register reset.
pub const RESET_REGISTERS: u32 = 1;

impl Path {
    /// Per-path configuration, control or timestamp register.
    #[must_use]
    #[inline]
    pub const fn reg(self, ipp: Reg<u32>) -> Reg<u32> {
        ipp.at(self as usize, 0x100)
    }
    /// Per-path interrupt register.
    #[must_use]
    #[inline]
    pub const fn irq(self, ipp: Reg<u32>) -> Reg<u32> {
        ipp.at(self as usize, 0x10)
    }
    /// Halt status.
    #[must_use]
    pub const fn status(self) -> Reg<u32> {
        match self {
            Self::Ipp => IPP_STATUS,
            _ => RDI_STATUS.at(self as usize - 1, 0x100),
        }
    }
    /// Overflow detection control.
    #[must_use]
    pub const fn recovery(self) -> Reg<u32> {
        match self {
            Self::Ipp => IPP_RECOVERY,
            _ => RDI_RECOVERY0.at(self as usize - 1, 0x100),
        }
    }
    /// Full reset strobe for this path.
    #[must_use]
    pub const fn reset_bits(self) -> u32 {
        match self {
            Self::Ipp => 0x17,
            _ => 0x97,
        }
    }
}
