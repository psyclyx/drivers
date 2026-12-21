//! linux: cal_9865/regs-dsim.h. Offsets are relative to each aperture.
hw::regs! {
    /// DSIM link and packet engine.
    pub map DSIM {
        /// Hardware revision.
        VERSION: u32 = 0x000, unordered;
        /// Link and function reset.
        SWRST: u32 = 0x004, unordered;
        /// Video state and line.
        LINK_STATUS0: u32 = 0x008, unordered;
        /// Command engine status.
        LINK_STATUS1: u32 = 0x00c, unordered;
        /// PLL ready.
        LINK_STATUS3: u32 = 0x014, unordered;
        /// Frame and shadow update.
        STATUS: u32 = 0x018, unordered;
        /// Stop, ULPS and high-speed state.
        DPHY_STATUS: u32 = 0x01c, unordered;
        /// Clock selection and escape divider.
        CLK_CTRL: u32 = 0x020, unordered;
        /// Hardware deskew.
        DESKEW_CTRL: u32 = 0x024, unordered;
        /// BTA and LP receive timeouts.
        TIMEOUT: u32 = 0x028, unordered;
        /// Escape mode and ULPS.
        ESCMODE: u32 = 0x02c, unordered;
        /// Packets per frame.
        NUM_OF_TRANSFER: u32 = 0x030, unordered;
        /// Command LP reference.
        UNDERRUN_CTRL: u32 = 0x034, unordered;
        /// Line threshold.
        THRESHOLD: u32 = 0x038, unordered;
        /// Active transfer geometry.
        RESOL: u32 = 0x03c, unordered;
        /// Horizontal blanking.
        HPORCH: u32 = 0x044, unordered;
        /// Sync pulse widths.
        SYNC: u32 = 0x048, unordered;
        /// Format, mode and lane enables.
        CONFIG: u32 = 0x04c, unordered;
        /// Latched IRQ sources, write one to clear.
        INTSRC: u32 = 0x050, unordered;
        /// Mask set disables the source.
        INTMSK: u32 = 0x054, unordered;
        /// Command packet header and BTA.
        PKTHDR: u32 = 0x058, unordered;
        /// Payload FIFO input.
        PAYLOAD: u32 = 0x05c, unordered;
        /// Read response FIFO.
        RXFIFO: u32 = 0x060, unordered;
        /// Shadow control.
        SFR_CTRL: u32 = 0x064, unordered;
        /// FIFO levels.
        FIFOCTRL: u32 = 0x068, unordered;
        /// DSC packet mode.
        CPRS_CTRL: u32 = 0x074, unordered;
        /// First and second slice widths.
        SLICE01: u32 = 0x078, unordered;
        /// Third and fourth slice widths.
        SLICE23: u32 = 0x07c, unordered;
        /// Packet-go batch controls.
        CMD_CONFIG: u32 = 0x080, unordered;
        /// Stable VFP.
        CMD_TE_CTRL0: u32 = 0x084, unordered;
        /// TE protect and timeout.
        CMD_TE_CTRL1: u32 = 0x088, unordered;
        /// Compensation and VSYNC.
        VIDEO_TIMER: u32 = 0x090, unordered;
        /// Self-test pattern controls.
        BIST_CTRL0: u32 = 0x094, unordered;
        /// Vertical blanking.
        VPORCH: u32 = 0x104, unordered;
        /// Command allowance.
        VFP_DETAIL: u32 = 0x108, unordered;
        /// TE and PHY shadow update.
        OPTION_SUITE: u32 = 0x10c, unordered;
        /// Horizontal sync and active periods.
        VT_HTIMING0: u32 = 0x110, unordered;
        /// Horizontal porch periods.
        VT_HTIMING1: u32 = 0x114, unordered;
        /// Remaining packet capacity.
        FIFO_STATUS: u32 = 0x11c, unordered;
    }
}
hw::regs! {
    /// D-PHY clock, PLL and data lanes.
    pub map DPHY {
        /// PLL common control words.
        PLL_CON: u32 = 0x000, array(10, 4), unordered;
        /// PLL lock.
        PLL_STAT0: u32 = 0x040, unordered;
        /// Lane enable and ready.
        GNR_CON0: u32 = 0x200, array(5, 0x100), unordered;
        /// Lane startup timing.
        GNR_CON1: u32 = 0x204, array(5, 0x100), unordered;
        /// Analog drive.
        ANA_CON0: u32 = 0x208, array(5, 0x100), unordered;
        /// Signal polarity.
        ANA_CON1: u32 = 0x20c, array(5, 0x100), unordered;
        /// Clock lane control.
        ANA_CON2: u32 = 0x210, array(5, 0x100), unordered;
        /// Analog adjustment.
        ANA_CON3: u32 = 0x214, array(5, 0x100), unordered;
        /// LPX timing and high-speed selector.
        TIME_CON0: u32 = 0x230, array(5, 0x100), unordered;
        /// Prepare and zero timing.
        TIME_CON1: u32 = 0x234, array(5, 0x100), unordered;
        /// Exit and trail timing.
        TIME_CON2: u32 = 0x238, array(5, 0x100), unordered;
        /// Clock post or data turnaround.
        TIME_CON3: u32 = 0x23c, array(5, 0x100), unordered;
        /// ULPS exit.
        TIME_CON4: u32 = 0x240, array(5, 0x100), unordered;
        /// Lane inversion.
        DATA_CON0: u32 = 0x244, array(5, 0x100), unordered;
        /// Clock lane deskew calibration.
        MC_DESKEW_CON0: u32 = 0x250, unordered;
    }
}
hw::regs! {
    /// D-PHY analog bias.
    pub map BIAS {
        /// Bias trim.
        BIAS_CON: u32 = 0x0, array(6, 4), unordered;
    }
}
hw::regs! {
    /// Shared display system registers.
    pub map SYSREG {
        /// PHY reset control and selection.
        DISP_DPU_MIPI_PHY_CON: u32 = 0x8, unordered;
    }
}
/// Use PHY word clock.
pub const LINK_CLK: u32 = 1 << 26;
/// Noncontinuous clock lane.
pub const NONCONT: u32 = 1 << 25;
/// Request HS clock.
pub const TX_HS: u32 = 1 << 20;
/// Enable word clock.
pub const WORDCLK: u32 = 1 << 17;
/// Enable escape clock.
pub const ESC_EN: u32 = 1 << 16;
/// HS clock ready.
pub const HS_READY: u32 = 1 << 10;
/// Clock lane in ULPS.
pub const ULPS_CLK: u32 = 1 << 9;
/// Clock lane stopped.
pub const STOP_CLK: u32 = 1 << 8;
/// Data lanes in ULPS.
pub const ULPS_DATA: u32 = 0xf << 4;
/// Request ULPS for data and clock.
pub const ULPS_ENTER: u32 = 0xa;
/// Exit ULPS for data and clock.
pub const ULPS_LEAVE: u32 = 0x5;
/// Enable the D-PHY PLL.
pub const PLL_EN: u32 = 1 << 12;
/// Gate the PLL in idle.
pub const PLL_SLEEP: u32 = 1 << 29;
/// Lane power enable.
pub const PHY_ENABLE: u32 = 1;
/// Lane power ready.
pub const PHY_READY: u32 = 2;
/// PHY shadow writes.
pub const USE_SDW: u32 = 1 << 15;
/// RX FIFO empty.
pub const RX_EMPTY: u32 = 1 << 12;
/// TX header FIFO empty.
pub const PH_EMPTY: u32 = 1 << 10;
/// TX payload FIFO empty.
pub const PL_EMPTY: u32 = 1 << 8;
/// Transmit commands in LP mode.
pub const CMD_LPDT: u32 = 1 << 7;
/// Hold packets for release.
pub const GO_ENABLE: u32 = 1 << 16;
/// Send held packets.
pub const GO_READY: u32 = 1 << 17;
/// RX packet available.
pub const RX_DONE: u32 = 1 << 18;
/// Frame completed.
pub const FRAME_DONE: u32 = 1 << 24;
/// Tearing effect received.
pub const RX_TE: u32 = 1 << 17;
/// Video timing event.
pub const VT_STATUS: u32 = 1 << 13;
/// Display underrun.
pub const UNDER_RUN: u32 = 1 << 19;
/// Frame event sources.
pub const IRQ_MASK: u32 = FRAME_DONE | RX_TE | VT_STATUS | UNDER_RUN;
/// FIFO, SFR, command, timeout, ECC or CRC error.
pub const ERRORS: u32 = (1 << 27) | (3 << 22) | (3 << 20) | (3 << 14);
