//! Qualcomm PPI 1.0. Linux `cam_csid_ppi100.h` and `cam_csid_ppi_core.h`.
hw::regs! {
    /// PPI 1.0 register offsets.
    pub map PPI {
        /// PPI hardware revision.
        HW_VERSION: u32 = 0x000, unordered;
        /// Mode selectors and data-link enables.
        MODULE_CFG: u32 = 0x060, unordered;
        /// FIFO overflow and reset status.
        IRQ_STATUS: u32 = 0x068, unordered;
        /// Enabled IRQ sources.
        IRQ_MASK: u32 = 0x06c, unordered;
        /// Stage reset completion.
        IRQ_SET: u32 = 0x070, unordered;
        /// Staged W1C acknowledgements.
        IRQ_CLEAR: u32 = 0x074, unordered;
        /// Commit clear or set requests.
        IRQ_CMD: u32 = 0x078, unordered;
        /// Issue control reset.
        RST_CMD: u32 = 0x07c, unordered;
        /// Test bus selection.
        TEST_BUS_CTRL: u32 = 0x1f4, unordered;
        /// Link debug status.
        DEBUG: u32 = 0x1f8, unordered;
        /// Spare field.
        SPARE: u32 = 0x1fc, unordered;
    }
}

/// Revision ID in `cam_csid_ppi100.c`.
pub const V100: u32 = 0x1000_0000;
/// Commit pending IRQ clears.
pub const CLEAR: u32 = 1;
/// Commit pending IRQ sets.
pub const SET: u32 = 2;
