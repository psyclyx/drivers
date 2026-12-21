//! Pinctrl-samsung bank types 6/7 and Exynos7 EINT offsets.
hw::regs! {
    /// Zuma Pro bank and interrupt register arrays.
    pub map PINCTRL {
        /// Function.
        CON: u32 = 0x000, array(18, 0x20), unordered;
        /// Pin data.
        DAT: u32 = 0x004, array(18, 0x20), unordered;
        /// Bias.
        PUD: u32 = 0x008, array(18, 0x20), unordered;
        /// Drive.
        DRV: u32 = 0x00c, array(18, 0x20), unordered;
        /// Function in power down.
        CON_PDN: u32 = 0x010, array(18, 0x20), unordered;
        /// Bias in power down.
        PUD_PDN: u32 = 0x014, array(18, 0x20), unordered;
        /// Interrupt trigger.
        ECON: u32 = 0x700, array(18, 4), unordered;
        /// Filter selection and width.
        EFLTCON: u32 = 0x800, array(19, 4), unordered;
        /// Mask.
        EMASK: u32 = 0x900, array(18, 4), unordered;
        /// Pending, W1C.
        EPEND: u32 = 0xa00, array(18, 4), unordered;
        /// Group interrupt service.
        SVC: u32 = 0xb08, unordered;
    }
}
