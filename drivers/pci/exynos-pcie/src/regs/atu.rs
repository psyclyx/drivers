//! Exynos PCIe ATU registers.
//! linux: `drivers/pci/controller/dwc/pcie-designware.h`.

hw::regs! {
    /// Exynos PCIe ATU registers.
    pub map ATU {
        /// Transaction type and extended limit.
        CONTROL1: Type = 0x000, unordered;
        /// Enable and address mode.
        CONTROL2: Control = 0x004, unordered;
        /// Local base low dword.
        BASE_LOW: u32 = 0x008, unordered;
        /// Local base high dword.
        BASE_HIGH: u32 = 0x00c, unordered;
        /// Inclusive limit low dword.
        LIMIT: u32 = 0x010, unordered;
        /// Target low dword.
        TARGET_LOW: u32 = 0x014, unordered;
        /// Target high dword.
        TARGET_HIGH: u32 = 0x018, unordered;
        /// Inclusive limit high dword on newer cores.
        LIMIT_HIGH: u32 = 0x020, unordered;
    }
}
hw::bitfield! {
    /// Transaction type and extended limit.
    pub struct Type(u32) {
        TLP: [0..5],
        TD: [8],
        LARGE: [13],
    }
}
hw::bitfield! {
    /// Enable and address mode.
    pub struct Control(u32) {
        ENABLE: [31],
        BAR: [30],
        SHIFT: [28],
    }
}
