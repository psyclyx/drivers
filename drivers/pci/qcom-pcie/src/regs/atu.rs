//! One unrolled outbound translation region.
//! linux: `pci-msm.c` `PCIE_IATU_CTRL1` to `PCIE_IATU_UTAR`.

hw::regs! {
    /// Outbound translation region, relative to its base.
    pub map ATU {
        /// Transaction type.
        CONTROL1: u32 = 0x00, unordered;
        /// Enable and address mode.
        CONTROL2: Control = 0x04, unordered;
        /// Local base low dword.
        BASE_LOW: u32 = 0x08, unordered;
        /// Local base high dword.
        BASE_HIGH: u32 = 0x0c, unordered;
        /// Inclusive limit low dword.
        LIMIT: u32 = 0x10, unordered;
    }
}
hw::bitfield! {
    /// Enable and address mode.
    pub struct Control(u32) {
        /// Region is active.
        ENABLE: [31],
        /// Take bus, device and function from the address.
        SHIFT: [28],
    }
}
/// Bytes between regions.
pub const STRIDE: usize = 0x200;
/// `PCIE20_CTRL1_TYPE_CFG0`: the bus behind the port.
pub const CFG0: u32 = 4;
/// `PCIE20_CTRL1_TYPE_CFG1`: every bus further away.
pub const CFG1: u32 = 5;
