//! BAR0 core windows, Gen2 PCIe rev 64 and later.
//! linux: `include/pcicfg.h, include/pcie_core.h, include/sbchipc.h`.

hw::regs! {
    /// BAR0 core windows, Gen2 PCIe rev 64 and later.
    pub map BAR0 {
        /// Programmable backplane aperture.
        WINDOW: u32 = 0x000, array(1024, 4), unordered;
        /// NCI wrapper soft reset control in window 2.
        IDM_RESET_CONTROL: Reset = 0x1140, unordered;
        /// Ring kick.
        H2D0_DOORBELL0: u32 = 0x2140;
        /// Mailbox notification and host ready.
        H2D0_DOORBELL1: u32 = 0x2144;

        /// PCIe fast view of the power domains.
        POWER_CONTROL: Power = 0x21e8, unordered;
        /// Direct access power domains.
        DAR_POWER_CONTROL: DarPower = 0x2a0c, unordered;
        /// Direct ring kick.
        DAR_H2D0_DOORBELL0: u32 = 0x2a20;

        /// Direct doorbell events, write one to clear.
        DAR_MAILBOX_INT: u32 = 0x2a68, unordered;
        /// Direct security status. Bit one selects ROM authentication.
        DAR_SECURITY_STATUS: u32=0x2a74, unordered;
        /// Device doorbell events, write one to clear.
        MAILBOX_INT: u32 = 0x2c30, unordered;
        /// Device doorbell enables.
        MAILBOX_MASK: u32 = 0x2c34, unordered;
        /// Chipcommon identity.
        CHIP_ID: Chip = 0x3000, unordered;
        /// NCI EROM part two.
        EROM_PTR: u32 = 0x30fc, unordered;
        /// Read-only BCM4390 module tuple words in CORE2_WIN.
        CIS:u32=0x415c,array(22,4),unordered;
    }
}
hw::bitfield! {
    /// NCI wrapper soft reset control in window 2.
    pub struct Reset(u32) {
        ENTRY: [0],
    }
}
hw::bitfield! {
    /// PCIe fast view of the power domains.
    pub struct Power(u32) {
        REQUEST: [8..15],
        STATUS: [16..23],
    }
}
hw::bitfield! {
    /// Direct access power domains.
    pub struct DarPower(u32) {
        REQUEST: [8..15],
        STATUS: [16..23],
    }
}
hw::bitfield! {
    /// Chipcommon identity.
    pub struct Chip(u32) {
        ID: [0..16],
        REV: [16..20],
        PKG: [20..24],
        TYPE: [28..32],
    }
}

/// PCI configuration offsets. BAR1 here names the second memory
/// resource, BAR2 in standard PCI terminology with 64-bit BARs.
pub mod config {
    /// Second 4 KiB mapping in BAR0.
    pub const BAR0_WIN2: u16 = 0x70;
    /// Fifth 4 KiB mapping in BAR0.
    pub const CORE2_WIN: u16 = 0x74;
    /// First 4 KiB mapping in BAR0.
    pub const BAR0_WIN: u16 = 0x80;
    /// System memory window.
    pub const BAR1_WIN: u16 = 0x84;
    /// A7 coherency and indirect access.
    pub const SUBSYSTEM_CONTROL: u16 = 0x88;
    /// Indirect backplane address.
    pub const INDBP_ADDR: u16 = 0x98;
    /// Indirect backplane data.
    pub const INDBP_DATA: u16 = 0x9c;
}

hw::bitfield! {
   /// OOB router clock and reset signals.
   pub struct Dmp(u32) {
       CLOCK_EN:[0], FGC:[1], CPU_HALT:[5],
   }
}

/// Device RAM is a window with firmware-defined layout.
pub mod tcm {
    hw::regs! {
        /// Dword and packed accesses to shared TCM.
        pub map TCM {
            /// RAM window selected by BAR1_WIN.
            RAM:u32=0x0, region, unordered;
        }
    }
}
