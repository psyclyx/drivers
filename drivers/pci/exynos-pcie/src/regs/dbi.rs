//! Exynos PCIe DBI registers.
//! linux: `pcie-exynos-rc.h and pcie-exynos-zuma-rc-cal.c`.

hw::regs! {
    /// Exynos PCIe DBI registers.
    pub map DBI {
        /// Vendor and device identification.
        ID: u32 = 0x000, unordered;
        /// PCI command.
        COMMAND: u16 = 0x004, unordered;
        /// Base class and subclass.
        CLASS: u16 = 0x00a, unordered;
        /// Header type.
        HEADER: u8 = 0x00e, unordered;
        /// Root port BAR0.
        BAR0: u32 = 0x010, unordered;
        /// Root port BAR1.
        BAR1: u32 = 0x014, unordered;
        /// Primary, secondary and subordinate bus numbers.
        BUSES: u32 = 0x018, unordered;
        /// Non-prefetchable bridge memory aperture.
        MEMORY: u32 = 0x020, unordered;
        /// Prefetchable bridge memory aperture.
        PREFETCH: u32 = 0x024, unordered;
        /// Upper bits of the prefetchable base.
        PREFETCH_BASE: u32 = 0x028, unordered;
        /// Upper bits of the prefetchable limit.
        PREFETCH_LIMIT: u32 = 0x02c, unordered;
        /// Legacy interrupt pin.
        PIN: u8 = 0x03d, unordered;
        /// Power management control.
        PM_CTRL: u16 = 0x044, unordered;
        /// Root port link capabilities.
        LINK_CAP: Cap = 0x07c, unordered;
        /// Link control.
        LINK_CONTROL: u16 = 0x080, unordered;
        /// Negotiated speed and width.
        LINK_STATUS: u16 = 0x082, unordered;
        /// Completion timeout and latency reporting.
        DEVCTL2: u16 = 0x098, unordered;
        /// Target link speed.
        LINK_CONTROL2: u16 = 0x0a0, unordered;
        /// L1 PM substate capabilities.
        L1SS_CAP: u32 = 0x164, unordered;
        /// L1 PM substate enables and thresholds.
        L1SS_CONTROL: u32 = 0x168, unordered;
        /// L1 PM substate power-on timing.
        L1SS_CONTROL2: u32 = 0x16c, unordered;
        /// ASPM L1 entry latency.
        ACK: Latency = 0x70c, unordered;
        /// Link mode and fast training.
        PORT: Mode = 0x710, unordered;
        /// Link width and directed speed change.
        WIDTH: Speed = 0x80c, unordered;
        /// Integrated MSI target, low dword.
        MSI_LOW: u32 = 0x820, unordered;
        /// Integrated MSI target, high dword.
        MSI_HIGH: u32 = 0x824, unordered;
        /// MSI enable per 32-vector bank.
        MSI_ENABLE: u32 = 0x828, array(8, 12), unordered;
        /// MSI mask per bank.
        MSI_MASK: u32 = 0x82c, array(8, 12), unordered;
        /// MSI status, write one to clear.
        MSI_STATUS: u32 = 0x830, array(8, 12), unordered;
        /// Equalization policy.
        EQ: u32 = 0x890, unordered;
        /// DBI access to read-only fields.
        MISC: Protect = 0x8bc, unordered;
        /// Directed width change.
        MULTI_LANE: Multi = 0x8c0, unordered;
        /// AXI shareability configuration.
        COHERENCY: u32 = 0x8e8, unordered;
        /// DesignWare revision.
        VERSION: u32 = 0x8f8, unordered;
        /// Auxiliary clock in MHz.
        AUX_FREQ: u32 = 0xb40, unordered;
        /// L1.2 entry duration.
        L1_DURATION: u32 = 0xb44, unordered;
        /// DBI2 BAR0 mask.
        SHADOW_BAR0: u32 = 0x10_0010, unordered;
        /// DBI2 expansion ROM mask.
        SHADOW_ROM: u32 = 0x10_0030, unordered;
    }
}
hw::bitfield! {
    /// Root port link capabilities.
    pub struct Cap(u32) {
        SPEED: [0..4],
        WIDTH: [4..10],
        L1_EXIT: [15..18],
    }
}
hw::bitfield! {
    /// ASPM L1 entry latency.
    pub struct Latency(u32) {
        ENTRY: [27..30],
    }
}
hw::bitfield! {
    /// Link mode and fast training.
    pub struct Mode(u32) {
        DLL: [5],
        FAST: [7],
        ENABLE: [16..22],
    }
}
hw::bitfield! {
    /// Link width and directed speed change.
    pub struct Speed(u32) {
        LANES: [8..13],
        DIRECT: [17],
    }
}
hw::bitfield! {
    /// DBI access to read-only fields.
    pub struct Protect(u32) {
        RO_WRITE: [0],
    }
}
hw::bitfield! {
    /// Directed width change.
    pub struct Multi(u32) {
        TARGET: [0..6],
        DIRECT: [6],
        UPCFG: [7],
    }
}
