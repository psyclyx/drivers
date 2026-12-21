//! Exynos PCIe ELBI registers.
//! linux: `pcie-exynos-rc.h and pcie-exynos-zuma-rc-cal.c`.

hw::regs! {
    /// Exynos PCIe ELBI registers.
    pub map ELBI {
        /// Legacy interrupts and PME turn-off ACK, write one to clear.
        IRQ0: Primary = 0x000, unordered;
        /// Link errors, write one to clear.
        IRQ1: Faults = 0x004, unordered;
        /// MSI edges and transaction timeout, write one to clear.
        IRQ2: Secondary = 0x008, unordered;
        /// Legacy interrupt enables.
        IRQ0_EN: u32 = 0x010, unordered;
        /// Link interrupt enables.
        IRQ1_EN: u32 = 0x014, unordered;
        /// MSI and timeout enables.
        IRQ2_EN: u32 = 0x018, unordered;
        /// Link training enable.
        LTSSM: Training = 0x054, unordered;
        /// Request L1 exit.
        REQ_EXIT_L1: u32 = 0x06c, unordered;
        /// Hold traffic during link configuration.
        TRANSFER_PENDING: u32 = 0x074, unordered;
        /// Select root complex mode.
        DEVICE_TYPE: u32 = 0x080, unordered;
        /// Application reset.
        INIT_RESET: u32 = 0x100, unordered;
        /// Send PME turn-off.
        XMIT_PME_TURNOFF: u32 = 0x118, unordered;
        /// Current LTSSM state.
        STATE: Link = 0x2c8, unordered;
        /// Link debug flags.
        DEBUG: u32 = 0x2cc, unordered;
        /// Power-management D-state.
        DSTATE: u32 = 0x2e8, unordered;
        /// L1.2 error control.
        L12_ERROR: u32 = 0x2f0, unordered;
        /// Instruction assist interrupt route.
        IA: u32 = 0x388, unordered;
        /// Select link down reset ownership.
        LINK_RESET: u32 = 0x3a0, unordered;
        /// Software reset controls.
        SOFT_RESET: Reset = 0x3a4, unordered;
        /// Q-channel clock gating.
        QCH: Clock = 0x3a8, unordered;
        /// L1 exit mode and NAK policy.
        EXIT_L1_MODE: Exit = 0x3bc, unordered;
        /// Software wake control.
        SW_WAKE: u32 = 0x3d4, unordered;
        /// Slave pending selection.
        SLAVE_NAK: u32 = 0x3d8, unordered;
        /// Master pending selection.
        MASTER_NAK: u32 = 0x474, unordered;
        /// History control.
        HISTORY: Control = 0xc00, unordered;
        /// Slave history mask.
        POWER_SLAVE: u32 = 0xc04, unordered;
        /// Master history mask.
        POWER_MASTER: u32 = 0xc08, unordered;
        /// Captured LTSSM, D-state and L1 substate transitions.
        ENTRY: u32 = 0xc0c, array(32, 4), unordered;
        /// Prevent DBI accesses from unnecessarily waking the link.
        DBI_L1_EXIT_DISABLE: u32 = 0x1078, unordered;
        /// PHY subsystem reset release.
        PHY_RESET: u32 = 0x1400, unordered;
        /// PMA reset release.
        PMA_RESET: u32 = 0x1404, unordered;
        /// PCS reset release.
        PCS_RESET: u32 = 0x1408, unordered;
    }
}
hw::bitfield! {
    /// Legacy interrupts and PME turn-off ACK, write one to clear.
    pub struct Primary(u32) {
        INTA: [14],
        INTB: [16],
        INTC: [18],
        INTD: [20],
        PME_ACK: [29],
    }
}
hw::bitfield! {
    /// Link errors, write one to clear.
    pub struct Faults(u32) {
        LINK_DOWN: [10],
    }
}
hw::bitfield! {
    /// MSI edges and transaction timeout, write one to clear.
    pub struct Secondary(u32) {
        MSI_FALL: [16],
        MSI_RISE: [17],
        COMPLETION: [24],
    }
}
hw::bitfield! {
    /// Link training enable.
    pub struct Training(u32) {
        ENABLE: [0],
    }
}
hw::bitfield! {
    /// Current LTSSM state.
    pub struct Link(u32) {
        LTSSM: [0..6],
    }
}
hw::bitfield! {
    /// Software reset controls.
    pub struct Reset(u32) {
        CORE: [0],
        POWER: [1],
        STICKY: [2],
        NON_STICKY: [3],
        PHY: [4],
    }
}
hw::bitfield! {
    /// Q-channel clock gating.
    pub struct Clock(u32) {
        AXI: [0..4],
        APB: [4..8],
        PMU: [8..12],
    }
}
hw::bitfield! {
    /// L1 exit mode and NAK policy.
    pub struct Exit(u32) {
        HARDWARE: [0],
        NAK: [4..6],
    }
}
hw::bitfield! {
    /// History control.
    pub struct Control(u32) {
        ENABLE: [0],
        CLEAR: [1],
        CONDITION: [2],
    }
}
