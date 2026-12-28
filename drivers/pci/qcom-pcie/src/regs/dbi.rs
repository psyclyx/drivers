//! The root port's own configuration space and `DesignWare` port logic.
//! linux: `pci-msm.c` `PCIE20_CAP` and `PCIE_GEN3_*`.

hw::regs! {
    /// Root port configuration space.
    pub map DBI {
        /// Vendor and device identification.
        ID: u32 = 0x000, unordered;
        /// Revision and class code.
        CLASS: Class = 0x008, unordered;
        /// Interrupt line and pin, bridge control.
        BRIDGE: Bridge = 0x03c, unordered;
        /// Device control and status.
        DEVICE: Device = 0x078, unordered;
        /// Link capabilities.
        LINK_CAP: Cap = 0x07c, unordered;
        /// Link control.
        LINK_CONTROL: u16 = 0x080, unordered;
        /// Negotiated speed and width.
        LINK_STATUS: u16 = 0x082, unordered;
        /// Target link speed.
        LINK_CONTROL2: Target = 0x0a0, unordered;
        /// Fast training sequences and L0s entry.
        ACK: Ack = 0x70c, unordered;
        /// Lane skew and width upgrade.
        LANE_SKEW: u32 = 0x714, unordered;
        /// Predetermined lane count.
        GEN2: Gen2 = 0x80c, unordered;
        /// Equalization shadow select.
        GEN3: Gen3 = 0x890, unordered;
        /// Equalization preset requests.
        EQ_CONTROL: EqControl = 0x8a8, unordered;
        /// Equalization figure of merit timing.
        EQ_CHANGE: EqChange = 0x8ac, unordered;
        /// Write access to read-only fields.
        MISC: Misc = 0x8bc, unordered;
        /// Auxiliary clock in MHz.
        AUX_FREQ: u32 = 0xb40, unordered;
    }
}
hw::bitfield! {
    /// Revision and class code.
    pub struct Class(u32) {
        CODE: [8..32],
    }
}
hw::bitfield! {
    /// Interrupt pin and bridge control.
    pub struct Bridge(u32) {
        PIN: [8..16],
        PARITY: [16],
        SERR: [17],
    }
}
hw::bitfield! {
    /// Device control.
    pub struct Device(u32) {
        /// Correctable, non-fatal, fatal and unsupported request reports.
        ERRORS: [0..4],
        READ_REQUEST: [12..15],
    }
}
hw::bitfield! {
    /// Link capabilities.
    pub struct Cap(u32) {
        SPEED: [0..4],
        WIDTH: [4..10],
    }
}
hw::bitfield! {
    /// Target link speed.
    pub struct Target(u32) {
        SPEED: [0..4],
    }
}
hw::bitfield! {
    /// Fast training sequences and L0s entry.
    pub struct Ack(u32) {
        /// Set when no fast training count is given.
        COMMON_FTS: [15],
    }
}
hw::bitfield! {
    /// Predetermined lane count.
    pub struct Gen2(u32) {
        LANES: [8..13],
    }
}
hw::bitfield! {
    /// Equalization shadow select.
    pub struct Gen3(u32) {
        NONCOMPLIANT: [0],
        RATE: [24..26],
    }
}
hw::bitfield! {
    /// Equalization preset requests.
    pub struct EqControl(u32) {
        PRESETS: [8..24],
    }
}
hw::bitfield! {
    /// Equalization timing.
    pub struct EqChange(u32) {
        MIN_PHASE23: [0..5],
    }
}
hw::bitfield! {
    /// Write access to read-only fields.
    pub struct Misc(u32) {
        RO_WRITE: [0],
    }
}
/// `PCIE20_LANE_SKEW_OFF` bit 5: allow width upgrades.
pub const UPCONFIGURE: u32 = 1 << 5;
