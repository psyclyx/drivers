//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid control state.
        State => "Invalid control state",
        /// Invalid MMIO aperture.
        Window => "Invalid MMIO aperture",
        /// Page table buffer too short, misaligned or aliases another.
        Page => "Page table buffer too short, misaligned or aliases another",
        /// Invalid address width or pool capacity.
        Size => "Invalid address width or pool capacity",
        /// Misaligned or overflowing DMA range.
        Range(u64) => "invalid DMA range at {:#x}",
        /// Mapping grants no access.
        Access => "Mapping grants no access",
        /// Overlapping mapping.
        Mapped(u64) => "IOVA {:#x} is already mapped",
        /// Absent mapping.
        Unmapped(u64) => "unmapped IOVA {:#x}",
        /// Partial large mapping.
        Split(u64) => "IOVA {:#x} splits an existing mapping",
        /// Insufficient second-level table pages.
        Pool => "Insufficient second-level table pages",
        /// Inconsistent page descriptor.
        Table => "Inconsistent page descriptor",
        /// Unmanaged or invalid VID.
        Vid => "Unmanaged or invalid VID",
        /// Domain shape incompatible with controller.
        Domain => "Domain shape incompatible with controller",
        /// QoS override outside 0 to 15.
        Qos => "QoS override outside 0 to 15",
        /// Invalid stream configuration.
        Stream => "Invalid stream configuration",
        /// Stale fault event.
        Stale => "Stale fault event",
        /// No VID refers to this table.
        Detached => "No VID refers to this table",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported SysMMU revision.
        Version(u16) => "SysMMU revision {:#x}",
        /// VM or PMMU register layout.
        Layout => "VM or PMMU register layout",
    }
    /// Device faults.
    pub enum Fault {
        /// Register programming failed.
        Write(usize) => "register readback failed at {:#x}",
        /// Secure SFR access failed.
        Secure(u32) => "secure fault service status {:#x}",
        /// SMCCC conduit failed.
        Conduit(hw::Kind) => "secure conduit {:?}",
    }
}
