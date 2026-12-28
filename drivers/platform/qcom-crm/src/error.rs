//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// The last software vote to take hold.
        Vote => "the software vote to complete",
        /// The channel with the new votes to take over.
        Switch(u8) => "client {} to switch channels",
    }
    /// Request errors.
    pub enum Invalid {
        /// Not started.
        State => "controller not started",
        /// This client does not exist.
        Client => "no such client",
        /// Clock domain or node out of range.
        Resource(u8) => "resource {}",
        /// Power state out of range.
        PowerState(u8) => "power state {}",
        /// Level above 7, or bandwidth without its valid flag.
        Data(u32) => "vote {:#x}",
    }
    /// Missing capabilities.
    pub enum Unsupported {
        /// The firmware left the block off.
        Disabled => "resource manager is not enabled",
        /// Fewer clients than the platform expects.
        Clients => "too few clients",
        /// More resources or power states than the registers have room for.
        Layout => "unexpected register layout",
        /// This block has no such resources.
        Kind => "kind of vote",
    }
    /// Device faults.
    pub enum Fault {
        /// Neither channel is marked as in use.
        Channel(u32) => "channel state {:#x}",
    }
}
