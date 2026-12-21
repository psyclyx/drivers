//! Lifecycle, packet transport and peer errors.
hw::errors! {
    /// Bounded queue operations.
    pub enum Wait {
        /// Discard previous transactions before reusing the counter.
        Empty => "AoC USB stale replies",
        /// Space for one complete command.
        Space => "AoC USB transmit space",
        /// Reclaim an endpoint from the host controller.
        Host => "Reclaim isochronous endpoint",
        /// Matching response.
        Reply => "AoC USB reply",
    }
    /// Invalid arguments and ordering.
    pub enum Invalid {
        /// The command does not apply to the current service state.
        State => "wrong AoC USB service state",
        /// Invalid device address, slot or lifecycle.
        Device => "invalid AoC USB device",
        /// Invalid coherent memory geometry, permissions or backing.
        Memory => "invalid xHCI coherent window",
        /// No complete aligned page run is available.
        Pages => "no xHCI coherent pages",
        /// Unaligned or missing device context base address array.
        Dcbaa => "invalid DCBAA",
        /// The transfer ring is live or has invalid geometry.
        Ring => "invalid isochronous ring",
        /// Ring is held by the other producer or has pending mappings.
        Loan => "Release or republish the isochronous ring",
        /// Short packet buffer.
        Buffer => "short AoC USB packet buffer",
    }
    /// Limits of the USB firmware protocol.
    pub enum Unsupported {
        /// A ring segment lies beyond the 32-bit window.
        Address => "AoC USB ring outside 32 bits",
    }
    /// IPC and firmware faults.
    pub enum Fault {
        /// The HCD could not lend or reclaim its endpoint.
        Host(usb::host::TransferError) => "USB host {}",
        /// The channel rejected an operation.
        Port(hw::Kind) => "AoC USB transport {:?}",
        /// Bad header, framing or response size.
        Framing => "malformed AoC USB reply",
        /// Nonzero service status.
        Reply(i16) => "AoC USB reply {}",
    }
}
