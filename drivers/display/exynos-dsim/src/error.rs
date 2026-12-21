//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// DSIM reset release.
        Reset => "DSIM reset release",
        /// D-PHY PLL lock.
        Pll => "D-PHY PLL lock",
        /// Lane ready.
        Lane => "Lane ready",
        /// Clock lane HS entry.
        HighSpeed => "Clock lane HS entry",
        /// Clock lane stop state.
        Stop => "Clock lane stop state",
        /// Video engine idle.
        Idle => "Video engine idle",
        /// Ultra-low-power state.
        Ulps => "Ultra-low-power state",
        /// Header and payload drain.
        Tx => "Header and payload drain",
        /// Return packet.
        Rx => "Return packet",
    }
    /// Request errors.
    pub enum Invalid {
        /// DSIM is in the wrong state.
        State => "DSIM is in the wrong state",
        /// Outstanding command or frequency update.
        Busy => "Outstanding command or frequency update",
        /// Invalid configuration or wait bound.
        Config => "Invalid configuration or wait bound",
        /// PLL parameters out of range.
        Pll => "PLL parameters out of range",
        /// Lane or escape rate out of range.
        Clock => "Lane or escape rate out of range",
        /// Display timing or bandwidth out of range.
        Timing => "Display timing or bandwidth out of range",
        /// Invalid packet.
        Message(dsi::Error) => "Invalid DSI message {:?}",
        /// Packet exceeds FIFO or output capacity.
        Length => "Packet exceeds FIFO or output capacity",
        /// Incompatible packet batch.
        Batch => "Incompatible packet batch",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unrecognized DSIM version.
        Version(u32) => "DSIM version {:#x}",
        /// Unsupported DSC slice count.
        Slices => "Unsupported DSC slice count",
        /// Clock change needs full PHY programming.
        Hopping => "Clock change needs full PHY programming",
    }
    /// Device faults.
    pub enum Fault {
        /// Link error.
        Transfer(u32) => "DSIM status {:#x}",
        /// Frame or command interrupt mask did not latch.
        InterruptMask => "DSIM interrupt mask ignored",
        /// High-speed transmit request did not latch.
        HighSpeed => "DSIM high-speed request ignored",
        /// PLL enable request rejected.
        Pll => "PLL enable request rejected",
        /// Malformed response.
        Response(dsi::Error) => "DSI response error {:?}",
        /// Truncated or extra receive data.
        Fifo => "Truncated or extra receive data",
        /// Firmware settings differ from requested mode.
        Handoff => "Firmware settings differ from requested mode",
    }
}
