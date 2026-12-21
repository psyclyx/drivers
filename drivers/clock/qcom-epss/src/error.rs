//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Controller is offline or already running.
        State => "Controller is offline or already running",
        /// Invalid source clocks or geometry.
        Config => "Invalid source clocks or geometry",
        /// Invalid frequency demand.
        Rate => "Invalid frequency demand",
        /// Invalid operating point.
        Index(u8) => "invalid point {}",
        /// Invalid core ordinal.
        Core(u8) => "invalid core {}",
        /// Boost permission required.
        Boost => "Boost permission required",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Rate unavailable.
        Rate(u64) => "no rate at or above {} Hz",
        /// Firmware left EPSS disabled.
        Disabled => "Firmware left EPSS disabled",
    }
    /// Device faults.
    pub enum Fault {
        /// Malformed frequency or voltage entry.
        Table(u8) => "bad firmware row {}",
        /// Unpublished performance level.
        Index(u32) => "invalid firmware index {}",
        /// GT remains pending after acknowledgement. Keep the line masked.
        LimitPending => "frequency limit still asserted",
        /// Performance request did not latch.
        Readback(u32) => "observed vote {:#x}",
    }
}
