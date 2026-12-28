//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// The type of this pin to read back after a restore.
        Restore(u8) => "the type of pin {} to read back",
    }
    /// Request errors.
    pub enum Invalid {
        /// The call does not fit the state.
        State => "controller state",
        /// The pin has no trigger yet.
        Trigger => "pin without a trigger",
        /// The interrupt is outside the SPI configuration window.
        Window => "SPI configuration window",
        /// The GPIO has no route to this controller.
        Gpio(u16) => "GPIO {} has no route",
    }
}
