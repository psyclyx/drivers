//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Comparator to stop.
        Disable(u8) => "comparator {} to stop",
        /// Comparator to start.
        Enable(u8) => "comparator {} to start",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid oscillator, RTC or divider.
        Clock => "Invalid oscillator, RTC or divider",
        /// Clock event period outside hardware range.
        Period => "Clock event period outside hardware range",
        /// Comparator outside mapped aperture.
        Mapping => "Comparator outside mapped aperture",
        /// Timer outside the required state.
        State => "Timer outside the required state",
    }
    /// Device faults.
    pub enum Fault {
        /// Setting did not latch.
        Readback(usize) => "register {:#x} failed to latch",
        /// Free-running counter stopped unexpectedly.
        Stopped => "Free-running counter stopped unexpectedly",
        /// Counter changed high word twice during sampling.
        Unstable => "Counter changed high word twice during sampling",
    }
}
