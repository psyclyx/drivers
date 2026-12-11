//! Everything that can go wrong, as data. The LPSS block never waits
//! (no `Wait` labels) and reports no faults of its own (no `Fault`):
//! what is left is a removed function, an unknown function type, and a
//! clock request for a function Linux gives no divider.

hw::errors! {
    /// Requests the driver refused.
    pub enum Invalid {
        /// A clock rate of 0 Hz.
        ClockRate => "a clock rate of 0 Hz",
    }
    /// What the block or this driver does not do.
    pub enum Unsupported {
        /// `LPSS_PRIV_CAPS` names a function type Linux does not know
        /// (`intel_lpss_assign_devs`: `-ENODEV`).
        Type(u32) => "unknown LPSS function type {}",
        /// The I2C function's clock has no divider
        /// (`intel_lpss_register_clock`).
        NoDivider => "the I2C function's clock has no divider",
        /// The row has no input clock (`info->clk_rate == 0`).
        NoClock => "no input clock",
    }
}
