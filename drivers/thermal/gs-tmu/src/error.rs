//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Thermal plugin inactive, frozen or paused.
        State => "Thermal plugin inactive or snapshot outstanding",
        /// Invalid thermal zone.
        Zone => "Invalid thermal zone",
        /// Invalid threshold or hysteresis.
        Trip => "Invalid threshold or hysteresis",
        /// Invalid governor setting.
        Governor => "Invalid governor setting",
        /// No probes selected.
        Probes => "No probes selected",
        /// Unaligned or out of range TMU register.
        Register => "Unaligned or out of range TMU register",
        /// Invalid residency thresholds.
        Buckets => "Invalid residency thresholds",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported thermal trace version or size.
        Trace => "Unsupported thermal trace version or size",
    }
    /// Device faults.
    pub enum Fault {
        /// Malformed or missing calibration table.
        Table(ect::Error) => "ECT {:?}",
        /// The CPU system register provider rejected the request.
        System(hw::Kind) => "SYSREG {:?}",
        /// Plugin transport failure.
        Transport(hw::Kind) => "ACPM {:?}",
        /// Malformed plugin response.
        Reply(u32) => "TMU header {:#x}",
        /// Thermal firmware error.
        Status(i8) => "TMU status {}",
        /// Bad threshold count.
        Count(u32) => "TMU thresholds {}",
    }
}
pub(crate) fn bus(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
