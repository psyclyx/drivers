//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// HALO command acknowledgement.
        Mailbox => "HALO command acknowledgement",
        /// Hibernate prevention.
        Lock => "Hibernate prevention",
        /// Standby before HALO reset.
        Standby => "Standby before HALO reset",
        /// Firmware startup.
        Boot => "Firmware startup",
        /// Firmware event completion.
        Completion => "Firmware event completion",
        /// Serial port start.
        Asp => "Serial port start",
        /// Waiting for an SVC inductance estimate.
        Inductance => "SVC inductance estimate",
        /// Control port wake.
        Wake => "Control port wake",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid I²C client or short message buffer.
        Bus => "Invalid I²C client or short message buffer",
        /// Operation requires a different controller state.
        State => "Operation requires a different controller state",
        /// Drain existing mailbox events before starting new work.
        Pending => "Pending mailbox events",
        /// Unrepresentable boost or output limit.
        Limits => "Unrepresentable boost or output limit",
        /// Invalid brownout settings.
        Brownout => "Invalid brownout settings",
        /// Invalid analogue, calibration or PM setting.
        Options => "Invalid analogue, calibration or PM setting",
        /// Invalid control, size or value.
        Control => "Invalid control, size or value",
        /// Malformed image or algorithm.
        Image(cirrus_dsp::Error) => "HALO image {:?}",
        /// Invalid power sequencer program.
        Sequence => "Invalid power sequencer program",
        /// Workspace or sequencer full.
        Space => "Workspace or sequencer full",
        /// Invalid waveform selection or gain.
        Effect => "Invalid waveform selection or gain",
        /// Invalid open wavetable entry.
        Wave => "Invalid open wavetable entry",
        /// GPIO mapping unavailable.
        Mapping => "GPIO mapping unavailable",
        /// Invalid serial format, clock or level.
        Stream => "Invalid serial format, clock or level",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown device or silicon revision.
        Chip(u32) => "Unsupported silicon {:#x}",
        /// Unknown firmware family.
        Firmware(u32) => "Unsupported firmware {:#x}",
        /// Firmware revision below minimum or unknown branch.
        Version(u32) => "Unsupported firmware revision {:#x}",
        /// Calibration firmware required.
        Calibration => "Calibration firmware required",
        /// Feature unavailable on this silicon or firmware.
        Feature => "Feature unavailable on this silicon or firmware",
    }
    /// Device faults.
    pub enum Fault {
        /// Control port error.
        Bus(i2c::ErrorKind) => "I²C {:?}",
        /// External reset line fault.
        Gpio => "External reset line fault",
        /// Unexpected DSP power state.
        State(u32) => "Invalid DSP PM state {:#x}",
        /// Register did not retain its setting.
        Readback(usize) => "Readback mismatch at {:#x}",
        /// Voltage monitor sample overflowed.
        Monitor => "Voltage monitor overflow",
        /// Power or amplifier fault.
        Protection(u32) => "Protection status {:#x}",
        /// Boost startup short.
        Short => "Boost startup short",
        /// Corrupt firmware event ring.
        Queue => "Corrupt firmware event ring",
        /// Firmware queue error.
        Overflow(u32) => "Event queue status {:#x}",
        /// HALO panic.
        Panic(u32) => "HALO panic {:#x}",
        /// Unexpected wavetable count.
        Count(u32) => "Unexpected wave count {}",
        /// Large-signal characterization has no usable result.
        Load(u32) => "Load characterization status {}",
        /// Firmware calibration failed.
        Calibration => "Firmware calibration failed",
    }
}
impl From<cirrus_dsp::Error> for Invalid {
    fn from(e: cirrus_dsp::Error) -> Self {
        Self::Image(e)
    }
}
pub(crate) fn image(e: cirrus_dsp::Error) -> Error {
    Error::Invalid(Invalid::Image(e))
}
pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
