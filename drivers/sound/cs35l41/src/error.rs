//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// OTP boot.
        Otp => "OTP boot",
        /// Output stage power-down.
        PowerDown => "Output stage power-down",
        /// CSPL command acknowledgement.
        Mailbox => "CSPL command acknowledgement",
        /// HALO control acknowledgement.
        Control => "HALO control acknowledgement",
        /// CSPL online tuning.
        Switch => "CSPL online tuning",
        /// DSP hibernate exit.
        Wake => "DSP hibernate exit",
        /// Power manager write completion.
        PowerManager => "Power manager write completion",
        /// Reference PLL lock.
        Lock => "Reference PLL lock",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid SPI speed or transfer size.
        Bus => "Invalid SPI speed or transfer size",
        /// Operation requires a different amplifier state.
        State => "Operation requires a different amplifier state",
        /// Unrepresentable boost parameters.
        Boost => "Unrepresentable boost parameters",
        /// Invalid analogue or pad setting.
        Options => "Invalid analogue or pad setting",
        /// Invalid ASP format or slot assignment.
        Frame => "Invalid ASP format or slot assignment",
        /// Unrepresentable playback level.
        Level => "Unrepresentable playback level",
        /// Ramp settings or playback state do not match.
        Ramp => "Invalid or stale volume ramp",
        /// Firmware image failure.
        Image(cirrus_dsp::Error) => "HALO image {:?}",
        /// Selected route requires a different DSP state.
        Route => "Selected route requires a different DSP state",
        /// Invalid CSPL update payload.
        Parameters => "Invalid CSPL update payload",
        /// DSP update still pending.
        Updating => "DSP update still pending",
        /// DSP control size or access mismatch.
        Control => "DSP control size or access mismatch",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Device ID mismatch.
        Device(u32) => "Unexpected DEVID {:#x}",
        /// Unknown silicon revision.
        Revision(u32) => "Unrecognized revision {:#x}",
        /// Unknown OTP map.
        Otp(u32) => "Unrecognized OTP ID {:#x}",
        /// Unsupported PCM rate.
        Rate(u32) => "Unsupported sample rate {} Hz",
        /// Unsupported reference or frame rate.
        Clock(u32) => "Unsupported input clock {} Hz",
        /// Hibernate requires revision B2 and CSPL.
        Hibernate => "Hibernate requires revision B2 and CSPL",
    }
    /// Device faults.
    pub enum Fault {
        /// SPI transfer failure.
        Bus(hw::Kind) => "SPI {:?}",
        /// External reset line fault.
        Gpio => "External reset line fault",
        /// OTP boot error.
        Otp => "OTP boot error",
        /// Protection fault pending.
        Protection(u32) => "Protection status {:#x}",
        /// CSPL entered the ERROR state after a live update.
        Tuning => "CSPL tuning rejected",
        /// Invalid firmware state.
        Mailbox(u32) => "Unexpected CSPL state {:#x}",
        /// Device identity changed across hibernation.
        Changed => "Device identity changed across hibernation",
        /// Register failed verification.
        Readback(usize) => "Readback mismatch at {:#x}",
    }
}
impl From<cirrus_dsp::Error> for Invalid {
    fn from(issue: cirrus_dsp::Error) -> Self {
        Self::Image(issue)
    }
}
pub(crate) fn image(issue: cirrus_dsp::Error) -> Error {
    Error::Invalid(Invalid::Image(issue))
}
pub(crate) fn bus(e: impl spi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
