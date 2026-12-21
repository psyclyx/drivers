//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// RISC-V reboot.
        Reboot => "PMIC RISC-V reboot",
        /// Update session handoff.
        Session => "Firmware loader startup",
        /// Firmware command response.
        Response => "Firmware command response",
        /// Percentage accumulator readback.
        Accumulator => "Percentage accumulator readback",
        /// Gauge firmware boot.
        Boot => "Gauge firmware boot",
        /// Gauge data ready.
        Ready => "Gauge data ready",
        /// Battery model load.
        Load => "Battery model load",
        /// Power-on indication clear.
        Reset => "Power-on indication clear",
    }
    /// Request errors.
    pub enum Invalid {
        /// Incompatible paths, missing output or duplicate signal.
        Route => "Invalid power path",
        /// Truncated, misaligned or incompatible image.
        Image => "Invalid firmware image",
        /// Conflicting target addresses or invalid update timing.
        Service => "Invalid PMIC service configuration",
        /// Unrepresentable comparator or counter setting.
        Droop => "Invalid droop configuration",
        /// Invalid trigger mask, count or sample buffer.
        Capture => "Invalid capture configuration or buffer",
        /// Mask contains reserved bits.
        Mask => "Reserved interrupt mask bits",
        /// Function outside the required state.
        State => "Function outside the required state",
        /// Invalid SGPIO configuration.
        Pin => "Invalid SGPIO configuration",
        /// Invalid storage range.
        Range => "Invalid storage range",
        /// Unrepresentable charge limits.
        Limits => "Unrepresentable charge limits",
        /// Failed checksum or invalid learned state.
        Record => "Invalid learned state",
        /// Invalid battery model parameters.
        Model => "Invalid battery model parameters",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported PMIC ID.
        Id(u8) => "PMIC ID {:#x}",
        /// Incompatible power path.
        Mode(u8) => "Power path {:#x}",
        /// Gauge firmware version unavailable.
        Firmware => "Gauge firmware version unavailable",
    }
    /// Device faults.
    pub enum Fault {
        /// NVMEM read or write error.
        Storage(hw::Kind) => "Learned state storage {:?}",
        /// Failed to drive an output.
        Output(hw::Kind) => "Power control output {:?}",
        /// Charging inhibited by current protection.
        Overcurrent => "Overcurrent limit exceeded",
        /// Firmware validation or command error.
        Response(u8) => "Firmware status {:#x}",
        /// Failed storage readback, secure status or CRC.
        Verification => "Failed storage or firmware verification",
        /// Post-reset version did not match the selected image.
        Version => "Firmware version mismatch",
        /// Gauge timer failed to progress.
        Timer => "Gauge timer stopped",
        /// Invalid monitor start pointer or sample count.
        Capture => "Invalid sample metadata",
        /// I²C adapter failure.
        Bus(i2c::ErrorKind) => "I²C {:?}",
        /// Readback mismatch.
        Mismatch(u8) => "Readback mismatch at {:#x}",
        /// Battery model readback failed.
        Model => "Battery model readback failed",
        /// Battery model reload required.
        Reset => "Battery model reload required",
        /// Battery disconnected.
        Missing => "Battery disconnected",
        /// Selected input unavailable.
        Source => "Selected input unavailable",
        /// Charge or cycle counter overflow.
        Counter => "Charge or cycle counter overflow",
    }
}
pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
