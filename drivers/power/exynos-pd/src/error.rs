//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Domain power on.
        On => "Domain power on",
        /// Domain power off.
        Off => "Domain power off",
        /// Retained PLL lock.
        Lock => "Retained PLL lock",
    }
    /// Request errors.
    pub enum Invalid {
        /// Window too short.
        Short(crate::Unit) => "Short {:?}",
        /// Missing register window.
        Missing(crate::Unit) => "Missing {:?}",
        /// Duplicated register window.
        Duplicate(crate::Unit) => "Duplicate {:?}",
        /// Insufficient context storage.
        Storage(usize) => "Requires {} context words",
        /// Unexpected lifecycle state or opposite transition pending.
        State => "Unexpected lifecycle state or opposite transition pending",
        /// TCXO startup count exceeds its field.
        Timing => "TCXO duration",
        /// CPU outside the online mask, already idle or missing an active vote.
        Cpu(usize) => "Invalid idle CPU {}",
        /// Overlapping, absent or duplicate CPU assignments.
        Topology => "Invalid CPU power topology",
        /// Blocked by a live CPU, activity vote, pending work or CP state.
        Busy => "Low power blocked",
        /// Unknown power-mode hint.
        Hint(u32) => "Power hint {}",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// CPU suspend state is incompatible with the provider.
        Format => "Unsupported PSCI state format",
        /// Unsupported sleep mode.
        Mode => "Unsupported sleep mode",
    }
    /// Device faults.
    pub enum Fault {
        /// Register or firmware service error.
        Transport(hw::Kind) => "Transport {:?}",
        /// Firmware rejected a power transition.
        Firmware(i32) => "TZPC status {}",
        /// CPU or wake latch did not accept a protected write.
        Readback(usize) => "PMU latch {:#x}",
        /// Unexpected power state during retention.
        Changed => "Unexpected power state during retention",
    }
}
pub(crate) fn access(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        kind => Fault::Transport(kind).into(),
    }
}
