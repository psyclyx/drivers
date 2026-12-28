//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Remote processor readiness.
        Ready => "Remote processor readiness",
        /// Force-stop acknowledgment.
        Stop => "Force-stop acknowledgment",
        /// Answer to a ping.
        Pong => "Answer to a ping",
        /// Modem memory release.
        Decrypt => "Modem memory release",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in the current state.
        State => "Operation invalid in the current state",
        /// Invalid, overlapping or insufficient physical memory.
        Window => "Invalid, overlapping or insufficient physical memory",
        /// Missing segment destination.
        Segment(u16) => "Missing physical window for segment {}",
        /// Invalid image metadata.
        Metadata(mdt::Error) => "MDT error {:?}",
        /// Missing, unaligned or undersized scratch memory.
        Scratch => "Missing, unaligned or undersized scratch memory",
        /// Invalid or conflicting VM number.
        Vm => "Invalid or conflicting VM number",
        /// Secure monitor outcome unresolved.
        Uncertain => "Secure monitor outcome unresolved",
        /// Invalid PIL record or table full.
        Record => "Invalid PIL record or table full",
        /// Invalid clock or regulator profile.
        Resources => "Invalid clock or regulator profile",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// No force-stop output.
        ForceStop => "No force-stop output",
        /// Sideband without a ping output.
        Ping => "Sideband without a ping output",
    }
    /// Device faults.
    pub enum Fault {
        /// Firmware status.
        Service(u64) => "Secure status {:#x}",
        /// Secure transport failure.
        Transport(hw::Kind) => "Secure transport {:?}",
        /// Power vote failed.
        Power(hw::Kind) => "Power vote {:?}",
        /// Sideband transport failure.
        Signals(hw::Kind) => "Signal transport {:?}",
        /// Remote fatal error.
        Fatal => "Remote fatal error",
        /// Remote watchdog expired.
        Watchdog => "Remote watchdog expired",
        /// PIL record readback mismatch.
        Record => "PIL record readback mismatch",
        /// Cleanup failed after boot error.
        Cleanup(hw::Kind) => "Cleanup failure {:?}",
    }
}

use hw::error::BusError;
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const WINDOW: Error = Error::Invalid(Invalid::Window);
pub(crate) const SCRATCH: Error = Error::Invalid(Invalid::Scratch);
pub(crate) fn transport(e: impl BusError, kind: fn(hw::Kind) -> Fault) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(kind(k)),
    }
}
pub(crate) fn signals(e: impl BusError) -> Error {
    transport(e, Fault::Signals)
}
pub(crate) fn power(e: impl BusError) -> Error {
    transport(e, Fault::Power)
}
