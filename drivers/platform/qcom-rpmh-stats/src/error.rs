//! Errors.
hw::errors! {
    /// Wait labels. Nothing waits here but the mailbox.
    pub enum Wait {
        /// An answer of the mailbox.
        Mailbox => "the AOSS mailbox",
    }
    /// Request errors.
    pub enum Invalid {
        /// The line lies outside the log.
        Line => "log line",
    }
    /// Unknown firmware.
    pub enum Unsupported {
        /// Not the DDR statistics.
        Magic(u32) => "DDR statistics magic {:#x}",
        /// More DDR modes than the format has.
        Modes(u32) => "{} DDR modes",
        /// Unknown kind of violator log.
        Mode(u8) => "violator log of kind {:#x}",
        /// Timestamps of the log do not fit.
        Shift(u8) => "timestamps shifted by {}",
    }
    /// Device faults.
    pub enum Fault {
        /// The mailbox failed.
        Aoss(hw::Kind) => "AOSS channel {:?}",
        /// The record changed at every attempt to read it.
        Changing => "sleep record kept changing",
    }
}
pub(crate) fn fault(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Aoss(k)),
    }
}
