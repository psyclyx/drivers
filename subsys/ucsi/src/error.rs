//! Command, transport and firmware errors.
use crate::ErrorStatus;
hw::errors! {
    /// Bounded waits and discarded results.
    pub enum Wait{
        /// Platform reset indication.
        Reset=>"UCSI reset",
        /// Command or acknowledgement completion.
        Command=>"UCSI command completion",
        /// Change reported for a connector that does not exist.
        Connector=>"UCSI connector number",
        /// Notifications disabled during shutdown.
        Quiet=>"UCSI notification shutdown",
    }
    /// Caller errors.
    pub enum Invalid{
        /// Not started, or a command was cancelled.
        State=>"UCSI is not ready for a command",
        /// Connector outside the reported range.
        Connector(u8)=>"invalid UCSI connector {}",
        /// Response buffer larger than the interface.
        Length(usize)=>"invalid UCSI data length {}",
        /// Power object window outside seven objects.
        Objects=>"invalid UCSI power object range",
    }
    /// Missing firmware features.
    pub enum Unsupported{
        /// Interface revision.
        Version(u16)=>"unsupported UCSI version {:#06x}",
        /// Firmware rejected the command.
        Command(u8)=>"UCSI command {:#x} is not supported",
        /// Feature bit not set in the capability.
        Feature(u16)=>"UCSI feature {:#x} is not offered",
    }
    /// Firmware or transport failures.
    pub enum Fault{
        /// Mailbox failure.
        Transport(hw::Kind)=>"UCSI transport {:?}",
        /// Firmware still busy. The command was cancelled.
        Busy=>"UCSI firmware is busy",
        /// Completion without the completion bit.
        Protocol=>"invalid UCSI completion",
        /// No connectors reported.
        Empty=>"UCSI reports no connectors",
        /// Decoded error status of the last command.
        Command(ErrorStatus)=>"UCSI command failed {:?}",
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Transport(k).into(),
    }
}
