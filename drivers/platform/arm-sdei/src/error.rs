//! Controller errors.
use crate::Status;
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Wrong controller state.
        State => "wrong controller state",
        /// CPU number over 63.
        Cpu(u8) => "invalid CPU {}",
        /// The controller does not have this event, or already has it.
        Event(u32) => "invalid event {:#x}",
        /// All places for events are in use.
        Full => "too many events",
        /// Only registers 0 to 17 are saved by the firmware.
        Register(u8) => "register x{} is not in the event context",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// The firmware has no SDEI, or not this function of it.
        Function => "SDEI function not supported",
        /// Another major version.
        Version(u16) => "SDEI version {}",
    }
    /// Failures of the firmware.
    pub enum Fault {
        /// It refused the call.
        Refused(Status) => "SDEI call refused: {}",
        /// The call to the firmware itself failed.
        Conduit(hw::Kind) => "SDEI conduit failed: {:?}",
    }
}
