//! Invalid configuration, power votes and dropped writes.
use crate::Resource;
hw::errors! {
    /// Steps a diagnostic can name. The PHY has no status to wait for.
    pub enum Wait {
        /// A secondary cleanup failure.
        Release => "eUSB2 resource unwind",
    }
    /// Inputs and lifecycle.
    pub enum Invalid {
        /// An unaligned or out-of-window offset.
        Register(usize) => "invalid board register {:#x}",
        /// The call does not fit the current state.
        State => "wrong PHY state",
    }
    /// Boards this driver cannot run.
    pub enum Unsupported {
        /// The PLL has no divider setting for this rate.
        Reference(u32) => "reference clock of {} Hz",
    }
    /// Hardware failures.
    pub enum Fault {
        /// A resource change failed.
        Resource { resource: Resource, enable: bool } => "resource {resource:?} enable={enable} failed",
        /// A read-back did not match the requested bits.
        Readback { offset: usize, wanted: u32, got: u32 } => "register {offset:#x} wanted {wanted:#x}, got {got:#x}",
    }
}
