//! Invalid configuration, power votes and PLL failures.
use crate::Resource;
hw::errors! {
    /// Bounded checks.
    pub enum Wait {
        /// Calibration at power up.
        Ready => "QUSB2 core ready",
        /// Lock after the PLL override pulse.
        Lock => "QUSB2 PLL lock",
        /// A secondary cleanup failure.
        Release => "QUSB2 resource unwind",
    }
    /// Inputs and lifecycle.
    pub enum Invalid {
        /// An unaligned, read-only or out-of-window offset.
        Register(usize) => "invalid tuning register {:#x}",
        /// Consumer has not stopped or the PHY is not running.
        State => "wrong PHY state",
    }
    /// Resources already in use.
    pub enum Unsupported {
        /// The hardware debugger owns the transceiver.
        Debugger => "embedded USB debugger active",
    }
    /// Hardware failures.
    pub enum Fault {
        /// An atomic resource change failed.
        Resource { resource: Resource, enable:bool } => "resource {resource:?} enable={enable} failed",
        /// A read-back did not match the requested bits.
        Readback { offset:usize, wanted:u32, got:u32 } => "register {offset:#x} wanted {wanted:#x}, got {got:#x}",
    }
}
