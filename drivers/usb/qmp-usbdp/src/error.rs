//! Typed configuration, resource, timeout and status failures.
use crate::Resource;
hw::errors! {
    /// Bounded checks.
    pub enum Wait {
        /// USB PCS readiness.
        Usb => "USB PHYSTATUS to fall",
        /// DP PLL lock.
        DpPll => "DP common ready",
        /// DP port initial lock and recalibration.
        DpReady => "DP port ready",
        /// Secondary resource failure while unwinding.
        Release => "QMP resources released",
    }
    /// Invalid local arguments or lifecycle.
    pub enum Invalid {
        /// Unaligned or out-of-window register in the USB program.
        Register(usize) => "invalid USB tuning register {:#x}",
        /// The built-in tables are for another PHY version.
        Program => "v3 tuning on another PHY version",
        /// Required PHY state is absent.
        State => "wrong QMP PHY state",
        /// Lane count invalid or does not fit the route.
        Lanes(usize) => "incorrect DP lane count {}",
        /// Drive request is not realizable.
        Drive => "invalid DP training request",
    }
    /// Resources held elsewhere.
    pub enum Unsupported {
        /// Joining another owner would disrupt the active DP mux.
        Route => "external DP mode or orientation mismatch",
        /// No DP tables for this PHY version.
        Dp => "DP on this PHY version",
    }
    /// Device and platform failures.
    pub enum Fault {
        /// A resource vote did not take effect.
        Resource { resource: Resource, enable:bool } => "resource {resource:?} enable={enable} failed",
        /// Control register write failed.
        Readback {offset:usize,wanted:u32,got:u32} => "register {offset:#x} wanted {wanted:#x}, got {got:#x}",
    }
}
