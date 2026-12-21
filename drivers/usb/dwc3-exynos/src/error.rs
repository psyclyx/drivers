//! Integration errors.
use crate::Resource;
hw::errors! {
    /// Secondary error reporting.
    pub enum Wait {
        /// Undoing an incomplete transition.
        Release => "Exynos USB resource unwind",
    }
    /// Caller errors.
    pub enum Invalid {
        /// Operation cannot run in the current state or role.
        State => "wrong USB wrapper state or role",
        /// There must be at least one data or display consumer.
        Empty => "no consumer in USB allocation",
        /// Unsupported speed limit.
        Speed => "unsupported USB maximum speed",
        /// Timeout or frame adjustment is too wide.
        Field => "USB setting exceeds field width",
        /// Wake request requires an unavailable path.
        Wake => "wake assistance unavailable",
        /// A child requires the active link.
        Busy => "a USB device cannot autosuspend",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// DWC USB 3.0 and 3.1 are recognized.
        Core { id:u32 } => "unknown DWC3 core {id:#x}",
        /// The IP has a fixed role.
        Role { mode:u32 } => "incompatible DWC3 mode {mode}",
    }
    /// Hardware and resource failures.
    pub enum Fault {
        /// Rejected by the owner.
        Resource { resource:Resource, enable:bool } => "resource {resource:?} enable={enable} failed",
        /// A control field did not latch.
        Readback { offset:usize, wanted:u32, got:u32 } => "register {offset:#x} wanted {wanted:#x}, got {got:#x}",
    }
}
