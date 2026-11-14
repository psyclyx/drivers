//! Errors shared by every driver.

/// A bounded wait elapsed without the awaited condition becoming true.
///
/// Carries the deadline that was missed so the caller can report how long
/// it waited. Drivers wrap this in their own error enum.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeout {
    /// How long the driver was prepared to wait.
    pub after: core::time::Duration,
}

impl core::fmt::Display for Timeout {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "timed out after {:?}", self.after)
    }
}

impl core::error::Error for Timeout {}
