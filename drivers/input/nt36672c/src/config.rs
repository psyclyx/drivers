//! Caller-selected bounds for reset, boot and host command handling.
use core::time::Duration;
use hw::{Bound, time::ms};
/// Controller settling intervals and polling bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// From the engineering reset to the release of the reset line.
    pub release: Duration,
    /// Bootloader reset delay.
    pub reset: Duration,
    /// Delay before another chip identification attempt.
    pub trim: Duration,
    /// Boot ready settling interval.
    pub start: Duration,
    /// Time to reach RESET_STATE_INIT after initial delay.
    pub boot: Bound,
    /// Host mailbox completion and reissue interval.
    pub command: Bound,
    /// Display bridge idle reset.
    pub idle: Duration,
    /// F2C request enable clear.
    pub display: Bound,
    /// Inactivity interval after a firmware recovery indication.
    pub esd: Duration,
}

impl Timeouts {
    /// Vendor Linux timings.
    pub const LINUX: Self = Self {
        release: ms(1),
        reset: ms(5),
        trim: ms(10),
        start: ms(5),
        boot: Bound::new(ms(100), ms(10)),
        command: Bound::new(ms(80), ms(20)),
        idle: ms(15),
        display: Bound::new(ms(20), ms(1)),
        esd: ms(2000),
    };
}
/// Additional attempts after the first one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Unrecognized chip ID.
    pub trim: u8,
    /// Boot did not reach ready state.
    pub download: u8,
    /// Inconsistent firmware version complement.
    pub info: u8,
    /// Unacknowledged host command.
    pub command: u8,
    /// Unsuccessful display bridge completion.
    pub display: u16,
}

impl Retries {
    /// Vendor Linux retry limits.
    pub const LINUX: Self = Self {
        trim: 4,
        download: 2,
        info: 3,
        command: 4,
        display: 1000,
    };
}
/// Host-controlled boot and runtime policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Settling intervals.
    pub timeouts: Timeouts,
    /// Retry policy.
    pub retries: Retries,
    /// Frame count for extended edge rejection commands.
    pub monitor_frames: u8,
}

impl Config {
    /// Reference behavior for a caller-supplied panel image.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
        retries: Retries::LINUX,
        monitor_frames: 40,
    };
}
