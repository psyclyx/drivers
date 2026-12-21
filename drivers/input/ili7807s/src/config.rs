//! Firmware timing and protocol options. P5.x selects the coordinate
//! scale separately from the packet layout.
use crate::Resolution;
use core::time::Duration;
use hw::{Bound, time::ms};

/// Delays after writes are also required when multiple commands share
/// a single mode transition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Local DMA engine completion.
    pub crc: Bound,
    /// Quiet period after P5.x slave command writes.
    pub command: Duration,
    /// Firmware settle time after an application reset.
    pub startup: Duration,
    /// CDC application-ready polling.
    pub ready: Bound,
}
impl Timeouts {
    /// Linux delays, retaining the longer startup for older firmware.
    pub const LINUX: Self = Self {
        crc: Bound::new(ms(50), ms(1)),
        command: ms(1),
        startup: ms(100),
        ready: Bound::new(ms(200), ms(20)),
    };
}

/// Retries after the first attempt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Whole IRAM reloads with a dedicated reset pin.
    pub download: u8,
}
impl Retries {
    /// linux: ili_fw_upgrade, three attempts.
    pub const LINUX: Self = Self { download: 2 };
}

/// Host and panel settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Report format selected by the panel firmware.
    pub resolution: Resolution,
    /// Force sense-stop before sleep or gestures even on core 1.4.3+.
    pub stop_sense: bool,
    /// Settling and polling bounds.
    pub timeouts: Timeouts,
    /// Dedicated reset retry limits.
    pub retries: Retries,
}
impl Config {
    /// Standard resolution P5.x settings.
    pub const LINUX: Self = Self {
        resolution: Resolution::Standard,
        stop_sense: false,
        timeouts: Timeouts::LINUX,
        retries: Retries::LINUX,
    };
}
