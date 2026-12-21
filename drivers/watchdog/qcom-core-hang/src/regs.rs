//! Register pairs and CPU monitor fields.
//! Linux drivers/soc/qcom/core_hang_detect.c, PMU_MUX_MASK_BITS,
//! PMU_MUX_OFFSET, ENABLE_OFFSET and msm_hang_detect_probe.
use crate::{Invalid, Result};

/// Firmware-owned physical register locations for one CPU.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Registers {
    /// Threshold word.
    pub threshold: u64,
    /// PMU mux and enable word.
    pub config: u64,
}

impl Registers {
    /// A register must occupy its own aligned 32-bit word.
    #[must_use]
    pub const fn valid(self) -> bool {
        self.threshold != 0
            && self.config != 0
            && self.threshold.is_multiple_of(4)
            && self.config.is_multiple_of(4)
            && self.config != self.threshold
    }
    /// Check for shared words across CPU entries.
    #[must_use]
    pub const fn overlaps(self, other: Self) -> bool {
        self.threshold == other.threshold
            || self.threshold == other.config
            || self.config == other.threshold
            || self.config == other.config
    }
}

hw::bitfield! {
 /// Monitor control. Preserve every unowned field on each update.
 pub struct Control(u32) {
    /// Enable the core monitor.
    ENABLE:[1],
    /// Event input multiplexer.
    PMU_MUX:[4..8],
 }
}

/// Request to change any subset of the monitor settings.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Change {
    /// New nonzero threshold.
    pub threshold: Option<u32>,
    /// New four-bit PMU selector.
    pub event: Option<u8>,
    /// Arm or disarm.
    pub enabled: Option<bool>,
}

/// Per-core monitor settings.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Settings {
    /// Raw threshold, including an inherited zero.
    pub threshold: u32,
    /// Selected PMU event.
    pub event: u8,
    /// Current detector enable.
    pub enabled: bool,
}

impl Settings {
    /// Read both owned fields.
    #[inline]
    #[must_use]
    pub const fn decode(control: Control, threshold: u32) -> Self {
        Self {
            threshold,
            event: control.get(Control::PMU_MUX) as u8,
            enabled: control.is_set(Control::ENABLE),
        }
    }
    /// Form the requested configuration, retaining all unrelated fields.
    /// PMU_EVENT_MAX in the kernel is larger than PMU_MUX_MASK_BITS.
    /// Reject a selector that would spill into bit eight.
    #[inline]
    pub const fn encode(self, base: Control) -> Result<Control> {
        if self.event > 15 {
            return Err(crate::Error::Invalid(Invalid::Event));
        }
        Ok(base
            .with(Control::PMU_MUX, self.event as u32)
            .with(Control::ENABLE, self.enabled as u32))
    }
    /// Validate the entire target before any monitor is modified.
    #[inline]
    pub fn changed(self, c: Change) -> Result<Self> {
        if c == Change::default() {
            return Err(Invalid::Empty.into());
        }
        if c.threshold == Some(0) {
            return Err(Invalid::Threshold.into());
        }
        let next = Self {
            threshold: c.threshold.unwrap_or(self.threshold),
            event: c.event.unwrap_or(self.event),
            enabled: c.enabled.unwrap_or(self.enabled),
        };
        if next.event > 15 {
            return Err(Invalid::Event.into());
        }
        if next.enabled && next.threshold == 0 {
            return Err(Invalid::Threshold.into());
        }
        Ok(next)
    }
}
