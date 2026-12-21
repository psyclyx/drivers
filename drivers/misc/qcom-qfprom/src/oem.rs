//! Read-only reports for the OEM configuration and anti-rollback words.
//!
//! linux: oplus_secure_common.c get_secureType and the serial binding
//! report. These fields describe the fuse configuration. They cannot
//! authenticate a running image or prove the outcome of the last boot.

/// Byte offsets in the caller's corrected QFPROM window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Words {
    /// OEM configuration word.
    pub config: u32,
    /// OEM anti-rollback word.
    pub anti: u32,
}

impl Words {
    /// Both locations must allow one aligned word access.
    pub(crate) fn valid(self, span: u32) -> bool {
        let fits = |offset| {
            u32::is_multiple_of(offset, 4) && crate::wire::range(span, offset, 4).is_some()
        };
        self.config != self.anti && fits(self.config) && fits(self.anti)
    }
}

/// OEM fuse stage reported by the Qualcomm path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    /// The configuration word is clear.
    Off,
    /// The configuration word is set and the anti-rollback word is clear.
    One,
    /// Both words are set.
    Two,
}

/// Serial binding report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Binding {
    /// No report for this stage on this platform.
    Unknown,
    /// Serial binding is reported as disabled.
    Off,
    /// Serial binding is reported as enabled.
    On,
}

impl Stage {
    /// Interpret whole words, including bits outside the low byte.
    pub const fn decode(config: u32, anti: u32) -> Self {
        match (config, anti) {
            (0, _) => Self::Off,
            (_, 0) => Self::One,
            _ => Self::Two,
        }
    }

    /// Pass `Some(value == enabled_value)` only for platforms implementing
    /// the separate override report. The override is outside this window.
    /// A mapping or read error there must be propagated by its owner.
    pub const fn binding(self, override_enabled: Option<bool>) -> Binding {
        match (self, override_enabled) {
            (Self::Two, None | Some(false)) => Binding::Off,
            (_, Some(_)) => Binding::On,
            (_, None) => Binding::Unknown,
        }
    }
}
