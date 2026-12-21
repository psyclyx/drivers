//! PSCI idle entry shared by system power coordinators.
//!
//! Firmware determines the power-state argument format through
//! PSCI_FEATURES(CPU_SUSPEND). The caller provides platform state IDs
//! and the resume trampoline. Arm DEN0022E, 5.4 and 5.15.
use crate::Monitor;
/// Encoding of the CPU_SUSPEND power_state argument.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// PSCI 0.2 format with explicit power level.
    Original,
    /// PSCI 1.0 extended StateID.
    Extended,
}

/// Context retention behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Execution resumes at the suspended call site.
    Standby,
    /// Firmware may enter the supplied resume address.
    PowerDown,
}

/// Decoded power state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PowerState {
    /// Platform-specific StateID.
    pub id: u32,
    /// Power state type.
    pub kind: Kind,
    /// Highest power level in the original encoding, zero in extended format.
    pub level: u8,
}

impl PowerState {
    /// Validate all reserved bits before interpreting the state.
    /// linux: psci_power_state_is_valid, psci_power_state_loses_context.
    #[inline]
    #[must_use]
    pub const fn decode(format: Format, word: u32) -> Option<Self> {
        let (id, level, kind) = match format {
            Format::Original if word & !0x0301_ffff == 0 => {
                (word & 0xffff, (word >> 24) as u8, word >> 16)
            }
            Format::Extended if word & !0x4fff_ffff == 0 => (word & 0x0fff_ffff, 0, word >> 30),
            _ => return None,
        };
        Some(Self {
            id,
            level,
            kind: if kind & 1 == 0 {
                Kind::Standby
            } else {
                Kind::PowerDown
            },
        })
    }
    /// Reject unrepresentable fields instead of masking them.
    #[inline]
    #[must_use]
    pub const fn encode(self, format: Format) -> Option<u32> {
        let down = matches!(self.kind, Kind::PowerDown) as u32;
        match format {
            Format::Original if self.level <= 3 && self.id <= 0xffff => {
                Some(self.id | down << 16 | (self.level as u32) << 24)
            }
            Format::Extended if self.level == 0 && self.id <= 0x0fff_ffff => {
                Some(self.id | down << 30)
            }
            _ => None,
        }
    }
}
/// AArch64 cold-start or resume trampoline and opaque x0 value.
/// The caller owns the physical mapping and cache maintenance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    address: u64,
    context: u64,
}
impl Entry {
    /// AArch64 execution starts on a four-byte boundary.
    #[must_use]
    pub const fn new(address: u64, context: u64) -> Option<Self> {
        if address.is_multiple_of(4) {
            Some(Self { address, context })
        } else {
            None
        }
    }
    /// Physical address with the MMU disabled.
    #[must_use]
    pub const fn address(self) -> u64 {
        self.address
    }
    /// Initial x0.
    #[must_use]
    pub const fn context(self) -> u64 {
        self.context
    }
}
/// A PSCI provider used from a platform idle controller.
/// Prepare, serialize and save CPU state in the host before entry.
pub trait Suspend<M: Monitor + ?Sized> {
    /// Provider error, separate from conduit status.
    type Error: hw::error::BusError;
    /// Negotiated argument format, absent when suspend is unavailable.
    fn format(&self) -> Option<Format>;
    /// Request a local low-power transition. A power-down needs a resume
    /// entry. Standby resumes normally and takes no entry.
    fn suspend(
        &self,
        m: &mut M,
        state: PowerState,
        entry: Option<Entry>,
    ) -> Result<(), Self::Error>;
}
