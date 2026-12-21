//! linux: get_cluster_id, psci_enter_sleep and us_to_ticks in lpm-levels.c.
use crate::{Invalid, Result, Unsupported, error::bus, regs::ARCH_TIMER_HZ};
use cpuidle::Timing;
use smccc::{
    Monitor,
    psci::{Entry, Format, Kind, PowerState, Suspend},
};
/// One CPU idle level. Index zero is WFI.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Level {
    /// Unshifted CPU state ID.
    pub id: u32,
    /// Entry loses CPU context.
    pub reset: bool,
    /// Switch from local to broadcast timer in idle.
    pub broadcast: bool,
    /// Idle timing.
    pub timing: Timing,
}

/// One parent mode. Index zero retains the default state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClusterLevel {
    /// Unshifted parent mode.
    pub id: u32,
    /// Minimum idle index required on every online CPU.
    pub min_child: u8,
    /// Require RPM sleep and MPM wake handoff.
    pub notify: bool,
    /// Shared timing.
    pub timing: Timing,
}

/// Field assignment in Qualcomm's extended PSCI StateID.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Encoding {
    /// Bit position of the parent mode.
    pub shift: u8,
    /// Unshifted parent mode mask.
    pub mask: u32,
}

impl Encoding {
    /// The affinity level occupies bits 25:24. Reject mode truncation
    /// and overlapping CPU, shared and affinity fields.
    #[must_use]
    #[inline]
    pub const fn valid(self) -> bool {
        self.shift < 24 && self.mask <= (0x00ff_ffff >> self.shift)
    }
    /// Construct the suspend argument for a non-WFI CPU state. Supply
    /// the cluster ID only when leaving its default state.
    #[must_use]
    #[inline]
    pub const fn power(self, level: Level, parent: Option<u32>) -> Option<PowerState> {
        if !self.valid() || level.id >= 1 << 24 || level.id & (self.mask << self.shift) != 0 {
            return None;
        }
        let shared = match parent {
            Some(id) if id & !self.mask == 0 => {
                (id << self.shift) | (((self.shift != 0) as u32) << 24)
            }
            Some(_) => return None,
            None => 0,
        };
        Some(PowerState {
            id: level.id | shared,
            level: 0,
            kind: if level.reset {
                Kind::PowerDown
            } else {
                Kind::Standby
            },
        })
    }
}
/// RIMPS relative value. Round down and saturate long sleeps at the
/// largest hardware interval, keeping the wakeup no later than requested.
#[inline]
#[must_use]
pub fn ticks(ns: u64) -> u32 {
    hw::time::elapsed_ticks(hw::time::ns(ns), ARCH_TIMER_HZ).unwrap_or(u32::MAX)
}
/// One local entry. Execute after releasing the domain lock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Instruction {
    /// Shallow idle, caller supplies the architectural instruction.
    Wfi,
    /// Firmware power-state request.
    Suspend(PowerState),
}
impl Instruction {
    /// linux: psci_enter_sleep. The caller keeps the entry trampoline
    /// mapped and supplies a resume address exactly for power-down.
    #[inline]
    pub fn run<M: Monitor + ?Sized>(
        self,
        p: &impl Suspend<M>,
        m: &mut M,
        entry: Option<Entry>,
        wfi: impl FnOnce(),
    ) -> Result<()> {
        match self {
            Self::Wfi if entry.is_none() => {
                wfi();
                Ok(())
            }
            Self::Wfi => Err(Invalid::Entry.into()),
            Self::Suspend(power) => {
                if p.format() != Some(Format::Extended) {
                    return Err(Unsupported::Format.into());
                }
                if entry.is_some() != (power.kind == Kind::PowerDown) {
                    return Err(Invalid::Entry.into());
                }
                p.suspend(m, power, entry).map_err(bus)
            }
        }
    }
}
