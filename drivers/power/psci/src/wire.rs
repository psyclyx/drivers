//! PSCI standard owner function IDs, argument widths and status values.
//! Arm DEN0022E section 5. linux: include/uapi/linux/psci.h.
use crate::{Cpu, Fault, Invalid, Result, Unsupported};
use smccc::{Function, Kind, Registers, Width, owner};

/// AArch64 native PSCI calls in function number order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Operation {
    /// Discover the PSCI revision.
    Version,
    /// Enter a platform-defined idle state.
    CpuSuspend,
    /// Offline the calling CPU.
    CpuOff,
    /// Start another CPU.
    CpuOn,
    /// Query a topology group.
    AffinityInfo,
    /// Move a uniprocessor Trusted OS.
    Migrate,
    /// Discover Trusted OS residency.
    MigrateInfoType,
    /// Discover the resident CPU.
    MigrateInfoUpCpu,
    /// Power down.
    SystemOff,
    /// Cold reboot.
    SystemReset,
    /// Query the implementation of a function.
    Features,
    /// Wait for a CPU_ON.
    CpuFreeze,
    /// Enter the firmware default idle state.
    CpuDefaultSuspend,
    /// Sample the physical state of a node.
    NodeHwState,
    /// Suspend to RAM.
    SystemSuspend,
    /// Select power coordination.
    SetSuspendMode,
    /// Query microseconds in a state.
    StatResidency,
    /// Query the number of state entries.
    StatCount,
    /// Architectural warm or implementation-defined reset.
    SystemReset2,
    /// Control memory scrubbing across cold resets.
    MemProtect,
    /// Query the scrubbed memory region.
    MemProtectCheckRange,
}

impl Operation {
    /// All native operations through PSCI 1.2.
    pub const ALL: [Self; 21] = [
        Self::Version,
        Self::CpuSuspend,
        Self::CpuOff,
        Self::CpuOn,
        Self::AffinityInfo,
        Self::Migrate,
        Self::MigrateInfoType,
        Self::MigrateInfoUpCpu,
        Self::SystemOff,
        Self::SystemReset,
        Self::Features,
        Self::CpuFreeze,
        Self::CpuDefaultSuspend,
        Self::NodeHwState,
        Self::SystemSuspend,
        Self::SetSuspendMode,
        Self::StatResidency,
        Self::StatCount,
        Self::SystemReset2,
        Self::MemProtect,
        Self::MemProtectCheckRange,
    ];
    /// SMC64 when the specification defines a 64-bit version.
    #[must_use]
    pub const fn function(self) -> Function {
        let width = match self {
            Self::CpuSuspend
            | Self::CpuOn
            | Self::AffinityInfo
            | Self::Migrate
            | Self::MigrateInfoUpCpu
            | Self::CpuDefaultSuspend
            | Self::NodeHwState
            | Self::SystemSuspend
            | Self::StatResidency
            | Self::StatCount
            | Self::SystemReset2
            | Self::MemProtectCheckRange => Width::Smc64,
            _ => Width::Smc32,
        };
        Function::new(Kind::Fast, width, owner::STANDARD, self as u16).unwrap()
    }
    /// Pack a0 through a3, zeroing unused registers and any undefined
    /// high halves of narrow parameters.
    #[inline]
    #[must_use]
    pub const fn frame(self, args: [u64; 3]) -> Registers {
        self.function()
            .frame([args[0], args[1], args[2], 0, 0, 0, 0])
    }
    /// Parse a native function ID, including calling convention and owner.
    #[must_use]
    pub const fn parse(id: u32) -> Option<Self> {
        let index = (id & 0xffff) as usize;
        if index < Self::ALL.len() && Self::ALL[index].function().raw() == id {
            Some(Self::ALL[index])
        } else {
            None
        }
    }
    /// Interpret a signed return, never a residency or count.
    #[inline]
    pub fn status(self, word: u64) -> Result<u64> {
        let code = match self.function().width() {
            Width::Smc32 => i64::from(word as i32),
            Width::Smc64 => word.cast_signed(),
        };
        match code {
            0.. => Ok(code.cast_unsigned()),
            -1 => Err(Unsupported::Function(self.function().raw()).into()),
            -2 => Err(Invalid::Parameters.into()),
            -3 => Err(Fault::Denied.into()),
            -4 => Err(Fault::AlreadyOn.into()),
            -5 => Err(Fault::OnPending.into()),
            -6 => Err(Fault::Internal.into()),
            -7 => Err(Fault::NotPresent.into()),
            -8 => Err(Fault::Disabled.into()),
            -9 => Err(Invalid::Address.into()),
            n => Err(Fault::Status(n).into()),
        }
    }
    pub(crate) const fn bit(self) -> u32 {
        1 << (self as u16)
    }
}
/// Logical state reported by AFFINITY_INFO.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Affinity {
    /// Online.
    On,
    /// Offline.
    Off,
    /// Start in progress.
    Pending,
}

/// Physical state reported by NODE_HW_STATE.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hardware {
    /// Operational.
    On,
    /// Powered down.
    Off,
    /// Retained.
    Standby,
}

/// CPU_SUSPEND coordination mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Mode {
    /// Firmware coordinates shared domains.
    Platform,
    /// OS coordinates shared domains.
    Os,
}

/// Trusted OS placement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Residency {
    /// No migration interface.
    Unavailable,
    /// Multiprocessor Trusted OS.
    Multiple,
    /// Uniprocessor Trusted OS.
    Single {
        /// Current processor.
        cpu: Cpu,
        /// Can transfer to another CPU.
        migratable: bool,
    },
}
/// Reset type for SYSTEM_RESET2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reset {
    /// SYSTEM_WARM_RESET. Cookie reserved.
    Warm,
    /// An implementation-defined reset.
    Vendor {
        /// Lower 31 bits of reset_type.
        kind: u32,
        /// Firmware cookie.
        cookie: u64,
    },
}
impl Reset {
    /// Validate and encode type and cookie.
    #[must_use]
    pub const fn encode(self) -> Option<[u64; 3]> {
        match self {
            Self::Warm => Some([0; 3]),
            Self::Vendor { kind, cookie } if kind < 1 << 31 => {
                Some([(kind | 1 << 31) as u64, cookie, 0])
            }
            Self::Vendor { .. } => None,
        }
    }
}
