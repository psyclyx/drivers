//! Per-cluster MPMM settings for the firmware thermal governor.
//! linux: gs_get_mpmm_level, gs_get_mpmm_enable and
//! exynos_acpm_tmu_ipc_set_mpmm_enable. The policy switch chooses
//! firmware control. The enable byte selects individual cores.

use crate::{Error, Fault, Invalid, Result, Zone, wire::Op};
use hw::{Diag, Kind, Reg, Sleep, error::BusError};
use ipc::Rpc;
use syscon::Syscon;

hw::regs! {
    /// Read-only view of the cluster zero system registers.
    pub map SYSREG {
        /// Little cluster level.
        CLUSTER0_LIT_MPMM: u32 = 0x1408, unordered;
        /// Middle cluster level.
        CLUSTER0_MID_MPMM: u32 = 0x140c, unordered;
        /// Big cluster level.
        CLUSTER0_BIG_MPMM: u32 = 0x1410, unordered;
        /// Enable bits indexed by physical CPU.
        CLUSTER0_MPMMEN: u32 = 0x1414, unordered;
    }
}

/// CPU level register. The host identifies each cluster's thermal zone.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bank {
    /// Little cores.
    Little,
    /// Middle cores.
    Middle,
    /// Big cores.
    Big,
}
impl Bank {
    const fn level(self) -> Reg<u32> {
        match self {
            Self::Little => CLUSTER0_LIT_MPMM,
            Self::Middle => CLUSTER0_MID_MPMM,
            Self::Big => CLUSTER0_BIG_MPMM,
        }
    }
}
/// Mapping between the hardware CPU bitmap and a local IPC mask.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cluster {
    bank: Bank,
    mapped: u32,
    shift: u32,
}
/// Live hardware values when inspecting the current governor state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status {
    /// Hardware level word.
    pub level: u32,
    /// Enables in the same local order accepted by [`Zone::mpmm`].
    pub enabled: u8,
}
fn system(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::System(k).into(),
    }
}
impl Cluster {
    /// Use the CPU mask supplied for this thermal zone. All mapped
    /// positions must fit in a byte relative to the first mapped CPU.
    pub const fn new(bank: Bank, mapped: u32) -> Result<Self> {
        if mapped == 0 {
            return Err(Error::Invalid(Invalid::Governor));
        }
        let shift = mapped.trailing_zeros();
        if mapped >> shift > 0xff {
            return Err(Error::Invalid(Invalid::Governor));
        }
        Ok(Self {
            bank,
            mapped,
            shift,
        })
    }
    /// Convert a physical CPU subset to the enable byte for this zone.
    pub const fn local(self, selected: u32) -> Result<u8> {
        if selected & !self.mapped != 0 {
            return Err(Error::Invalid(Invalid::Governor));
        }
        Ok((selected >> self.shift) as u8)
    }
    /// Read the active setting after handoff or a rejected firmware
    /// request. The level and enables are separate hardware reads.
    pub fn status(self, sys: &(impl Syscon + ?Sized)) -> Result<Status> {
        let level = sys.read(self.bank.level()).map_err(system)?;
        let enabled = sys.status(CLUSTER0_MPMMEN).map_err(system)?;
        Ok(Status {
            level,
            enabled: self.local(enabled & self.mapped)?,
        })
    }
}
impl<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized> Zone<'_, B, H> {
    /// Program both thresholds before publishing the per-CPU enable
    /// mask. Bit zero addresses the first CPU mapped to the zone.
    /// These are hardware codes. Repeat the complete sequence after
    /// cancellation or a rejected command. Use [`Cluster::status`] to
    /// inspect the applied hardware state independently.
    pub async fn mpmm(&mut self, release: u16, throttle: u16, enabled: u8) -> Result<()> {
        self.set(Op::ClearLevel, u64::from(release)).await?;
        self.set(Op::ThrottleLevel, u64::from(throttle)).await?;
        self.send(Op::Mpmm, enabled, 0).await.map(|_| ())
    }
}
