//! CAL power-domain trusted context service and CPU power hints.
use crate::{Invalid, Result, error::access, mapping::latch, regs::CPU_INFORM};
use hw::Reg;
use smccc::Registers;
use syscon::Syscon;
/// SMC_CMD_PREPARE_PD_ONOFF, RUNTIME_PM_TZPC_GROUP.
/// linux: exynos-pd_el3.c, exynos_pd_tz_save and exynos_pd_tz_restore.
pub const fn tzpc(id: u32, restore: bool) -> Registers {
    [0x8200_0410, restore as u64, id as u64, 2, 0, 0, 0, 0]
}
/// Firmware CPU_INFORM values from flexpmu_cal_define_zuma.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Hint {
    /// Normal operation or clear.
    C1,
    /// Core power down.
    C2,
    /// Cluster power down.
    Cluster,
    /// System idle.
    Sicd,
    /// Suspend to RAM.
    Sleep,
    /// Suspend with SLC monitoring.
    SlcMonitor,
    /// Suspend with HSI1 active.
    Hsi1,
    /// Stop.
    Stop,
}
impl Hint {
    /// linux: pmucal_is_lastcore_detecting.
    pub const fn last_core(self) -> bool {
        matches!(self, Self::Cluster | Self::Sicd)
    }
}
/// Firmware status and inform slots. The host supplies the CPU mapping.
/// This allows remapping when the populated cores differ from the full die.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cpu {
    /// PMU_CPU_STATUS.
    pub status: Reg<u32>,
    /// SYSIP_DAT slot used for the power hint.
    pub inform: Reg<u32>,
}
impl Cpu {
    /// Bind a hardware core slot and an independently selected inform slot.
    pub const fn new(core: u8, slot: u8) -> Option<Self> {
        if slot > 8 || core > 8 {
            return None;
        }
        let offset = match core {
            0..=3 => 0x1004,
            4..=7 => 0x1304,
            _ => 0x1604,
        } + (core as usize % 4) * 0x80;
        Some(Self {
            status: Reg::new(offset),
            inform: CPU_INFORM.at(slot as usize, 4),
        })
    }
    /// Verify a pair passed through a public descriptor.
    #[must_use]
    pub fn valid(self) -> bool {
        let slot = self.inform.offset.wrapping_sub(CPU_INFORM.offset) / 4;
        slot < 9 && (0..=8).any(|core| Self::new(core, slot as u8) == Some(self))
    }
    /// linux: pmucal_is_lastcore_detecting. A powered-off peer no longer
    /// participates in the firmware's last-core decision.
    pub fn detecting(self, p: &impl Syscon) -> Result<bool> {
        let hint = self.hint(p)?;
        Ok(hint.last_core() && self.powered(p)?)
    }
    /// Local power request acknowledged.
    pub fn powered(self, p: &impl Syscon) -> Result<bool> {
        Ok(p.status(self.status).map_err(access)? & 1 != 0)
    }
    /// Set the idle state. Use `Hint::C1` to clear it after waking.
    pub fn set(self, p: &mut impl Syscon, hint: Hint) -> Result<()> {
        latch(p, self.inform, hint as u32)
    }
    /// Retrieve a known power hint.
    pub fn hint(self, p: &impl Syscon) -> Result<Hint> {
        let code = p.status(self.inform).map_err(access)?;
        [
            Hint::C1,
            Hint::C2,
            Hint::Cluster,
            Hint::Sicd,
            Hint::Sleep,
            Hint::SlcMonitor,
            Hint::Hsi1,
            Hint::Stop,
        ]
        .get(code as usize)
        .copied()
        .ok_or(Invalid::Hint(code).into())
    }
}
