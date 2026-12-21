//! Interface-scoped MLO and EHT station iovars.
use super::{Completion, Session};
use crate::{
    Invalid, Result,
    wire::wl::{Request, mlo},
};
use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep};

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, H: Barrier + Diag + Sleep + ?Sized, N: FnMut(Completion)>
    Session<'_, '_, M, B, D, H, N>
{
    /// Probe firmware support before supplying any multi-link configuration.
    /// Older branches can reject the iovar altogether.
    pub async fn mlo_capabilities(&mut self) -> Result<mlo::Capabilities> {
        let bytes = self
            .read::<8>(Request::get("mlo", &mlo::CAPABILITIES))
            .await?;
        mlo::Capabilities::parse(&bytes)
    }
    /// Read current firmware EHT features. Bit two inhibits station EHT.
    pub async fn eht_features(&mut self) -> Result<u32> {
        Ok(u32::from_le_bytes(
            self.read(Request::get("eht", &mlo::EHT)).await?,
        ))
    }
    /// Toggle just station EHT before joining. Serialize with other feature
    /// updates. If interrupted, drain the control first, then re-read.
    pub async fn station_eht(&mut self, enabled: bool) -> Result<()> {
        let current = self.eht_features().await?;
        let wanted = mlo::station_eht(current, enabled);
        if wanted != current {
            let mut update = [2, 0, 4, 0, 0, 0, 0, 0];
            update[4..].copy_from_slice(&wanted.to_le_bytes());
            self.set(Request::set("eht", &update)).await?;
        }
        Ok(())
    }
    /// Apply or withdraw automatic MLO link selection on the station
    /// interface before joining. The host checks security compatibility,
    /// regulatory and EHT policy. Configuration persists across a failed join.
    pub async fn configure_mlo(&mut self, config: mlo::Config, enable: bool) -> Result<()> {
        let mut arg = [0; mlo::CONFIG_BYTES];
        let size = config.encode(enable, &mut arg)?;
        self.set(Request::set("mlo", &arg[..size])).await
    }
    /// Read current beacon and data routing before changing it.
    pub async fn mlo_active(&mut self) -> Result<mlo::Active> {
        let [policy] = self.read(Request::get("mlo", &mlo::ACTIVE)).await?;
        mlo::Active::parse(policy)
    }
    /// Select beacon and data routing. Save the original setting when
    /// temporarily switching to single-link operation.
    pub async fn set_mlo_active(&mut self, policy: mlo::Active) -> Result<()> {
        self.set(Request::set("mlo", &policy.encode())).await
    }
    /// Refresh link peers, channels and power after a successful join,
    /// roam or reconfiguration. Use the same interface and BSS as the
    /// event owner. Failures leave its last valid snapshot intact.
    pub async fn mlo_status(&mut self, station: &mut mlo::Station) -> Result<()> {
        let route = station.device();
        if self.interface != route.interface || self.bss != u32::from(route.bss) {
            return Err(Invalid::Command.into());
        }
        let mut status = [0; mlo::STATUS_BYTES];
        let len = self
            .command(Request::get("mlo", &mlo::STATUS), &mut status)
            .await?;
        station.refresh(&status[..len])
    }
}
