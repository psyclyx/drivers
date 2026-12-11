//! Downstream Port Containment (`pcie/dpc.c`) on a port with the DPC
//! capability: turn it on (`dpc_enable()`), read why it fired
//! (`dpc_process_error()`), and bring the link back (`dpc_reset_link()`).
//! When DPC triggers, the hardware has already taken the link down and
//! every function below is gone; recovery is: wait for the link to be
//! inactive, wait for the root port to finish (`RP_BUSY`), clear the
//! trigger, wait for the secondary bus.

use pure_hw::{Hal, PciConfig, log};

use crate::device::Device;
use crate::error::{Error, Reset, Unsupported};
use crate::regs::{
    PCI_EXP_DPC_CAP, PCI_EXP_DPC_CAP_RP_EXT, PCI_EXP_DPC_CTL, PCI_EXP_DPC_CTL_EN_FATAL,
    PCI_EXP_DPC_CTL_EN_MASK, PCI_EXP_DPC_CTL_INT_EN, PCI_EXP_DPC_RP_BUSY, PCI_EXP_DPC_SOURCE_ID,
    PCI_EXP_DPC_STATUS, PCI_EXP_DPC_STATUS_INTERRUPT, PCI_EXP_DPC_STATUS_TRIGGER,
};
use crate::wire::dpc::TriggerReason;

/// A containment event as `dpc_process_error()` reads it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DpcEvent {
    /// Why.
    pub reason: TriggerReason,
    /// `PCI_EXP_DPC_SOURCE_ID` when the reason carries one.
    pub source_id: Option<u16>,
    /// The raw `PCI_EXP_DPC_STATUS`.
    pub status: u16,
}

impl<C: PciConfig> Device<C> {
    /// `dpc_enable()`: clear a stale interrupt status, trigger on
    /// `ERR_FATAL` only (Linux's choice), interrupt on trigger.
    pub fn dpc_enable(&self) -> Result<(), Error> {
        let d = self.ext_at(|c| c.dpc, Unsupported::Dpc)?;
        let cfg = self.config();
        d.write16(cfg, PCI_EXP_DPC_STATUS, PCI_EXP_DPC_STATUS_INTERRUPT);
        d.clear_and_set16(
            cfg,
            PCI_EXP_DPC_CTL,
            PCI_EXP_DPC_CTL_EN_MASK,
            PCI_EXP_DPC_CTL_EN_FATAL | PCI_EXP_DPC_CTL_INT_EN,
        );
        Ok(())
    }

    /// `dpc_disable()`: no triggers, no interrupt.
    pub fn dpc_disable(&self) -> Result<(), Error> {
        let d = self.ext_at(|c| c.dpc, Unsupported::Dpc)?;
        d.clear_and_set16(
            self.config(),
            PCI_EXP_DPC_CTL,
            PCI_EXP_DPC_CTL_EN_MASK | PCI_EXP_DPC_CTL_INT_EN,
            0,
        );
        Ok(())
    }

    /// Has containment triggered? `None` if not (`dpc_handler()`'s
    /// first check); the interrupt status is acknowledged either way.
    pub fn dpc_poll(&self) -> Result<Option<DpcEvent>, Error> {
        let d = self.ext_at(|c| c.dpc, Unsupported::Dpc)?;
        let cfg = self.config();
        let status = d.read16(cfg, PCI_EXP_DPC_STATUS);
        if status == u16::MAX {
            return Err(Error::ControllerGone);
        }
        if status & PCI_EXP_DPC_STATUS_INTERRUPT != 0 {
            d.write16(cfg, PCI_EXP_DPC_STATUS, PCI_EXP_DPC_STATUS_INTERRUPT);
        }
        if status & PCI_EXP_DPC_STATUS_TRIGGER == 0 {
            return Ok(None);
        }
        let reason = TriggerReason::decode(status);
        Ok(Some(DpcEvent {
            reason,
            source_id: reason
                .has_source()
                .then(|| d.read16(cfg, PCI_EXP_DPC_SOURCE_ID)),
            status,
        }))
    }

    /// `dpc_reset_link()` on this port, then wait for `child` (the
    /// function 0 below) to answer. `RootPortBusy` if the root port's
    /// PIO handling never finished; the containment stays in force.
    pub async fn dpc_reset_link<H: Hal + ?Sized, D: PciConfig>(
        &self,
        hal: &H,
        child: Option<&Device<D>>,
    ) -> Result<(), Error> {
        let d = self.ext_at(|c| c.dpc, Unsupported::Dpc)?;
        let cfg = self.config();
        if self.wait_for_link(hal, false).await.is_err() {
            log!(
                hal,
                Info,
                "pci: {}: Data Link Layer Link Active not cleared in 1000 msec",
                self.bdf()
            );
        }
        if d.read16(cfg, PCI_EXP_DPC_CAP) & PCI_EXP_DPC_CAP_RP_EXT != 0 {
            // dpc_wait_rp_inactive()
            let t = self.timeouts();
            let r = pure_hw::wait_for(hal, t.dpc_rp_busy, t.dpc_rp_busy_poll, || {
                (d.read16(cfg, PCI_EXP_DPC_STATUS) & PCI_EXP_DPC_RP_BUSY == 0).then_some(())
            })
            .await;
            if r.is_err() {
                log!(hal, Warn, "pci: {}: root port still busy", self.bdf());
                return Err(Error::RootPortBusy);
            }
        }
        d.write16(cfg, PCI_EXP_DPC_STATUS, PCI_EXP_DPC_STATUS_TRIGGER);
        if let Some(c) = child {
            self.wait_for_secondary_bus(hal, c, Reset::Dpc).await
        } else {
            hal.sleep(self.timeouts().link_settle).await;
            Ok(())
        }
    }
}
