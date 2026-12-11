//! Downstream Port Containment (`pcie/dpc.c`) on a port with the DPC
//! capability: turn it on (`dpc_enable()`), read why it fired
//! (`dpc_process_error()`), and bring the link back (`dpc_reset_link()`).
//! When DPC triggers, the hardware has already taken the link down and
//! every function below is gone; recovery is: wait for the link to be
//! inactive, wait for the root port to finish (`RP_BUSY`), clear the
//! trigger, wait for the secondary bus.

use hw::pci::ConfigMmio;
use hw::{Diag, Field, PciConfig, Reg, Sleep, wait};

use crate::device::Device;
use crate::error::{Error, Reset, Unsupported, Wait};
use crate::regs::{
    PCI_EXP_DPC_CAP, PCI_EXP_DPC_CAP_RP_EXT, PCI_EXP_DPC_CTL, PCI_EXP_DPC_CTL_EN_FATAL,
    PCI_EXP_DPC_CTL_EN_MASK, PCI_EXP_DPC_CTL_INT_EN, PCI_EXP_DPC_RP_BUSY, PCI_EXP_DPC_SOURCE_ID,
    PCI_EXP_DPC_STATUS, PCI_EXP_DPC_STATUS_INTERRUPT, PCI_EXP_DPC_STATUS_TRIGGER,
};
use crate::wire::aer::RootError;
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
    pub fn take_dpc_irq(&self) -> Result<Option<DpcEvent>, Error> {
        let d = self.ext_at(|c| c.dpc, Unsupported::Dpc)?;
        let cfg = self.config();
        let status = d.read16(cfg, PCI_EXP_DPC_STATUS);
        if status == u16::MAX {
            return Err(Error::Gone);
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
    /// function 0 below) to answer. Times out as [`Wait::RootPortIdle`]
    /// if the root port's PIO handling never finished ("root port still
    /// busy"); the containment then stays in force.
    pub async fn dpc_reset_link<H: Sleep + Diag + ?Sized, D: PciConfig>(
        &self,
        hal: &H,
        child: Option<&Device<D>>,
    ) -> Result<(), Error> {
        let d = self.ext_at(|c| c.dpc, Unsupported::Dpc)?;
        let cfg = self.config();
        // linux: dpc_reset_link() only logs "Data Link Layer Link Active
        // not cleared in 1000 msec".
        hw::ignore(
            hal,
            Wait::LinkActive { active: false },
            self.wait_for_link(hal, false).await,
        );
        if d.read16(cfg, PCI_EXP_DPC_CAP) & PCI_EXP_DPC_CAP_RP_EXT != 0 {
            // dpc_wait_rp_inactive(); DPC_STATUS 15:13 are reserved, so
            // all ones is a port that left: Gone, not a busy timeout.
            let status: Reg<u16> = Reg::new(usize::from(d.at(PCI_EXP_DPC_STATUS)));
            wait::bit(
                hal,
                Wait::RootPortIdle,
                &ConfigMmio::new(cfg),
                status,
                Field::bit(PCI_EXP_DPC_RP_BUSY.trailing_zeros()),
                false,
                self.timeouts().dpc_rp_busy,
            )
            .await?;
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

/// What a port's shared interrupt vector reported: Linux's port services
/// (`pcie_portdrv`) put AER and DPC on one vector.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PortIrq {
    /// [`Device::take_aer_irq`]: root errors received (correctable first).
    pub aer: Option<[Option<RootError>; 2]>,
    /// [`Device::take_dpc_irq`]: containment triggered.
    pub dpc: Option<DpcEvent>,
}

impl PortIrq {
    /// Nothing to handle (`IRQ_NONE`).
    #[must_use]
    pub const fn is_none(&self) -> bool {
        self.aer.is_none() && self.dpc.is_none()
    }
}

impl<C: PciConfig> Device<C> {
    /// The port's interrupt entry (`aer_irq()` and `dpc_irq()` for the
    /// services the port has): read and acknowledge their status
    /// registers and return what they reported. Takes no `hal` and
    /// touches only configuration space; a `Device` holds no state, so a
    /// copy of it is the interrupt context's handle. The owner then reads
    /// the reports ([`aer_report`](Self::aer_report)) and recovers
    /// ([`dpc_reset_link`](Self::dpc_reset_link)).
    pub fn take_irq(&self) -> Result<PortIrq, Error> {
        Ok(PortIrq {
            aer: absent_is_none(self.take_aer_irq())?,
            dpc: absent_is_none(self.take_dpc_irq())?,
        })
    }
}

/// A service the port does not have reports nothing.
fn absent_is_none<T>(r: Result<Option<T>, Error>) -> Result<Option<T>, Error> {
    match r {
        Err(Error::Unsupported(_)) => Ok(None),
        r => r,
    }
}
