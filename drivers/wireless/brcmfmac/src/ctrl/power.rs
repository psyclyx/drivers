//! Multi-backplane power requests. linux: `siutils.c`
//! si_srpwr_request and `dhd_pcie.c` dhdpcie_dongle_attach,
//! dhd_bus_pcie_pwr_req_wl_domain and dhdpcie_readshared.
//!
//! PCIe and DAR each carry an independent vote. Keep the original
//! bit across an interrupted transition. Other requesters can keep
//! the status high after we withdraw a request, so only check status
//! on acquisition.
use super::{Controller, read};
use crate::{Fault, Quirks, Result, Wait, regs as r};
use hw::{Diag, Field, Mmio, Sleep, wait};

#[derive(Clone, Copy)]
enum Vote {
    Pcie,
    Arm,
    Direct,
}

impl Vote {
    const fn mask(self) -> u32 {
        match self {
            Self::Pcie => 1 << 8,
            Self::Arm | Self::Direct => 1 << 9,
        }
    }
    fn read(self, bar: &impl Mmio) -> Result<u32> {
        match self {
            Self::Direct => read(bar, r::DAR_POWER_CONTROL).map(|v| v.0),
            Self::Arm | Self::Pcie => read(bar, r::POWER_CONTROL).map(|v| v.0),
        }
    }
    fn change(self, bar: &impl Mmio, previous: u32, value: bool) -> Result<()> {
        let mask = self.mask();
        let wanted = (previous & !mask) | if value { mask } else { 0 };
        if wanted == previous {
            return Ok(());
        }
        match self {
            Self::Direct => bar.write(r::DAR_POWER_CONTROL, r::DarPower(wanted)),
            Self::Arm | Self::Pcie => bar.write(r::POWER_CONTROL, r::Power(wanted)),
        }
        if self.read(bar)? & mask != wanted & mask {
            return Err(Fault::Domain {
                direct: matches!(self, Self::Direct),
                mask,
                requested: value,
            }
            .into());
        }
        Ok(())
    }
}

#[derive(Default)]
pub(super) struct Domains([Option<bool>; 3]);

impl Domains {
    fn request(&mut self, bar: &impl Mmio, vote: Vote, value: bool) -> Result<()> {
        let previous = vote.read(bar)?;
        self.0[vote as usize].get_or_insert(previous & vote.mask() != 0);
        vote.change(bar, previous, value)
    }

    fn restore(&mut self, bar: &impl Mmio, vote: Vote) -> Result<()> {
        let saved = &mut self.0[vote as usize];
        if let Some(value) = *saved {
            vote.change(bar, vote.read(bar)?, value)?;
            *saved = None;
        }
        Ok(())
    }
}

impl<M: Mmio> Controller<M> {
    pub(crate) async fn domain(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.domains.request(&self.bar, Vote::Arm, true)?;
        wait::bit(
            h,
            Wait::Domain,
            &self.bar,
            r::POWER_CONTROL,
            Field::bit(17),
            true,
            self.cfg.timeouts.domain,
        )
        .await?;
        Ok(())
    }

    pub(crate) fn release_domain(&mut self) -> Result<()> {
        self.domains.restore(&self.bar, Vote::Arm)
    }

    pub(super) fn cold_boot(&mut self, quirks: Quirks) -> Result<()> {
        // Clear the hardware default common-domain vote after the
        // PCIe reset. Our ARM vote stays held while accessing cores.
        self.domains.request(&self.bar, Vote::Pcie, false)?;
        if quirks.contains(Quirks::DAR_COLD_BOOT) {
            self.domains.request(&self.bar, Vote::Direct, true)?;
        }
        Ok(())
    }

    pub(crate) fn shared_ready(&mut self) -> Result<()> {
        self.domains.restore(&self.bar, Vote::Direct)
    }

    pub(super) fn restore_domains(&mut self) -> Result<()> {
        self.shared_ready()?;
        self.domains.restore(&self.bar, Vote::Pcie)?;
        self.release_domain()
    }
}
