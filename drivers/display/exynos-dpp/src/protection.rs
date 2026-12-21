//! Secure display layer handoff. linux: exynos_drm_dpp.c set_protection,
//! update_resource_protection, cal_9865/dpp_reg.c
//! dma_reg_is_mst_security_enabled. Firmware owns the mode transition.
use crate::{
    Channel, Controller, Error, Fault, Invalid, Result, State, Unsupported, read,
    regs::{IDMA_OP_STATUS, RDMA_ENABLE, RDMA_MST_SECURITY},
};
use hw::{Kind, Mmio, error::BusError};
/// Media protection request. linux: exynos-smc.h SMC_PROTECTION_SET.
pub use smccc::exynos::media::SET;
use smccc::{Monitor, exynos::media::Resource};
/// Bit zero of RDMA_MST_SECURITY denotes a nonsecure DMA master.
pub const NONSECURE: u32 = 1;

impl Channel {
    /// Return the logical DPP index and the associated secure-world ID.
    /// The second group starts with L8. linux: protection_ids.
    #[must_use]
    pub const fn protection(self) -> Option<(u8, u32)> {
        match self {
            Self::Video(id) | Self::Graphics(id) => match id {
                0..=6 => Some((id, 3 + id as u32)),
                7..=13 => Some((id, 25 + id as u32 - 7)),
                _ => None,
            },
            _ => None,
        }
    }
}

/// Display-wide protection state. Keep a single owner across the DPP,
/// DECON, DQE and DSIM instances that share protected resources.
pub struct Protection {
    mask: u16,
    uncertain: u16,
}
impl Protection {
    /// Supply the bootloader's protected DPP mask, or zero on a cold
    /// start. Establish protected routing before adopting a nonzero mask.
    pub const fn new(mask: u16) -> Result<Self> {
        if mask >= 1 << 14 {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(Self { mask, uncertain: 0 })
    }
    /// Last acknowledged setting for each DPP.
    #[must_use]
    pub const fn mask(&self) -> u16 {
        self.mask
    }
    /// Changes still needing reconciliation before the channel can run.
    #[must_use]
    pub const fn uncertain(&self) -> u16 {
        self.uncertain
    }
    /// Keep shared register writes directed through the monitor.
    #[must_use]
    pub const fn active(&self) -> bool {
        self.mask | self.uncertain != 0
    }

    /// Change a quiesced channel with its upstream trigger disabled.
    /// `route(true)` selects the already prepared protected register paths
    /// before the first request. `route(false)` restores ordinary writes
    /// only after the last master is verified nonsecure. The caller holds
    /// the shared-resource lock for the entire operation.
    ///
    /// An ambiguous result interlocks frame submission. Keep resources
    /// pinned, recover the conduit if necessary and repeat the request.
    pub fn set<M: Mmio>(
        &mut self,
        dpp: &mut Controller<M>,
        monitor: &mut (impl Monitor + ?Sized),
        enable: bool,
        mut route: impl FnMut(bool),
    ) -> Result<()> {
        let (index, id) = dpp
            .config()
            .channel
            .protection()
            .ok_or(Unsupported::Protection)?;
        let bit = 1 << index;
        if !matches!(dpp.state(), State::Ready | State::Stopped | State::Handoff)
            || read(&dpp.regs.dma, RDMA_ENABLE)? & IDMA_OP_STATUS != 0
            || dpp.unresolved != (self.uncertain & bit != 0)
        {
            return Err(Invalid::State.into());
        }
        let previous = self.mask & bit != 0;
        let confirmed = read(&dpp.regs.dma, RDMA_MST_SECURITY)? & NONSECURE == 0;
        let known = !dpp.unresolved && confirmed == previous;
        if known && previous == enable {
            return Ok(());
        }
        if !self.active() {
            route(true);
        }
        self.uncertain |= bit;
        dpp.unresolved = true;
        let request = Resource::Engine(id).frame(enable);
        let reply = monitor.invoke(request).map_err(|e| match e.bus_kind() {
            Kind::Gone => Error::Gone,
            k => Error::Device(Fault::Transport(k)),
        })?;
        let status = reply[0] as u32;
        let raw = read(&dpp.regs.dma, RDMA_MST_SECURITY)?;
        let protected = raw & NONSECURE == 0;
        let result = if status == 0 {
            if protected != enable {
                return Err(Fault::Security(raw).into());
            }
            self.mask = (self.mask & !bit) | if enable { bit } else { 0 };
            Ok(())
        } else {
            if !known || protected != previous {
                return Err(Fault::Protection(status).into());
            }
            Err(Fault::Protection(status).into())
        };
        dpp.unresolved = false;
        self.uncertain &= !bit;
        if !self.active() {
            route(false);
        }
        result
    }
}
