//! Per-job layer protection on self-protecting G2D revisions.
//!
//! Linux `g2d_regs.c:g2d_hw_push_task` programs the slot's source
//! and destination mask separately from the ordinary DMA list. Source
//! bits follow the hardware bank numbering, including the reserved
//! first bank on Zuma. `g2d_task.c` requests `G2D_ALWAYS_S` around
//! execution. Hold a single grant across all overlapping hardware jobs
//! so a shorter job cannot remove protection from another slot.
//!
//! Supply an exclusive monitor binding to [`crate::Controller::protected`]
//! even for an all-ordinary pool if the integration requires monitor
//! entry for every batch. Image protection is derived from the actual
//! [`hw::dma::memory::Memory`] allocations. Secure inputs require a
//! secure destination. The caller owns device address-space setup,
//! isolation and credential checks for every protected allocation.

use crate::{Family, Fault, Invalid, Result};
use smccc::{
    Monitor, Registers,
    exynos::media::{Protection, Resource, State},
};

/// Secure-world engine ID from Linux `g2d_secure.h`.
pub const ENGINE: u32 = 37;

/// No monitor exists on the ordinary path. The empty type makes it
/// impossible to construct a protected controller without a conduit.
pub enum NoMonitor {}
impl Monitor for NoMonitor {
    type Error = hw::Kind;
    fn invoke(&mut self, _: Registers) -> core::result::Result<Registers, Self::Error> {
        match *self {}
    }
}

pub(crate) struct Session<T> {
    pub(crate) monitor: T,
    grant: Protection,
}
impl<T: Monitor> Session<T> {
    pub(crate) fn new(monitor: T) -> Self {
        Self {
            monitor,
            grant: Protection::new(Resource::Engine(ENGINE)),
        }
    }
    pub(crate) const fn state(&self) -> State {
        self.grant.state()
    }
    pub(crate) fn set<H: hw::Barrier + ?Sized>(&mut self, h: &H, on: bool) -> Result<()> {
        h.fence(hw::Fence::Full);
        self.grant.set(&mut self.monitor, on).map_err(|e| match e {
            smccc::exynos::media::Error::Transport(hw::Kind::Gone) => crate::Error::Gone,
            other => Fault::Protection(other).into(),
        })?;
        h.fence(hw::Fence::Full);
        Ok(())
    }
}

/// Only image-backed sources can contribute bits. A protected source
/// may never be composed into an ordinary target.
pub(crate) fn mask(family: Family, sources: u32, target: bool) -> Result<u32> {
    if sources >= (1u32 << family.layers()) || sources != 0 && !target {
        return Err(Invalid::Protection.into());
    }
    Ok((sources << family.first()) | u32::from(target) << 24)
}
