//! Shared interfaces between Exynos PMU, ACPM and the CPU idle driver.
//! linux: exynos-pm.c, exynos-cpupm.c, acpm/acpm_flexpmu_dbg.c.
use hw::{Barrier, error::BusError};
/// Firmware counts from the FLEXPMU_DBG sleep record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Counters {
    /// Completed application processor power downs.
    pub ap_down: u32,
    /// Completed memory interface power downs.
    pub mif_down: u32,
    /// Early wakeups.
    pub early: u32,
    /// Outstanding memory interface requests.
    pub mif_request: u8,
}

/// Activity across a suspend interval.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Delta {
    /// Completed application processor power downs.
    pub ap_down: u32,
    /// Completed memory interface power downs.
    pub mif_down: u32,
    /// Early wakeups.
    pub early: u32,
    /// Outstanding memory interface requests at entry.
    pub mif_request: u8,
}

impl Counters {
    /// Counters wrap independently. The request bitmap is sampled at entry.
    #[inline]
    #[must_use]
    pub const fn since(self, prior: Self) -> Delta {
        Delta {
            ap_down: self.ap_down.wrapping_sub(prior.ap_down),
            mif_down: self.mif_down.wrapping_sub(prior.mif_down),
            early: self.early.wrapping_sub(prior.early),
            mif_request: prior.mif_request,
        }
    }
}
/// Secure firmware's power-state counters. Read immediately before and
/// after sleep while new system power transitions are blocked.
pub trait PowerStats {
    /// Visibility or transport failure.
    type Error: BusError;
    /// Read the firmware's counter bank.
    fn sample(&self, h: &impl Barrier) -> Result<Counters, Self::Error>;
}
/// An already acquired power sample, e.g. when the kernel owns the
/// firmware IPC lock. Lend separate snapshots at entry and exit.
impl PowerStats for Counters {
    type Error = hw::Kind;
    fn sample(&self, _: &impl Barrier) -> Result<Self, Self::Error> {
        Ok(*self)
    }
}
/// Wake routing during system idle and suspend.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Route {
    /// Use the normal system suspend wake sources.
    Suspend,
    /// Override the two PMU interrupt enable words during system idle.
    Sicd([u32; 2]),
}
/// PMU wake register operations. External interrupt selection and the
/// status layout belong to the PMU provider.
pub trait Wake {
    /// Firmware access failure.
    type Error: BusError;
    /// External wake line mask.
    type Mask: Copy;
    /// Raw or decoded wake reason.
    type Event: Copy;
    /// Clear stale events and install the requested routing.
    fn arm(&mut self, mask: Self::Mask, route: Route) -> Result<(), Self::Error>;
    /// Sample latched sources before arming again.
    fn wake_reason(&self) -> Result<Self::Event, Self::Error>;
}

/// Cluster collapse interlock for clock changes. Supply exactly one
/// owner per cluster. Members are logical CPU bits in the idle topology.
/// Retry a failed clock transition with the same provider. The hold
/// must remain in force until the request has been reconciled.
pub trait Hold {
    /// Prevent cluster and system collapse. Repeating a successful hold
    /// is idempotent. Return false if the host must wake a CPU first.
    fn hold(&mut self, members: u64) -> bool;
    /// Undo an earlier successful hold.
    fn release(&mut self, members: u64);
}
/// No collapse coordination is available. For domains that need no
/// interlock, pass this implementation and leave the requirement off.
impl Hold for () {
    fn hold(&mut self, _: u64) -> bool {
        false
    }
    fn release(&mut self, _: u64) {}
}
/// Host-managed interlock. The caller guarantees that all clusters
/// in this logical CPU mask remain awake for the complete transition.
#[derive(Debug, Clone, Copy)]
pub struct Pinned(pub u64);
impl Hold for Pinned {
    fn hold(&mut self, members: u64) -> bool {
        members != 0 && members & !self.0 == 0
    }
    fn release(&mut self, _: u64) {}
}
