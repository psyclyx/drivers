//! Partial ICNSS regulator operations translated into complete client votes.
use super::{Rail, Resource};
use crate::{Error, Fault, Invalid, Result};
use hw::{Diag, Sleep, error::BusError};
use regulator::demand::{Consumer, Demand};

impl Resource {
    /// Supply affected by a voltage, load or enable transition.
    pub const fn rail(self) -> Option<Rail> {
        match self {
            Self::Supply(r) | Self::Voltage(r, ..) | Self::Load(r, _) => Some(r),
            _ => None,
        }
    }
}

/// One WLAN slot on one regulator. Retain this across power cycles and
/// use distinct provider slots for any other clients of the same rail.
pub struct Supply {
    rail: Rail,
    demand: Demand,
}
impl Supply {
    /// Begin with the WLAN slot withdrawn.
    pub const fn new(rail: Rail) -> Self {
        Self {
            rail,
            demand: Demand::OFF,
        }
    }

    /// Last committed contribution. This is an input to the provider's
    /// aggregate and cannot be used to infer the physical rail state.
    pub const fn demand(&self) -> Demand {
        self.demand
    }

    fn next(&self, resource: Resource, on: bool) -> Result<Demand> {
        if resource.rail() != Some(self.rail) {
            return Err(Invalid::Plan.into());
        }
        let mut next = self.demand;
        match resource {
            Resource::Voltage(_, lo, hi) if lo != 0 && lo <= hi => {
                next.voltage = if on {
                    Some((lo, hi))
                } else if next.enabled {
                    Some((0, hi))
                } else {
                    None
                };
            }
            Resource::Load(_, ua) if ua != 0 => {
                next.load_ua = if on {
                    Some(ua)
                } else if next.enabled {
                    Some(0)
                } else {
                    None
                };
            }
            Resource::Supply(_) => {
                next.enabled = on;
                // After icnss_vreg_unvote_single these fields no longer
                // have separate release callbacks. Drop relaxed requests
                // together with the software enable.
                if !on {
                    next.voltage = next.voltage.filter(|(lo, _)| *lo != 0);
                    next.load_ua = next.load_ua.filter(|&ua| ua != 0);
                }
            }
            _ => return Err(Invalid::Plan.into()),
        }
        Ok(next)
    }

    /// Apply an ICNSS callback. Replaying even an unchanged request
    /// lets the provider reconcile a prior interruption. The caller
    /// recovers failed provider transactions before further changes.
    ///
    /// linux: icnss_vreg_on_single, icnss_vreg_unvote_single,
    /// icnss_vreg_off_single.
    pub async fn change<B: ?Sized>(
        &mut self,
        provider: &mut (impl Consumer<B> + ?Sized),
        b: &mut B,
        h: &(impl Diag + Sleep + ?Sized),
        resource: Resource,
        on: bool,
    ) -> Result<()> {
        let next = self.next(resource, on)?;
        provider
            .demand(b, h, next)
            .await
            .map_err(|e| match e.bus_kind() {
                hw::Kind::Gone => Error::Gone,
                kind => Fault::Supply(self.rail, kind).into(),
            })?;
        self.demand = next;
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn disabled_after_unvote() {
    let lo: u32 = kani::any();
    let hi: u32 = kani::any();
    let load: u32 = kani::any();
    kani::assume(lo > 0 && lo <= hi && load > 0);
    let rail = Rail::CxMx;
    let mut supply = Supply::new(rail);
    let voltage = Resource::Voltage(rail, lo, hi);
    let current = Resource::Load(rail, load);
    supply.demand = supply.next(voltage, true).unwrap();
    supply.demand = supply.next(current, true).unwrap();
    supply.demand = supply.next(Resource::Supply(rail), true).unwrap();
    let active = supply.demand;
    supply.demand = supply.next(current, false).unwrap();
    supply.demand = supply.next(voltage, false).unwrap();
    assert_eq!(supply.demand, active.relaxed());
    assert_eq!(
        supply.next(Resource::Supply(rail), false).unwrap(),
        Demand::OFF
    );
}
