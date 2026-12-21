//! Multiple client slots on a shared set of physical regulators.
//!
//! A Linux device can request separate loads for two supplies that
//! reach the same physical rail. Store each contribution in its own
//! controller slot. Borrow the physical controller only for the current
//! operation, preserving the transport's normal serialization.
use crate::{Controller, Error, Invalid, Result, Scope, Type};
use hw::{Diag, Sleep};
use regulator::{
    LinearRange,
    demand::{Consumer, Demand},
};
use rpm::{Resource, Rpm};

/// One physical resource and its common selector and load constraints.
pub struct Rail<'a, const N: usize> {
    controller: &'a mut Controller<N>,
    ranges: &'a [LinearRange],
    hpm_ua: u32,
}
impl<'a, const N: usize> Rail<'a, N> {
    /// Supply the same physical limits as for [`Controller::consumer`].
    pub fn new(controller: &'a mut Controller<N>, ranges: &'a [LinearRange], hpm_ua: u32) -> Self {
        Self {
            controller,
            ranges,
            hpm_ua,
        }
    }
}

/// A borrowed regulator bank. Each resource appears once. Keep the same
/// controller order, voltage ranges, thresholds and transport when
/// rebuilding a bank after recovery or between dependent operations.
pub struct Bank<'a, 'r, B: ?Sized, const N: usize> {
    rails: &'a mut [Rail<'r, N>],
    bus: &'a mut B,
}

/// One logical supply vote. A slot can outlive a borrow of its bank.
/// Keep the slot and its rail assigned to the same consumer until its
/// request has been withdrawn, including after an interrupted transfer.
pub struct Slot {
    rail: usize,
    client: usize,
    scope: Scope,
    resource: Resource,
    ty: Type,
    hpm_ua: u32,
}

fn unique(bindings: &[(usize, usize, Scope)], rails: usize, clients: usize) -> bool {
    for (i, &(r, c, _)) in bindings.iter().enumerate() {
        if r >= rails || c >= clients || bindings[..i].iter().any(|&(p, q, _)| r == p && c == q) {
            return false;
        }
    }
    true
}
impl<'a, 'r, B: ?Sized, const N: usize> Bank<'a, 'r, B, N> {
    /// Bind distinct physical controllers to the common RPM service.
    /// The caller starts each rail and restores failed requests via
    /// [`Controller::restore`] after draining or resetting that service.
    pub fn new(rails: &'a mut [Rail<'r, N>], bus: &'a mut B) -> Result<Self> {
        for (i, r) in rails.iter().enumerate() {
            if rails[..i]
                .iter()
                .any(|other| other.controller.cfg.resource == r.controller.cfg.resource)
            {
                return Err(Error::Invalid(Invalid::Rail));
            }
        }
        Ok(Self { rails, bus })
    }
    /// Assign a set of distinct (rail index, client slot, scope) tuples
    /// in consumer order. Assign each logical client once across all sets.
    /// Active and sleep requests overwrite the same client slot.
    pub fn consumers<const M: usize>(
        &self,
        bindings: [(usize, usize, Scope); M],
    ) -> Result<[Slot; M]> {
        if !unique(&bindings, self.rails.len(), N) {
            return Err(Error::Invalid(Invalid::Client));
        }
        Ok(bindings.map(|(rail, client, scope)| {
            let supply = &self.rails[rail];
            let cfg = supply.controller.cfg;
            Slot {
                rail,
                client,
                scope,
                resource: cfg.resource,
                ty: cfg.ty,
                hpm_ua: supply.hpm_ua,
            }
        }))
    }
}

impl<B: Rpm + ?Sized, const N: usize> Consumer<Bank<'_, '_, B, N>> for Slot {
    type Error = Error;
    async fn demand<H: Sleep + Diag + ?Sized>(
        &mut self,
        bank: &mut Bank<'_, '_, B, N>,
        h: &H,
        request: Demand,
    ) -> Result<()> {
        let Some(rail) = bank.rails.get_mut(self.rail) else {
            return Err(Error::Invalid(Invalid::Rail));
        };
        let cfg = rail.controller.cfg;
        if cfg.resource != self.resource || cfg.ty != self.ty || rail.hpm_ua != self.hpm_ua {
            return Err(Error::Invalid(Invalid::Rail));
        }
        let mut port =
            rail.controller
                .consumer(self.client, self.scope, rail.ranges, rail.hpm_ua)?;
        port.demand(bank.bus, h, request).await
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(4)]
fn independent_slots() {
    let a: usize = kani::any();
    let b: usize = kani::any();
    let c: usize = kani::any();
    let d: usize = kani::any();
    let rails: usize = kani::any();
    let clients: usize = kani::any();
    let accepted = unique(
        &[(a, b, Scope::Sleep), (c, d, Scope::Active)],
        rails,
        clients,
    );
    assert_eq!(
        accepted,
        a < rails && c < rails && b < clients && d < clients && (a != c || b != d)
    );
}
