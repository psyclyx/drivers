//! Apply a group of complete consumer votes in caller-specified order.
//!
//! Linux regulator/core.c has bulk enable and disable operations. Devices
//! such as UFS and SDCC also change voltage, load and enable together.
//! The forward and recovery orders depend on the device and its old state.

use super::{Consumer, Demand};
use hw::{Diag, Kind, Sleep, error::BusError};

/// An invalid plan or a failure identified by logical consumer index.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Failure {
    /// Recover the previous operation before replacing requests.
    Pending,
    /// The order must visit every position exactly once.
    Order,
    /// Inconsistent voltage window.
    Invalid(usize),
    /// The output may have changed, including on an ambiguous timeout.
    Provider {
        /// Position in the consumer array, independent of visit order.
        index: usize,
        /// Transport-independent failure class.
        kind: Kind,
    },
}

impl BusError for Failure {
    fn bus_kind(&self) -> Kind {
        match self {
            Self::Provider { kind, .. } => *kind,
            _ => Kind::Invalid,
        }
    }
}

/// Leave an unwired consumer out of an ordered group. It can only
/// accept a complete withdrawal. Check the wiring before submitting
/// a new plan when any position is optional.
impl<B: ?Sized, C: Consumer<B>> Consumer<B> for Option<C> {
    type Error = Kind;
    async fn demand<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        next: Demand,
    ) -> Result<(), Kind> {
        match self {
            Some(c) => c.demand(b, h, next).await.map_err(|e| e.bus_kind()),
            None if next == Demand::OFF => Ok(()),
            None => Err(Kind::Unsupported),
        }
    }
}

/// Logical votes held on behalf of one device. Use distinct client
/// slots, including where several requirements share a physical rail.
/// Serialize all changes and keep the same slots until withdrawal.
pub struct Group<const N: usize> {
    accepted: [Demand; N],
    dirty: [bool; N],
}

fn check_order<const N: usize>(order: &[usize; N]) -> Result<(), Failure> {
    let mut seen = [false; N];
    for &index in order {
        if index >= N || seen[index] {
            return Err(Failure::Order);
        }
        seen[index] = true;
    }
    Ok(())
}

fn check(next: &[Demand]) -> Result<(), Failure> {
    if let Some(i) = next.iter().position(|d| !d.valid()) {
        return Err(Failure::Invalid(i));
    }
    Ok(())
}

impl<const N: usize> Default for Group<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Group<N> {
    /// Every consumer starts withdrawn.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            accepted: [Demand::OFF; N],
            dirty: [false; N],
        }
    }

    /// Adopt settled contributions after verifying the provider state.
    pub fn adopt(accepted: [Demand; N]) -> Result<Self, Failure> {
        check(&accepted)?;
        Ok(Self {
            accepted,
            ..Self::new()
        })
    }

    /// Last fully accepted contributions. During recovery, hardware
    /// and individual provider slots can differ from this array.
    #[must_use]
    pub const fn committed(&self) -> &[Demand; N] {
        &self.accepted
    }

    /// At least one provider call was attempted without committing
    /// the whole group or restoring the affected contribution.
    #[must_use]
    pub const fn pending(&self) -> bool {
        let mut i = 0;
        while i < N {
            if self.dirty[i] {
                return true;
            }
            i += 1;
        }
        false
    }

    /// Validate every window and the complete permutation before the
    /// first effect. Unchanged requests produce no provider calls.
    /// If interrupted, retain the group and use [Self::rollback].
    pub async fn apply<B: ?Sized, C: Consumer<B>, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        slots: &mut [C; N],
        next: [Demand; N],
        order: [usize; N],
    ) -> Result<(), Failure> {
        if self.pending() {
            return Err(Failure::Pending);
        }
        check(&next)?;
        check_order(&order)?;
        for index in order {
            if self.accepted[index] != next[index] {
                self.dirty[index] = true;
                slots[index]
                    .demand(b, h, next[index])
                    .await
                    .map_err(|e| Failure::Provider {
                        index,
                        kind: e.bus_kind(),
                    })?;
            }
        }
        self.accepted = next;
        self.dirty = [false; N];
        Ok(())
    }

    /// Restore the previous contributions in a safe order chosen by
    /// the caller. First reconcile the transport, each interrupted
    /// provider and any [super::Bank]. This can be retried. Only
    /// unfinished positions, including the failed one, are reissued.
    pub async fn rollback<B: ?Sized, C: Consumer<B>, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        slots: &mut [C; N],
        order: [usize; N],
    ) -> Result<(), Failure> {
        check_order(&order)?;
        for index in order {
            if self.dirty[index] {
                slots[index]
                    .demand(b, h, self.accepted[index])
                    .await
                    .map_err(|e| Failure::Provider {
                        index,
                        kind: e.bus_kind(),
                    })?;
                self.dirty[index] = false;
            }
        }
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(5)]
fn every_three_slot_order_is_a_permutation() {
    let a = kani::any();
    let b = kani::any();
    let c = kani::any();
    let order = [a, b, c];
    assert_eq!(
        check_order(&order).is_ok(),
        a < 3 && b < 3 && c < 3 && a != b && a != c && b != c
    );
    let dirty = kani::any();
    let group = Group::<3> {
        dirty,
        ..Group::new()
    };
    assert_eq!(group.pending(), dirty[0] || dirty[1] || dirty[2]);
}
