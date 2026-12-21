//! Shared physical supply constraints. Linux drivers/regulator/core.c
//! combines voltage ranges and client loads for each output. A client
//! here submits its entire contribution, including any constraints to
//! keep between changing the enable bit and releasing the supply.
use super::{Consumer, Demand};
use hw::{Diag, Kind, Sleep, error::BusError};

/// A bank of physical regulators with one serialized hardware owner.
/// All register changes and settling belong to this provider. Applying
/// a complete demand must be idempotent. Recover the hardware transport
/// and any in-progress provider transaction before [Bank::recover].
pub trait Provider<B: ?Sized = ()> {
    /// A physical output.
    type Id: Copy + Eq;
    /// Hardware, transport or selection failure.
    type Error: BusError;
    /// Check a complete aggregate without changing hardware. Reject
    /// unsupported constraints and unrepresentable voltage intervals.
    fn check(&self, id: Self::Id, request: Demand) -> Result<(), Self::Error>;
    /// Apply and settle a complete aggregate. On error the output may
    /// have changed. Reapplying a previous aggregate must be possible.
    fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        id: Self::Id,
        request: Demand,
    ) -> impl core::future::Future<Output = Result<(), Self::Error>>;
}

/// Consumer table for one provider. Repeated IDs identify shared
/// physical outputs. Only one update may be in flight across the bank.
pub struct Manager<I, const N: usize> {
    slots: [(I, Demand); N],
    pending: Option<I>,
}

/// A fixed logical consumer. Bind each slot to only one owner for the
/// lifetime of the manager, including when a transport is rebuilt.
pub struct Slot<I> {
    index: usize,
    id: I,
}

/// Temporary association of logical consumers and their hardware.
pub struct Bank<'a, I, const N: usize, P: ?Sized, B: ?Sized> {
    votes: &'a mut Manager<I, N>,
    provider: &'a mut P,
    bus: &'a mut B,
}

impl<I: Copy + Eq, const N: usize> Manager<I, N> {
    /// Start with the corresponding physical outputs disabled.
    #[must_use]
    pub fn new(ids: [I; N]) -> Self {
        Self {
            slots: ids.map(|id| (id, Demand::OFF)),
            pending: None,
        }
    }
    /// Adopt verified, settled requests, including any firmware owners.
    /// This validates the table's arithmetic only. The caller must
    /// match it to live hardware and provider limits before use.
    pub fn adopt(slots: [(I, Demand); N]) -> Result<Self, Kind> {
        let manager = Self {
            slots,
            pending: None,
        };
        for &(id, _) in &manager.slots {
            manager.total(id, None)?;
        }
        Ok(manager)
    }
    /// Assign distinct logical consumers in the requested order.
    pub fn consumers<const M: usize>(&self, indices: [usize; M]) -> Result<[Slot<I>; M], Kind> {
        for (i, &index) in indices.iter().enumerate() {
            if index >= N || indices[..i].contains(&index) {
                return Err(Kind::Invalid);
            }
        }
        Ok(indices.map(|index| Slot {
            index,
            id: self.slots[index].0,
        }))
    }
    /// Keep the provider, transport and table association stable.
    pub fn bind<'a, P: Provider<B, Id = I> + ?Sized, B: ?Sized>(
        &'a mut self,
        provider: &'a mut P,
        bus: &'a mut B,
    ) -> Bank<'a, I, N, P, B> {
        Bank {
            votes: self,
            provider,
            bus,
        }
    }
    /// Last accepted contribution of a client.
    pub fn requested(&self, index: usize) -> Option<(I, Demand)> {
        self.slots.get(index).copied()
    }
    /// Output whose hardware update failed or was interrupted.
    pub const fn pending(&self) -> Option<I> {
        self.pending
    }
    fn total(&self, id: I, change: Option<(usize, Demand)>) -> Result<Demand, Kind> {
        let mut result = Demand::OFF;
        for (i, &(rail, old)) in self.slots.iter().enumerate() {
            if rail == id {
                let next = match change {
                    Some((j, d)) if i == j => d,
                    _ => old,
                };
                result = result.merge(next).ok_or(Kind::Invalid)?;
            }
        }
        Ok(result)
    }
    /// Last committed aggregate. An absent output contributes no vote.
    pub fn aggregate(&self, id: I) -> Demand {
        // Construction and every commit require valid totals.
        self.total(id, None)
            .expect("committed regulator constraints")
    }
    /// Proposed aggregate for upstream supply planning. A pending
    /// transaction blocks all replacements until [Bank::recover].
    pub fn preview(&self, slot: &Slot<I>, next: Demand) -> Result<Demand, Kind> {
        if self.pending.is_some()
            || self
                .requested(slot.index)
                .is_none_or(|(id, _)| id != slot.id)
        {
            return Err(Kind::Invalid);
        }
        self.total(slot.id, Some((slot.index, next)))
    }
}

impl<I: Copy> Slot<I> {
    /// Physical output bound to this client.
    pub const fn id(&self) -> I {
        self.id
    }
}

impl<I: Copy + Eq, const N: usize, P: Provider<B, Id = I> + ?Sized, B: ?Sized>
    Bank<'_, I, N, P, B>
{
    /// Reapply the last accepted aggregate after provider recovery.
    /// Unconstrained fields may retain their last hardware setting.
    /// Safe to retry. Keep upstream supplies valid through completion.
    pub async fn recover(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<(), P::Error> {
        if let Some(id) = self.votes.pending {
            let old = self.votes.aggregate(id);
            self.provider.apply(self.bus, h, id, old).await?;
            self.votes.pending = None;
        }
        Ok(())
    }
}

impl<I: Copy + Eq, const N: usize, P: Provider<B, Id = I> + ?Sized, B: ?Sized>
    Consumer<Bank<'_, I, N, P, B>> for Slot<I>
{
    type Error = Kind;
    async fn demand<H: Sleep + Diag + ?Sized>(
        &mut self,
        bank: &mut Bank<'_, I, N, P, B>,
        h: &H,
        next: Demand,
    ) -> Result<(), Kind> {
        let m = &mut *bank.votes;
        let combined = m.preview(self, next)?;
        if combined != m.aggregate(self.id) {
            bank.provider
                .check(self.id, combined)
                .map_err(|e| e.bus_kind())?;
            m.pending = Some(self.id);
            bank.provider
                .apply(bank.bus, h, self.id, combined)
                .await
                .map_err(|e| e.bus_kind())?;
            m.pending = None;
        }
        m.slots[self.index].1 = next;
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(4)]
fn replacing_a_client() {
    let request = || Demand {
        enabled: kani::any(),
        voltage: kani::any(),
        load_ua: kani::any(),
    };
    let id: u8 = kani::any();
    let old = request();
    let other = request();
    let new = request();
    if let Ok(m) = Manager::adopt([(id, old), (2, other)]) {
        let [slot] = m.consumers([0]).unwrap();
        let expected = if id == 2 {
            new.merge(other)
        } else {
            new.merge(Demand::OFF)
        };
        assert_eq!(m.preview(&slot, new).ok(), expected);
        assert!(m.pending().is_none());
        assert_eq!(m.requested(0), Some((id, old)));
    }
}
