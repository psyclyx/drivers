//! Transactional minimum votes for two coupled clocks.
//!
//! Index zero is the prerequisite. Raise it before the consumer, lower
//! it after the consumer. When a plan includes auxiliary data, retain
//! the whole plan for recovery. Each output must have its own identifier.
//! A provider or manager must be recovered before [Pair::restore].
use crate::{Demand, Invalid, Provider, Result, error};
use hw::{Diag, Sleep};
/// Public demands plus any consumer-specific state that must commit
/// with the physical clock changes.
pub trait PairPlan: Copy {
    /// A plan with no outstanding votes.
    const OFF: Self;
    /// Prerequisite, consumer. A zero rate releases the corresponding vote.
    fn khz(self) -> [u32; 2];
}
impl PairPlan for [u32; 2] {
    const OFF: Self = [0, 0];
    fn khz(self) -> [u32; 2] {
        self
    }
}
/// One consumer's pair of clock requests, with a retained rollback plan.
pub struct Pair<I, T = [u32; 2]> {
    ids: [I; 2],
    current: T,
    pending: Option<T>,
}
impl<I: Copy + Eq, T: PairPlan> Pair<I, T> {
    /// Bind the prerequisite and consumer to a single provider.
    pub fn new(first: I, second: I) -> Result<Self> {
        if first == second {
            return Err(Invalid::Pair.into());
        }
        Ok(Self {
            ids: [first, second],
            current: T::OFF,
            pending: None,
        })
    }
    /// Most recent committed plan.
    #[must_use]
    pub const fn current(&self) -> T {
        self.current
    }
    /// Partially applied plan. Further requests require recovery.
    #[must_use]
    pub const fn pending(&self) -> Option<T> {
        self.pending
    }
    /// Issue a new vote, retaining the plan across any interrupted update.
    pub async fn apply<B: ?Sized, P: Provider<B, Id = I> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        b: &mut B,
        h: &H,
        to: T,
    ) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        self.drive(p, b, h, to).await
    }
    /// Replay both committed rates after failure, cancellation or power loss.
    pub async fn restore<B: ?Sized, P: Provider<B, Id = I> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.pending.get_or_insert(self.current);
        self.drive(p, b, h, self.current).await
    }
    async fn drive<B: ?Sized, P: Provider<B, Id = I> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        b: &mut B,
        h: &H,
        to: T,
    ) -> Result<()> {
        let force = self.pending.is_some();
        let old = self.pending.unwrap_or(self.current).khz();
        let new = to.khz();
        self.pending.get_or_insert(to);
        for i in order(old, new) {
            if force || old[i] != new[i] {
                p.request(b, h, self.ids[i], Demand::from_khz(new[i]))
                    .await
                    .map_err(error::map)?;
            }
        }
        self.current = to;
        self.pending = None;
        Ok(())
    }
}
pub(crate) const fn order(old: [u32; 2], new: [u32; 2]) -> [usize; 2] {
    if new[0] < old[0] { [1, 0] } else { [0, 1] }
}
