//! Shared performance levels for a single supply.
//!
//! Give each consumer its own slot, including any boot-time owner.
//! The provider sees only the maximum requested minimum. Supply an
//! initially withdrawn provider and serialize the whole transaction.
//! After an error or cancelled update call [Manager::recover] with the
//! same provider before allowing another request.
use crate::Level;
use hw::{Diag, Kind, Sleep, error::BusError};

/// Accepted levels for one regulator.
pub struct Manager<const N: usize> {
    levels: [u16; N],
    pending: bool,
}
impl<const N: usize> Default for Manager<N> {
    fn default() -> Self {
        Self::new()
    }
}
impl<const N: usize> Manager<N> {
    /// Begin with every consumer withdrawn.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            levels: [0; N],
            pending: false,
        }
    }
    /// Last confirmed request by the client.
    #[must_use]
    pub fn requested(&self, index: usize) -> Option<u16> {
        self.levels.get(index).copied()
    }
    /// Current committed minimum level.
    #[must_use]
    pub fn demand(&self) -> u16 {
        self.levels.iter().copied().max().unwrap_or(0)
    }
    /// Whether the provider requires reconciliation.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.pending
    }
    /// Give one consumer access to its own vote.
    pub fn port<'a, P: ?Sized>(
        &'a mut self,
        provider: &'a mut P,
        index: usize,
    ) -> Option<Port<'a, P, N>> {
        (index < N).then_some(Port {
            manager: self,
            provider,
            index,
        })
    }
    /// Reapply the last committed level after an interrupted change.
    pub async fn recover<B: ?Sized, P: Level<B> + ?Sized>(
        &mut self,
        p: &mut P,
        b: &mut B,
        h: &(impl Diag + Sleep + ?Sized),
    ) -> Result<(), P::Error> {
        if self.pending {
            p.level(b, h, self.demand()).await?;
            self.pending = false;
        }
        Ok(())
    }
}
pub(crate) fn demand<const N: usize>(levels: &[u16; N], index: usize, level: u16) -> u16 {
    levels
        .iter()
        .enumerate()
        .fold(level, |n, (i, &v)| if i == index { n } else { n.max(v) })
}
/// One consumer's view of a shared supply.
pub struct Port<'a, P: ?Sized, const N: usize> {
    manager: &'a mut Manager<N>,
    provider: &'a mut P,
    index: usize,
}
impl<B: ?Sized, P: Level<B> + ?Sized, const N: usize> Level<B> for Port<'_, P, N> {
    type Error = Kind;
    async fn level<H: Diag + Sleep + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
    ) -> Result<(), Kind> {
        let m = &mut *self.manager;
        if m.pending {
            return Err(Kind::Invalid);
        }
        let next = demand(&m.levels, self.index, level);
        if next != m.demand() {
            m.pending = true;
            self.provider
                .level(b, h, next)
                .await
                .map_err(|e| e.bus_kind())?;
            m.pending = false;
        }
        m.levels[self.index] = level;
        Ok(())
    }
}
