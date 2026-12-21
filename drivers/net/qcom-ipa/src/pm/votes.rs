//! Ordered IPA clock and path transitions. Linux enables the bus
//! before gating on the core and drops it after disabling the core.
//! For a change under load raise every component that increases before
//! changing the clock. Lower any remaining components afterwards.
use super::{Level, Manager, Point, Selection};
use crate::{Error, Fault, Invalid, Result};
use clock::{Demand, Provider};
use hw::{Diag, Kind, Sleep, error::BusError};
use interconnect::{Bandwidth, Path};

/// Next idempotent provider operation. Retain clock and path bindings
/// until every request, including any withdrawal, has finished.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vote {
    /// Rate on the dedicated IPA core request.
    Clock(Demand),
    /// One component of the ICC vector.
    Path {
        /// Host slot in the power table.
        index: usize,
        /// Absolute path request.
        bandwidth: Bandwidth,
    },
}
fn vote<const P: usize>(old: Point<P>, new: Point<P>, cursor: usize, force: bool) -> Option<Vote> {
    if cursor == P {
        if !force && old.hz == new.hz {
            return None;
        }
        return Some(Vote::Clock(if new.hz == 0 {
            Demand::Off
        } else {
            Demand::Rate(new.hz)
        }));
    }
    let raising = cursor < P;
    let index = if raising { cursor } else { cursor - P - 1 };
    let (from, to) = (old.paths[index], new.paths[index]);
    let peak = Bandwidth {
        average: from.average.max(to.average),
        peak: from.peak.max(to.peak),
    };
    let (current, bandwidth) = if raising { (from, peak) } else { (peak, to) };
    (force || current != bandwidth).then_some(Vote::Path { index, bandwidth })
}
fn failure(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        kind => Fault::Vote(kind).into(),
    }
}
impl<const N: usize, const P: usize> Manager<'_, N, P> {
    /// Last fully applied level. During a transition some requests
    /// may already have advanced beyond this point.
    pub const fn current(&self) -> Level {
        self.current
    }
    /// Whether all committed requests match the current desired level.
    pub fn settled(&self) -> bool {
        self.pending.is_none() && self.current == self.selection().level
    }
    /// First unfinished request. Returning `None` here does not cover
    /// edits that have yet to be submitted by [Self::begin].
    pub const fn pending(&self) -> Option<Vote> {
        self.pending
    }
    fn advance(&mut self) {
        let old = self.plan.point(self.current);
        let new = self.plan.point(self.target);
        while self.cursor <= 2 * P {
            let step = vote(old, new, self.cursor, self.withdrawing);
            self.cursor += 1;
            if step.is_some() {
                self.pending = step;
                return;
            }
        }
        self.pending = None;
        self.current = self.target;
        self.withdrawing = false;
    }
    /// Submit the current client edits. Drain [Self::pending] using
    /// [Self::path] and [Self::clock]. Further edits are refused until
    /// completion or explicit withdrawal.
    pub fn begin(&mut self) -> Result<Selection> {
        self.editable()?;
        let selection = self.selection();
        self.target = selection.level;
        self.cursor = 0;
        self.advance();
        Ok(selection)
    }
    /// Quiesced shutdown, including an interrupted level change. First
    /// recover providers with uncertain operations. This cancels all
    /// clients and emits unconditional releases for the clock and then
    /// each path. Finish those steps before releasing their owners.
    pub fn withdraw(&mut self) {
        if self.withdrawing {
            return;
        }
        self.activity.fill(super::Activity::Idle);
        self.target = Level::Off;
        self.cursor = P;
        self.withdrawing = true;
        self.advance();
    }
    /// Apply the current clock step through a provider or shared manager
    /// port. The same logical consumer and clock ID must be used each time.
    pub async fn clock<B: ?Sized, C: Provider<B> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        provider: &mut C,
        h: &H,
        id: C::Id,
    ) -> Result<()> {
        let Some(Vote::Clock(demand)) = self.pending else {
            return Err(Invalid::State.into());
        };
        provider
            .request(bus, h, id, demand)
            .await
            .map_err(failure)?;
        self.advance();
        Ok(())
    }
    /// Apply one path step. The caller can lend a different port on the
    /// same interconnect controller for each successive request.
    pub async fn path<B: ?Sized, C: Path<B> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        port: &mut C,
        h: &H,
        slot: usize,
    ) -> Result<()> {
        let Some(Vote::Path { index, bandwidth }) = self.pending else {
            return Err(Invalid::State.into());
        };
        if index != slot {
            return Err(Invalid::Resource.into());
        }
        port.request(bus, h, bandwidth).await.map_err(failure)?;
        self.advance();
        Ok(())
    }
}
#[cfg(kani)]
#[kani::proof]
fn mixed_bandwidth() {
    let point = || Point {
        hz: 1,
        paths: [Bandwidth {
            average: kani::any(),
            peak: kani::any(),
        }],
    };
    let a = point();
    let b = point();
    let mut live = a.paths[0];
    if let Some(Vote::Path { index, bandwidth }) = vote(a, b, 0, false) {
        assert_eq!(index, 0);
        live = bandwidth;
    }
    assert!(live.average >= a.paths[0].average && live.peak >= a.paths[0].peak);
    assert!(live.average >= b.paths[0].average && live.peak >= b.paths[0].peak);
    if let Some(Vote::Path { index, bandwidth }) = vote(a, b, 2, false) {
        assert_eq!(index, 0);
        live = bandwidth;
    }
    assert_eq!(live, b.paths[0]);
}
