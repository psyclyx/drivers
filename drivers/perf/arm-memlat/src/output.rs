//! Apply devfreq votes to clock providers and interconnect paths.
use crate::{Invalid, Result, Table, error};
use clock::{Demand, Provider};
use hw::{Diag, Sleep};
use interconnect::{Bandwidth, OperatingPoints, Path, Vote};
/// Unit of one clock target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unit {
    /// Output already in hertz.
    Hertz,
    /// Output in kHz.
    Kilohertz,
}

impl Unit {
    /// An inactive source releases its vote.
    #[must_use]
    pub const fn demand(self, rate: u32) -> Demand {
        if rate == 0 {
            Demand::Off
        } else {
            Demand::Rate(match self {
                Self::Hertz => rate as u64,
                Self::Kilohertz => (rate as u64) * 1000,
            })
        }
    }
}
/// A domain whose minimum follows the primary clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Secondary<'a, I> {
    /// Secondary clock identifier.
    pub id: I,
    /// Primary kHz to secondary kHz map.
    pub table: Table<'a>,
}

/// One primary clock with optional dependent minima. The active request
/// and the interrupted request are enough to restore all domains.
/// linux: gs_governor_dsulat_update_all_freq_votes, update_bci_freq.
pub struct Votes<'a, I> {
    id: I,
    unit: Unit,
    links: &'a [Secondary<'a, I>],
    current: u32,
    pending: Option<u32>,
}
impl<'a, I: Copy + Eq> Votes<'a, I> {
    /// A single clock without dependent votes.
    pub const fn single(id: I, unit: Unit) -> Self {
        Self {
            id,
            unit,
            links: &[],
            current: 0,
            pending: None,
        }
    }
    /// Create a set of linked clocks in kHz. Each identifier must be unique.
    pub fn linked(id: I, links: &'a [Secondary<'a, I>]) -> Result<Self> {
        if links
            .iter()
            .enumerate()
            .any(|(i, l)| l.id == id || links[..i].iter().any(|s| s.id == l.id))
        {
            return Err(Invalid::Output.into());
        }
        Ok(Self {
            links,
            ..Self::single(id, Unit::Kilohertz)
        })
    }
    /// Committed primary rate in declared units.
    #[must_use]
    pub const fn current(&self) -> u32 {
        self.current
    }
    /// Interrupted vote, retained across a failed or cancelled transition.
    #[must_use]
    pub const fn pending(&self) -> Option<u32> {
        self.pending
    }
    async fn change<B: ?Sized, P: Provider<B, Id = I> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        p: &mut P,
        b: &mut B,
        h: &H,
        old: u32,
        next: u32,
    ) -> Result<()> {
        let demand = self.unit.demand(next);
        if next < old {
            p.request(b, h, self.id, demand)
                .await
                .map_err(error::clock)?;
        }
        for link in self.links {
            let rate = link.table.lookup(next);
            if rate != link.table.lookup(old) {
                p.request(b, h, link.id, Unit::Kilohertz.demand(rate))
                    .await
                    .map_err(error::clock)?;
            }
        }
        if next > old {
            p.request(b, h, self.id, demand)
                .await
                .map_err(error::clock)?;
        }
        Ok(())
    }
    /// Raise dependencies before the primary clock. Lower them last.
    /// A zero target releases the request.
    pub async fn apply<B: ?Sized, P: Provider<B, Id = I> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        b: &mut B,
        h: &H,
        target: u32,
    ) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        if self.current == target {
            return Ok(());
        }
        self.pending = Some(target);
        self.change(p, b, h, self.current, target).await?;
        self.current = target;
        self.pending = None;
        Ok(())
    }
    /// Restore the previous vote after restoring the provider or manager.
    pub async fn recover<B: ?Sized, P: Provider<B, Id = I> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if let Some(target) = self.pending {
            self.change(p, b, h, target, self.current).await?;
            self.pending = None;
        }
        Ok(())
    }
}
/// Request a DDR peak in MiB/s. The compute and latency clients have no
/// sustained vote. `Some(0)` selects the device minimum. `None` withdraws
/// the request even when the minimum is nonzero.
/// linux: devfreq_icc.c icc_target.
pub async fn bandwidth<B: ?Sized, P: Path<B> + ?Sized, H: Sleep + Diag + ?Sized>(
    p: &mut P,
    b: &mut B,
    h: &H,
    opps: OperatingPoints<'_>,
    peak: Option<u32>,
) -> Result<()> {
    let vote = peak.map_or(Bandwidth::ZERO, |peak| {
        Vote { average: 0, peak }.bandwidth(opps)
    });
    p.request(b, h, vote).await.map_err(error::path)
}
