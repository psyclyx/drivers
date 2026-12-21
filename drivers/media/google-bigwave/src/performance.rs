//! Active load selection and the bandwidth-before-clock protocol.
//! Linux `bigo_pm.c:bigo_update_qos`, `bigo_scale_bw`,
//! `update_mif_floor` and `bigo_clocks_off`.
use crate::{Bandwidth, Controller, Dispatch, Invalid, Policy, Resources, Result, Vote, Votes};
use clock::{Demand, Provider};
use hw::{Diag, Kind, Mmio, Sleep, error::BusError};
use interconnect::{Path, Traffic};
use video::Memory;

impl Bandwidth {
    /// Convert decimal kB/s in firmware tables to directional bytes/s.
    #[must_use]
    pub const fn traffic(self) -> Traffic {
        Traffic::kbps(self.read, self.write, self.peak, 0)
    }
}

/// Direct binding for platform clocks and a BTS client. Separate buses
/// allow a core clock bank and the interconnect to use independent
/// firmware transports. A shared transport can be bound behind ports.
pub struct Performance<'a, C: Provider<B> + ?Sized, F: ?Sized, B: ?Sized = (), I: ?Sized = ()> {
    /// Absolute clock requests, already bound to the active client.
    pub clocks: &'a mut C,
    /// Clock provider transport.
    pub clock_bus: &'a mut B,
    /// Directional bandwidth requests dedicated to this engine.
    pub fabric: &'a mut F,
    /// Interconnect transport.
    pub fabric_bus: &'a mut I,
    /// Codec frequency output.
    pub core: C::Id,
    /// Additional memory throughput floor for legacy BigOcean.
    /// Leave unset on Bigwave.
    pub memory: Option<C::Id>,
}

impl<C: Provider<B> + ?Sized, F: Path<I, Traffic> + ?Sized, B: ?Sized, I: ?Sized> Resources
    for Performance<'_, C, F, B, I>
{
    type Error = Kind;
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        vote: Vote,
    ) -> core::result::Result<(), Kind> {
        if self.memory == Some(self.core)
            || self.memory.is_none() && vote.memory_khz != 0
            || vote.khz == 0 && vote != Vote::default()
        {
            return Err(Kind::Invalid);
        }
        self.fabric
            .request(self.fabric_bus, h, vote.bandwidth.traffic())
            .await
            .map_err(|e| e.bus_kind())?;
        if let Some(id) = self.memory {
            self.clocks
                .request(self.clock_bus, h, id, Demand::from_khz(vote.memory_khz))
                .await
                .map_err(|e| e.bus_kind())?;
        }
        self.clocks
            .request(self.clock_bus, h, self.core, Demand::from_khz(vote.khz))
            .await
            .map_err(|e| e.bus_kind())
    }
}

impl<M: Mmio, D: Memory, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    /// Select the next job and ensure its bandwidth and clock demands
    /// are acknowledged before returning the dispatch snapshot. No job
    /// leaves the queue during reservation. An empty queue leaves any
    /// active demand intact until [`Self::expire`] allows an idle vote.
    /// Recover providers and [`Votes::restore`] before retrying an
    /// interrupted or failed update.
    pub async fn reserve<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        policy: Policy<'_>,
        votes: &mut Votes,
        p: &mut impl Resources,
    ) -> Result<Option<Dispatch>> {
        if policy.revision() != self.config().revision {
            return Err(Invalid::Table.into());
        }
        if votes.pending().is_some() {
            return Err(Invalid::Vote.into());
        }
        let next = self.next_job()?;
        if let Some(job) = next {
            votes.apply(p, h, policy.vote(job.demand())).await?;
        }
        Ok(next)
    }
}
