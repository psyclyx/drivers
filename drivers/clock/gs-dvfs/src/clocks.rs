//! Clock framework view of synchronous ACPM domains.
//!
//! A demand votes for a minimum. A domain cannot be gated through this
//! interface, so `Off` releases to the inclusive policy floor. Use the
//! CMU gate separately. Match a devfreq minimum by rounding up to an
//! allowed FVMAP point. A [`Ceiling`] vote can temporarily reduce this
//! target. Limits round down, and release restores the latest demand.
//! Firmware still controls the running rate.
use crate::{Controller, Error, Invalid, Point, Result, State};
use clock::{Ceiling, Demand, Provider};
use hw::{Diag, Sleep};
use ipc::Rpc;

/// Convert a minimum frequency to firmware units without rounding down.
pub fn minimum(demand: Demand) -> Result<u32> {
    match demand {
        Demand::Rate(0) => Err(Error::Invalid(Invalid::Frequency)),
        Demand::Rate(hz) => {
            u32::try_from(hz.div_ceil(1000)).map_err(|_| Error::Invalid(Invalid::Frequency))
        }
        Demand::Gate | Demand::Off => Ok(0),
    }
}

/// Convert a cap to firmware units without exceeding it.
pub fn maximum(limit: Ceiling) -> Result<u32> {
    match limit {
        Ceiling::Unbounded => Ok(u32::MAX),
        Ceiling::Rate(0..=999) => Err(Error::Invalid(Invalid::Frequency)),
        Ceiling::Rate(hz) => Ok(u32::try_from(hz / 1000).unwrap_or(u32::MAX)),
    }
}
/// A live domain and the device's permitted operating range.
pub struct Output<'d, 'a> {
    ctrl: &'d mut Controller<'a>,
    floor: u32,
    ceiling: u32,
    target: Option<Point>,
    limit: Ceiling,
}
impl<'d, 'a> Output<'d, 'a> {
    /// Borrow a started domain with no outstanding shared-memory vote.
    /// Limits are inclusive, in kHz. Use `0..=u32::MAX` for the entire table.
    pub fn new(ctrl: &'d mut Controller<'a>, floor: u32, ceiling: u32) -> Result<Self> {
        if ctrl.state() != State::Running || ctrl.voted() {
            return Err(Error::Invalid(Invalid::State));
        }
        ctrl.domain().select(floor, ceiling)?;
        Ok(Self {
            ctrl,
            floor,
            ceiling,
            target: None,
            limit: Ceiling::Unbounded,
        })
    }
    /// Borrow a domain using the physically permitted range from ECT.
    pub fn calibrated(ctrl: &'d mut Controller<'a>, table: &crate::opp::Table<'_>) -> Result<Self> {
        let domain = ctrl.domain();
        if table.domain().id() != domain.id() || !table.domain().points().eq(domain.points()) {
            return Err(Invalid::Domain.into());
        }
        Self::new(ctrl, table.lowest().khz, table.highest().khz)
    }
    /// The lowest allowed point that meets this request.
    pub fn resolve(&self, demand: Demand) -> Result<Point> {
        self.ctrl
            .domain()
            .select(self.floor.max(minimum(demand)?), self.ceiling)
    }
    fn below(&self, khz: u32) -> Result<Point> {
        let max = self.ceiling.min(khz);
        self.ctrl
            .domain()
            .points()
            .filter(|p| (self.floor..=max).contains(&p.khz))
            .max_by_key(|p| p.khz)
            .ok_or(Error::Invalid(Invalid::Frequency))
    }
    fn clipped(&self, target: Point, limit: Ceiling) -> Result<Point> {
        let max = maximum(limit)?;
        if target.khz <= max {
            Ok(target)
        } else {
            self.below(max)
        }
    }
    /// Accepted demand before application of any temporary cap.
    pub const fn target(&self) -> Option<Point> {
        self.target
    }
    /// Most recently accepted dynamic cap.
    pub const fn limit(&self) -> Ceiling {
        self.limit
    }
    /// ACPM index, also the clock identifier.
    pub const fn id(&self) -> u8 {
        self.ctrl.domain().id()
    }
}
/// A group of physical domains sharing one ACPM DVFS service endpoint.
pub struct Clocks<'c, 'd, 'a>(&'c mut [Output<'d, 'a>]);
impl<'c, 'd, 'a> Clocks<'c, 'd, 'a> {
    /// Borrow unique domains. Each identifier names one firmware writer.
    pub fn new(outputs: &'c mut [Output<'d, 'a>]) -> Result<Self> {
        for (i, out) in outputs.iter().enumerate() {
            if outputs[..i].iter().any(|x| x.id() == out.id()) {
                return Err(Error::Invalid(Invalid::Domain));
            }
        }
        Ok(Self(outputs))
    }
    fn output(&mut self, id: u8) -> Result<&mut Output<'d, 'a>> {
        self.0
            .iter_mut()
            .find(|out| out.id() == id)
            .ok_or(Error::Invalid(Invalid::Domain))
    }
}
impl<B: Rpc<4> + ?Sized> Provider<B> for Clocks<'_, '_, '_> {
    type Id = u8;
    type Error = Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: u8,
        demand: Demand,
    ) -> Result<()> {
        let out = self.output(id)?;
        let target = out.resolve(demand)?;
        let point = out.clipped(target, out.limit)?;
        out.ctrl.set_rate(b, h, point.khz).await?;
        out.target = Some(target);
        Ok(())
    }
}

impl<B: Rpc<4> + ?Sized> Provider<B, Ceiling> for Clocks<'_, '_, '_> {
    type Id = u8;
    type Error = Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: u8,
        limit: Ceiling,
    ) -> Result<()> {
        let out = self.output(id)?;
        let target = if let Some(p) = out.target {
            p
        } else {
            if limit == Ceiling::Unbounded {
                return Ok(());
            }
            // Reject an impossible cap before I/O. Remember the original
            // point before the first write, even if that write is cancelled.
            out.below(maximum(limit)?)?;
            let running = out.ctrl.rate(b, h).await?;
            let p = out.below(running)?;
            out.target = Some(p);
            p
        };
        let point = out.clipped(target, limit)?;
        out.ctrl.set_rate(b, h, point.khz).await?;
        out.limit = limit;
        Ok(())
    }
}
