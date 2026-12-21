//! Firmware cooling for Google accelerators.
//!
//! Linux gcip-thermal.c, gxp-thermal.c and edgetpu-thermal.c. Use
//! one controller per accelerator. A callback sends a kHz limit to
//! the current firmware or stages it on a powered-down controller.
//! Keep the same controller and provider across interrupted calls.
use crate::{Error, Invalid, Result, error::bus};
use hw::error::BusError;

/// Maximum rows in a GCIP DVFS table.
pub const MAX_STATES: usize = 26;

/// A firmware operating point. The host supplies these in descending order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Point {
    /// Clock rate in kilohertz.
    pub khz: u32,
    /// Estimated power in milliwatts.
    pub mw: u32,
}

/// Validated per-device DVFS rows, including duplicate cooling states.
#[derive(Clone, Copy, Debug)]
pub struct Table<'a>(&'a [Point]);
impl<'a> Table<'a> {
    /// Preserve state numbering. Duplicate rates must agree in power.
    pub fn new(points: &'a [Point]) -> Result<Self> {
        if points.len() > MAX_STATES
            || points.last().is_none_or(|p| p.khz == 0)
            || points.windows(2).any(|w| {
                w[1].khz > w[0].khz
                    || w[1].mw > w[0].mw
                    || w[1].khz == w[0].khz && w[1].mw != w[0].mw
            })
        {
            return Err(Invalid::Table.into());
        }
        Ok(Self(points))
    }
    /// Highest cooling state, the slowest operating point.
    pub const fn maximum(self) -> u32 {
        (self.0.len() - 1) as u32
    }

    /// Rate and power associated with a state index.
    pub fn point(self, state: u32) -> Result<Point> {
        self.0
            .get(state as usize)
            .copied()
            .ok_or_else(|| Invalid::Level.into())
    }

    /// Exact firmware measurement to estimated power in milliwatts.
    /// A powered-down accelerator consumes no active power.
    pub fn requested(self, khz: Option<u32>) -> Result<u32> {
        let Some(khz) = khz else {
            return Ok(0);
        };
        self.0
            .iter()
            .find(|p| p.khz == khz)
            .map(|p| p.mw)
            .ok_or_else(|| Invalid::Level.into())
    }
    fn first(self, allows: impl Fn(&Point) -> bool) -> u32 {
        self.0
            .iter()
            .position(allows)
            .map_or(self.maximum(), |i| i as u32)
    }
    /// Fastest state within the power budget. Saturates at the slowest.
    pub fn power_state(self, mw: u32) -> u32 {
        self.first(|p| p.mw <= mw)
    }
    /// State for an external maximum clock notification in kHz.
    pub fn rate_state(self, khz: u32) -> u32 {
        self.first(|p| p.khz <= khz)
    }
}

/// Inputs to the three cooling votes and the independent thermal pause.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Vote {
    /// Cooling device request by state index.
    State(u32),
    /// Cooling device request by available milliwatts. Replaces its state vote.
    Budget(u32),
    /// Host policy request by state index.
    User(u32),
    /// Firmware clock ceiling in kHz from the thermal notifier.
    Ceiling(u32),
    /// A paused device receives rate zero. Keep votes for resume.
    Pause(bool),
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Votes {
    pub(crate) governor: u32,
    pub(crate) user: u32,
    pub(crate) ceiling: u32,
    pub(crate) paused: bool,
}
impl Votes {
    pub(crate) fn state(self) -> u32 {
        self.governor.max(self.user).max(self.ceiling)
    }
    fn rate(self, table: Table<'_>) -> u32 {
        if self.paused {
            0
        } else {
            table.0[self.state() as usize].khz
        }
    }
    fn change(mut self, table: Table<'_>, vote: Vote) -> Result<Self> {
        match vote {
            Vote::State(s) => self.governor = s,
            Vote::Budget(mw) => self.governor = table.power_state(mw),
            Vote::User(s) => self.user = s,
            Vote::Ceiling(khz) => self.ceiling = table.rate_state(khz),
            Vote::Pause(paused) => self.paused = paused,
        }
        if self.state() > table.maximum() {
            return Err(Invalid::Level.into());
        }
        Ok(self)
    }
}

/// All three voters share one serialized firmware notification stream.
/// Changes made while paused take effect together on resume.
pub struct Controller<'a> {
    table: Table<'a>,
    accepted: Votes,
    pending: Option<Votes>,
}
impl<'a> Controller<'a> {
    /// Start in the default unthrottled state.
    pub fn new(table: Table<'a>) -> Self {
        Self {
            table,
            accepted: Votes::default(),
            pending: None,
        }
    }
    /// Highest state, with the strongest limit.
    pub const fn maximum(&self) -> u32 {
        self.table.maximum()
    }
    /// Last accepted cooling state, retained while paused.
    pub fn current(&self) -> u32 {
        self.accepted.state()
    }
    /// Accepted rate limit in kHz, or zero during a thermal pause.
    pub fn khz(&self) -> u32 {
        self.accepted.rate(self.table)
    }
    /// A potentially submitted notification must be replayed.
    pub const fn pending(&self) -> bool {
        self.pending.is_some()
    }

    /// Request a change. Recover the transport and call [Self::restore]
    /// on error or cancellation before taking an unrelated vote.
    pub async fn apply<F, E>(&mut self, notify: &mut F, vote: Vote) -> Result<()>
    where
        F: AsyncFnMut(u32) -> core::result::Result<(), E> + ?Sized,
        E: BusError,
    {
        if self.pending() {
            return Err(Invalid::State.into());
        }
        let next = self.accepted.change(self.table, vote)?;
        if next.paused == self.accepted.paused && (next.paused || next.state() == self.current()) {
            self.accepted = next;
            return Ok(());
        }
        self.pending = Some(next);
        self.restore(notify).await
    }
    /// Reissue an interrupted request, or replay the committed limit to
    /// newly booted firmware. This includes rank zero and a paused rate.
    pub async fn restore<F, E>(&mut self, notify: &mut F) -> Result<()>
    where
        F: AsyncFnMut(u32) -> core::result::Result<(), E> + ?Sized,
        E: BusError,
    {
        let next = *self.pending.get_or_insert(self.accepted);
        notify(next.rate(self.table)).await.map_err(bus)?;
        self.accepted = next;
        self.pending = None;
        Ok(())
    }
}
impl<F, E> thermal::Cooling<F> for Controller<'_>
where
    F: AsyncFnMut(u32) -> core::result::Result<(), E> + ?Sized,
    E: BusError,
{
    type Error = Error;
    fn maximum(&self) -> u32 {
        self.maximum()
    }
    fn current(&self) -> u32 {
        self.current()
    }
    async fn cool<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        notify: &mut F,
        _: &H,
        state: u32,
    ) -> Result<()> {
        self.apply(notify, Vote::State(state)).await
    }
}
