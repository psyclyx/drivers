//! CPU frequency, shared cache and bus cooling.
use crate::{Invalid, Levels, Result, error::bus};
use clock::{Ceiling, Provider};
use hw::{Diag, Sleep, lifecycle::enter};
use thermal::{Connection, Cooling};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No votes taken.
    Attached,
    /// Ready.
    Running,
    /// A clock vote may be visible.
    Changing,
    /// All thermal votes released.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Changing => Configured,
        Stopped => Stopped,
    }
}
/// One descending CPU to DSU and BCI table row in kHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Constraint {
    /// Minimum CPU rate for this row.
    pub cpu: u32,
    /// Maximum shared cache rate.
    pub dsu: u32,
    /// Maximum interconnect rate.
    pub bci: u32,
}

/// Optional supporting clock caps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link<'a, I> {
    /// Shared cache identifier.
    pub dsu: I,
    /// Interconnect identifier.
    pub bci: I,
    /// Ordered constraints.
    pub rows: &'a [Constraint],
}

/// Clock identities and supported operating points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a, I> {
    /// CPU clock.
    pub cpu: I,
    /// Descending performance levels.
    pub levels: Levels<'a>,
    /// Optional linked cooling.
    pub link: Option<Link<'a, I>>,
}

impl<I: Copy + Eq> Config<'_, I> {
    /// Validate all clocks and constraints before the first vote.
    pub fn validate(&self) -> Result<()> {
        if let Some(link) = self.link {
            if self.cpu == link.dsu || link.dsu == link.bci || link.bci == self.cpu {
                return Err(Invalid::Clocks.into());
            }
            let low = self.levels.point(self.levels.maximum())?.khz;
            if link.rows.last().is_none_or(|r| r.cpu > low)
                || link
                    .rows
                    .iter()
                    .any(|r| r.cpu == 0 || r.dsu == 0 || r.bci == 0)
                || link
                    .rows
                    .windows(2)
                    .any(|w| w[0].cpu <= w[1].cpu || w[0].dsu < w[1].dsu || w[0].bci < w[1].bci)
            {
                return Err(Invalid::Table.into());
            }
        }
        Ok(())
    }
    /// Select the first threshold at or below the CPU cap. The
    /// unconstrained state releases all three votes.
    pub fn caps(&self, state: u32) -> Result<[Ceiling; 3]> {
        let point = self.levels.point(state)?;
        let mut caps = [Ceiling::Unbounded; 3];
        if state != 0 {
            caps[0] = Ceiling::from_khz(point.khz);
            if let Some(link) = self.link {
                let row = link
                    .rows
                    .iter()
                    .find(|r| point.khz >= r.cpu)
                    .ok_or(Invalid::Table)?;
                caps[1] = Ceiling::from_khz(row.dsu);
                caps[2] = Ceiling::from_khz(row.bci);
            }
        }
        Ok(caps)
    }
}
/// Controller for one group of sibling CPUs.
pub struct Controller<'a, I> {
    cfg: Config<'a, I>,
    state: State,
    current: u32,
    pending: u32,
}

pub(crate) const fn order(tighten: bool) -> [usize; 3] {
    if tighten { [0, 1, 2] } else { [2, 1, 0] }
}

impl<'a, I: Copy + Eq> Controller<'a, I> {
    /// Bind a clock group. No clock access.
    pub const fn new(cfg: Config<'a, I>) -> Self {
        Self {
            cfg,
            state: State::Attached,
            current: 0,
            pending: 0,
        }
    }
    /// Access immutable bindings.
    pub const fn config(&self) -> Config<'a, I> {
        self.cfg
    }
    /// Lifecycle phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Acknowledged cooling level.
    pub const fn current(&self) -> u32 {
        self.current
    }
    /// Highest supported cooling level.
    pub const fn maximum(&self) -> u32 {
        self.cfg.levels.maximum()
    }
    /// Validate before accepting the first change.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.cfg.validate()?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    async fn write<
        P: Provider<B, Ceiling, Id = I> + ?Sized,
        B: ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        c: &mut Connection<'_, P, B>,
        h: &H,
        to: u32,
        tighten: bool,
    ) -> Result<()> {
        let caps = self.cfg.caps(to)?;
        let ids = [
            Some(self.cfg.cpu),
            self.cfg.link.map(|l| l.dsu),
            self.cfg.link.map(|l| l.bci),
        ];
        for i in order(tighten) {
            if let Some(id) = ids[i] {
                c.provider
                    .request(c.bus, h, id, caps[i])
                    .await
                    .map_err(bus)?;
            }
        }
        self.current = to;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Restore the last acknowledged cooling state after transport
    /// recovery. Safe to repeat after another interruption.
    pub async fn restore<
        P: Provider<B, Ceiling, Id = I> + ?Sized,
        B: ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        c: &mut Connection<'_, P, B>,
        h: &H,
    ) -> Result<()> {
        if self.state == State::Changing {
            self.write(c, h, self.current, self.current > self.pending)
                .await?;
        }
        Ok(())
    }
    /// Release all limits before returning the clock port.
    pub async fn stop<
        P: Provider<B, Ceiling, Id = I> + ?Sized,
        B: ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        c: &mut Connection<'_, P, B>,
        h: &H,
    ) -> Result<()> {
        self.cool(c, h, 0).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
impl<I: Copy + Eq, B: ?Sized, P: Provider<B, Ceiling, Id = I> + ?Sized>
    Cooling<Connection<'_, P, B>> for Controller<'_, I>
{
    type Error = crate::Error;
    fn maximum(&self) -> u32 {
        self.maximum()
    }
    fn current(&self) -> u32 {
        self.current()
    }
    async fn cool<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Connection<'_, P, B>,
        h: &H,
        state: u32,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if self.current == state {
            return Ok(());
        }
        if state > self.maximum() {
            return Err(Invalid::Level.into());
        }
        self.pending = state;
        enter(h, &mut self.state, State::Changing);
        self.write(c, h, state, state > self.current).await
    }
}
