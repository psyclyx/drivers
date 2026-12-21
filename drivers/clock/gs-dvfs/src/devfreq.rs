//! Device frequency control for ACPM domains. Linux gs-devfreq.c
//! and exynos-dm.c. The caller supplies clocks and power, a DVFS RPC
//! endpoint, and the policy floor, cap and optional boot deadline.
//! Keep the owner alive across suspend. Retry any interrupted power
//! transition before accepting new votes.
use crate::{
    Controller, Invalid, Result,
    clocks::{maximum, minimum},
    constraints::{self, Graph, Link, Setting},
    opp::Table,
};
use clock::{Ceiling, Demand, Provider};
use hw::{Diag, Instant, Sleep, lifecycle::enter};
use ipc::Rpc;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No firmware contact.
    Attached,
    /// Discovering and initializing rates.
    Starting,
    /// Ready for minimum votes and caps.
    Running,
    /// Releasing device constraints.
    Suspending,
    /// Suspended rate active.
    Suspended,
    /// Restoring device constraints.
    Resuming,
    /// Applying the reboot floor.
    Rebooting,
    /// Reboot rates active.
    Reboot,
    /// Detached.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Suspending => Handoff,
        Suspended => Stopped,
        Resuming => Handoff,
        Rebooting => Handoff,
        Reboot => Running,
        Stopped => Stopped,
    }
}
/// Temporary boot floor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Boost {
    /// Requested minimum in kHz.
    pub khz: u32,
    /// Release deadline.
    pub until: Instant,
}

/// Device frequency policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Steady-state QoS minimum and soft ceiling in kHz.
    pub base: Setting,
    /// Temporary minimum.
    pub boost: Option<Boost>,
    /// Suspend rate override in kHz, otherwise use ECT.
    pub suspend: Option<u32>,
    /// Minimum rate on reboot, zero for the ordinary floor.
    pub reboot: u32,
    /// Optional FVP release ID, separate from the ACPM domain ID.
    pub fvp: Option<u8>,
    /// Send maximum policy changes to ACPM.
    pub publish_max: bool,
}

impl Config {
    /// No additional policy or firmware notifications.
    pub const OPEN: Self = Self {
        base: Setting::OPEN,
        boost: None,
        suspend: None,
        reboot: 0,
        fvp: None,
        publish_max: false,
    };
}

/// Hardware domains with dependency ordering. Fixed-size scratch and
/// the acknowledged rates are owned here rather than by each future.
pub struct Manager<'a, const N: usize> {
    ctrl: [Controller<'a>; N],
    tables: [Table<'a>; N],
    cfg: [Config; N],
    graph: Graph<'a, N>,
    state: State,
    votes: [Setting; N],
    live: [Setting; N],
    plan: [Setting; N],
    pending: Option<usize>,
}

impl<'a, const N: usize> Manager<'a, N> {
    /// Bind distinct firmware domains. Constraint links use array
    /// indices, while clock consumers use firmware IDs.
    pub fn new(tables: [Table<'a>; N], cfg: [Config; N], links: &'a [Link<'a>]) -> Result<Self> {
        let graph = Graph::new(links)?;
        for (i, (t, c)) in tables.iter().zip(&cfg).enumerate() {
            let id = t.domain().id();
            if tables[..i].iter().any(|d| d.domain().id() == id)
                || c.fvp.is_some() && cfg[..i].iter().any(|p| p.fvp == c.fvp)
            {
                return Err(Invalid::Domain.into());
            }
            if c.base.maximum < t.lowest().khz
                || c.base.rate > t.highest().khz
                || c.suspend == Some(0)
            {
                return Err(Invalid::Frequency.into());
            }
        }
        let ctrl = tables.map(|t| Controller::new(t.domain(), false));
        Ok(Self {
            ctrl,
            tables,
            cfg,
            graph,
            state: State::Attached,
            votes: [Setting::OPEN; N],
            live: [Setting::OPEN; N],
            plan: [Setting::OPEN; N],
            pending: None,
        })
    }
    /// Lifecycle phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Firmware domain whose last transaction lacks acknowledgement.
    pub fn pending(&self) -> Option<u8> {
        self.pending.map(|i| self.tables[i].domain().id())
    }
    /// Latest fully acknowledged plan for a clock. Query the actual
    /// frequency via [Self::rate] to observe autonomous firmware limits.
    pub fn setting(&self, id: u8) -> Result<Setting> {
        if self.pending.is_some()
            || !matches!(
                self.state,
                State::Running | State::Suspended | State::Reboot
            )
        {
            return Err(Invalid::State.into());
        }
        Ok(self.live[self.find(id)?])
    }
    fn find(&self, id: u8) -> Result<usize> {
        self.tables
            .iter()
            .position(|t| t.domain().id() == id)
            .ok_or(Invalid::Domain.into())
    }
    /// Next boost expiration. Issue [Self::refresh] at that time.
    pub fn deadline(&self, now: Instant) -> Option<Instant> {
        self.cfg
            .iter()
            .filter_map(|c| c.boost)
            .map(|b| b.until)
            .filter(|&t| t > now)
            .min()
    }
    /// Read one live firmware rate in kHz.
    pub async fn rate<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        id: u8,
    ) -> Result<u32> {
        self.setting(id)?;
        self.ctrl[self.find(id)?].rate(b, h).await
    }
    fn prepare(
        &mut self,
        now: Instant,
        mode: State,
        change: Option<(usize, Setting)>,
    ) -> Result<()> {
        let mut request = self.votes;
        if let Some((i, v)) = change {
            request[i] = v;
        }
        for (i, want) in request.iter_mut().enumerate() {
            let cfg = self.cfg[i];
            want.maximum = want.maximum.min(cfg.base.maximum);
            match mode {
                State::Suspending => {
                    let off = self.tables[i].resume(cfg.suspend).khz;
                    if cfg.fvp.is_some() {
                        want.maximum = want.maximum.min(off);
                        want.rate = off;
                    } else {
                        want.rate = want.rate.max(off);
                    }
                }
                State::Rebooting => {
                    want.rate = want.rate.max(if cfg.reboot == 0 {
                        cfg.base.rate
                    } else {
                        cfg.reboot
                    });
                }
                _ => {
                    want.rate = want.rate.max(cfg.base.rate);
                    if let Some(boost) = cfg.boost
                        && now < boost.until
                    {
                        want.rate = want.rate.max(boost.khz);
                    }
                }
            }
        }
        self.plan = self.graph.resolve(&self.tables, request)?;
        Ok(())
    }
    async fn program<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        i: usize,
        to: Setting,
        force: bool,
    ) -> Result<()> {
        let before = self.live[i];
        let policy = self.cfg[i].publish_max && (force || before.maximum != to.maximum);
        let rate = force || before.rate != to.rate;
        if !policy && !rate {
            // A local ceiling can change without moving this rate. Keep
            // the resolved limit even when no firmware command is needed.
            self.live[i] = to;
            return Ok(());
        }
        self.pending = Some(i);
        // Open a raised limit before increasing the request. Lower a
        // limit only after the previous vote has been reduced.
        let first = force || to.maximum > before.maximum;
        if policy && first {
            self.ctrl[i].policy(b, h, to.maximum).await?;
        }
        if rate {
            self.ctrl[i].set_rate(b, h, to.rate).await?;
        }
        if policy && !first {
            self.ctrl[i].policy(b, h, to.maximum).await?;
        }
        self.live[i] = to;
        self.pending = None;
        Ok(())
    }
    async fn flush<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        // Complete restoration of a possibly partial change before
        // touching a clock at either end of one of its dependencies.
        if let Some(i) = self.pending {
            self.program(b, h, i, self.live[i], true).await?;
        }
        for n in 0..N {
            let i = self.graph.order()[n];
            if self.plan[i].rate < self.live[i].rate {
                self.program(b, h, i, self.plan[i], false).await?;
            }
        }
        for n in (0..N).rev() {
            let i = self.graph.order()[n];
            self.program(b, h, i, self.plan[i], false).await?;
        }
        Ok(())
    }

    /// Read current rates, publish the initial FVP points and activate
    /// the starting plan. Restart here after an interrupted handoff.
    pub async fn start<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Starting
        ) {
            return Err(Invalid::State.into());
        }
        self.votes = [Setting::OPEN; N];
        self.prepare(h.now(), State::Starting, None)?;
        enter(h, &mut self.state, State::Starting);
        self.pending = None;
        for i in 0..N {
            let rate = self.ctrl[i].start(b, h).await?;
            self.live[i] = Setting {
                rate,
                maximum: u32::MAX,
            };
            if self.cfg[i].fvp.is_some() {
                self.ctrl[i]
                    .initial(b, h, self.tables[i].boot().khz)
                    .await?;
            }
        }
        self.flush(b, h).await?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    async fn update<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        change: Option<(usize, Setting)>,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.prepare(h.now(), State::Running, change)?;
        self.flush(b, h).await?;
        if let Some((i, v)) = change {
            self.votes[i] = v;
        }
        Ok(())
    }
    /// Reapply committed votes and release expired boosts. After a
    /// failed update this restores every affected clock, including
    /// supporting clocks whose first writes had already succeeded.
    pub async fn refresh<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.update(b, h, None).await
    }
    async fn transition<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: State,
    ) -> Result<()> {
        let (from, to) = match mode {
            State::Suspending => (State::Running, State::Suspended),
            State::Resuming => (State::Suspended, State::Running),
            State::Rebooting => (State::Running, State::Reboot),
            _ => return Err(Invalid::State.into()),
        };
        if self.state != mode && (self.pending.is_some() || self.state != from) {
            return Err(Invalid::State.into());
        }
        self.prepare(h.now(), mode, None)?;
        enter(h, &mut self.state, mode);
        if mode != State::Rebooting {
            for cfg in self.cfg {
                if let Some(id) = cfg.fvp {
                    constraints::active(b, h, id, mode == State::Resuming).await?;
                }
            }
        }
        self.flush(b, h).await?;
        enter(h, &mut self.state, to);
        Ok(())
    }
    /// Release AP constraints and switch to suspend rates. Stop
    /// collecting performance counter samples before this step.
    pub async fn suspend<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.transition(b, h, State::Suspending).await
    }
    /// Reacquire AP constraints and reapply active client demands.
    pub async fn resume<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.transition(b, h, State::Resuming).await
    }
    /// Freeze requests with the reboot floors in place.
    pub async fn reboot<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.transition(b, h, State::Rebooting).await
    }
    /// Detach after clients have released their votes.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.pending.is_some() || !matches!(self.state, State::Running | State::Reboot) {
            return Err(Invalid::State.into());
        }
        for domain in &mut self.ctrl {
            domain.stop(h)?;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
impl<B: Rpc<4> + ?Sized, const N: usize> Provider<B> for Manager<'_, N> {
    type Id = u8;
    type Error = crate::Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: u8,
        demand: Demand,
    ) -> Result<()> {
        let i = self.find(id)?;
        let rate = minimum(demand)?;
        if rate > self.tables[i].highest().khz {
            return Err(Invalid::Frequency.into());
        }
        self.update(
            b,
            h,
            Some((
                i,
                Setting {
                    rate,
                    ..self.votes[i]
                },
            )),
        )
        .await
    }
}
impl<B: Rpc<4> + ?Sized, const N: usize> Provider<B, Ceiling> for Manager<'_, N> {
    type Id = u8;
    type Error = crate::Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: u8,
        limit: Ceiling,
    ) -> Result<()> {
        let i = self.find(id)?;
        let maximum = maximum(limit)?;
        self.update(
            b,
            h,
            Some((
                i,
                Setting {
                    maximum,
                    ..self.votes[i]
                },
            )),
        )
        .await
    }
}
