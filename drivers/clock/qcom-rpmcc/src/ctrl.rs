//! Clock votes and boot handoff. linux: rpm_smd_clk_probe.
use crate::error::bus;
use crate::{
    Clock, Error, Invalid, Output, Result, Votes,
    clocks::{ENABLE, SCALING},
};
use clock::{Demand, Provider};
use hw::lifecycle::enter;
use hw::{Diag, Sleep};
use rpm::Rpm;
use rpm::{Set, Vote};
/// Startup policy for Holi.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Hold BIMC high until sync.
    pub bootstrap_memory: bool,
    /// Retain all clocks at boot levels until sync.
    pub handoff: bool,
    /// Retain active XO and 19.2 MHz CNOC, SNOC and QUP votes.
    pub keep_alive: bool,
}

impl Config {
    /// Linux defaults without optional hardware handoff.
    pub const LINUX: Self = Self {
        bootstrap_memory: true,
        handoff: false,
        keep_alive: true,
    };
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No votes made.
    Attached,
    /// Establishing firmware scaling.
    Starting,
    /// Accepting client votes.
    Running,
    /// Updating a physical pair.
    Changing,
    /// Dropping votes.
    Stopping,
    /// No local clock votes.
    Stopped,
    /// Reconcile with firmware before reuse.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Changing => Configured,
        Stopping => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
const N: usize = Clock::ALL.len();
#[derive(Clone, Copy)]
struct Pair {
    normal: Demand,
    active: Demand,
    applied: Votes,
}
impl Pair {
    const OFF: Self = Self {
        normal: Demand::Off,
        active: Demand::Off,
        applied: Votes {
            active: 0,
            sleep: 0,
        },
    };
}
/// One controller for all clock resources on the RPM endpoint.
pub struct Controller {
    cfg: Config,
    state: State,
    held: bool,
    pairs: [Pair; N],
}
impl Controller {
    /// Prepare empty peer state.
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            state: State::Attached,
            held: true,
            pairs: [Pair::OFF; N],
        }
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last acknowledged physical levels, including boot and keepalive votes.
    pub const fn votes(&self, c: Clock) -> Votes {
        self.pairs[c as usize].applied
    }
    /// Last committed logical request.
    pub fn requested(&self, id: u16) -> Result<Demand> {
        let out = Output::decode(id)?;
        let p = self.pairs[out.clock as usize];
        Ok(if out.active_only { p.active } else { p.normal })
    }
    fn target(&self, c: Clock, p: Pair, boot: bool) -> Result<Votes> {
        let mut v = c.votes(p.normal, p.active)?;
        if self.cfg.keep_alive {
            v.active = v.active.max(c.votes(Demand::Off, c.keep())?.active);
        }
        if boot && self.cfg.handoff && c != Clock::BimcLog {
            let level = if c.kind() == crate::Kind::Rate {
                (i32::MAX as u32).div_ceil(1000)
            } else {
                1
            };
            v.active = v.active.max(level);
            v.sleep = v.sleep.max(level);
        }
        if boot && self.cfg.bootstrap_memory && c == Clock::Bimc {
            v.active = v.active.max(i32::MAX as u32);
        }
        Ok(v)
    }
    async fn update<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        c: Clock,
        target: Votes,
        force: bool,
    ) -> Result<()> {
        let applied = &mut self.pairs[c as usize].applied;
        if force || target.active != applied.active {
            b.vote(
                h,
                Set::Active,
                c.resource(),
                &[Vote::word(c.key(), target.active)],
            )
            .await
            .map_err(bus)?;
            applied.active = target.active;
        }
        if force || target.sleep != applied.sleep {
            b.vote(
                h,
                Set::Sleep,
                c.resource(),
                &[Vote::word(c.key(), target.sleep)],
            )
            .await
            .map_err(bus)?;
            applied.sleep = target.sleep;
        }
        Ok(())
    }
    fn finish<H: Diag + ?Sized>(&mut self, h: &H, r: Result<()>, success: State) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() { success } else { State::Failed },
        );
        r
    }
    async fn bootstrap<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        force: bool,
    ) -> Result<()> {
        if self.cfg.bootstrap_memory {
            let c = Clock::Bimc;
            b.vote(
                h,
                Set::Active,
                c.resource(),
                &[Vote::word(c.key(), i32::MAX as u32)],
            )
            .await
            .map_err(bus)?;
            self.pairs[c as usize].applied.active = i32::MAX as u32;
        }
        if self.cfg.handoff && self.held {
            self.replay(b, h, true, false).await?;
        }
        for context in [Set::Sleep, Set::Active] {
            b.vote(h, context, SCALING, &[Vote::word(ENABLE, 1)])
                .await
                .map_err(bus)?;
        }
        self.replay(b, h, self.held, force).await
    }
    async fn replay<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        boot: bool,
        force: bool,
    ) -> Result<()> {
        for clock in Clock::ALL {
            let target = self.target(clock, self.pairs[clock as usize], boot)?;
            self.update(b, h, clock, target, force).await?;
        }
        Ok(())
    }
    /// Bootstrap the memory clock, enable firmware scaling, install active
    /// keepalives and optional boot votes.
    pub async fn start<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.held = true;
        enter(h, &mut self.state, State::Starting);
        let r = self.bootstrap(b, h, false).await;
        self.finish(h, r, State::Running)
    }
    /// Release boot votes after all consumers have submitted initial demands.
    pub async fn sync<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Changing);
        let r = self.replay(b, h, false, false).await;
        if r.is_ok() {
            self.held = false;
        }
        self.finish(h, r, State::Running)
    }
    /// Replace one request. Retain the old logical pair until both firmware
    /// operations have succeeded. Recover interrupted updates with `restore`.
    pub async fn set<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: u16,
        demand: Demand,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let out = Output::decode(id)?;
        let clock = out.clock;
        let mut p = self.pairs[clock as usize];
        if out.active_only {
            p.active = demand;
        } else {
            p.normal = demand;
        }
        let target = self.target(clock, p, self.held)?;
        enter(h, &mut self.state, State::Changing);
        let r = self.update(b, h, clock, target, false).await;
        if r.is_ok() {
            p.applied = target;
            self.pairs[clock as usize] = p;
        }
        self.finish(h, r, State::Running)
    }
    /// Reestablish scaling and both votes for each logical pair. Valid
    /// after firmware restart, request failure or cancellation.
    pub async fn restore<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        let r = self.bootstrap(b, h, true).await;
        self.finish(h, r, State::Running)
    }
    /// Release local clock votes, leaving global scaling enabled. Callers
    /// must already have moved execution off clocks that will be dropped.
    pub async fn stop<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Stopping);
        let r = async {
            for c in Clock::ALL.into_iter().rev() {
                self.update(b, h, c, Votes::default(), false).await?;
            }
            self.pairs.fill(Pair::OFF);
            Ok(())
        }
        .await;
        self.finish(h, r, State::Stopped)
    }
}
impl<B: Rpm + ?Sized> Provider<B> for Controller {
    type Error = Error;
    type Id = u16;
    fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: u16,
        demand: Demand,
    ) -> impl core::future::Future<Output = Result<()>> {
        self.set(b, h, id, demand)
    }
}
