//! Two-context aggregation, acknowledgement and settling.
use crate::demand::{Contribution, Total};
use crate::error::bus;
use crate::{Error, Invalid, Key, Parameters, Request, Result, Scope, Type};
use core::time::Duration;
use hw::lifecycle::enter;
use hw::{Diag, Sleep};
use regulator::Settle;
use rpm::Rpm;
use rpm::{Fields, Resource, Set, Vote};
/// Physical rail description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// RPM address.
    pub resource: Resource,
    /// Regulator type.
    pub ty: Type,
    /// Delay on a rising software or pin enable.
    pub enable_time: Duration,
    /// Optional voltage slew rate (zero for firmware-managed).
    pub slew_uv_per_us: u32,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Accept initial requests.
    Attached,
    /// Sending initial levels.
    Starting,
    /// Accepting updates.
    Running,
    /// Replacing levels.
    Changing,
    /// Dropping levels.
    Stopping,
    /// Released.
    Stopped,
    /// Restore the last committed requests.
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
#[derive(Clone, Copy, Default)]
struct Pair {
    active: Parameters,
    sleep: Parameters,
}
impl Pair {
    fn set(self, set: Set) -> Parameters {
        match set {
            Set::Active => self.active,
            Set::Sleep => self.sleep,
        }
    }
}
impl Config {
    fn settling(self, old: Parameters, new: Parameters) -> Duration {
        let enabled = |p: &Parameters| {
            [Key::Enable, Key::PinEnable]
                .iter()
                .any(|&k| p.get(k).unwrap_or(0) != 0)
        };
        let ramp = match (old.get(Key::Voltage), new.get(Key::Voltage)) {
            (Some(a), Some(b)) => {
                regulator::ramp_time(a, b, self.slew_uv_per_us).unwrap_or_default()
            }
            _ => Duration::ZERO,
        };
        if !enabled(&old) && enabled(&new) {
            self.enable_time.max(ramp)
        } else {
            ramp
        }
    }
}
/// One physical resource with N independent consumers.
pub struct Controller<const N: usize> {
    pub(crate) cfg: Config,
    state: State,
    requests: [Option<Contribution>; N],
    committed: Pair,
    sent: [Parameters; 2],
    // Includes any unacknowledged fields. A cancelled update might still
    // reach the RPM. Restore must withdraw even newly introduced keys.
    exposed: [u32; 2],
    settle: Settle,
    // A request that never reached the committed set may have reached
    // hardware. Preserve the reverse voltage delta until restored.
    rollback: Duration,
}
impl<const N: usize> Controller<N> {
    /// No I/O. A fresh RPM resource inherits active votes at sleep entry.
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            state: State::Attached,
            requests: [None; N],
            committed: Pair {
                active: Parameters::EMPTY,
                sleep: Parameters::EMPTY,
            },
            sent: [Parameters::EMPTY; 2],
            exposed: [0; 2],
            settle: Settle::new(),
            rollback: Duration::ZERO,
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Requested values for a client.
    pub fn client(&self, idx: usize) -> Result<Option<Request>> {
        self.requests
            .get(idx)
            .map(|slot| slot.map(|contribution| contribution.request))
            .ok_or(Error::Invalid(Invalid::Client))
    }
    /// Borrow a physical supply consumer. Each replacement can change
    /// the voltage range, load and enable fields independently. Use the
    /// same selector ranges and high-power threshold for every consumer
    /// on this rail. Pass an empty slice on voltage switches and a zero
    /// threshold on regulators other than LDOs.
    pub fn consumer<'a>(
        &'a mut self,
        client: usize,
        scope: Scope,
        ranges: &'a [regulator::LinearRange],
        hpm_ua: u32,
    ) -> Result<crate::demand::Port<'a, N>> {
        self.client(client)?;
        Ok(crate::demand::Port {
            ty: self.cfg.ty,
            rail: self,
            client,
            scope,
            ranges,
            hpm_ua,
        })
    }
    /// Borrow a consumer with preconfigured voltage, load, mode or other
    /// fields. Level one selects `levels[0]`, level two `levels[1]`, and
    /// so on. Nonzero levels also assert the software enable vote. Level
    /// zero withdraws the complete vote for this consumer.
    ///
    /// Supply parameters in increasing order of required performance.
    /// Every entry must be valid for this regulator and may omit enable.
    /// This checks the table without I/O. Each operation still validates
    /// the aggregate against the other clients before requesting a change.
    pub fn preset<'a>(
        &'a mut self,
        client: usize,
        scope: Scope,
        levels: &'a [Parameters],
    ) -> Result<crate::level::Preset<'a, N>> {
        self.client(client)?;
        if levels.is_empty() || levels.len() > usize::from(u16::MAX) {
            return Err(Error::Invalid(Invalid::Preset));
        }
        for params in levels {
            if params.get(Key::Enable) == Some(0) {
                return Err(Error::Invalid(Invalid::Parameter(Key::Enable)));
            }
            Parameters::EMPTY.aggregate(self.cfg.ty, params)?;
        }
        Ok(crate::level::Preset {
            rail: self,
            client,
            scope,
            levels,
        })
    }
    /// Last committed aggregate. May differ from firmware after failure.
    pub fn aggregate(&self, set: Set) -> Parameters {
        self.committed.set(set)
    }
    fn proposed(&self, edit: Option<(usize, Option<Contribution>)>) -> Result<Pair> {
        if edit.is_some_and(|(i, _)| i >= N) {
            return Err(Error::Invalid(Invalid::Client));
        }
        let mut active = Total::EMPTY;
        let mut sleep = Total::EMPTY;
        for (i, &old) in self.requests.iter().enumerate() {
            let request = match edit {
                Some((j, new)) if j == i => new,
                _ => old,
            };
            if let Some(r) = request {
                if r.request.scope != Scope::Sleep {
                    active.add(self.cfg.ty, r)?;
                }
                if r.request.scope != Scope::Active {
                    sleep.add(self.cfg.ty, r)?;
                }
            }
        }
        Ok(Pair {
            active: active.resolve(self.cfg.ty)?,
            sleep: sleep.resolve(self.cfg.ty)?,
        })
    }
    /// Prepare initial demands. No RPC until start.
    pub fn stage(&mut self, idx: usize, r: Option<Request>) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        let r = r.map(Contribution::from);
        self.proposed(Some((idx, r)))?;
        self.requests[idx] = r;
        Ok(())
    }
    async fn send<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        set: Set,
        next: &Parameters,
        force: bool,
    ) -> Result<()> {
        let i = set as usize;
        let mut diff = Fields::<{ Key::ALL.len() }>::new();
        for key in Key::ALL {
            let bit = 1 << key as u8;
            let new = next.get(key);
            if self.exposed[i] & bit == 0 && new.is_none() {
                continue;
            }
            if !force && new == self.sent[i].get(key) {
                continue;
            }
            let field = new.map_or_else(
                || Vote::release(key.code()),
                |word| Vote::word(key.code(), word),
            );
            if !diff.insert(field) {
                return Err(Error::Invalid(Invalid::Capacity));
            }
        }
        if !diff.is_empty() {
            self.exposed[i] |= next.mask();
            b.vote(h, set, self.cfg.resource, diff.votes())
                .await
                .map_err(bus)?;
            self.exposed[i] = next.mask();
            self.sent[i] = *next;
        }
        Ok(())
    }
    async fn apply<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        target: &Pair,
        force: bool,
    ) -> Result<()> {
        self.settle.finish(h).await;
        let prev = if force {
            Parameters::EMPTY
        } else {
            self.committed.active
        };
        let settle = self.cfg.settling(prev, target.active);
        // Active-only requests on an otherwise unused rail must not leak
        // into sleep via the implicit RPM active-to-sleep fallback.
        let mut sleep = target.sleep;
        if target.active != target.sleep || self.exposed[1] != 0 {
            for key in Key::ALL {
                if target.active.get(key).is_some()
                    && sleep.get(key).is_none()
                    && key.sleep_zero(self.cfg.ty)
                {
                    sleep = sleep.with(self.cfg.ty, key, 0)?;
                }
            }
        } else {
            sleep = Parameters::EMPTY;
        }
        if force {
            // Restore can also follow a remote restart. Account for both
            // the previous voltage vote and a cold enable.
            self.settle.arm(self.rollback);
        } else {
            self.rollback = self.cfg.settling(target.active, prev);
        }
        self.settle.arm(settle);
        self.send(b, h, Set::Active, &target.active, force).await?;
        if force {
            self.rollback = Duration::ZERO;
        }
        self.send(b, h, Set::Sleep, &sleep, force).await?;
        self.settle.finish(h).await;
        self.rollback = Duration::ZERO;
        self.committed = *target;
        Ok(())
    }
    async fn transition<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        target: Pair,
        during: State,
        force: bool,
    ) -> Result<()> {
        enter(h, &mut self.state, during);
        let result = self.apply(b, h, &target, force).await;
        let next = if result.is_err() {
            State::Failed
        } else if during == State::Stopping {
            State::Stopped
        } else {
            State::Running
        };
        enter(h, &mut self.state, next);
        result
    }
    /// Submit initial requests.
    pub async fn start<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.transition(b, h, self.proposed(None)?, State::Starting, false)
            .await
    }
    /// Submit a complete replacement for a consumer.
    pub async fn set<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        idx: usize,
        r: Request,
    ) -> Result<()> {
        self.change(b, h, idx, Some(r.into())).await
    }
    /// Withdraw a single consumer's contribution.
    pub async fn remove<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        idx: usize,
    ) -> Result<()> {
        self.change(b, h, idx, None).await
    }
    pub(crate) async fn change<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        idx: usize,
        r: Option<Contribution>,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let next = self.proposed(Some((idx, r)))?;
        self.transition(b, h, next, State::Changing, false).await?;
        self.requests[idx] = r;
        Ok(())
    }
    /// Replay the last requests after a firmware restart or interrupted change.
    /// If startup failed the initial staged requests are retried.
    pub async fn restore<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.transition(b, h, self.proposed(None)?, State::Starting, true)
            .await
    }
    /// Invalidate all local votes after dependent clients have quiesced.
    pub async fn stop<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        self.transition(b, h, Pair::default(), State::Stopping, false)
            .await?;
        self.requests.fill(None);
        Ok(())
    }
}
