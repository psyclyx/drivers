//! Vote aggregation and delivery. linux: drivers/clk/qcom/clk-rpmh.c.
use crate::{
    Clock, Invalid, Output, Result, Unsupported,
    clocks::{BINDINGS, Votes, gate, scale},
    error::fault,
};
use clock::{Demand, Provider};
use cmd_db::{Db, aux::Bcm};
use hw::{ByteSource, Diag, Sleep, lifecycle::enter};
use rpmh::{Command, Rpmh, Set};

/// Controller lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Addresses unknown.
    New,
    /// Accepting votes.
    Running,
    /// A vote is on its way. Left behind by a cancelled request.
    Changing,
    /// A vote failed. Call [`Controller::restore`].
    Failed,
}
hw::staged! {
    State {
        New => Attached,
        Running => Running,
        Changing => Configured,
        Failed => Failed,
    }
}
const N: usize = Clock::ALL.len();
#[derive(Clone, Copy)]
struct Resource {
    addr: u32,
    unit: u64,
    // A request was made, so the boot votes may be gone.
    touched: bool,
    sent: Votes,
}

/// All clocks of `qcom,canoe-rpmh-clk`.
pub struct Controller {
    state: State,
    resources: [Resource; N],
    requests: [Demand; BINDINGS],
}
impl Default for Controller {
    fn default() -> Self {
        Self::new()
    }
}
impl Controller {
    /// No votes, no addresses.
    pub const fn new() -> Self {
        Self {
            state: State::New,
            resources: [Resource {
                addr: 0,
                unit: 1,
                touched: false,
                sent: Votes {
                    active: 0,
                    sleep: None,
                },
            }; N],
            requests: [Demand::Off; BINDINGS],
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Look up the resources. A missing buffer only makes its clock
    /// unavailable. Sends nothing: boot votes stay until the first request
    /// for a clock. linux: clk_rpmh_probe.
    pub fn start<S: ByteSource, H: Diag + ?Sized>(&mut self, h: &H, db: &Db<S>) -> Result<()> {
        if self.state != State::New {
            return Err(Invalid::State.into());
        }
        for clock in Clock::ALL {
            let r = &mut self.resources[clock as usize];
            r.addr = 0;
            let Some(e) = db.get(clock.name()) else {
                if clock.required() {
                    return Err(Unsupported::Absent(clock).into());
                }
                continue;
            };
            if clock.scales() {
                // Without factors the vote unit is unknown.
                let factors = Bcm::read(db, &e).ok_or(Unsupported::Absent(clock))?;
                r.unit = u64::from(factors.unit) * 1000;
            }
            r.addr = e.addr + clock.offset();
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Last vote the resource took. `None` while the boot votes hold.
    pub fn votes(&self, clock: Clock) -> Option<Votes> {
        let r = &self.resources[clock as usize];
        r.touched.then_some(r.sent)
    }
    /// Accepted request for a binding.
    pub fn requested(&self, id: u16) -> Result<Demand> {
        Output::decode(id)?;
        Ok(self.requests[usize::from(id)])
    }
    fn target(&self, clock: Clock, edit: Option<(u16, Demand)>) -> Result<Votes> {
        let (mut normal, mut active) = (false, false);
        let mut rate = Demand::Off;
        for id in 0..BINDINGS as u16 {
            let Ok(out) = Output::decode(id) else {
                continue;
            };
            if out.clock != clock {
                continue;
            }
            let d = match edit {
                Some((i, d)) if i == id => d,
                _ => self.requests[usize::from(id)],
            };
            rate = rate.merge(d);
            if d != Demand::Off {
                normal |= !out.active_only;
                active |= out.active_only;
            }
        }
        if clock.scales() {
            scale(rate, self.resources[clock as usize].unit)
        } else {
            Ok(gate(clock, normal, active))
        }
    }
    // The sleep vote goes first, so that a rail never drops in sleep after
    // its user was told it is on. Only a release may return early.
    async fn send<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        clock: Clock,
        v: Votes,
        force: bool,
    ) -> Result<()> {
        let r = &mut self.resources[clock as usize];
        r.touched = true;
        if let Some(sleep) = v.sleep
            && (force || r.sent.sleep != v.sleep)
        {
            bus.write(h, Set::Sleep, &[Command::new(r.addr, sleep)])
                .await
                .map_err(fault)?;
            r.sent.sleep = v.sleep;
        }
        if force || r.sent.active != v.active {
            let c = [Command::new(r.addr, v.active)];
            // The endpoint keeps an active value for the wake set too.
            if v.active & !rpmh::bcm::COMMIT == 0 && !force {
                bus.post(h, &c).await
            } else {
                bus.write(h, Set::Active, &c).await
            }
            .map_err(fault)?;
            r.sent.active = v.active;
        }
        Ok(())
    }
    /// Replace the request for one binding. Several users of one binding
    /// go through [`clock::Manager`].
    pub async fn set<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: u16,
        demand: Demand,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let out = Output::decode(id)?;
        if matches!(demand, Demand::Rate(_)) && !out.clock.scales() {
            return Err(Invalid::Rate.into());
        }
        if self.resources[out.clock as usize].addr == 0 {
            return Err(Unsupported::Absent(out.clock).into());
        }
        let v = self.target(out.clock, Some((id, demand)))?;
        let old = self.votes(out.clock);
        if old != Some(v) {
            enter(h, &mut self.state, State::Changing);
            let r = self.send(b, h, out.clock, v, old.is_none()).await;
            let next = if r.is_ok() {
                State::Running
            } else {
                State::Failed
            };
            enter(h, &mut self.state, next);
            r?;
        }
        self.requests[usize::from(id)] = demand;
        Ok(())
    }
    /// Send the accepted votes of every clock that was requested, after a failed
    /// or cancelled request.
    pub async fn restore<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state == State::New {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Failed);
        for clock in Clock::ALL {
            if !self.resources[clock as usize].touched {
                continue;
            }
            let v = self.target(clock, None)?;
            self.send(b, h, clock, v, true).await?;
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
}
impl<B: Rpmh + ?Sized> Provider<B> for Controller {
    type Id = u16;
    type Error = crate::Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: u16,
        demand: Demand,
    ) -> Result<()> {
        self.set(b, h, id, demand).await
    }
}
