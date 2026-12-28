//! Aggregation and delivery.
//! linux: rpmh_regulator_send_aggregate_requests.
use crate::{
    Invalid, Result, Unsupported,
    error::fault,
    rail::{Bound, ENABLE, Kind, Registers, VOLTAGE},
};
use hw::{Diag, Sleep, lifecycle::enter};
use regulator::{
    Level,
    demand::{Consumer, Demand},
};
use rpmh::{Command, Rpmh, Set};

/// Power sets a client's requests count in. linux: `qcom,set`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scope {
    /// While the processors run, `_ao` regulators.
    Active,
    /// While they sleep, `_so` regulators.
    Sleep,
    /// Always.
    Both,
}
impl Scope {
    const fn covers(self, sleep: bool) -> bool {
        match self {
            Self::Active => !sleep,
            Self::Sleep => sleep,
            Self::Both => true,
        }
    }
}
/// Controller lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No request yet. The boot votes hold.
    New,
    /// Accepting requests.
    Running,
    /// A request is on its way. Left behind by a cancelled one.
    Changing,
    /// A request failed. Call [`Controller::restore`].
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
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Request {
    Corner(u16),
    Demand(Demand),
}
#[derive(Clone, Copy, Debug)]
struct Client {
    scope: Scope,
    request: Option<Request>,
}

/// One physical rail with `N` clients.
pub struct Controller<const N: usize> {
    rail: Bound,
    state: State,
    clients: [Client; N],
    sent: [Registers; 2],
    // A sleep vote was made. It never goes back to following the active
    // one. linux: sleep_request_sent.
    split: bool,
    // A client request was accepted, which ends the platform defaults.
    asked: bool,
}
impl<const N: usize> Controller<N> {
    /// No request.
    pub const fn new(rail: Bound) -> Self {
        Self {
            rail,
            state: State::New,
            clients: [Client {
                scope: Scope::Both,
                request: None,
            }; N],
            sent: [Registers([None; 4]); 2],
            split: false,
            asked: false,
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Rail and address.
    pub const fn rail(&self) -> &Bound {
        &self.rail
    }
    /// Registers last sent for the active set, and for the sleep set if it
    /// differs.
    pub fn sent(&self) -> (Registers, Option<Registers>) {
        (self.sent[0], self.split.then_some(self.sent[1]))
    }
    /// Lend slot `client` to one consumer. Its requests count in `scope`.
    pub fn port(&mut self, client: u8, scope: Scope) -> Result<Port<'_, N>> {
        if usize::from(client) >= N {
            return Err(Invalid::Client(client).into());
        }
        Ok(Port {
            rail: self,
            client: usize::from(client),
            scope,
        })
    }
    fn target(&self, sleep: bool, edit: Option<(usize, Client)>) -> Result<Registers> {
        let own = self
            .clients
            .iter()
            .enumerate()
            .map(|(i, c)| match edit {
                Some((j, new)) if i == j => new,
                _ => *c,
            })
            .filter(|c| c.scope.covers(sleep))
            .filter_map(|c| c.request);
        let (mut corner, mut demand, mut any) = (0, Demand::OFF, false);
        for r in own {
            any = true;
            match r {
                Request::Corner(c) => corner = corner.max(c),
                Request::Demand(d) => {
                    let overflow = matches!(
                        (demand.load_ua, d.load_ua),
                        (Some(a), Some(b)) if a.checked_add(b).is_none()
                    );
                    demand = demand.merge(d).ok_or(if overflow {
                        Invalid::Load
                    } else {
                        Invalid::Voltage
                    })?;
                }
            }
        }
        match self.rail.rail.kind {
            Kind::Arc { .. } if any => self.rail.corner(corner),
            Kind::Arc { .. } if !self.asked && edit.is_none() => self.rail.initial(),
            // Every client left: off, or the lowest corner there is.
            Kind::Arc { .. } => self.rail.corner(0),
            _ => self.rail.demand(demand),
        }
    }
    // The largest voltage the clients accept, in mV.
    fn ceiling(&self, edit: (usize, Client)) -> u32 {
        self.clients
            .iter()
            .enumerate()
            .map(|(i, c)| if i == edit.0 { edit.1 } else { *c })
            .filter(|c| c.scope.covers(false))
            .filter_map(|c| match c.request {
                Some(Request::Demand(d)) => d.voltage.map(|v| v.1 / 1000),
                _ => None,
            })
            .min()
            .unwrap_or(u32::MAX)
    }
    async fn send<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        to: [Registers; 2],
        force: bool,
        ack: bool,
    ) -> Result<()> {
        let [active, sleep] = to;
        // Until the sets first differ the sleep set stays open and the
        // rail keeps its active state.
        let first =
            !self.split && (0..4).any(|i| sleep.0[i].is_some() && sleep.0[i] != active.0[i]);
        if self.split || first {
            // A cancelled first sleep vote has to be repaired as well.
            self.split = true;
            let (c, n) = commands(self.rail.addr, self.sent[1], sleep, force || first);
            if n != 0 {
                bus.write(h, Set::Sleep, &c[..n]).await.map_err(fault)?;
                self.sent[1] = sleep;
            }
        }
        let old = self.sent[0];
        // With the first sleep vote the wake values must be complete.
        let (c, n) = commands(self.rail.addr, old, active, force || first);
        if n != 0 {
            let rises = (0..4).any(|i| active.0[i].unwrap_or(0) > old.0[i].unwrap_or(0));
            if force || ack || rises || self.rail.rail.ack {
                bus.write(h, Set::Active, &c[..n]).await
            } else {
                bus.post(h, &c[..n]).await
            }
            .map_err(fault)?;
            self.sent[0] = active;
        }
        Ok(())
    }
    async fn change<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        i: usize,
        client: Client,
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Running) {
            return Err(Invalid::State.into());
        }
        let edit = Some((i, client));
        let to = [self.target(false, edit)?, self.target(true, edit)?];
        let ack = matches!(self.rail.rail.kind, Kind::Vrm(_))
            && self.sent[0].0[VOLTAGE].is_some_and(|mv| mv > self.ceiling((i, client)));
        enter(h, &mut self.state, State::Changing);
        let r = self.send(bus, h, to, false, ack).await;
        let next = if r.is_ok() {
            State::Running
        } else {
            State::Failed
        };
        enter(h, &mut self.state, next);
        r?;
        self.clients[i] = client;
        self.asked = true;
        Ok(())
    }
    /// Send the platform defaults before any client asks. Linux does this
    /// for rails with `qcom,send-defaults`.
    pub async fn start<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::New {
            return Err(Invalid::State.into());
        }
        self.resend(bus, h).await
    }
    /// Send the accepted requests again, after a failed or cancelled one.
    pub async fn restore<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state == State::New {
            return Err(Invalid::State.into());
        }
        self.resend(bus, h).await
    }
    async fn resend<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
    ) -> Result<()> {
        let to = [self.target(false, None)?, self.target(true, None)?];
        enter(h, &mut self.state, State::Failed);
        self.send(bus, h, to, true, true).await?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
}
/// The registers that change, in a safe order: a regulator is configured
/// before it is enabled and disabled before it is reconfigured. Each waits
/// for the one before. linux: rpmh_regulator_reorder_cmds.
pub(crate) fn commands(
    addr: u32,
    old: Registers,
    new: Registers,
    all: bool,
) -> ([Command; 4], usize) {
    let mut out = [Command::default(); 4];
    let mut n = 0;
    let off = new.0[ENABLE] == Some(0);
    let order = if off { [1, 0, 2, 3] } else { [0, 2, 3, 1] };
    for i in order {
        if let Some(data) = new.0[i]
            && (all || old.0[i] != new.0[i])
        {
            out[n] = Command {
                addr: addr + 4 * i as u32,
                data,
                wait: true,
            };
            n += 1;
        }
    }
    (out, n)
}

/// One consumer of a rail.
pub struct Port<'a, const N: usize> {
    rail: &'a mut Controller<N>,
    client: usize,
    scope: Scope,
}
/// Corners of an ARC rail. The numbers are those of
/// `include/dt-bindings/regulator/qcom,rpmh-regulator-levels.h`: 64 for
/// low SVS, 256 for nominal and so on. A corner the rail lacks rounds up.
impl<B: Rpmh + ?Sized, const N: usize> Level<B> for Port<'_, N> {
    type Error = crate::Error;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        level: u16,
    ) -> Result<()> {
        if !matches!(self.rail.rail.rail.kind, Kind::Arc { .. }) {
            return Err(Unsupported::Demand.into());
        }
        let client = Client {
            scope: self.scope,
            request: (level != 0).then_some(Request::Corner(level)),
        };
        self.rail.change(bus, h, self.client, client).await
    }
}
/// Enable, voltage range and load of a VRM regulator, or the enable of a
/// switch.
impl<B: Rpmh + ?Sized, const N: usize> Consumer<B> for Port<'_, N> {
    type Error = crate::Error;
    async fn demand<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        d: Demand,
    ) -> Result<()> {
        let kind = self.rail.rail.rail.kind;
        if !d.valid() {
            return Err(Invalid::Voltage.into());
        }
        // A switch passes its input on and knows no voltage.
        if matches!(kind, Kind::Arc { .. }) || d.voltage.is_some() && !matches!(kind, Kind::Vrm(_))
        {
            return Err(Unsupported::Demand.into());
        }
        let client = Client {
            scope: self.scope,
            request: (d != Demand::OFF).then_some(Request::Demand(d)),
        };
        self.rail.change(bus, h, self.client, client).await
    }
}
