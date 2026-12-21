//! Cable isolation and timer work. linux: usb_cdev_work,
//! suspend_usb, resume_usb, usb_connected_notifier.
use crate::{
    Demand, Error, Fault, Intervals, Invalid, Result, Stats,
    timing::{deadline, sample},
};
use charger::{Gate, GateMode};
use hw::{Clock, Diag, Instant, Kind, Sleep, error::BusError, lifecycle::enter};

/// Verified physical state handed over by the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Handoff {
    /// Power permitted. Include current physical attachment.
    Open(bool),
    /// Power, data and CC toggling have already been inhibited.
    Blocked,
}
/// Physical state and alarm owner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Awaiting handoff.
    New,
    /// Ordinary role handling is allowed.
    Open,
    /// Isolated until the thermal vote clears.
    Blocked,
    /// Isolated until the next contact check.
    Waiting,
    /// CC detection active with power and data still inhibited.
    Detecting,
    /// A gate operation is in progress, or was cancelled.
    Changing,
    /// Gate state unconfirmed after an error.
    Failed,
    /// Isolated and unregistered.
    Stopped,
}
hw::staged! { State{
    New=>Attached, Open=>Running, Blocked=>Running, Waiting=>Running,
    Detecting=>Running,Changing=>Handoff,Failed=>Failed,Stopped=>Stopped
}}
/// Alarm and notification work for the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use]
pub struct Update {
    /// Resulting connector state.
    pub state: State,
    /// Replace the previous alarm, or cancel it on `None`.
    pub next: Option<Instant>,
    /// Notify consumers of this completed release exactly once.
    pub resumed: Option<Stats>,
}
fn fault(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Gate(k).into(),
    }
}
/// Per-connector alarm state. Instants at boot, including zero, are valid.
#[must_use]
pub struct Controller {
    intervals: Intervals,
    state: State,
    demand: Demand,
    next: Option<Instant>,
    connected: Option<Instant>,
    tripped: Instant,
    to_trip: Option<core::time::Duration>,
    clear: Option<Instant>,
    unplug: Option<Instant>,
    edge: bool,
    stats: Option<Stats>,
}
impl Controller {
    /// Validate all timers without touching the port.
    pub fn new(intervals: Intervals) -> Result<Self> {
        intervals.validate()?;
        Ok(Self {
            intervals,
            state: State::New,
            demand: Demand::Unavailable,
            next: None,
            connected: None,
            tripped: Instant::ZERO,
            to_trip: None,
            clear: None,
            unplug: None,
            edge: false,
            stats: None,
        })
    }
    /// Physical state or recovery requirement.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last applied vote, usable with [`crate::Trip::read`].
    pub const fn demand(&self) -> Demand {
        self.demand
    }
    /// Last completed cooling episode.
    pub const fn stats(&self) -> Option<Stats> {
        self.stats
    }
    /// Pending alarm. Also changes on a positive contact edge.
    pub const fn next(&self) -> Option<Instant> {
        self.next
    }
    /// Adopt a verified port. Feed a fresh vote immediately after handoff.
    pub fn start(&mut self, h: &(impl Clock + Diag + ?Sized), initial: Handoff) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.clear = None;
        self.next = None;
        self.unplug = None;
        self.to_trip = None;
        self.edge = false;
        self.tripped = h.now();
        self.connected = matches!(initial, Handoff::Open(true)).then_some(self.tripped);
        let state = if initial == Handoff::Blocked {
            self.demand = Demand::Unavailable;
            State::Blocked
        } else {
            self.demand = Demand::Cool;
            State::Open
        };
        enter(h, &mut self.state, state);
        Ok(())
    }
    /// Relay a latched physical connection. A positive edge completes
    /// detection early. A negative edge can never authorize release.
    pub fn connected(&mut self, now: Instant, present: bool) {
        if self.state == State::Open {
            if present {
                self.connected.get_or_insert(now);
            } else {
                self.connected = None;
            }
        }
        if present {
            self.unplug = None;
            if self.state == State::Detecting {
                self.edge = true;
                self.next = Some(now);
            }
        }
    }
    fn trip(&mut self, now: Instant) {
        if self.state == State::Open {
            self.to_trip = self.connected.take().map(|t| now.since(t));
            self.tripped = now;
        }
        self.edge = false;
        self.next = None;
        self.unplug = None;
        self.clear = None;
    }
    async fn gate<B: ?Sized, H: Sleep + Diag + ?Sized, G: Gate<B> + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        g: &mut G,
        mode: GateMode,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Changing);
        self.next = None;
        self.edge = false;
        g.gate(b, h, mode).await.map_err(fault)?;
        let state = match mode {
            GateMode::Block => State::Blocked,
            GateMode::Detect => State::Detecting,
            GateMode::Open => State::Open,
        };
        enter(h, &mut self.state, state);
        Ok(())
    }
    async fn plugged<B: ?Sized, H: Sleep + Diag + ?Sized, G: Gate<B> + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        g: &mut G,
    ) -> Result<bool> {
        let previous = self.state;
        enter(h, &mut self.state, State::Changing);
        self.next = None;
        let present = g.plugged(b, h).await.map_err(fault)?;
        enter(h, &mut self.state, previous);
        Ok(present)
    }
    /// Force an unconditional inhibit, discarding any interrupted
    /// detection window. A new cool vote must qualify unplug again.
    pub async fn recover<B: ?Sized, H: Sleep + Diag + ?Sized, G: Gate<B> + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        g: &mut G,
    ) -> Result<()> {
        self.demand = Demand::Unavailable;
        self.trip(h.now());
        self.tripped = h.now();
        self.to_trip = None;
        if let Err(e) = self.gate(b, h, g, GateMode::Block).await {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        Ok(())
    }
    /// Apply a fresh vote on an alarm or connector or thermal event.
    /// Returns without sleeping across alarm intervals. On any failed
    /// operation, try to isolate the port unless the provider is gone.
    pub async fn step<B: ?Sized, H: Sleep + Diag + ?Sized, G: Gate<B> + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        g: &mut G,
        vote: Demand,
    ) -> Result<Update> {
        if !matches!(
            self.state,
            State::Open | State::Blocked | State::Waiting | State::Detecting
        ) {
            return Err(Invalid::State.into());
        }
        self.demand = vote;
        match self.apply(b, h, g).await {
            Ok(resumed) => Ok(Update {
                state: self.state,
                next: self.next,
                resumed,
            }),
            Err(e) => {
                self.next = None;
                if e == Error::Gone {
                    enter(h, &mut self.state, State::Failed);
                } else {
                    self.recover(b, h, g).await?;
                }
                Err(e)
            }
        }
    }
    async fn apply<B: ?Sized, H: Sleep + Diag + ?Sized, G: Gate<B> + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        g: &mut G,
    ) -> Result<Option<Stats>> {
        let now = h.now();
        if self.demand.blocked() {
            self.trip(now);
            match self.state {
                State::Blocked => {}
                State::Waiting => enter(h, &mut self.state, State::Blocked),
                _ => self.gate(b, h, g, GateMode::Block).await?,
            }
            return Ok(None);
        }
        if self.state == State::Open {
            let plugged = self.plugged(b, h, g).await?;
            self.connected(h.now(), plugged);
            return Ok(None);
        }
        if self.next.is_some_and(|at| now < at) {
            return Ok(None);
        }
        let clear = *self.clear.get_or_insert(now);
        if self.state != State::Detecting {
            self.gate(b, h, g, GateMode::Detect).await?;
            self.next = Some(deadline(
                h.now(),
                self.intervals.connected.as_nanos() as u64,
            )?);
            return Ok(None);
        }
        let present = self.edge || self.plugged(b, h, g).await?;
        let observed = h.now();
        self.gate(b, h, g, GateMode::Block).await?;
        if !sample(
            &mut self.unplug,
            observed,
            present,
            self.intervals.unplug.as_nanos() as u64,
        ) {
            self.next = Some(deadline(h.now(), self.intervals.poll.as_nanos() as u64)?);
            enter(h, &mut self.state, State::Waiting);
            return Ok(None);
        }
        self.gate(b, h, g, GateMode::Open).await?;
        let stats = Stats {
            to_trip: self.to_trip,
            throttled: clear.since(self.tripped),
            clearing: h.now().since(clear),
        };
        self.stats = Some(stats);
        self.connected = None;
        self.unplug = None;
        self.clear = None;
        Ok(Some(stats))
    }
    /// Cancel alarms and isolate the connector. Safe after cancellation.
    pub async fn stop<B: ?Sized, H: Sleep + Diag + ?Sized, G: Gate<B> + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        g: &mut G,
    ) -> Result<()> {
        if self.state != State::Stopped {
            self.recover(b, h, g).await?;
            enter(h, &mut self.state, State::Stopped);
        }
        Ok(())
    }
}
