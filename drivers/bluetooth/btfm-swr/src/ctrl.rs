//! Reset, binding and stream changes.
//!
//! linux: btfm_swr.c btfm_swr_hw_init, btfm_swr_enable_port and
//! btfm_swr_disable_port.
use crate::{Dai, Error, Fault, Invalid, Params, Result, Variant, Wait, wire};
use core::time::Duration;
use hw::{Bound, Diag, Kind, Sleep, lifecycle::enter, time::ms, wait::Paced, wait::delay};
use soundwire::{Bus, BusError, Client, Manager, Number, Request, Schedule, wire as scp};

/// Fixed delays and bounds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Wait for the identity at a number.
    pub attach: Bound,
    /// Before the reset write.
    pub before_reset: Duration,
    /// After the reset write.
    pub reset: Duration,
    /// After the last stream closes.
    pub idle: Duration,
}
impl Config {
    /// linux: MAX_GET_DEV_NUM_RETRY tries 2 ms apart,
    /// DELAY_BEFORE_SLAVE_RESET, DELAY_FOR_SWR_SLAVE_RESET and
    /// DELAY_FOR_PORT_OPEN_MS.
    pub const LINUX: Self = Self {
        attach: Bound::new(ms(30), ms(2)),
        before_reset: ms(10),
        reset: ms(20),
        idle: ms(200),
    };
}

/// Stage of the peripheral.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Needs a reset before use.
    Detached,
    /// Reset, waiting for a new number.
    Enumerating,
    /// Bound, no stream open.
    Ready,
    /// At least one stream open.
    Active,
}
hw::staged! {
    State {
        Detached => Stopped,
        Enumerating => Reset,
        Ready => Configured,
        Active => Running,
    }
}

/// Planned edit of the open set.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Change {
    /// Add a stream.
    Open(Dai, Params),
    /// Remove a stream.
    Close(Dai),
    /// Remove every stream.
    Stop,
}

type Streams = [Option<Params>; Dai::ALL.len()];

/// Owner of the radio's audio ports. No I/O on drop.
#[must_use]
pub struct Controller {
    variant: Variant,
    config: Config,
    state: State,
    client: Client,
    assignment: Option<u64>,
    streams: Streams,
    pending: Option<Dai>,
    stopping: bool,
    /// The last close did not get its full delay.
    settling: bool,
}

fn bus(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}

impl Controller {
    /// Record the wiring. No I/O.
    pub const fn new(variant: Variant, config: Config) -> Self {
        Self {
            variant,
            config,
            state: State::Detached,
            client: Client(Number::FIRST),
            assignment: None,
            streams: [None; Dai::ALL.len()],
            pending: None,
            stopping: false,
            settling: false,
        }
    }
    /// Current stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Interface with an interrupted change. Its ports may be enabled.
    #[must_use]
    pub const fn pending(&self) -> Option<Dai> {
        self.pending
    }
    /// Format of an open stream.
    #[must_use]
    pub const fn stream(&self, dai: Dai) -> Option<Params> {
        self.streams[dai.index()]
    }

    // Poll the identity registers. The number may be empty for a while.
    async fn locate<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        number: Number,
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Attach, self.config.attach);
        loop {
            match Client(number).identify(b, h).await {
                Ok(id) if id == self.variant.id() => {
                    wait.ready(());
                    return Ok(());
                }
                Ok(_) => return Err(Fault::Identity.into()),
                Err(e) if e.bus_kind() == Kind::Gone => return Err(Error::Gone),
                Err(_) => wait.not_yet(0_u32).await?,
            }
        }
    }
    /// Reset the peripheral found at `number`. It then drops off the link
    /// and enumerates again, possibly at another number. The vendor
    /// driver does this before the first stream, also after all streams
    /// were closed.
    pub async fn reset<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        number: Number,
    ) -> Result<()> {
        if self.state == State::Active || self.pending.is_some() || self.stopping {
            return Err(Invalid::State.into());
        }
        if self.settling {
            delay(h, self.config.idle).await;
            self.settling = false;
        }
        enter(h, &mut self.state, State::Detached);
        self.locate(b, h, number).await?;
        delay(h, self.config.before_reset).await;
        enter(h, &mut self.state, State::Enumerating);
        let r = Client(number).write(b, h, scp::CONTROL, scp::RESET).await;
        r.map_err(bus)?;
        delay(h, self.config.reset).await;
        Ok(())
    }
    /// Adopt the number assigned after [`Self::reset`].
    pub async fn bind<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        number: Number,
    ) -> Result<()> {
        if self.state != State::Enumerating {
            return Err(Invalid::State.into());
        }
        self.locate(b, h, number).await?;
        self.client = Client(number);
        self.assignment = b.assignment(number);
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }

    // Validate a change and return the set it leads to.
    fn plan(&self, change: Change) -> Result<Streams> {
        if !matches!(self.state, State::Ready | State::Active) {
            return Err(Invalid::State.into());
        }
        let mut next = self.streams;
        match change {
            Change::Open(dai, params) => {
                if self.pending.is_some() || self.stopping {
                    return Err(Invalid::Pending.into());
                }
                wire::port(self.variant, dai)?;
                params.check(dai)?;
                if next[dai.index()].replace(params).is_some() {
                    return Err(Invalid::Stream.into());
                }
            }
            Change::Close(dai) => {
                if self.stopping || self.pending.is_some_and(|p| p != dai) {
                    return Err(Invalid::Pending.into());
                }
                if next[dai.index()].take().is_none() {
                    return Err(Invalid::Stream.into());
                }
            }
            Change::Stop => next = [None; Dai::ALL.len()],
        }
        Ok(next)
    }
    /// Requests of every stream that is open after `change`. Resolve them
    /// with the manager's map, add the paths of other devices and pass
    /// the schedule to the matching operation.
    pub fn requests(
        &self,
        change: Change,
    ) -> Result<impl Iterator<Item = Request> + Clone + use<>> {
        Ok(requests(self.variant, self.client.0, self.plan(change)?))
    }
    // The schedule must carry our requests and nothing else of ours.
    fn check(&self, next: &Streams, schedule: Schedule<'_>) -> Result<()> {
        let device = self.client.0;
        let wanted = requests(self.variant, device, *next);
        let ours = || schedule.paths().iter().filter(|p| p.device == device);
        let carried = wanted.clone().all(|r| {
            ours().any(|p| {
                p.peripheral.port == r.port
                    && p.peripheral.channels == r.channels
                    && p.direction == r.direction
                    && p.prepare == r.prepare
            })
        });
        if !carried || ours().count() != wanted.count() {
            return Err(Invalid::Schedule.into());
        }
        Ok(())
    }
    async fn apply<B: Manager + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        next: Streams,
        schedule: Schedule<'_>,
    ) -> Result<()> {
        // linux reads SCP_STATUS before a change and ignores the result.
        // Here a dead link stops the change.
        self.client.read(b, h, scp::CONTROL).await.map_err(bus)?;
        b.configure(h, schedule).await.map_err(bus)?;
        self.streams = next;
        self.pending = None;
        self.stopping = false;
        Ok(())
    }
    fn current<B: Bus + ?Sized>(&self, b: &B) -> Result<()> {
        if b.assignment(self.client.0) != self.assignment {
            return Err(Invalid::Stale.into());
        }
        Ok(())
    }
    /// Start a stream. `schedule` is the complete link schedule including
    /// it. On failure the stream counts as open and pending.
    pub async fn open<B: Manager + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        dai: Dai,
        params: Params,
        schedule: Schedule<'_>,
    ) -> Result<()> {
        let next = self.plan(Change::Open(dai, params))?;
        self.check(&next, schedule)?;
        self.current(b)?;
        self.streams = next;
        self.pending = Some(dai);
        enter(h, &mut self.state, State::Active);
        self.apply(b, h, next, schedule).await
    }
    /// Stop a stream. `schedule` no longer carries it. The last close
    /// waits and leaves the peripheral in need of a reset. May be
    /// repeated after a failure.
    pub async fn close<B: Manager + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        dai: Dai,
        schedule: Schedule<'_>,
    ) -> Result<()> {
        let next = self.plan(Change::Close(dai))?;
        self.check(&next, schedule)?;
        self.current(b)?;
        self.pending = Some(dai);
        self.apply(b, h, next, schedule).await?;
        self.settle(h).await;
        Ok(())
    }
    /// Stop every stream, interrupted ones included. `schedule` carries
    /// only other devices.
    pub async fn stop<B: Manager + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        schedule: Schedule<'_>,
    ) -> Result<()> {
        if self.state != State::Active {
            return Ok(());
        }
        let next = self.plan(Change::Stop)?;
        self.check(&next, schedule)?;
        self.current(b)?;
        self.stopping = true;
        self.apply(b, h, next, schedule).await?;
        self.settle(h).await;
        Ok(())
    }
    async fn settle<H: Sleep + Diag + ?Sized>(&mut self, h: &H) {
        if self.streams.iter().any(Option::is_some) {
            return;
        }
        self.settling = true;
        enter(h, &mut self.state, State::Detached);
        delay(h, self.config.idle).await;
        self.settling = false;
    }
    /// The peripheral left the link or lost power. Forgets the number and
    /// all streams without I/O. The host drops their paths from the next
    /// schedule.
    pub fn detached(&mut self, h: &(impl Diag + ?Sized)) {
        enter(h, &mut self.state, State::Detached);
        *self = Self::new(self.variant, self.config);
    }
}

fn requests(
    variant: Variant,
    device: Number,
    streams: Streams,
) -> impl Iterator<Item = Request> + Clone + use<> {
    Dai::ALL
        .into_iter()
        .zip(streams)
        .filter_map(move |(dai, params)| {
            let params = params?;
            Some(Request {
                device,
                port: variant.port(dai)?,
                channels: params.mask(),
                target: dai.target(),
                rate: params.codec.link_rate(params.hz),
                direction: dai.direction(),
                // The vendor manager never prepares channels.
                prepare: false,
            })
        })
}
