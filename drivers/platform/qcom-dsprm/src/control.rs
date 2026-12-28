//! Serialize the tokenless CDSPRM protocol while allowing unsolicited
//! resource requests in both directions.
//!
//! linux: cdsprm_rpmsg_send_details, cdsprm_rpmsg_callback,
//! process_cdsp_request_thread, process_rm_request and
//! process_delayed_rm_request in drivers/soc/qcom/cdsprm.c.
use crate::{
    Command, Corner, Error, Fault, Priority, Result, Table, Thermal, Unsupported, Vtcm, Wait,
    error::{SETTINGS, STATE, WIRE, hardware, transport},
    wire::{self, Latency, Message},
};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::Paced,
};
use ipc::{BusError, Packet};
/// Host deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Initial compute firmware announcement.
    pub version: Bound,
    /// One compute operation or settings replay.
    pub command: Bound,
    /// ADSP manual vote exchange.
    pub vote: Bound,
    /// Stable SMEM power snapshot.
    pub stats: Bound,
}

impl Timeouts {
    /// Linux PGS timeout. Use finite host budgets for unbounded RPMsg
    /// and snapshot paths.
    pub const LINUX: Self = Self {
        version: Bound::new(ms(5000), us(100)),
        command: Bound::new(ms(500), us(100)),
        vote: Bound::new(ms(3000), us(100)),
        stats: Bound::new(ms(10), us(20)),
    };
}
/// Host latency policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Qos {
    /// Resume latency in microseconds.
    pub latency_us: u32,
    /// Strict upper bound on each vote duration.
    pub max_hold_ms: u32,
    /// Ticks per millisecond of the DSP and host counter.
    pub ticks_per_ms: u32,
}

impl Qos {
    /// Linux SYS_CLK_TICKS_PER_MS for the common architectural timebase.
    pub const TICKS_PER_MS: u32 = 19_200;
    pub(crate) const fn valid(self) -> bool {
        self.latency_us <= i32::MAX as u32 && self.max_hold_ms != 0 && self.ticks_per_ms != 0
    }
    /// Expired or excessive votes withdraw an old deadline.
    pub const fn check(self, now: u64, end: u64) -> Option<u64> {
        let max = (self.max_hold_ms as u64) * (self.ticks_per_ms as u64);
        if now < end && end - now < max {
            Some(end)
        } else {
            None
        }
    }
}
/// Compute resource features selected by the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// CPU resume latency, when supported.
    pub qos: Option<Qos>,
    /// Enable shared power corner coordination.
    pub cx_limit: bool,
    /// Bounded waits.
    pub timeouts: Timeouts,
}

impl Config {
    /// Start with optional host capabilities disabled.
    pub const LINUX: Self = Self {
        qos: None,
        cx_limit: false,
        timeouts: Timeouts::LINUX,
    };
}
/// Settings retained for reapplication after restart.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile<'a> {
    /// Active VTCM partition table.
    pub table: Option<Table<'a>>,
    /// Last accepted NPU operating corner.
    pub corner: Corner,
    /// NPU activity.
    pub active: bool,
    /// Compute scheduling policy.
    pub priority: Option<Priority>,
    /// Camera activity.
    pub camera: bool,
    /// Current cooling levels.
    pub thermal: Thermal,
    /// Whether the DSP may end processes. Left alone if unset, and with
    /// firmware that does not know it.
    pub kill: Option<bool>,
}

impl Profile<'_> {
    /// No active resource requests.
    pub const EMPTY: Self = Self {
        table: None,
        corner: Corner::Off,
        active: false,
        priority: None,
        camera: false,
        thermal: Thermal { hvx: 0, cdsp: 0 },
        kill: None,
    };
    fn validate(self, config: Config) -> Result<()> {
        if let Some(table) = self.table {
            table.validate()?;
        }
        if !self.thermal.valid() || config.qos.is_some_and(|q| !q.valid()) {
            return Err(SETTINGS);
        }
        if !config.cx_limit && (self.active || self.camera || self.corner != Corner::Off) {
            return Err(Error::Unsupported(Unsupported::Limit));
        }
        Ok(())
    }
}
impl<'a> Profile<'a> {
    pub(crate) fn replay(self, step: u8) -> Option<Command<'a>> {
        match step {
            0 => self.table.map(|t| Command::Partition(Vtcm::Set, t)),
            1 => (self.corner != Corner::Off).then_some(Command::Corner(self.corner)),
            2 => self.active.then_some(Command::Activity(true)),
            3 => self.priority.map(Command::Priority),
            4 => self.camera.then_some(Command::Camera(true)),
            5 => (self.thermal != Thermal::default()).then_some(Command::Thermal(self.thermal)),
            6 => self.kill.map(Command::Kill),
            _ => None,
        }
    }
    fn accepted(&mut self, command: Command<'a>, allowed: Option<Corner>) {
        match command {
            Command::Partition(op, table) => match op {
                Vtcm::Set => self.table = Some(table),
                Vtcm::Remove => self.table = None,
                Vtcm::Test => (),
            },
            Command::Priority(p) => self.priority = Some(p),
            Command::Corner(c) => self.corner = allowed.filter(|&v| v != Corner::Off).unwrap_or(c),
            Command::Activity(on) => self.active = on,
            Command::Camera(on) => self.camera = on,
            Command::Thermal(t) => self.thermal = t,
            Command::Kill(on) => self.kill = Some(on),
        }
    }
}
/// Synchronous host resource provider. Each method applies one vote.
/// None releases this client's constraint. The host selects CPUs and
/// clock devices. Return success for a limit only once it is effective.
pub trait Resources {
    /// Provider error class.
    type Error: BusError;
    /// Counter shared with the DSP.
    fn counter(&self) -> u64;
    /// Adjust permitted CPU resume latency.
    fn latency(&mut self, microseconds: Option<u32>) -> core::result::Result<(), Self::Error>;
    /// Set L3 frequency in kHz.
    fn l3(&mut self, khz: Option<u32>) -> core::result::Result<(), Self::Error>;
    /// Apply the NPU corner limit.
    fn limit(&mut self, corner: Option<Corner>) -> core::result::Result<(), Self::Error>;
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Host settings validated.
    Attached,
    /// Waiting for the remote version.
    Negotiating,
    /// Reapplying preserved commands.
    Restoring,
    /// Accepting host requests.
    Running,
    /// Link or local state requires recovery.
    Failed,
    /// Host votes removed.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Negotiating => Handoff,
        Restoring => Configured,
        Running => Running,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// One dispatcher action.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// No incoming request.
    Idle,
    /// Outgoing packet did not fit.
    Blocked,
    /// Received a firmware version.
    Version(u32),
    /// Completed initial settings.
    Restored,
    /// Command published, awaiting a completion.
    Published,
    /// Current command committed.
    Complete,
    /// Latency deadline changed.
    Latency(Option<u64>),
    /// Requested L3 vote applied.
    L3(u32),
    /// NPU corner ceiling applied.
    Limit(Corner),
    /// Local NPU limit application failed.
    Refused(hw::Kind),
    /// Limit outcome sent to firmware.
    Acknowledged,
    /// Irrelevant or unsolicited completion.
    Ignored(Message),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Ack {
    None,
    Corner,
    Activity,
    Partition,
    Test,
    Kill,
}
impl Ack {
    pub(crate) const fn expected(cmd: Command<'_>, prior: Corner) -> Self {
        match cmd {
            Command::Corner(c) if c as u32 > prior as u32 || matches!(c, Corner::Off) => {
                Self::Corner
            }
            Command::Activity(true) => Self::Activity,
            Command::Partition(Vtcm::Test, _) => Self::Test,
            Command::Partition(..) => Self::Partition,
            Command::Kill(_) => Self::Kill,
            _ => Self::None,
        }
    }
}
#[derive(Clone, Copy)]
struct Pending<'a> {
    command: Command<'a>,
    expected: Ack,
    sent: bool,
}
/// Single CDSPRM channel, including restoration progress.
#[must_use]
pub struct Controller<'a> {
    config: Config,
    boot: ipc::Binding,
    state: State,
    profile: Profile<'a>,
    version: u32,
    replay: u8,
    pending: Option<Pending<'a>>,
    ack: Option<Corner>,
    deadline: Option<u64>,
    l3: bool,
    limit: bool,
}
impl<'a> Controller<'a> {
    /// Validate host features and settings without accessing the transport.
    pub fn new(config: Config, profile: Profile<'a>) -> Result<Self> {
        profile.validate(config)?;
        Ok(Self {
            config,
            profile,
            boot: ipc::Binding::new(),
            state: State::Attached,
            version: 0,
            replay: 0,
            pending: None,
            ack: None,
            deadline: None,
            l3: false,
            limit: false,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last announcement or zero before discovery.
    pub const fn version(&self) -> u32 {
        self.version
    }
    /// Latest committed settings.
    pub const fn profile(&self) -> Profile<'a> {
        self.profile
    }
    /// Next latency expiration in host architectural counter ticks.
    pub const fn deadline(&self) -> Option<u64> {
        self.deadline
    }
    /// True after restoration or a request, including any required limit ACK.
    pub const fn ready(&self) -> bool {
        matches!(self.state, State::Running) && self.pending.is_none() && self.ack.is_none()
    }
    /// Begin negotiation. The peer advertises its version spontaneously.
    pub fn open(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Negotiating);
        Ok(())
    }
    fn queue(&mut self, command: Command<'a>, previous: Corner) -> Result<()> {
        command.validate()?;
        match command {
            Command::Partition(..) if self.version < 2 => {
                return Err(Error::Unsupported(Unsupported::Vtcm));
            }
            Command::Kill(_) if self.version < 3 => {
                return Err(Error::Unsupported(Unsupported::Kill));
            }
            Command::Activity(_) | Command::Corner(_) | Command::Camera(_)
                if !self.config.cx_limit =>
            {
                return Err(Error::Unsupported(Unsupported::Limit));
            }
            _ => (),
        }
        self.pending = Some(Pending {
            command,
            expected: Ack::expected(command, previous),
            sent: false,
        });
        Ok(())
    }
    /// Queue one user operation. Activity is the caller's aggregate state.
    pub fn begin(&mut self, command: Command<'a>) -> Result<()> {
        if !self.ready() {
            return Err(STATE);
        }
        self.queue(command, self.profile.corner)
    }
    /// Cancel a user command only before transport ownership transfer.
    pub fn cancel(&mut self) -> Result<()> {
        if self.state != State::Running || self.pending.is_none_or(|p| p.sent) {
            return Err(STATE);
        }
        self.pending = None;
        Ok(())
    }
    fn restore(&mut self, h: &(impl Diag + ?Sized)) -> Result<bool> {
        while self.replay < 7 {
            let step = self.replay;
            self.replay += 1;
            if let Some(cmd) = self.profile.replay(step)
                && !(matches!(cmd, Command::Kill(_)) && self.version < 3)
            {
                self.queue(cmd, Corner::Off)?;
                return Ok(false);
            }
        }
        enter(h, &mut self.state, State::Running);
        Ok(true)
    }
    fn latency(&mut self, host: &mut impl Resources, end: Option<u64>) -> Result<Event> {
        if self.deadline.is_some() != end.is_some() {
            host.latency(end.and(self.config.qos.map(|q| q.latency_us)))
                .map_err(hardware)?;
        }
        self.deadline = end;
        Ok(Event::Latency(end))
    }
    fn apply_limit(&mut self, host: &mut impl Resources, corner: Corner) -> Result<Event> {
        let result = if self.config.cx_limit {
            host.limit(Some(corner)).map_err(|e| e.bus_kind())
        } else {
            Err(hw::Kind::Unsupported)
        };
        match result {
            Ok(()) => {
                self.limit = true;
                self.ack = Some(corner);
                Ok(Event::Limit(corner))
            }
            Err(hw::Kind::Gone) => Err(Error::Gone),
            Err(k) => {
                self.ack = Some(Corner::Off);
                Ok(Event::Refused(k))
            }
        }
    }
    fn clear(&mut self, host: &mut impl Resources) -> Result<()> {
        if self.deadline.is_some() {
            self.latency(host, None)?;
        }
        if self.l3 {
            host.l3(None).map_err(hardware)?;
            self.l3 = false;
        }
        if self.limit {
            host.limit(None).map_err(hardware)?;
            self.limit = false;
        }
        Ok(())
    }
    fn acknowledge(&mut self, msg: Message) -> Result<Event> {
        let Some(pending) = self.pending.filter(|p| p.sent) else {
            return Ok(Event::Ignored(msg));
        };
        let mut allowed = None;
        match (msg, pending.expected) {
            (Message::Corner(c), Ack::Corner) => allowed = Some(c),
            (Message::Activity, Ack::Activity) => (),
            (Message::Partition(status), Ack::Partition) | (Message::Test(status), Ack::Test) => {
                if status != 0 {
                    self.pending = None;
                    return Err(Error::Device(Fault::Vtcm(status)));
                }
            }
            (Message::Kill(status), Ack::Kill) => {
                if status != 0 {
                    self.pending = None;
                    return Err(Error::Device(Fault::Kill(status)));
                }
            }
            _ => return Ok(Event::Ignored(msg)),
        }
        self.profile.accepted(pending.command, allowed);
        self.pending = None;
        Ok(Event::Complete)
    }
    fn handle(
        &mut self,
        h: &(impl Diag + ?Sized),
        host: &mut impl Resources,
        msg: Message,
    ) -> Result<Event> {
        match msg {
            Message::Version(version) => {
                if self.pending.is_some() || self.state == State::Restoring {
                    return Err(Error::Device(Fault::Restart));
                }
                self.clear(host)?;
                self.version = version;
                self.replay = 0;
                enter(h, &mut self.state, State::Restoring);
                Ok(Event::Version(version))
            }
            Message::Latency(Latency::Enable(timestamp)) => {
                let Some(qos) = self.config.qos else {
                    return Ok(Event::Ignored(msg));
                };
                self.latency(host, qos.check(host.counter(), timestamp))
            }
            Message::Latency(Latency::Disable) => self.latency(host, None),
            Message::Latency(Latency::Ignore) => Ok(Event::Ignored(msg)),
            Message::L3(khz) => {
                host.l3(Some(khz)).map_err(hardware)?;
                self.l3 = true;
                Ok(Event::L3(khz))
            }
            Message::Limit(corner) => self.apply_limit(host, corner),
            _ => self.acknowledge(msg),
        }
    }
    fn verify(&mut self, h: &(impl Diag + ?Sized), generation: Option<u64>) -> Result<()> {
        if self.boot.bind(generation) {
            Ok(())
        } else {
            enter(h, &mut self.state, State::Failed);
            Err(Error::Gone)
        }
    }
    fn dispatch(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
        host: &mut impl Resources,
    ) -> Result<Event> {
        if self.deadline.is_some_and(|end| host.counter() >= end) {
            return self.latency(host, None);
        }
        if let Some(corner) = self.ack {
            let mut frame = [0; wire::TX];
            wire::simple(&mut frame, 4, corner as u32)?;
            if !p.try_send(&frame).map_err(transport)? {
                return Ok(Event::Blocked);
            }
            self.ack = None;
            return Ok(Event::Acknowledged);
        }
        // Drain an already queued response before sending another tokenless command.
        let mut rx = [0; 32];
        if let Some(n) = p.try_recv(&mut rx).map_err(transport)? {
            return self.handle(h, host, Message::parse(rx.get(..n).ok_or(WIRE)?)?);
        }
        if self.state == State::Restoring && self.pending.is_none() && self.restore(h)? {
            return Ok(Event::Restored);
        }
        let Some(pending) = self.pending.as_mut().filter(|p| !p.sent) else {
            return Ok(Event::Idle);
        };
        let mut frame = [0; wire::EXTENDED];
        let n = pending.command.write(&mut frame)?;
        if !p.try_send(&frame[..n]).map_err(transport)? {
            return Ok(Event::Blocked);
        }
        if pending.expected != Ack::None {
            pending.sent = true;
            return Ok(Event::Published);
        }
        self.profile.accepted(pending.command, None);
        self.pending = None;
        Ok(Event::Complete)
    }
    /// Apply any expired vote and process at most one incoming or outgoing
    /// message. Call on an incoming interrupt and on latency expiration.
    pub fn step(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
        host: &mut impl Resources,
    ) -> Result<Event> {
        if !matches!(
            self.state,
            State::Negotiating | State::Restoring | State::Running
        ) {
            return Err(STATE);
        }
        self.verify(h, p.generation())?;
        let result = self.dispatch(p, h, host);
        if let Err(e) = result
            && !(self.state == State::Running
                && matches!(e, Error::Device(Fault::Vtcm(_) | Fault::Kill(_))))
        {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    // A command wait can span a shorter unsolicited latency vote.
    fn interval(&self, host: &impl Resources, poll: Duration) -> Duration {
        if let (Some(end), Some(qos)) = (self.deadline, self.config.qos) {
            let ticks = end.saturating_sub(host.counter());
            let nanos = (u128::from(ticks) * 1_000_000).div_ceil(u128::from(qos.ticks_per_ms));
            poll.min(Duration::from_nanos(
                u64::try_from(nanos).unwrap_or(u64::MAX).max(1),
            ))
        } else {
            poll
        }
    }
    /// Resume a negotiation, settings replay, request or pending limit
    /// acknowledgement. A timeout leaves the outstanding command intact.
    pub async fn finish(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        host: &mut impl Resources,
    ) -> Result<()> {
        if self.ready() {
            return self.verify(h, p.generation());
        }
        if self.state == State::Negotiating {
            let mut version = Paced::start(h, Wait::Version, self.config.timeouts.version);
            while self.state == State::Negotiating {
                self.step(p, h, host)?;
                if self.state == State::Negotiating {
                    version
                        .not_yet_unread_in(self.interval(host, self.config.timeouts.version.poll))
                        .await?;
                }
            }
            version.ready(());
        }
        let mut command = Paced::start(h, Wait::Command, self.config.timeouts.command);
        while !self.ready() {
            self.step(p, h, host)?;
            if !self.ready() {
                command
                    .not_yet_unread_in(self.interval(host, self.config.timeouts.command.poll))
                    .await?;
            }
        }
        command.ready(Ok(()))
    }
    /// Wait for version discovery and replay retained settings.
    pub async fn start(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        host: &mut impl Resources,
    ) -> Result<()> {
        self.open(h)?;
        self.finish(p, h, host).await
    }
    /// Queue and complete one host operation.
    pub async fn execute(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        host: &mut impl Resources,
        command: Command<'a>,
    ) -> Result<()> {
        self.begin(command)?;
        self.finish(p, h, host).await
    }
    /// Release all outstanding local votes after a clean service drain.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized), host: &mut impl Resources) -> Result<()> {
        if !self.ready() {
            return Err(STATE);
        }
        self.reset(h, host)
    }
    /// After transport teardown and removal of stale messages, discard
    /// in-flight commands and host votes. Retain committed settings.
    pub fn reset(&mut self, h: &(impl Diag + ?Sized), host: &mut impl Resources) -> Result<()> {
        if let Err(e) = self.clear(host) {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.boot.reset();
        self.version = 0;
        self.pending = None;
        self.ack = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
