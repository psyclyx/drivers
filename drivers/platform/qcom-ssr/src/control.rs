//! Ordered host and interprocessor notifications.
//!
//! linux: drivers/soc/qcom/msm_subsystem_restart.c,
//! notify_each_subsys_device, send_sysmon_notif, subsys_start,
//! subsys_stop and subsystem_restart_wq_func.
use crate::{
    Driven, Error, Event, Fault, Invalid, Protocol, Result, Stage,
    error::{NAME, NODE, STATE, TICKET},
    wire::valid,
};
use hw::{Diag, lifecycle::enter};
mod users;
pub use users::User;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Ready for an explicit transition.
    Idle,
    /// An ordered sequence is active.
    Transition,
    /// Notifying peers of a quiesced boot failure.
    Failing,
    /// Reconciliation required.
    Failed,
}
hw::staged! {
    State {
        Idle => Configured,
        Transition => Running,
        Failing => Running,
        Failed => Failed,
    }
}
/// A member in caller-supplied restart order. The controller updates
/// online state only on an acknowledged power operation or recovery.
#[derive(Debug, Clone, Copy)]
pub struct Node<'a> {
    name: &'a [u8],
    group: Option<u16>,
    monitor: Option<Protocol>,
    direct: bool,
    online: bool,
    last: Option<Stage>,
    selected: bool,
}
impl<'a> Node<'a> {
    /// Register the current state. A shared nonempty group identifier
    /// couples online peers during a restart. A missing monitor suppresses
    /// remote requests to this member only.
    pub const fn new(
        name: &'a [u8],
        group: Option<u16>,
        monitor: Option<Protocol>,
        online: bool,
    ) -> Self {
        Self {
            name,
            group,
            monitor,
            direct: false,
            online,
            last: if online {
                Some(Stage::AfterPowerup)
            } else {
                None
            },
            selected: false,
        }
    }
    /// Skip the ordinary system monitor shutdown request while retaining
    /// event notifications. Corresponds to PIL force shutdown.
    pub const fn direct_shutdown(mut self) -> Self {
        self.direct = true;
        self
    }
    /// Name reported in SSCTL events.
    pub const fn name(self) -> &'a [u8] {
        self.name
    }
    /// Registered or last acknowledged power state.
    pub const fn online(self) -> bool {
        self.online
    }
    /// Most recently dispatched lifecycle stage.
    pub const fn last(self) -> Option<Stage> {
        self.last
    }
    fn accepts(self, stage: Stage) -> bool {
        self.online
            && match self.monitor {
                None => false,
                Some(Protocol::Legacy) => stage == Stage::BeforeShutdown,
                Some(Protocol::Ssctl | Protocol::Confirmed | Protocol::Acknowledged) => true,
            }
    }
}
/// GLINK SSR subscription. A source can have multiple cleanup peers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Route<'a> {
    /// Index of the processor being stopped.
    pub source: usize,
    /// Index of the surviving GLINK SSR service owner.
    pub peer: usize,
    /// GLINK edge name carried in the cleanup request.
    pub label: &'a [u8],
}
/// Transition selected by the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Demand {
    /// Boot one offline member.
    Boot(usize),
    /// Gracefully stop one online member.
    Shutdown(usize),
    /// Force-stop and restart the online group.
    Restart(usize),
    /// Restart the online group, omitting requests to a crashed member.
    Crash(usize),
}

impl Demand {
    const fn target(self) -> usize {
        match self {
            Self::Boot(i) | Self::Shutdown(i) | Self::Restart(i) | Self::Crash(i) => i,
        }
    }
    const fn restart(self) -> bool {
        matches!(self, Self::Restart(_) | Self::Crash(_))
    }
    pub(crate) fn select(self, source: usize, group: Option<u16>, node: Node<'_>) -> bool {
        source == self.target()
            || self.restart() && node.online && group.is_some() && node.group == group
    }
    fn steps(self) -> &'static [Step] {
        match self {
            Self::Boot(_) => BOOT,
            Self::Shutdown(_) => SHUTDOWN,
            Self::Restart(_) | Self::Crash(_) => RESTART,
        }
    }
}
/// Host notifier phase.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// One of the four standard lifecycle stages.
    Transition(Stage),
    /// Dump notification before any image is released.
    Dump,
    /// Boot failed after quiescence.
    PowerupFailure,
}

/// Work issued to the owner of a hardware operation or IPC service.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action<'a> {
    /// Deliver an event to a surviving monitor, including initial state
    /// replay to a just-started monitor.
    Event {
        /// Member described by the event.
        from: usize,
        /// Monitor receiving the request.
        peer: usize,
        /// SSCTL or legacy event payload.
        event: Event<'a>,
    },
    /// Dispatch local callbacks in host priority order.
    Local(Phase),
    /// Ask the member's monitor to shut down gracefully.
    Shutdown,
    /// Quiesce drivers and stop the processor. A true value requests the
    /// force-stop sideband handshake before secure shutdown.
    Stop {
        /// The member is a healthy participant in a forced restart.
        force_stop: bool,
    },
    /// Release state held by a surviving remote peer.
    Cleanup {
        /// GLINK SSR destination.
        peer: usize,
        /// GLINK edge label.
        label: &'a [u8],
    },
    /// Complete optional dump collection after quiescence.
    Dump,
    /// Retire old mappings and resources.
    Release,
    /// Boot and wait for remote readiness.
    Boot,
}
/// Completion identity, unique within one controller lifetime.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ticket(u64);
/// Work item held until confirmation. The subject identifies the member
/// whose transition is in progress, including during replay to that member.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Task<'a> {
    /// Acknowledge only this exact operation.
    pub ticket: Ticket,
    /// Index of the member being transitioned.
    pub subject: usize,
    /// Outstanding action.
    pub action: Action<'a>,
}
#[derive(Clone, Copy)]
enum Step {
    Notify(Phase),
    Shutdown,
    Stop,
    Dump,
    Release,
    Boot,
}
const BEFORE_STOP: Step = Step::Notify(Phase::Transition(Stage::BeforeShutdown));
const AFTER_STOP: Step = Step::Notify(Phase::Transition(Stage::AfterShutdown));
const BEFORE_BOOT: Step = Step::Notify(Phase::Transition(Stage::BeforePowerup));
const AFTER_BOOT: Step = Step::Notify(Phase::Transition(Stage::AfterPowerup));
const BOOT: &[Step] = &[BEFORE_BOOT, Step::Boot, AFTER_BOOT];
const SHUTDOWN: &[Step] = &[
    BEFORE_STOP,
    Step::Shutdown,
    Step::Stop,
    AFTER_STOP,
    Step::Release,
];
const RESTART: &[Step] = &[
    BEFORE_STOP,
    Step::Stop,
    AFTER_STOP,
    Step::Notify(Phase::Dump),
    Step::Dump,
    Step::Release,
    BEFORE_BOOT,
    Step::Boot,
    AFTER_BOOT,
];
const FAILURE: &[Step] = &[Step::Notify(Phase::PowerupFailure)];
#[derive(Clone, Copy, Default)]
enum Part {
    #[default]
    Start,
    Forward,
    Replay,
    Local,
    Cleanup,
    Done,
}
#[derive(Default)]
struct Cursor {
    steps: &'static [Step],
    subject: usize,
    part: Part,
    index: usize,
}
impl Cursor {
    fn new(steps: &'static [Step]) -> Self {
        Self {
            steps,
            ..Self::default()
        }
    }
    fn part(&mut self, part: Part) {
        self.part = part;
        self.index = 0;
    }
    fn member(&mut self) {
        self.subject += 1;
        self.part(Part::Start);
    }
    fn next(&mut self) {
        self.steps = &self.steps[1..];
        self.subject = 0;
        self.part(Part::Start);
    }
}
/// Serialized domain of registered remote processors.
#[must_use]
pub struct Controller<'a> {
    nodes: &'a mut [Node<'a>],
    routes: &'a [Route<'a>],
    users: &'a mut [User],
    change: Option<users::Change>,
    demand: Option<Demand>,
    state: State,
    cursor: Cursor,
    serial: u64,
    pending: Option<Task<'a>>,
    failed: Option<usize>,
}
impl<'a> Controller<'a> {
    /// Validate membership, label lengths and every GLINK subscription.
    pub fn new(nodes: &'a mut [Node<'a>], routes: &'a [Route<'a>]) -> Result<Self> {
        if nodes.is_empty() {
            return Err(NODE);
        }
        for (i, node) in nodes.iter().enumerate() {
            if !valid(node.name, qmi::ssctl::MAX_NAME as usize)
                || node.name.contains(&b':')
                || nodes[..i].iter().any(|n| n.name == node.name)
            {
                return Err(NAME);
            }
        }
        for (i, r) in routes.iter().enumerate() {
            if r.source >= nodes.len()
                || r.peer >= nodes.len()
                || r.source == r.peer
                || !valid(r.label, 31)
                || routes[..i].contains(r)
            {
                return Err(Error::Invalid(Invalid::Route));
            }
        }
        Ok(Self {
            nodes,
            routes,
            users: &mut [],
            change: None,
            demand: None,
            state: State::Idle,
            cursor: Cursor::default(),
            serial: 0,
            pending: None,
            failed: None,
        })
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current state of a registered processor.
    pub fn node(&self, index: usize) -> Option<Node<'a>> {
        self.nodes.get(index).copied()
    }
    /// Start a transition. Membership of a coupled restart is fixed here.
    /// Use [Self::vote] for normal boot and shutdown of a managed member.
    pub fn begin(&mut self, h: &(impl Diag + ?Sized), demand: Demand) -> Result<()> {
        if !demand.restart() && self.managed(demand.target()) {
            return Err(STATE);
        }
        self.transition(h, demand)
    }
    fn transition(&mut self, h: &(impl Diag + ?Sized), demand: Demand) -> Result<()> {
        if self.state != State::Idle {
            return Err(STATE);
        }
        let node = self.node(demand.target()).ok_or(NODE)?;
        if node.online == matches!(demand, Demand::Boot(_)) {
            return Err(STATE);
        }
        for (i, n) in self.nodes.iter_mut().enumerate() {
            n.selected = demand.select(i, node.group, *n);
        }
        self.demand = Some(demand);
        self.cursor = Cursor::new(demand.steps());
        enter(h, &mut self.state, State::Transition);
        Ok(())
    }
    fn event(&self, from: usize, peer: usize, stage: Stage) -> Option<Action<'a>> {
        if from == peer
            || !self.nodes[peer].accepts(stage)
            || self.demand == Some(Demand::Crash(peer)) && stage == Stage::BeforeShutdown
        {
            return None;
        }
        let event = Event {
            name: self.nodes[from].name,
            stage,
            driven: Some(Driven::Forced),
        };
        Some(Action::Event { from, peer, event })
    }
    fn event_for(&self, subject: usize, i: usize, phase: Phase, part: Part) -> Option<Action<'a>> {
        match (phase, part) {
            (Phase::Transition(stage), Part::Forward) => self.event(subject, i, stage),
            // Linux tests notif_state > 0. SUBSYS_BEFORE_SHUTDOWN is zero.
            (Phase::Transition(Stage::AfterPowerup), Part::Replay) => {
                let previous = self.nodes[i].last?;
                if previous == Stage::BeforeShutdown {
                    return None;
                }
                self.event(i, subject, previous)
            }
            _ => None,
        }
    }
    fn notify(&mut self, phase: Phase) -> Option<Action<'a>> {
        let s = self.cursor.subject;
        loop {
            match self.cursor.part {
                Part::Start => match phase {
                    Phase::Transition(stage) => {
                        self.nodes[s].last = Some(stage);
                        self.cursor.part(Part::Forward);
                    }
                    Phase::PowerupFailure => {
                        self.nodes[s].last = None;
                        self.cursor.part(Part::Local);
                    }
                    Phase::Dump => self.cursor.part(Part::Local),
                },
                Part::Forward | Part::Replay => {
                    let part = self.cursor.part;
                    while self.cursor.index < self.nodes.len() {
                        let i = self.cursor.index;
                        self.cursor.index += 1;
                        if let Some(event) = self.event_for(s, i, phase, part) {
                            return Some(event);
                        }
                    }
                    if matches!(part, Part::Forward)
                        && phase == Phase::Transition(Stage::AfterPowerup)
                    {
                        self.cursor.part(Part::Replay);
                    } else {
                        self.cursor.part(Part::Local);
                    }
                }
                Part::Local => {
                    let cleanup = matches!(
                        phase,
                        Phase::PowerupFailure | Phase::Transition(Stage::AfterShutdown)
                    );
                    self.cursor
                        .part(if cleanup { Part::Cleanup } else { Part::Done });
                    return Some(Action::Local(phase));
                }
                Part::Cleanup => {
                    while let Some(r) = self.routes.get(self.cursor.index) {
                        self.cursor.index += 1;
                        if r.source == s && self.nodes[r.peer].online {
                            return Some(Action::Cleanup {
                                peer: r.peer,
                                label: r.label,
                            });
                        }
                    }
                    self.cursor.part(Part::Done);
                }
                Part::Done => return None,
            }
        }
    }
    fn advance(&mut self, request: Demand) -> Option<(usize, Action<'a>)> {
        while let Some(&step) = self.cursor.steps.first() {
            let subject = self.cursor.subject;
            let Some(node) = self.node(subject) else {
                self.cursor.next();
                continue;
            };
            if !node.selected {
                self.cursor.member();
                continue;
            }
            let action = match step {
                Step::Notify(phase) => {
                    if let Some(action) = self.notify(phase) {
                        return Some((subject, action));
                    }
                    None
                }
                Step::Shutdown if node.direct => None,
                Step::Shutdown => node.monitor.map(|_| Action::Shutdown),
                Step::Stop => Some(Action::Stop {
                    force_stop: request.restart() && request != Demand::Crash(subject),
                }),
                Step::Dump => Some(Action::Dump),
                Step::Release => Some(Action::Release),
                Step::Boot => Some(Action::Boot),
            };
            self.cursor.member();
            if let Some(action) = action {
                return Some((subject, action));
            }
        }
        None
    }
    /// Obtain the next action or the same unacknowledged action. A successful
    /// sequence returns `None` and goes idle. A failed boot reports its error
    /// once cleanup notifications have completed.
    pub fn next(&mut self, h: &(impl Diag + ?Sized)) -> Result<Option<Task<'a>>> {
        if self.state == State::Failed {
            return Err(STATE);
        }
        if self.pending.is_some() {
            return Ok(self.pending);
        }
        let Some(demand) = self.demand else {
            return Ok(None);
        };
        let Some((subject, action)) = self.advance(demand) else {
            self.demand = None;
            if let Some(i) = self.failed {
                enter(h, &mut self.state, State::Failed);
                return Err(Error::Device(Fault::Boot(i)));
            }
            self.finish_change();
            enter(h, &mut self.state, State::Idle);
            return Ok(None);
        };
        self.serial = self.serial.checked_add(1).ok_or_else(|| {
            enter(h, &mut self.state, State::Failed);
            Error::Device(Fault::Sequence)
        })?;
        self.pending = Some(Task {
            ticket: Ticket(self.serial),
            subject,
            action,
        });
        Ok(self.pending)
    }
    fn task(&self, ticket: Ticket) -> Result<Task<'a>> {
        self.pending.filter(|t| t.ticket == ticket).ok_or(TICKET)
    }
    /// Confirm one operation. For notifications the host may explicitly
    /// waive delivery after applying its own failure policy.
    pub fn complete(&mut self, ticket: Ticket) -> Result<()> {
        let task = self.task(ticket)?;
        match task.action {
            Action::Boot => self.nodes[task.subject].online = true,
            Action::Stop { .. } => self.nodes[task.subject].online = false,
            _ => (),
        }
        self.pending = None;
        Ok(())
    }
    /// A boot failed and the processor has been quiesced. Dispatch the local
    /// failure notification and subscribed GLINK cleanups before reporting
    /// the terminal error. Keep already-booted siblings in their actual state.
    pub fn powerup_failed(&mut self, h: &(impl Diag + ?Sized), ticket: Ticket) -> Result<()> {
        let task = self.task(ticket)?;
        if task.action != Action::Boot {
            return Err(STATE);
        }
        for (i, node) in self.nodes.iter_mut().enumerate() {
            node.selected = i == task.subject;
        }
        self.failed = Some(task.subject);
        self.pending = None;
        self.cursor = Cursor::new(FAILURE);
        enter(h, &mut self.state, State::Failing);
        Ok(())
    }
    /// A hardware transition is uncertain. Block further dispatch until
    /// the host has reconciled all hardware and retired outstanding work.
    pub fn abort(&mut self, h: &(impl Diag + ?Sized)) {
        self.pending = None;
        enter(h, &mut self.state, State::Failed);
    }
    /// Adopt externally verified power states following an abort or failed
    /// boot. Keep the operation number monotonic across recovery. A
    /// pending user request commits only if the observed state matches
    /// that request. Other users retain their existing references.
    pub fn recover(&mut self, h: &(impl Diag + ?Sized), online: &[bool]) -> Result<()> {
        if self.state != State::Failed {
            return Err(STATE);
        }
        if online.len() != self.nodes.len() {
            return Err(NODE);
        }
        for (n, &active) in self.nodes.iter_mut().zip(online) {
            n.online = active;
            n.last = Some(if active {
                Stage::AfterPowerup
            } else {
                Stage::AfterShutdown
            });
            n.selected = false;
        }
        self.finish_change();
        self.failed = None;
        self.demand = None;
        self.cursor = Cursor::default();
        enter(h, &mut self.state, State::Idle);
        Ok(())
    }
}
