//! Single AP control command slot. linux: gsi_channel_command,
//! gsi_evt_ring_command, gsi_generic_command and gsi_flow_control_ee.
use crate::{
    Controller, Error, Fault, Invalid, Irq, Result, State, Wait,
    regs::{
        CH_C_CNTXT_0, CH_CMD, CNTXT_GLOB_IRQ_CLR, CNTXT_GLOB_IRQ_EN, CNTXT_SCRATCH_0,
        CNTXT_SRC_CH_IRQ_CLR, CNTXT_SRC_CH_IRQ_MSK, CNTXT_SRC_EV_CH_IRQ_CLR,
        CNTXT_SRC_EV_CH_IRQ_MSK, CNTXT_TYPE_IRQ, EV_CH_CMD, EV_CH_E_CNTXT_0, GENERIC_CMD,
    },
    regs::{Generic as G, Scratch, read},
};
use hw::{
    Barrier, Fence, Hal, Mmio,
    wait::{Paced, delay},
};
/// Generic execution environment command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum RemoteOp {
    /// Halt an assigned channel.
    Halt = 1,
    /// Allocate a remote channel.
    Allocate = 2,
    /// Apply flow control.
    EnableFlow = 3,
    /// Remove flow control.
    DisableFlow = 4,
    /// Read primary or secondary flow-control state.
    QueryFlow = 5,
}

/// Remote channel selector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Remote {
    /// Execution environment.
    pub ee: u8,
    /// Channel index.
    pub channel: u8,
    /// Generic operation.
    pub op: RemoteOp,
    /// Secondary flow-control selector.
    pub secondary: bool,
}

impl Remote {
    /// Primary command with explicit execution environment.
    pub const fn new(ee: u8, channel: u8, op: RemoteOp) -> Self {
        Self {
            ee,
            channel,
            op,
            secondary: false,
        }
    }
    /// Validated GENERIC_CMD word.
    pub const fn encode(self) -> Option<u32> {
        if self.ee >= 16
            || self.channel >= 32
            || (self.secondary && matches!(self.op, RemoteOp::Allocate | RemoteOp::Halt))
        {
            return None;
        }
        Some(
            G(0).with(G::OPCODE, self.op as u32)
                .with(G::CHANNEL, self.channel as u32)
                .with(G::EE, self.ee as u32)
                .with(G::PARAMS, self.secondary as u32)
                .0,
        )
    }
}
/// GENERIC_EE return parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum FlowState {
    /// Primary flow control.
    Primary = 0,
    /// Secondary flow control.
    Secondary = 1,
    /// Transition in progress.
    Pending = 2,
}

/// Generic command outcome.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RemoteReply {
    /// Completed normally.
    Done,
    /// Channel already inactive.
    NotRunning,
    /// Retry requested by firmware.
    Retry,
    /// Flow-control state returned.
    Flow(FlowState),
}

impl RemoteReply {
    /// Decode the latched scratch word, retaining the distinct idle and retry
    /// outcomes for callers handling remote restarts.
    pub fn decode(op: RemoteOp, word: Scratch) -> Result<Self> {
        let code = word.get(Scratch::RESULT) as u8;
        Ok(match code {
            1 if op == RemoteOp::QueryFlow => Self::Flow(match word.get(Scratch::VALUE) {
                0 => FlowState::Primary,
                1 => FlowState::Secondary,
                2 => FlowState::Pending,
                v => return Err(Fault::Remote(v as u8).into()),
            }),
            1 => Self::Done,
            2 => Self::NotRunning,
            6 => Self::Retry,
            _ => return Err(Fault::Remote(code).into()),
        })
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Target {
    Event(u8),
    Channel(u8),
    Remote(Remote),
}
impl Target {
    pub(crate) fn state(self, m: &impl Mmio) -> Result<u8> {
        let reg = match self {
            Self::Channel(id) => CH_C_CNTXT_0.at(id as usize, 128),
            Self::Event(id) => EV_CH_E_CNTXT_0.at(id as usize, 128),
            Self::Remote(_) => return Err(Invalid::Command.into()),
        };
        Ok(((read(m, reg)? >> 20) & 15) as u8)
    }
    fn wait(self) -> Wait {
        match self {
            Self::Channel(_) => Wait::Channel,
            Self::Event(_) => Wait::Event,
            Self::Remote(_) => Wait::Remote,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum Op {
    Allocate = 0,
    Start = 1,
    Stop = 2,
    Reset = 9,
    Free = 10,
    DoorbellStop = 11,
}
impl Op {
    pub(crate) const fn state(self) -> u8 {
        match self {
            Self::Allocate | Self::Reset => 1,
            Self::Start => 2,
            Self::Stop | Self::DoorbellStop => 3,
            Self::Free => 0,
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub(crate) struct Active {
    pub(crate) target: Target,
    op: Option<Op>,
    done: bool,
    reply: Option<Scratch>,
    fault: Option<Fault>,
}
impl Active {
    pub(crate) fn on_irq(&mut self, irq: Irq) {
        if self.done {
            return;
        }
        self.done = match self.target {
            Target::Channel(id) => irq.channels & (1 << id) != 0,
            Target::Event(id) => irq.events & (1 << id) != 0,
            Target::Remote(_) => {
                self.reply = irq.reply;
                irq.reply.is_some()
            }
        };
        if let Err(Error::Device(fault)) = irq.check() {
            self.fault = Some(fault);
            // Allocation failure is delivered through ERROR_INT alone.
            if let Some(log) = irq.error {
                use crate::regs::Log;
                let index = log.get(Log::INDEX) as u8;
                self.done |= log.get(Log::CODE) == 3
                    && log.get(Log::EE) == 0
                    && match self.target {
                        Target::Channel(id) => log.get(Log::KIND) == 2 && id == index,
                        Target::Event(id) => log.get(Log::KIND) == 3 && id == index,
                        Target::Remote(_) => false,
                    };
            }
        }
    }
}
impl<M: Mmio> Controller<M> {
    fn issue(&mut self, b: &impl Barrier, target: Target, op: Option<Op>) -> Result<()> {
        if self.state() != State::Running {
            return Err(Invalid::State.into());
        }
        if self.active.is_some() {
            return Err(Invalid::Busy.into());
        }
        let m = &self.m;
        let (reg, value) = match target {
            Target::Channel(id) | Target::Event(id) => {
                let opcode = op.ok_or(Invalid::Command)? as u32;
                let mask = 1 << id;
                let (cmd, clear, enable) = if matches!(target, Target::Event(_)) {
                    (EV_CH_CMD, CNTXT_SRC_EV_CH_IRQ_CLR, CNTXT_SRC_EV_CH_IRQ_MSK)
                } else {
                    (CH_CMD, CNTXT_SRC_CH_IRQ_CLR, CNTXT_SRC_CH_IRQ_MSK)
                };
                m.write(clear, mask);
                m.write(enable, mask);
                (cmd, opcode << 24 | u32::from(id))
            }
            Target::Remote(req) => {
                let value = req.encode().ok_or(Invalid::Command)?;
                let scratch = Scratch(read(m, CNTXT_SCRATCH_0)?).without(Scratch::RESULT);
                m.write(CNTXT_GLOB_IRQ_CLR, 2);
                m.write(CNTXT_SCRATCH_0, scratch.0);
                m.write(CNTXT_GLOB_IRQ_EN, 3);
                (GENERIC_CMD, value)
            }
        };
        self.active = Some(Active {
            target,
            op,
            done: false,
            reply: None,
            fault: None,
        });
        self.update_mask();
        b.fence(Fence::DmaWrite);
        m.write(reg, value);
        Ok(())
    }
    fn check(&mut self) -> Result<Option<Active>> {
        if !self.active.ok_or(Invalid::Command)?.done
            && let Err(err) = self.service()
            && !self.active.is_some_and(|a| a.done)
        {
            return Err(err);
        }
        if !self.active.is_some_and(|a| a.done) {
            return Ok(None);
        }
        let active = self.active.take().ok_or(Invalid::Command)?;
        match active.target {
            Target::Event(_) => self.m.write(CNTXT_SRC_EV_CH_IRQ_MSK, 0),
            Target::Channel(_) => self.m.write(CNTXT_SRC_CH_IRQ_MSK, 0),
            Target::Remote(_) => self.m.write(CNTXT_GLOB_IRQ_EN, 1),
        }
        self.update_mask();
        read(&self.m, CNTXT_TYPE_IRQ)?;
        if let Some(f) = active.fault {
            return Err(f.into());
        }
        Ok(Some(active))
    }
    pub(crate) async fn local(&mut self, h: &impl Hal, target: Target, op: Op) -> Result<()> {
        if target.state(&self.m)? == 4 && matches!(op, Op::Reset | Op::Free) {
            return Err(Fault::Busy.into());
        }
        if self.active.is_some() {
            return Err(Invalid::Busy.into());
        }
        if op == Op::Reset && matches!(target, Target::Channel(_)) {
            delay(h, self.config.timeouts.reset).await;
        }
        self.issue(h, target, Some(op))?;
        self.finish_local(h).await
    }
    pub(crate) async fn finish_local(&mut self, h: &impl Hal) -> Result<()> {
        let a = self.active.ok_or(Invalid::Command)?;
        let op = a.op.ok_or(Invalid::Command)?;
        let mut wait = Paced::start(h, a.target.wait(), self.config.timeouts.command);
        loop {
            if self.check()?.is_some() {
                let actual = a.target.state(&self.m)?;
                if actual == op.state()
                    || actual == 5 && matches!(op, Op::Start)
                    || actual == 4 && matches!(op, Op::Stop | Op::DoorbellStop)
                {
                    return wait.ready(Ok(()));
                }
                return Err(Fault::State(actual).into());
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Whether a reserved AP channel reports FLOW_CONTROL. Sample after
    /// completing the generic command and before lifting a peripheral's
    /// publication barrier. The modem can subsequently release the hold.
    /// linux: gsi_enable_flow_control_ee.
    pub fn flow_controlled(&self, channel: u8) -> Result<bool> {
        if self.state() != State::Running {
            return Err(Invalid::State.into());
        }
        if channel >= 32 || self.channels & (1 << channel) == 0 {
            return Err(Invalid::Index.into());
        }
        Ok(Target::Channel(channel).state(&self.m)? == 5)
    }
    /// The outstanding generic command, if any.
    pub fn pending_remote(&self) -> Option<Remote> {
        match self.active?.target {
            Target::Remote(r) => Some(r),
            _ => None,
        }
    }
    /// Issue one AP or remote EE generic command. Poll through
    /// [`Self::poll_remote`] or resume with [`Self::remote`].
    pub fn submit_remote(&mut self, b: &impl Barrier, r: Remote) -> Result<()> {
        if r.channel >= self.detected().ok_or(Invalid::State)?.channels {
            return Err(Invalid::Index.into());
        }
        self.issue(b, Target::Remote(r), None)
    }
    /// Poll one generic command. An explicit Retry is returned directly.
    pub fn poll_remote(&mut self) -> Result<Option<RemoteReply>> {
        let r = self.pending_remote().ok_or(Invalid::Command)?;
        let Some(a) = self.check()? else {
            return Ok(None);
        };
        RemoteReply::decode(r.op, a.reply.ok_or(Fault::Remote(0))?).map(Some)
    }
    /// Issue or finish a generic command, retrying halt and flow disable
    /// on a firmware retry indication. Timeout retains the in-flight request.
    pub async fn remote(&mut self, h: &impl Hal, r: Remote) -> Result<RemoteReply> {
        let mut retries = match r.op {
            RemoteOp::Halt => self.config.retries.halt,
            RemoteOp::DisableFlow => self.config.retries.disable,
            _ => 0,
        };
        loop {
            if let Some(pending) = self.pending_remote() {
                if pending != r {
                    return Err(Invalid::Busy.into());
                }
            } else {
                self.submit_remote(h, r)?;
            }
            let mut wait = Paced::start(h, Wait::Remote, self.config.timeouts.command);
            let reply = loop {
                if let Some(reply) = self.poll_remote()? {
                    break wait.ready(reply);
                }
                wait.not_yet_unread().await?;
            };
            if reply != RemoteReply::Retry || retries == 0 {
                return Ok(reply);
            }
            retries -= 1;
            delay(h, self.config.timeouts.retry).await;
        }
    }
}
