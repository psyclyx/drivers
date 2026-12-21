//! Binding, alternate selection and drain. linux: f_etr_miu.c.
use crate::{
    Error, Fault, Function, Invalid, Link, Ports, Result, Wait,
    regs::{DRAIN, ETR_DESC_ROM_RD, ETR_MEM_CTRL_RD, ETR_MIU_ON, IDLE},
    wire::DATA_TRB_CTRL,
};
use hw::{
    Barrier, Bound, Fence, Hal, Mmio, Segment,
    lifecycle::{Votes, enter},
    time::{ms, us},
    wait::Paced,
};
use usb::Speed;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No resources requested.
    Attached,
    /// Acquiring power and starting the trace provider.
    Binding,
    /// Alternate setting zero.
    Bound,
    /// Endpoint control in progress.
    Changing,
    /// Alternate setting one.
    Streaming,
    /// Withdrawing resource requests.
    Stopping,
    /// No outstanding requests.
    Stopped,
    /// Stop before another bind.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Binding => Handoff,
        Bound => Configured,
        Changing => Handoff,
        Streaming => Running,
        Stopping => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Drain timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Timeout and interval between drain pulses.
    pub drain: Bound,
}

impl Timeouts {
    /// Linux drain_store, at most a million one-microsecond sleeps.
    pub const LINUX: Self = Self {
        drain: Bound::new(ms(1000), us(1)),
    };
}
/// Hardware drain budget.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Maximum drain requests per attempt.
    pub pulses: u32,
}

impl Retries {
    /// MAX_DRAIN.
    pub const LINUX: Self = Self { pulses: 1_000_000 };
}
/// Bridge routing and limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Device aperture in the ETR master's address space.
    pub sink: Segment,
    /// Ports mapped in the USB controller's address space.
    pub ports: Ports,
    /// Composite USB assignment.
    pub function: Function,
    /// Hardware timing.
    pub timeouts: Timeouts,
    /// Drain limits.
    pub retries: Retries,
}

impl Config {
    /// GS101-compatible port mappings and Linux timing.
    pub const fn gs101(sink: Segment, function: Function) -> Self {
        Self {
            sink,
            ports: Ports::GS101,
            function,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
    pub(crate) fn validate(self) -> Result<()> {
        self.function.validate()?;
        self.ports.words()?;
        if self.sink.is_empty()
            || self.sink.len & 15 != 0
            || !self.sink.addr.is_aligned(16)
            || self
                .sink
                .addr
                .0
                .checked_add(u64::from(self.sink.len))
                .is_none()
        {
            return Err(Invalid::Sink.into());
        }
        if !self.timeouts.drain.is_paced()
            || !(1..=Retries::LINUX.pulses).contains(&self.retries.pulses)
        {
            return Err(Invalid::Pace.into());
        }
        Ok(())
    }
}

/// Host operations, applied in order and released in reverse order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Resource {
    /// Power and clocks including required CPU idle constraints.
    Access,
    /// Authorized trace source, route and ETR peer sink.
    Trace(Segment),
    /// Reserved bulk IN endpoint and external ring.
    Endpoint(Link),
}

impl Resource {
    const fn id(self) -> u8 {
        match self {
            Self::Access => 0,
            Self::Trace(_) => 1,
            Self::Endpoint(_) => 2,
        }
    }
}
/// One idempotent request to the platform provider.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Resource to control.
    pub target: Resource,
    /// Desired state of this consumer's request.
    pub enable: bool,
}

/// One serialized MIU and USB function.
pub struct Controller<M> {
    m: M,
    cfg: Config,
    state: State,
    votes: Votes,
    link: Option<Link>,
    pending_drain: bool,
}
impl<M: Mmio> Controller<M> {
    /// Validate the routing and bounds without accessing hardware.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            m,
            cfg,
            state: State::Attached,
            votes: Votes::new(),
            link: None,
            pending_drain: false,
        })
    }
    /// Current bridge lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// GET_INTERFACE for a bound function. Withhold the reply if a
    /// provider transition is still in doubt.
    pub const fn alt(&self) -> Option<u8> {
        match self.state {
            State::Bound => Some(0),
            State::Streaming => Some(1),
            _ => None,
        }
    }
    fn status(&self) -> Result<u32> {
        if self.votes.status(Resource::Access.id()) != Some(true) {
            return Err(Invalid::State.into());
        }
        match self.m.read(ETR_MIU_ON) {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    /// Inspect the hardware idle flag while registers are powered.
    pub fn idle(&self) -> Result<bool> {
        Ok(self.status()? & IDLE != 0)
    }
    async fn set(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        target: Resource,
        enable: bool,
    ) -> Result<()> {
        if !self
            .votes
            .set(target.id(), enable, async || {
                op(Request { target, enable }).await
            })
            .await
        {
            return Err(Fault::Resource { target, enable }.into());
        }
        Ok(())
    }
    fn program(&self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        let words = self.cfg.ports.words()?;
        self.status()?;
        for (i, word) in words.into_iter().enumerate() {
            self.m.write(ETR_DESC_ROM_RD.at(i, 4), word);
        }
        h.fence(Fence::Full);
        self.status()?;
        Ok(())
    }
    /// Install both descriptors and attach a trace producer. On error
    /// or cancellation, call [`Self::stop`] to unwind all held resources.
    pub async fn bind(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Binding);
        let result = async {
            self.set(op, Resource::Access, true).await?;
            self.program(h)?;
            // The trace provider may start writing before it returns.
            self.pending_drain = true;
            self.set(op, Resource::Trace(self.cfg.sink), true).await
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Bound
            } else {
                State::Failed
            },
        );
        result
    }
    /// Reinstall the loop between transfers. Never modify a live chain.
    pub fn reprogram(&self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        if self.state != State::Bound {
            return Err(Invalid::State.into());
        }
        self.program(h)
    }
    /// Select the idle or streaming interface. Repeating the same
    /// setting is a no-op. A speed change first requires setting zero.
    pub async fn set_alt(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        interface: u8,
        alt: u8,
        speed: Speed,
    ) -> Result<()> {
        if interface != self.cfg.function.interface || alt > 1 {
            return Err(Invalid::Alternate.into());
        }
        let old = self.alt().ok_or(Invalid::State)?;
        let requested = if alt == 1 {
            Some(self.cfg.function.link(speed, self.cfg.ports)?)
        } else {
            None
        };
        if old == alt {
            if self.link != requested {
                return Err(Invalid::State.into());
            }
            return Ok(());
        }
        enter(h, &mut self.state, State::Changing);
        let result = if let Some(link) = requested {
            self.link = Some(link);
            self.start_endpoint(h, op, link).await
        } else {
            self.end_endpoint(op).await
        };
        let next = if result.is_err() {
            State::Failed
        } else if alt == 1 {
            State::Streaming
        } else {
            State::Bound
        };
        enter(h, &mut self.state, next);
        result
    }
    async fn start_endpoint(
        &mut self,
        h: &(impl Barrier + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        link: Link,
    ) -> Result<()> {
        self.status()?;
        // linux: etr_miu_function_set_alt, restore HWO before StartTransfer.
        self.m.write(ETR_DESC_ROM_RD.at(3, 4), DATA_TRB_CTRL);
        h.fence(Fence::Full);
        self.status()?;
        self.set(op, Resource::Endpoint(link), true).await
    }
    async fn end_endpoint(&mut self, op: &mut impl AsyncFnMut(Request) -> bool) -> Result<()> {
        if let Some(link) = self.link {
            self.set(op, Resource::Endpoint(link), false).await?;
            self.link = None;
        }
        Ok(())
    }
    /// Pulse the drain control until idle. Do this only with the USB
    /// endpoint disabled. After cancellation the next attempt checks
    /// for completion before sending another pulse.
    pub async fn drain(&self, h: &(impl Hal + ?Sized)) -> Result<u32> {
        if !matches!(self.state, State::Bound | State::Stopping) || self.link.is_some() {
            return Err(Invalid::State.into());
        }
        let mut wait = Paced::start(h, Wait::Idle, self.cfg.timeouts.drain);
        let mut pulses = 0;
        loop {
            let status = self.status()?;
            if status & IDLE != 0 {
                return Ok(wait.ready(pulses));
            }
            if !wait.expired() {
                if pulses == self.cfg.retries.pulses {
                    return Err(Fault::Pulses.into());
                }
                h.fence(Fence::DmaWrite);
                self.m.write(ETR_MEM_CTRL_RD, DRAIN);
                pulses += 1;
            }
            wait.not_yet(status).await?;
        }
    }
    /// End USB transfers, stop the trace provider, drain and release
    /// power. Retry this operation after interruptions or refusals.
    pub async fn stop(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        self.release(h, op, false).await
    }
    /// Release without MMIO once the host has positively isolated
    /// the bridge from both bus masters and retired all pending writes.
    pub async fn after_isolation(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        self.release(h, op, true).await
    }
    async fn release(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        isolated: bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        self.end_endpoint(op).await?;
        self.set(op, Resource::Trace(self.cfg.sink), false).await?;
        if self.pending_drain {
            if !isolated {
                self.drain(h).await?;
            }
            self.pending_drain = false;
        }
        self.set(op, Resource::Access, false).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
