//! Controller identity, admission checks and lifetime management.
use crate::{
    Buffers, ContextBanks, Demand, Error, Id, Instance, Invalid, Phase, Policy, Resources, Result,
    SessionView, Trace, Vote, power::Held, transport::Transport,
};
use core::time::Duration;
use hw::{
    Bound, Diag, DmaBuffer, Mmio, Reg,
    lifecycle::enter,
    time::{ms, us},
};
use vidc_hfi::Cache;

/// Bounded Linux waits. Wake polling workers on an interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Assertion interval for each bridge reset during power-up.
    pub bridge: Duration,
    /// Firmware control register handshake.
    pub boot: Bound,
    /// HFI control command or message.
    pub response: Bound,
    /// Both WFI and power-collapse-ready.
    pub collapse: Bound,
}
/// Optional system property for the firmware UBWC configuration. Omit each field to retain its firmware value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Ubwc {
    /// Maximum memory channel count.
    pub channels: Option<u32>,
    /// Minimum access length.
    pub mal: Option<u32>,
    /// Highest bank address bit.
    pub bank_bit: Option<u32>,
    /// Bank swizzle level.
    pub swizzle: Option<u32>,
    /// Bank spreading control.
    pub spread: Option<u32>,
}
/// Hardware and interface revisions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Identity {
    /// Wrapper ID.
    pub product: u32,
    /// Interface register after controller initialization.
    pub interface: u32,
}
/// Immutable hardware policy and platform-provided capabilities.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config<'a> {
    /// Allowed frequencies and bus allowance.
    pub policy: Policy<'a>,
    /// Number of AHB-to-AXI bridge reset controls.
    pub bridges: u8,
    /// Optional exact wrapper revision.
    pub product: Option<u32>,
    /// Previously mapped QDSS regions.
    pub trace: &'a [Trace],
    /// Previously granted subcaches.
    pub caches: &'a [Cache],
    /// Optional UBWC memory-controller integration.
    pub ubwc: Option<Ubwc>,
    /// Low, medium, high, error, fatal and performance mask.
    pub debug: u8,
    /// Permit firmware-controlled inter-frame power collapse.
    pub hardware_power: bool,
    /// Request the image version after initialization.
    pub version: bool,
    /// Bounded waits.
    pub timeouts: Timeouts,
}

impl Timeouts {
    /// AR50 boot and prepare-PC polls and the Linux one-second hardware response policy.
    pub const LINUX: Self = Self {
        bridge: us(400),
        boot: Bound::new(ms(100), us(50)),
        response: Bound::new(ms(1000), us(50)),
        collapse: Bound::new(us(2500), us(150)),
    };
}
impl Ubwc {
    /// OX embeds two reserved words before the override mask.
    pub const fn words(self) -> [u32; 10] {
        let fields = [
            self.channels,
            self.mal,
            self.bank_bit,
            self.swizzle,
            self.spread,
        ];
        let mut out = [0; 10];
        let mut i = 0;
        while i < fields.len() {
            if let Some(value) = fields[i] {
                out[2] |= 1 << i;
                out[i + 3] = value;
            }
            i += 1;
        }
        out
    }
}
impl<'a> Config<'a> {
    /// Ordinary-video policy without optional platform integrations.
    pub const fn new(policy: Policy<'a>) -> Self {
        Self {
            policy,
            bridges: 0,
            product: None,
            trace: &[],
            caches: &[],
            ubwc: None,
            debug: 0,
            hardware_power: false,
            version: true,
            timeouts: Timeouts::LINUX,
        }
    }
    fn check(self) -> Result<()> {
        self.policy.maximum()?;
        if self.product == Some(u32::MAX) || self.caches.len() > 4 || self.debug & !0x3f != 0 {
            return Err(Invalid::Config.into());
        }
        for (i, c) in self.caches.iter().enumerate() {
            if c.size == 0 || self.caches[..i].iter().any(|other| other.id == c.id) {
                return Err(Invalid::Config.into());
            }
        }
        for b in [
            self.timeouts.boot,
            self.timeouts.response,
            self.timeouts.collapse,
        ] {
            if b.poll.is_zero() && !b.limit.is_zero() {
                return Err(Invalid::Config.into());
            }
        }
        Ok(())
    }
}
/// Core lifecycle independent of the per-stream state machines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No hardware access yet.
    Attached,
    /// Power or boot handshake in progress.
    Starting,
    /// System initialization request submitted.
    Initializing,
    /// Accepting session and frame commands.
    Running,
    /// Resource vote changing.
    Scaling,
    /// Firmware collapse handshake in progress.
    Suspending,
    /// Secure firmware state retained with core clocks gated.
    Sleeping,
    /// Restoring access and queue registers.
    Resuming,
    /// Stopping the firmware and releasing resources.
    Stopping,
    /// All accesses revoked.
    Stopped,
    /// Firmware recovery or explicit stop required.
    Failed,
    /// Hardware has disappeared. External shutdown may still be required.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Starting=>Reset,Initializing=>Configured,Running=>Running,Scaling=>Running,
    Suspending=>Running,Sleeping=>Stopped,Resuming=>Configured,Stopping=>Reset,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}
/// Reclaimed host memory and current session ownership records.
pub struct Released<'a, D, const S: usize, const N: usize, F = D> {
    /// HFI queues and packet scratch.
    pub buffers: Buffers<'a, D>,
    /// All still-registered sessions.
    pub instances: [Option<Instance<D, N, F>>; S],
}
/// One AR50 Lite core, `S` firmware sessions and `N` slots per queue.
pub struct Controller<'a, M, D, const S: usize = 1, const N: usize = 16, F = D> {
    pub(crate) regs: M,
    pub(crate) cfg: Config<'a>,
    pub(crate) banks: Option<ContextBanks>,
    pub(crate) transport: Transport<'a, D>,
    pub(crate) instances: [Option<Instance<D, N, F>>; S],
    pub(crate) state: State,
    pub(crate) held: Held,
    pub(crate) identity: Option<Identity>,
    pub(crate) version: Option<[u8; 128]>,
    pub(crate) serial: u64,
    pub(crate) last: Option<Error>,
    pub(crate) ping: Option<u32>,
    pub(crate) cached: bool,
    pub(crate) accessible: bool,
    pub(crate) removed: bool,
    next: u32,
}
#[inline]
pub(crate) fn read(regs: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match regs.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
impl<'a, M: Mmio, D: DmaBuffer, const S: usize, const N: usize, F: video::Memory>
    Controller<'a, M, D, S, N, F>
{
    /// Validate integration policy, queue capacity and shared mappings.
    /// No MMIO or DMA modification occurs here.
    pub fn new(regs: M, buffers: Buffers<'a, D>, cfg: Config<'a>) -> Result<Self> {
        cfg.check()?;
        if !(1..=16).contains(&S) || !(1..=64).contains(&N) {
            return Err(Invalid::Capacity.into());
        }
        let transport = Transport::new(buffers, cfg.trace)?;
        Ok(Self {
            regs,
            cfg,
            transport,
            banks: None,
            instances: core::array::from_fn(|_| None),
            state: State::Attached,
            held: Held::default(),
            identity: None,
            version: None,
            serial: 0,
            last: None,
            ping: None,
            cached: false,
            accessible: false,
            removed: false,
            next: 0,
        })
    }
    /// Immutable integration policy.
    pub const fn config(&self) -> &Config<'a> {
        &self.cfg
    }
    /// Core lifecycle independent of active sessions.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Most recent controller failure.
    pub const fn last_error(&self) -> Option<Error> {
        self.last
    }
    /// Wrapper and firmware-interface IDs after startup.
    pub const fn identity(&self) -> Option<Identity> {
        self.identity
    }
    /// Latest asynchronous image-version reply.
    pub const fn version(&self) -> Option<&[u8; 128]> {
        self.version.as_ref()
    }
    /// Last applied clock and bandwidth vote.
    pub const fn vote(&self) -> Vote {
        self.held.vote
    }
    /// Transfers ownership without implicitly stopping DMA. Stop the
    /// controller first, or keep every live mapping pinned independently.
    pub fn into_buffers(self) -> Released<'a, D, S, N, F> {
        Released {
            buffers: self.transport.buffers,
            instances: self.instances,
        }
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.removed {
            return Err(Error::Gone);
        }
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        self.removed |= e == Error::Gone;
        self.last = Some(e);
        let target = if self.removed {
            State::Gone
        } else {
            State::Failed
        };
        enter(h, &mut self.state, target);
        e
    }
    pub(crate) fn index(&self, id: Id) -> Result<usize> {
        self.instances
            .iter()
            .position(|s| s.as_ref().is_some_and(|i| i.id == id))
            .ok_or(Invalid::Session.into())
    }
    /// Bind context banks before registering any sessions or starting
    /// the core. The normal bank must also contain the OX rings and any
    /// firmware trace windows. The successful boot path will issue
    /// [`crate::Step::Protect`] after PAS authentication.
    pub fn bind_contexts(&mut self, banks: ContextBanks) -> Result<()> {
        if self.state != State::Attached || self.instances.iter().any(Option::is_some) {
            return Err(Invalid::State.into());
        }
        banks.ordinary_area(self.transport.arena)?;
        for trace in self.cfg.trace {
            let window = video::Arena::new(hw::Segment::new(
                hw::BusAddr(u64::from(trace.iova.addr)),
                trace.iova.len,
            ))
            .map_err(Invalid::Video)?;
            banks.ordinary_area(window)?;
        }
        self.banks = Some(banks);
        Ok(())
    }
    /// Current protection configuration.
    #[must_use]
    pub const fn contexts(&self) -> Option<ContextBanks> {
        self.banks
    }

    /// Register one instance. No session command is sent yet.
    /// Use [`Self::register_slot`] to recover owners on rejection.
    pub fn register(&mut self, instance: Instance<D, N, F>) -> Result<Id> {
        self.register_slot(&mut Some(instance))
    }
    /// Register a session, taking it from the caller only on success.
    /// Closed instances retain their quota until unregistered, since
    /// a subsequent cold boot can return them to the attached state.
    pub fn register_slot(&mut self, pending: &mut Option<Instance<D, N, F>>) -> Result<Id> {
        let instance = pending.as_ref().ok_or(Invalid::Session)?;
        if self.removed {
            return Err(Error::Gone);
        }
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Running
        ) || instance.phase != Phase::Attached
        {
            return Err(Invalid::State.into());
        }
        if let Some(banks) = self.banks {
            banks.session(
                instance.areas,
                instance.workspace().protected,
                instance.setup.mode().decoding(),
            )?;
        } else if instance.is_protected() {
            return Err(Invalid::Protection.into());
        }
        // Linux msm_vidc_platform.c limits this core to three secure sessions.
        if instance.is_protected()
            && self
                .instances
                .iter()
                .flatten()
                .filter(|i| i.is_protected())
                .count()
                >= 3
        {
            return Err(Invalid::Capacity.into());
        }
        // See msm_vdec.c check_for_vp9d_overload.
        if instance.setup.codec == video::Codec::Vp9
            && self
                .instances
                .iter()
                .flatten()
                .filter(|i| i.setup.codec == video::Codec::Vp9)
                .count()
                >= 3
        {
            return Err(Invalid::Capacity.into());
        }
        for area in instance.areas() {
            if area.overlaps(self.transport.arena)
                || self
                    .instances
                    .iter()
                    .flatten()
                    .any(|i| i.areas().any(|a| area.overlaps(a)))
                || self.cfg.trace.iter().any(|v| {
                    area.segment().addr.0 < u64::from(v.iova.addr) + u64::from(v.iova.len)
                        && u64::from(v.iova.addr) < area.segment().end()
                })
            {
                return Err(Invalid::Overlap.into());
            }
        }
        let slot = self
            .instances
            .iter_mut()
            .find(|slot| slot.is_none())
            .ok_or(Invalid::Capacity)?;
        let next = self.next.checked_add(1).ok_or(Invalid::Exhausted)?;
        let mut instance = pending.take().ok_or(Invalid::Session)?;
        self.next = next;
        instance.id = Id(self.next);
        *slot = Some(instance);
        Ok(Id(self.next))
    }
    /// Remove a local or fully closed instance. A re-registration
    /// obtains a fresh firmware ID.
    pub fn unregister(&mut self, id: Id) -> Result<Instance<D, N, F>> {
        let index = self.index(id)?;
        let i = self.instances[index].as_mut().ok_or(Invalid::Session)?;
        if !matches!(i.phase, Phase::Attached | Phase::Closed) || i.pending.is_some() {
            return Err(Invalid::Busy.into());
        }
        i.phase = Phase::Attached;
        self.instances[index].take().ok_or(Invalid::Session.into())
    }
    /// Read-only stream state and negotiated requirements.
    pub fn instance(&self, id: Id) -> Result<&Instance<D, N, F>> {
        self.instances[self.index(id)?]
            .as_ref()
            .ok_or(Invalid::Session.into())
    }
    /// Client view for the shared video frame API.
    pub fn session(&mut self, id: Id) -> Result<SessionView<'_, D, N, F>> {
        self.running()?;
        let index = self.index(id)?;
        let i = self.instances[index].as_mut().ok_or(Invalid::Session)?;
        if matches!(i.phase, Phase::Failed | Phase::Closed) {
            return Err(Invalid::State.into());
        }
        Ok(SessionView(i))
    }
    /// Estimate total processing requirements for all registered streams.
    pub fn demand(&self) -> Result<Demand> {
        self.instances
            .iter()
            .flatten()
            .filter(|i| i.phase != Phase::Closed)
            .try_fold(Demand::default(), |d, i| d.combine(i.demand()?))
    }
    /// Retune to the aggregate demand, dropping excess votes. A caller
    /// can keep the initial peak vote throughout the run instead.
    pub async fn scale<H: Diag + ?Sized>(&mut self, h: &H, p: &mut impl Resources) -> Result<Vote> {
        self.running()?;
        let vote = self.cfg.policy.select(self.demand()?)?;
        self.set_vote(h, p, vote).await
    }
    /// Restore the power-on vote before a stream or bitrate increase.
    /// Use [`Self::scale`] again once the new demand is known.
    pub async fn boost<H: Diag + ?Sized>(&mut self, h: &H, p: &mut impl Resources) -> Result<Vote> {
        self.running()?;
        self.set_vote(h, p, self.cfg.policy.maximum()?).await
    }
    async fn set_vote<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
        vote: Vote,
    ) -> Result<Vote> {
        enter(h, &mut self.state, State::Scaling);
        self.held
            .scale(p, vote)
            .await
            .map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(vote)
    }
}
