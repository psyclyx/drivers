//! Binding and resumable vendor commands.
//! linux: `wonder/wondertap.c` wondertap_init and wondertap_deinit,
//! `wonder/mac80211.c` wonder_start and wonder_stop.
use crate::{Capabilities, Error, Fault, Features, Fixed, Invalid, Profile, Result, Unsupported};
use core::time::Duration;
use hw::{Diag, Hal, Instant, Kind, error::BusError, lifecycle::enter, time::ms};
use wlan::Definition;

/// One generation of a virtual interface. Providers must change
/// `generation` on every successful open, including after a reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Binding {
    /// Vendor virtual interface index.
    pub interface: u8,
    /// Provider-assigned lifetime.
    pub generation: u32,
}
/// A live change. Keep the original rate mode while updating the
/// preamble ceiling or the fixed rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Change {
    /// New permitted channel, subject to provider capabilities.
    Channel(Definition),
    /// New rate or preamble ceiling.
    Rate(Fixed),
}
impl Change {
    /// Apply a proposed change, checking its capability and validity
    /// before sending a request.
    pub fn apply(self, caps: Capabilities, mut profile: Profile) -> Result<Profile> {
        let feature = match self {
            Self::Channel(ch) => {
                profile.channel = ch;
                Features::CHANNEL
            }
            Self::Rate(rate) => {
                profile.rate = rate;
                if profile.adaptive() {
                    Features::RATE_ADAPTATION
                } else {
                    Features::FIXED
                }
            }
        };
        if !caps.features()?.contains(feature) {
            return Err(Unsupported::Feature.into());
        }
        profile.validate()?;
        caps.check_rate(profile)?;
        Ok(profile)
    }
}

/// One outstanding request per provider.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request {
    /// Configure and enable a virtual interface.
    Open(Profile),
    /// Change the configuration for this binding.
    Update(Binding, Change),
    /// Disable and release this binding.
    Close(Binding),
}
/// Definitive result. A rejection guarantees the previous state is
/// intact, including rollback of any partially created interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply {
    /// Successfully opened.
    Opened(Binding),
    /// Update or close complete.
    Done,
    /// Provider rejected the operation.
    Rejected {
        /// Firmware status.
        status: i32,
        /// A fresh open may be retried. Ignored for other operations.
        retry: bool,
    },
}
/// Vendor control half. Keep the same logical provider until close.
/// On cancellation or transport error it must retain the request
/// and all progress required to continue it. Each wait for firmware
/// must be bounded. Return [`Reply::Rejected`] only after rollback.
pub trait Provider {
    /// Transport-specific failure.
    type Error: BusError;
    /// Stable across this session.
    fn capabilities(&self) -> Capabilities;
    /// Request for which [`Self::finish`] can be resumed.
    fn pending(&self) -> Option<Request>;
    /// Validate and stage one operation. An error must leave no
    /// outstanding request and no newly acquired resources.
    fn begin(
        &mut self,
        h: &(impl Diag + ?Sized),
        request: Request,
    ) -> core::result::Result<(), Self::Error>;
    /// Continue the active request. A definitive result consumes it.
    fn finish(
        &mut self,
        h: &(impl Hal + ?Sized),
    ) -> impl Future<Output = core::result::Result<Reply, Self::Error>>;
}

/// Delays outside vendor calls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Minimum delay after a clean retryable open failure.
    pub reopen: Duration,
}
impl Timeouts {
    /// WONDER_INIT_RETRY_WAIT.
    pub const LINUX: Self = Self { reopen: ms(400) };
}
/// Attempt limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Additional open attempts after the first one.
    pub reopen: u8,
}
impl Retries {
    /// WONDER_INIT_RETRY_CNT.
    pub const LINUX: Self = Self { reopen: 5 };
}
/// Cached vendor settings and open policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Requested policy. See [`Controller::profile`] for the negotiated result.
    pub profile: Profile,
    /// Timing policy.
    pub timeouts: Timeouts,
    /// Limit for clean open retries.
    pub retries: Retries,
}
impl Config {
    /// Reference retry policy.
    #[must_use]
    pub const fn linux(profile: Profile) -> Self {
        Self {
            profile,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
}
/// Logical link state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Validated configuration.
    New,
    /// Vendor creation pending.
    Opening,
    /// Prior creation rolled back. Next attempt delayed.
    Backoff,
    /// Active binding.
    Up,
    /// Live update pending.
    Changing,
    /// Teardown pending.
    Closing,
    /// No outstanding binding.
    Stopped,
    /// Inconsistent provider reply. Reset required.
    Failed,
}
hw::staged! {
    State{New=>Attached,Opening=>Handoff,Backoff=>Configured,Up=>Running,Changing=>Handoff,Closing=>Handoff,Stopped=>Stopped,Failed=>Failed,}
}

/// One virtual radio interface. No drop-time actions.
#[derive(Debug)]
pub struct Controller {
    cfg: Config,
    state: State,
    profile: Profile,
    binding: Option<Binding>,
    pending: Option<Request>,
    reopen: u8,
    retry_at: Instant,
    pub(crate) sequences: [u16; 16],
}
fn transport(error: impl BusError) -> Error {
    match error.bus_kind() {
        Kind::Gone => Error::Gone,
        other => Fault::Provider(other).into(),
    }
}
impl Controller {
    /// Validate cached settings. No provider calls.
    pub fn new(cfg: Config) -> Result<Self> {
        cfg.profile.validate()?;
        Ok(Self {
            profile: cfg.profile,
            cfg,
            state: State::New,
            binding: None,
            pending: None,
            reopen: 0,
            retry_at: Instant::from_nanos(0),
            sequences: [0; 16],
        })
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last active binding, including during an update or close.
    #[must_use]
    pub const fn binding(&self) -> Option<Binding> {
        self.binding
    }
    /// Negotiated settings usable for data.
    #[must_use]
    pub fn profile(&self) -> Option<Profile> {
        (self.state == State::Up).then_some(self.profile)
    }
    /// Request outstanding or waiting for a retry delay.
    #[must_use]
    pub const fn pending(&self) -> Option<Request> {
        self.pending
    }
    pub(crate) fn active(&self) -> Result<(Binding, Profile)> {
        Ok((
            self.binding.ok_or(Invalid::State)?,
            self.profile().ok_or(Invalid::State)?,
        ))
    }
    fn begin(
        &mut self,
        p: &mut (impl Provider + ?Sized),
        h: &(impl Diag + ?Sized),
        request: Request,
    ) -> Result<()> {
        if p.pending().is_some() {
            return Err(Invalid::Binding.into());
        }
        p.begin(h, request).map_err(transport)?;
        self.pending = Some(request);
        enter(
            h,
            &mut self.state,
            match request {
                Request::Open(_) => State::Opening,
                Request::Update(..) => State::Changing,
                Request::Close(_) => State::Closing,
            },
        );
        Ok(())
    }
    /// Request a new binding and wait for confirmation. Only fully
    /// rolled-back, retryable attempts consume the retry budget.
    pub async fn start(
        &mut self,
        p: &mut (impl Provider + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let profile = p.capabilities().select(self.cfg.profile)?;
        self.reopen = self.cfg.retries.reopen;
        self.begin(p, h, Request::Open(profile))?;
        self.resume(p, h).await
    }
    /// Update the selected link. Channel and fixed-rate changes on
    /// providers without live support require closing and reopening.
    pub async fn change(
        &mut self,
        p: &mut (impl Provider + ?Sized),
        h: &(impl Hal + ?Sized),
        change: Change,
    ) -> Result<()> {
        let (binding, prior) = self.active()?;
        change.apply(p.capabilities(), prior)?;
        self.begin(p, h, Request::Update(binding, change))?;
        self.resume(p, h).await
    }
    /// Stop after draining traffic. Resume other requests first.
    /// Safe to repeat while closing or when already stopped.
    pub async fn stop(
        &mut self,
        p: &mut (impl Provider + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        match self.state {
            State::New | State::Backoff | State::Stopped => {
                self.after_reset(h);
                return Ok(());
            }
            State::Up => {
                let (binding, _) = self.active()?;
                self.begin(p, h, Request::Close(binding))?;
            }
            State::Closing => {}
            _ => return Err(Invalid::State.into()),
        }
        self.resume(p, h).await
    }
    /// Continue an interrupted command. The provider must still own
    /// that exact request. No blind retries after transport failure.
    pub async fn resume(
        &mut self,
        p: &mut (impl Provider + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        let request = self.pending.ok_or(Invalid::State)?;
        loop {
            if self.state == State::Backoff {
                hw::wait::delay(h, self.retry_at.since(h.now())).await;
                self.begin(p, h, request)?;
            }
            if p.pending() != Some(request) {
                return Err(Invalid::Binding.into());
            }
            let reply = p.finish(h).await.map_err(transport)?;
            if p.pending().is_some() {
                return self.protocol_error(h);
            }
            match reply {
                Reply::Rejected { retry: true, .. }
                    if matches!(request, Request::Open(_)) && self.reopen > 0 =>
                {
                    self.reopen -= 1;
                    self.retry_at = h.now().saturating_add(self.cfg.timeouts.reopen);
                    enter(h, &mut self.state, State::Backoff);
                }
                result => {
                    self.pending = None;
                    return self.complete(p, h, request, result);
                }
            }
        }
    }
    fn complete(
        &mut self,
        p: &(impl Provider + ?Sized),
        h: &(impl Diag + ?Sized),
        request: Request,
        reply: Reply,
    ) -> Result<()> {
        match (request, reply) {
            (Request::Open(profile), Reply::Opened(binding)) => {
                self.binding = Some(binding);
                self.profile = profile;
                self.sequences = [0; 16];
            }
            (Request::Update(_, change), Reply::Done) => {
                let Ok(profile) = change.apply(p.capabilities(), self.profile) else {
                    return self.protocol_error(h);
                };
                self.profile = profile;
                self.cfg.profile.rate = profile.rate;
                self.cfg.profile.channel = profile.channel;
            }
            (Request::Close(_), Reply::Done) => {
                self.after_reset(h);
                return Ok(());
            }
            (_, Reply::Rejected { status, .. }) => {
                enter(
                    h,
                    &mut self.state,
                    if self.binding.is_some() {
                        State::Up
                    } else {
                        State::Stopped
                    },
                );
                return Err(Fault::Rejected(status).into());
            }
            _ => return self.protocol_error(h),
        }
        enter(h, &mut self.state, State::Up);
        Ok(())
    }
    fn protocol_error(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.pending = None;
        enter(h, &mut self.state, State::Failed);
        Err(Fault::Protocol.into())
    }
    /// Release bookkeeping after confirmed provider reset or removal.
    /// Reclaim DMA and discard all in-flight fragments separately.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.pending = None;
        self.binding = None;
        enter(h, &mut self.state, State::Stopped);
    }
}
