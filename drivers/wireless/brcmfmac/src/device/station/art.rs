//! Broadcom Wondertap v1.4 provider using the normal fullmac control
//! and event paths.
//!
//! Select [`TxTags::ART`] when starting the radio. Subscribe to
//! [`crate::wire::wl::event::Kind::IF`], supply event buffers and
//! hold the radio awake. Serialize scans and other users with this
//! provider. Call [`Art::port`] with the same radio and control buffers
//! until close completes. A timeout preserves both the command ID and
//! any early IF notice. The host can refill event buffers between
//! attempts. After a physical reset also call [`Art::after_reset`].
//!
//! linux: `dhd_custom_google.c` dhd_wondertap_ops_init,
//! dhd_wondertap_ops_deinit, `dhd_linux.c` dhd_monitor_open,
//! dhd_monitor_stop and `wl_cfgvif.c` wl_cfgvif_interface_ops.
use super::{
    Control,
    vif::{self, Owner},
};
use crate::{
    Completion, Device, Error, Fault, FlowState, Invalid, Result, TxTags, Unsupported,
    wire::wl::{
        Country, Request as Wlc,
        art::{self, Notice},
        channel, code,
        interface::{Create, Created, Role},
    },
};
use hw::{
    Bound, Diag, DmaBuffer, Hal, Mmio,
    lifecycle::enter,
    time::{ms, us},
};
use wondertap::{Binding, Capabilities, Change, Profile, Provider, Reply, Request};

/// Provider timing outside ordinary WLC operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Wait for a matching IF notification.
    pub interface: Bound,
}
impl Timeouts {
    /// linux: `wl_cfgvif.c` MAX_WAIT_TIME.
    pub const LINUX: Self = Self {
        interface: Bound::new(ms(1500), us(100)),
    };
}
/// Host-authorized regulatory and firmware settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// `interface_create` ABI version, 2 or 3.
    pub version: u16,
    /// Approved country mapping for this session.
    pub country: Country,
    /// Approved mapping to restore when closing or rolling back.
    pub restore: Country,
    /// Interface timing.
    pub timeouts: Timeouts,
}
/// Physical provider state, independent of the virtual interface owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No claimed interface.
    New,
    /// Opening, before data admission.
    Opening,
    /// Ready for QoS traffic.
    Active,
    /// Changing an adaptive preamble ceiling.
    Updating,
    /// Releasing a live interface or rolling back a failed open.
    Closing,
    /// Fully released.
    Stopped,
    /// The firmware interface identity is uncertain. Reset required.
    Failed,
}
hw::staged! {
    State{New=>Attached,Opening=>Handoff,Active=>Running,Updating=>Handoff,Closing=>Handoff,Stopped=>Stopped,Failed=>Failed,}
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Idle,
    Country,
    Create,
    Added,
    Channel,
    Filter,
    Ceiling,
    Enable,
    Monitor,
    Fixed,
    Update,
    Disable,
    Remove,
    Removed,
    Restore,
}

/// Persistent firmware transaction owner for one radio.
#[derive(Debug)]
pub struct Art {
    cfg: Config,
    state: State,
    phase: Phase,
    owner: Option<Owner>,
    pending: Option<Request>,
    transaction: Option<u16>,
    generation: u32,
    created: Option<Created>,
    event: Option<Notice>,
    rejection: Option<i16>,
}
impl Art {
    /// Validate the interface ABI. No I/O.
    pub fn new(cfg: Config) -> Result<Self> {
        if !matches!(cfg.version, 2 | 3) {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            cfg,
            state: State::New,
            phase: Phase::Idle,
            owner: None,
            pending: None,
            transaction: None,
            generation: 0,
            created: None,
            event: None,
            rejection: None,
        })
    }
    /// Current physical transition.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Firmware request outstanding, if any.
    #[must_use]
    pub const fn pending(&self) -> Option<Request> {
        self.pending
    }
    /// Bind a temporary [`Provider`]. The callback owns all unrelated
    /// control completions and returns [`Notice::parse`] results after
    /// synchronizing the matching DMA event buffers. Return `None` if
    /// an event has no ART notification.
    pub fn port<'c, 'a, M, B, D, N: FnMut(Completion) -> Option<Notice>>(
        &'c mut self,
        device: &'c mut Device<'a, M, B>,
        control: &'c mut Control<D>,
        notify: N,
    ) -> Port<'c, 'a, M, B, D, N> {
        Port {
            art: self,
            device,
            control,
            notify,
        }
    }
    fn idle(&mut self, h: &(impl Diag + ?Sized)) {
        self.pending = None;
        self.transaction = None;
        self.event = None;
        self.phase = Phase::Idle;
        self.rejection = None;
        if self.created.is_some() {
            enter(h, &mut self.state, State::Active);
        } else {
            self.owner = None;
            enter(h, &mut self.state, State::Stopped);
        }
    }
    /// Clear ownership after isolating DMA and resetting the physical
    /// device. The next binding receives a new generation number.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.created = None;
        self.idle(h);
    }
    fn identity(&self) -> Result<(u8, u8)> {
        let created = self.created.ok_or(Invalid::State)?;
        Ok((created.interface.ok_or(Invalid::State)?, created.bss))
    }
    fn binding(&self) -> Result<Binding> {
        Ok(Binding {
            interface: self.identity()?.0,
            generation: self.generation,
        })
    }
    fn interface(&self) -> Result<u8> {
        match self.phase {
            Phase::Country | Phase::Create | Phase::Restore => Ok(0),
            _ => Ok(self.identity()?.0),
        }
    }
    fn open_profile(&self) -> Result<Profile> {
        match self.pending {
            Some(Request::Open(profile)) => Ok(profile),
            _ => Err(Invalid::State.into()),
        }
    }
    fn issue(&self, send: impl FnOnce(Wlc<'_>, usize) -> Result<u16>) -> Result<u16> {
        match self.phase {
            Phase::Country | Phase::Restore => {
                let country = if self.phase == Phase::Country {
                    self.cfg.country
                } else {
                    self.cfg.restore
                };
                send(Wlc::set("country", &country.encode()), 0)
            }
            Phase::Create => {
                let create = Create {
                    version: self.cfg.version,
                    role: Role::Art,
                    address: Some(self.open_profile()?.mac),
                };
                let mut bytes = [0; 28];
                let len = create.encode(&mut bytes)?;
                send(Wlc::get("interface_create", &bytes[..len]), 28)
            }
            Phase::Channel => {
                let ch = u32::from(channel::encode(self.open_profile()?.channel)?);
                send(Wlc::set("chanspec", &ch.to_le_bytes()), 0)
            }
            Phase::Filter => send(
                Wlc::set("art", &art::filter(self.open_profile()?.bssid)?),
                0,
            ),
            Phase::Ceiling | Phase::Update => {
                let rate = match self.pending {
                    Some(Request::Update(_, Change::Rate(rate))) => rate,
                    _ => self.open_profile()?.rate,
                };
                send(Wlc::set("art", &art::maximum(rate.preamble)), 0)
            }
            Phase::Enable => send(Wlc::set("art", &art::active(true)), 0),
            Phase::Monitor | Phase::Disable => {
                let enable = u32::from(self.phase == Phase::Monitor);
                send(Wlc::direct(code::SET_MONITOR, &enable.to_le_bytes()), 0)
            }
            Phase::Fixed => {
                let (name, bits) = art::fixed(self.open_profile()?)?;
                send(Wlc::set(name, &bits.to_le_bytes()), 0)
            }
            Phase::Remove => send(
                Wlc::set("interface_remove", &[]).indexed(u32::from(self.identity()?.1)),
                0,
            ),
            Phase::Idle | Phase::Added | Phase::Removed => Err(Invalid::State.into()),
        }
    }
    fn expected(&self, notice: Notice) -> bool {
        let change = notice.change();
        match self.phase {
            Phase::Create | Phase::Added => {
                change.operation == 1
                    && self.open_profile().is_ok_and(|p| notice.address() == p.mac)
                    && self.created.is_none_or(|info| {
                        info.bss == change.bss
                            && info.interface.is_none_or(|id| id == change.interface)
                    })
            }
            Phase::Remove | Phase::Removed => {
                change.operation == 2 && self.identity() == Ok((change.interface, change.bss))
            }
            _ => false,
        }
    }
    fn observe(&mut self, notice: Option<Notice>) {
        if let Some(n) = notice
            && self.expected(n)
        {
            self.event = Some(n);
        }
    }
}

/// One borrow of the provider and shared WLC control resources.
pub struct Port<'c, 'a, M, B, D, N> {
    art: &'c mut Art,
    device: &'c mut Device<'a, M, B>,
    control: &'c mut Control<D>,
    notify: N,
}

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, N: FnMut(Completion) -> Option<Notice>>
    Port<'_, '_, M, B, D, N>
{
    fn owner(&self) -> Owner {
        Owner::new(self.device, self.control)
    }
    fn check_bound(&self, binding: Binding) -> Result<Profile> {
        if self.art.state != State::Active
            || self.art.owner != Some(self.owner())
            || self.art.binding()? != binding
        {
            return Err(Invalid::State.into());
        }
        self.device
            .art
            .filter(|(id, _)| *id == binding)
            .map(|(_, p)| p)
            .ok_or_else(|| Invalid::State.into())
    }
    fn check_prepare(&self, request: Request) -> Result<(Phase, State)> {
        if self.art.pending.is_some()
            || self.device.art_busy
            || self.device.direct.claimed()
            || self.control.pending()
            || self.device.command().is_some()
        {
            return Err(Invalid::Busy.into());
        }
        if !self.device.active()?.arena.tags().contains(TxTags::ART) {
            return Err(Unsupported::Ipc.into());
        }
        if self.control.input.len() < 45 || self.control.response.len() < 45 {
            return Err(Invalid::Dma.into());
        }
        if !matches!(request, Request::Update(..)) {
            self.device.require_event(5)?;
            if self
                .device
                .flows
                .iter()
                .any(|f| f.state() != FlowState::Free)
            {
                return Err(Invalid::Busy.into());
            }
        }
        match request {
            Request::Open(profile) => {
                if !matches!(self.art.state, State::New | State::Stopped)
                    || self.device.art.is_some()
                {
                    return Err(Invalid::State.into());
                }
                if profile.country != self.art.cfg.country.abbreviation
                    || art::CAPABILITIES.select(profile) != Ok(profile)
                {
                    return Err(Invalid::Config.into());
                }
                channel::encode(profile.channel)?;
                if !profile.adaptive() {
                    art::fixed(profile)?;
                }
                Ok((Phase::Country, State::Opening))
            }
            Request::Update(binding, change) => {
                let prior = self.check_bound(binding)?;
                change
                    .apply(art::CAPABILITIES, prior)
                    .map_err(|_| Invalid::Command)?;
                Ok((Phase::Update, State::Updating))
            }
            Request::Close(binding) => {
                self.check_bound(binding)?;
                Ok((Phase::Disable, State::Closing))
            }
        }
    }
    fn finish_request(&mut self, h: &(impl Diag + ?Sized), reply: Reply) -> Reply {
        self.device.art_busy = false;
        self.art.idle(h);
        reply
    }
    fn reject(&mut self, h: &(impl Diag + ?Sized), status: i16) -> Reply {
        self.finish_request(
            h,
            Reply::Rejected {
                status: status.into(),
                retry: matches!(status, -16 | -22 | -25),
            },
        )
    }
    fn rejected(
        &mut self,
        h: &(impl Diag + ?Sized),
        code: u32,
        status: i16,
    ) -> Result<Option<Reply>> {
        if self.art.state == State::Opening && self.art.phase != Phase::Country {
            // No fresh Open until removal and the regulatory restore
            // have both been positively acknowledged.
            self.art.rejection = Some(status);
            self.art.phase = match self.art.phase {
                Phase::Create => Phase::Restore,
                Phase::Fixed => Phase::Disable,
                _ => Phase::Remove,
            };
            enter(h, &mut self.art.state, State::Closing);
            return Ok(None);
        }
        match self.art.phase {
            Phase::Country | Phase::Update => Ok(Some(self.reject(h, status))),
            Phase::Disable if self.art.rejection.is_none() => Ok(Some(self.reject(h, status))),
            // Teardown already modified the radio. Keep the failed
            // phase so an explicit resume retries this rejected command.
            _ => Err(Fault::Command { code, status }.into()),
        }
    }
    fn activated(&mut self, h: &(impl Diag + ?Sized)) -> Result<Reply> {
        self.art.generation = self.art.generation.wrapping_add(1);
        let binding = self.art.binding()?;
        self.device.art = Some((binding, self.art.open_profile()?));
        Ok(self.finish_request(h, Reply::Opened(binding)))
    }
    fn created(&mut self, bytes: &[u8]) -> Result<()> {
        let created = Created::parse(bytes)?;
        if created.address != self.art.open_profile()?.mac {
            return Err(Invalid::Event.into());
        }
        if let Some(id) = created.interface {
            self.device.interface(id)?;
        }
        self.art.created = Some(created);
        self.art.phase = Phase::Added;
        if self.art.event.is_some_and(|n| !self.art.expected(n)) {
            self.art.event = None;
        }
        Ok(())
    }
    fn advance(&mut self, h: &(impl Diag + ?Sized), out: &[u8]) -> Result<Option<Reply>> {
        self.art.phase = match self.art.phase {
            Phase::Country => Phase::Create,
            Phase::Create => {
                if self.created(out).is_err() {
                    enter(h, &mut self.art.state, State::Failed);
                    return Err(Fault::Response {
                        code: code::GET_VAR,
                    }
                    .into());
                }
                return Ok(None);
            }
            Phase::Channel => Phase::Filter,
            Phase::Filter => {
                if self.art.open_profile()?.adaptive() {
                    Phase::Ceiling
                } else {
                    Phase::Enable
                }
            }
            Phase::Ceiling => Phase::Enable,
            Phase::Enable => Phase::Monitor,
            Phase::Monitor if !self.art.open_profile()?.adaptive() => Phase::Fixed,
            Phase::Monitor | Phase::Fixed => return self.activated(h).map(Some),
            Phase::Update => {
                let Some(Request::Update(_, change)) = self.art.pending else {
                    return Err(Invalid::State.into());
                };
                let (_, p) = self.device.art.as_mut().ok_or(Invalid::State)?;
                *p = change
                    .apply(art::CAPABILITIES, *p)
                    .map_err(|_| Invalid::Command)?;
                return Ok(Some(self.finish_request(h, Reply::Done)));
            }
            Phase::Disable => Phase::Remove,
            Phase::Remove => Phase::Removed,
            Phase::Restore => {
                self.device.art = None;
                return Ok(Some(if let Some(status) = self.art.rejection {
                    self.reject(h, status)
                } else {
                    self.finish_request(h, Reply::Done)
                }));
            }
            Phase::Idle | Phase::Added | Phase::Removed => return Err(Invalid::State.into()),
        };
        Ok(None)
    }
    async fn command(&mut self, h: &(impl Hal + ?Sized)) -> Result<Option<Reply>> {
        let interface = self.art.interface()?;
        if self.art.transaction.is_none() {
            let mut session = self.control.session(self.device, h, interface, |_| {});
            self.art.transaction = Some(self.art.issue(|command, n| session.begin(command, n))?);
        }
        if self.art.transaction != self.device.command().map(|(_, txn, _)| txn)
            || !self.control.pending()
        {
            return Err(Invalid::State.into());
        }
        let art = &mut *self.art;
        let notify = &mut self.notify;
        let mut session = self
            .control
            .session(self.device, h, interface, |completion| {
                art.observe(notify(completion));
            });
        let mut out = [0; 28];
        match session.finish(&mut out).await {
            Ok(n) => {
                self.art.transaction = None;
                self.advance(h, &out[..n])
            }
            Err(Error::Device(Fault::Command { code, status })) => {
                self.art.transaction = None;
                self.rejected(h, code, status)
            }
            Err(e) => Err(e),
        }
    }
    async fn event(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.art.event.is_none() {
            vif::wait(
                self.device,
                h,
                self.art.cfg.timeouts.interface,
                |completion| {
                    self.art.observe((self.notify)(completion));
                    self.art.event.is_some()
                },
            )
            .await?;
        }
        let change = self.art.event.ok_or(Invalid::State)?.change();
        if self.art.phase == Phase::Added {
            self.device.interface(change.interface)?;
            self.art.created.as_mut().ok_or(Invalid::State)?.interface = Some(change.interface);
            self.art.phase = Phase::Channel;
        } else {
            self.art.created = None;
            self.art.phase = Phase::Restore;
        }
        self.art.event = None;
        Ok(())
    }
}
impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, N: FnMut(Completion) -> Option<Notice>> Provider
    for Port<'_, '_, M, B, D, N>
{
    type Error = Error;
    fn capabilities(&self) -> Capabilities {
        art::CAPABILITIES
    }
    fn pending(&self) -> Option<Request> {
        self.art.pending
    }
    fn begin(&mut self, h: &(impl Diag + ?Sized), request: Request) -> Result<()> {
        let (phase, state) = self.check_prepare(request)?;
        self.art.owner = Some(self.owner());
        self.art.pending = Some(request);
        self.art.phase = phase;
        self.device.art_busy = true;
        enter(h, &mut self.art.state, state);
        Ok(())
    }
    async fn finish(&mut self, h: &(impl Hal + ?Sized)) -> Result<Reply> {
        if self.art.pending.is_none()
            || self.art.state == State::Failed
            || self.art.owner != Some(self.owner())
            || !self.device.art_busy
        {
            return Err(Invalid::State.into());
        }
        loop {
            match self.art.phase {
                Phase::Added | Phase::Removed => self.event(h).await?,
                _ => {
                    if let Some(reply) = self.command(h).await? {
                        return Ok(reply);
                    }
                }
            }
        }
    }
}

impl<M: Mmio, B: DmaBuffer> Device<'_, M, B> {
    /// Ready physical ART binding. Appears only after matching the
    /// firmware's reply and IF notification and completing setup.
    pub fn art_binding(&self) -> Option<Binding> {
        if self.art_busy || self.active().is_err() {
            None
        } else {
            self.art.map(|(binding, _)| binding)
        }
    }
    /// Map an outbound Wondertap packet to an ART flow. The lower
    /// three TID bits select the PCIe priority. The full TID remains
    /// in the inline QoS header.
    pub fn art_key(&self, tx: &wondertap::Tx<'_>) -> Result<crate::FlowKey> {
        let (binding, profile) = self.art.ok_or(Invalid::State)?;
        if self.art_binding() != Some(tx.binding())
            || tx.header()[10..16] != profile.mac.0
            || tx.header()[16..22] != profile.bssid.0
        {
            return Err(Invalid::Frame.into());
        }
        Ok(crate::FlowKey {
            interface: binding.interface,
            source: profile.mac,
            destination: tx.destination(),
            tid: tx.tid() & 7,
        })
    }
    /// Verify a radio completion against the current ART session. The
    /// host supplies the binding captured for these buffers. Synchronize
    /// the returned mapping, then pass the indicated portion and the
    /// returned fragment type to [`wondertap::Receiver::push`].
    /// Firmware can indicate the primary or virtual interface index.
    pub fn art_fragment(
        &self,
        binding: Binding,
        completion: Completion,
    ) -> Result<wondertap::Fragment> {
        self.active()?;
        let Completion::Receive {
            interface,
            status: 0,
            length,
            ..
        } = completion
        else {
            return Err(Invalid::Frame.into());
        };
        if self.art.map(|(active, _)| active) != Some(binding)
            || (interface != 0 && interface != binding.interface)
            || length == 0
        {
            return Err(Invalid::Frame.into());
        }
        if let Some(crate::wire::post::Receive::Radio(fragment)) = completion.receive_kind() {
            Ok(fragment)
        } else {
            Err(Invalid::Frame.into())
        }
    }
}
