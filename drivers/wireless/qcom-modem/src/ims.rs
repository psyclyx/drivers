//! Independent IMS settings, application registration, presence and
//! packet-context clients. Network and carrier choices belong to the caller.
//! Service and settings notifications may contain only the changed fields.
//! Merge them after older command results even when received first.
use crate::{
    Endpoint, Result,
    controller::private::{Operation, Service},
    error::frame,
};
use qmi::{
    Header, Kind, Message, ServiceResult, ims, imsa, imsp,
    radio::{Bind, Bound, Empty, Failure, Method, Notice},
};
mod contexts;
pub use contexts::{Activation, Context, ContextEvent, Contexts};

/// Scalar policy fields. Access point names remain borrowed packet data.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Policy {
    /// Automatic configuration server priority.
    pub acs: Option<u8>,
    /// IMS subscriber module priority.
    pub isim: Option<u8>,
    /// Persistent configuration priority.
    pub nv: Option<u8>,
    /// Network configuration priority.
    pub pco: Option<u8>,
    /// Service mask.
    pub services: Option<u64>,
}
impl Policy {
    fn from_request(p: ims::Policy<'_>) -> Self {
        Self {
            acs: p.acs,
            isim: p.isim,
            nv: p.nv,
            pco: p.pco,
            services: p.services,
        }
    }
    fn merge(&mut self, p: Self) {
        merge!(*self, p; acs, isim, nv, pco, services);
    }
}
/// Notification from the IMS settings service.
#[derive(Clone, Copy)]
pub enum Event<'a> {
    /// Service configuration update.
    Services(ims::Settings),
    /// Policy fields, possibly including access point names.
    Policy(ims::Policy<'a>),
    /// Unknown message or stale reply.
    Other(Header),
}
/// IMS settings and policy manager.
#[derive(Default)]
pub struct Ims {
    binding: Option<u32>,
    index: u32,
    error: Option<u32>,
    settings: ims::Settings,
    input: ims::Settings,
    newer: ims::Settings,
    policy: Policy,
    request: Policy,
    updated: Policy,
}
fn settings(d: &mut ims::Settings, v: ims::Settings) {
    merge!(*d, v; voice, video, wifi, mode, registration, ut, sms, ussd, presence, auto, xdm,
        rcs, carrier);
}
impl Ims {
    /// Last successful subscription binding on this port.
    pub const fn binding(&self) -> Option<u32> {
        self.binding
    }
    /// Reported service settings, including successful partial writes.
    pub const fn settings(&self) -> ims::Settings {
        self.settings
    }
    /// Reported priorities and service mask.
    pub const fn policy(&self) -> Policy {
        self.policy
    }
    /// Additional settings error in the most recent policy reply.
    pub const fn error(&self) -> Option<u32> {
        self.error
    }
    fn applied(&mut self, error: Option<u32>, p: Policy) {
        self.error = error;
        if error.unwrap_or_default() == 0 {
            self.policy.merge(p);
            self.policy.merge(self.updated);
        }
    }
}
impl Endpoint for Ims {
    const SERVICE: u32 = ims::SERVICE;
    type Event<'a> = Event<'a>;
}
impl Service for Ims {
    fn reset(&mut self) {
        *self = Self::default();
    }
    fn sent(&mut self, _: Header) {
        self.newer = ims::Settings::default();
        self.updated = Policy::default();
    }
    fn rejected(&mut self, id: u16, f: Failure<'_>) -> Result<()> {
        if matches!(id, ims::SetPolicy::ID | ims::GetPolicy::ID) {
            self.error = f.detail::<ims::Result>().map_err(frame)?.error;
        }
        Ok(())
    }
    fn observe(
        &mut self,
        msg: Message<'_>,
        _: Option<Header>,
        notify: &mut impl FnMut(Event<'_>),
    ) -> ServiceResult<()> {
        match (msg.header.kind, msg.header.id) {
            (Kind::Indication, ims::PolicyChanged::ID) => {
                let data = ims::PolicyChanged.read(msg)?;
                let p = Policy::from_request(data);
                self.policy.merge(p);
                self.updated.merge(p);
                notify(Event::Policy(data));
            }
            (Kind::Indication, ims::ServicesChanged::ID) => {
                let data = ims::ServicesChanged.read(msg)?;
                settings(&mut self.settings, data);
                settings(&mut self.newer, data);
                notify(Event::Services(data));
            }
            _ => notify(Event::Other(msg.header)),
        }
        Ok(())
    }
}
impl Operation<Ims> for ims::BindSubscription {
    fn prepare(d: &mut Ims, v: Bind) -> Result<()> {
        d.index = v.subscription;
        Ok(())
    }
    fn commit(d: &mut Ims, _: &Empty) -> Result<()> {
        *d = Ims {
            binding: Some(d.index),
            ..Default::default()
        };
        Ok(())
    }
}
impl Operation<Ims> for ims::SetPolicy {
    fn prepare(d: &mut Ims, v: ims::Policy<'_>) -> Result<()> {
        d.request = Policy::from_request(v);
        Ok(())
    }
    fn commit(d: &mut Ims, v: &ims::Result) -> Result<()> {
        d.applied(v.error, d.request);
        Ok(())
    }
}
impl Operation<Ims> for ims::GetPolicy {
    fn commit(d: &mut Ims, v: &ims::Current<'_>) -> Result<()> {
        let p = Policy {
            acs: v.acs,
            isim: v.isim,
            nv: v.nv,
            pco: v.pco,
            services: v.services,
        };
        d.applied(v.error, p);
        Ok(())
    }
}
impl Operation<Ims> for ims::SetServices {
    fn prepare(d: &mut Ims, v: ims::Settings) -> Result<()> {
        d.input = v;
        Ok(())
    }
    fn commit(d: &mut Ims, _: &Empty) -> Result<()> {
        settings(&mut d.settings, d.input);
        settings(&mut d.settings, d.newer);
        Ok(())
    }
}
impl Operation<Ims> for ims::GetServices {
    fn commit(d: &mut Ims, v: &ims::Services) -> Result<()> {
        merge!(d.settings, v; voice, video, wifi, registration, ut, sms, ussd);
        settings(&mut d.settings, d.newer);
        Ok(())
    }
}
/// IMS application registration without the optional network-supplied text.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Status {
    /// Registration state.
    pub status: Option<u32>,
    /// Failure code.
    pub error: Option<u16>,
    /// Access technology.
    pub technology: Option<u32>,
}
/// Application status event.
#[derive(Clone, Copy)]
pub enum RegistrationEvent<'a> {
    /// Registration change and optional error detail.
    Registration(imsa::Update<'a>),
    /// Per-service availability and technology.
    Services(imsa::Services),
    /// Unknown message or stale reply.
    Other(Header),
}
/// IMS application status service.
#[derive(Default)]
pub struct Registration {
    binding: Option<u32>,
    index: Option<u32>,
    selection: imsa::Indications,
    requested: imsa::Indications,
    status: Status,
    changed: bool,
    services: imsa::Services,
    newer: imsa::Services,
}
fn services(d: &mut imsa::Services, v: imsa::Services) {
    merge!(*d, v; sms, voice, video, sms_rat, voice_rat, video_rat, tas, tas_rat, sharing,
        sharing_rat);
}
impl Registration {
    /// Current subscription.
    pub const fn binding(&self) -> Option<u32> {
        self.binding
    }
    /// Active notification subscriptions.
    pub const fn subscriptions(&self) -> imsa::Indications {
        self.selection
    }
    /// Most recent registration status.
    pub const fn status(&self) -> Status {
        self.status
    }
    /// Service availability.
    pub const fn services(&self) -> imsa::Services {
        self.services
    }
    /// Whether the application reports full registration and voice availability.
    pub fn voice_available(&self) -> Option<bool> {
        if self.status.status? != imsa::REGISTERED {
            return Some(false);
        }
        Some(self.services.voice? == imsa::AVAILABLE)
    }
    fn bind(&mut self, binding: Option<u32>) {
        *self = Self {
            binding,
            ..Default::default()
        };
    }
}
impl Endpoint for Registration {
    const SERVICE: u32 = imsa::SERVICE;
    type Event<'a> = RegistrationEvent<'a>;
}
impl Service for Registration {
    fn reset(&mut self) {
        *self = Self::default();
    }
    fn sent(&mut self, _: Header) {
        self.changed = false;
        self.newer = imsa::Services::default();
    }
    fn observe(
        &mut self,
        msg: Message<'_>,
        _: Option<Header>,
        notify: &mut impl FnMut(RegistrationEvent<'_>),
    ) -> ServiceResult<()> {
        match (msg.header.kind, msg.header.id) {
            (Kind::Indication, imsa::RegistrationChanged::ID) => {
                let v = imsa::RegistrationChanged.read(msg)?;
                self.status = Status {
                    status: v.status,
                    error: v.error,
                    technology: v.technology,
                };
                self.changed = true;
                notify(RegistrationEvent::Registration(v));
            }
            (Kind::Indication, imsa::ServicesChanged::ID) => {
                let v = imsa::ServicesChanged.read(msg)?;
                services(&mut self.services, v);
                services(&mut self.newer, v);
                notify(RegistrationEvent::Services(v));
            }
            _ => notify(RegistrationEvent::Other(msg.header)),
        }
        Ok(())
    }
}
impl Operation<Registration> for imsa::BindSubscription {
    fn prepare(d: &mut Registration, v: Bound) -> Result<()> {
        d.index = v.subscription;
        Ok(())
    }
    fn commit(d: &mut Registration, _: &Empty) -> Result<()> {
        d.bind(d.index);
        Ok(())
    }
}
impl Operation<Registration> for imsa::GetSubscription {
    fn commit(d: &mut Registration, v: &Bound) -> Result<()> {
        if d.binding != v.subscription {
            d.bind(v.subscription);
        }
        Ok(())
    }
}
impl Operation<Registration> for imsa::Register {
    fn prepare(d: &mut Registration, v: imsa::Indications) -> Result<()> {
        d.requested = v;
        Ok(())
    }
    fn commit(d: &mut Registration, _: &Empty) -> Result<()> {
        merge!(d.selection, d.requested; registration, services);
        Ok(())
    }
}
impl Operation<Registration> for imsa::GetRegistration {
    fn commit(d: &mut Registration, v: &imsa::Registration<'_>) -> Result<()> {
        if !d.changed {
            d.status = Status {
                status: v.status,
                error: v.error,
                technology: v.technology,
            };
        }
        Ok(())
    }
}
impl Operation<Registration> for imsa::GetServices {
    fn commit(d: &mut Registration, v: &imsa::Services) -> Result<()> {
        services(&mut d.services, *v);
        services(&mut d.services, d.newer);
        Ok(())
    }
}
/// IMS presence enabler state.
#[derive(Default)]
pub struct Presence(Option<u32>);
impl Presence {
    /// Last reported state.
    pub const fn status(&self) -> Option<u32> {
        self.0
    }
}
impl Endpoint for Presence {
    const SERVICE: u32 = imsp::SERVICE;
    type Event<'a> = Header;
}
impl Service for Presence {
    fn reset(&mut self) {
        self.0 = None;
    }
    fn observe(
        &mut self,
        msg: Message<'_>,
        _: Option<Header>,
        notify: &mut impl FnMut(Header),
    ) -> ServiceResult<()> {
        notify(msg.header);
        Ok(())
    }
}
impl Operation<Presence> for imsp::GetPresence {
    fn commit(d: &mut Presence, v: &imsp::Presence) -> Result<()> {
        d.0 = v.state;
        Ok(())
    }
}
