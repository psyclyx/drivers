//! WDS packet service state and link transitions.
use crate::{
    Binding, Config, Error, Event, Fault, Network, Result, State, Timeouts,
    controller::private::{Operation, Service},
    error::{CONFIG, STATE},
};
use hw::{Bound, Diag, lifecycle::enter};
use qmi::{
    Header, Kind, Message, ServiceResult,
    radio::{Bind, Failure, Method, Notice},
    wds::{self, runtime},
};

/// A packet service client. Link indications alone never confer ownership
/// of a packet data handle on a new client.
pub struct Data {
    config: Config,
    state: State,
    handle: Option<u32>,
    network: Option<Network>,
    bearer: Option<u8>,
    xlat: Option<bool>,
    end: wds::End,
    transition: Option<u8>,
    changed: bool,
    refreshing: bool,
}
impl Data {
    /// Validate the client mapping before any service operation.
    pub fn new(config: Config) -> Result<Self> {
        config.validate()?;
        Ok(Self {
            config,
            state: State::Attached,
            handle: None,
            network: None,
            bearer: None,
            xlat: None,
            end: wds::End::default(),
            transition: None,
            changed: false,
            refreshing: false,
        })
    }
    /// Selected interface, family and subscription.
    pub const fn config(&self) -> Config {
        self.config
    }
    /// Live packet handle, including a suspended or reconfiguring link.
    pub const fn handle(&self) -> Option<u32> {
        self.handle
    }
    /// Last active, current network snapshot. Suspended links are gated.
    pub const fn network(&self) -> Option<Network> {
        if matches!(self.state, State::Online) {
            self.network
        } else {
            None
        }
    }
    /// Most recent termination or activation failure detail.
    pub const fn end(&self) -> wds::End {
        self.end
    }
    /// Bearer reported for this packet service.
    pub const fn bearer(&self) -> Option<u8> {
        self.bearer
    }
    /// Modem address translation capability when reported.
    pub const fn xlat(&self) -> Option<bool> {
        self.xlat
    }
    fn selected(&self) -> bool {
        self.state
            == if self.config.subscription.is_some() {
                State::Selected
            } else {
                State::Attached
            }
    }
    fn disconnected<H: Diag + ?Sized>(&mut self, h: &H) {
        self.handle = None;
        self.network = None;
        self.bearer = None;
        self.xlat = None;
        enter(h, &mut self.state, State::Ready);
    }
    fn sync<H: Diag + ?Sized>(&mut self, h: &H, suspended: bool) {
        if self.handle.is_some() {
            let next = if suspended {
                State::Suspended
            } else if self.network.is_some() {
                State::Online
            } else {
                State::Linked
            };
            enter(h, &mut self.state, next);
        }
    }
    fn changed<H: Diag + ?Sized>(&mut self, h: &H) {
        self.changed = true;
        self.network = None;
        if self.state == State::Online {
            self.sync(h, false);
        }
    }
    fn status<H: Diag + ?Sized>(&mut self, h: &H, state: u8) {
        self.transition = Some(state);
        match state {
            wds::DISCONNECTED if self.handle.is_some() => self.disconnected(h),
            wds::CONNECTED => self.sync(h, false),
            wds::SUSPENDED | wds::AUTHENTICATING => self.sync(h, true),
            _ => (),
        }
    }
    fn link<H: Diag + ?Sized>(&mut self, h: &H, r: wds::LinkChange) {
        if r.family.is_some_and(|f| f != self.config.family.code()) {
            return;
        }
        if r.change.state == wds::DISCONNECTED {
            self.end = wds::End {
                reason: r.reason,
                detail: r.detail,
            };
        } else {
            self.bearer = r.bearer.or(self.bearer);
            self.xlat = r.xlat.or(self.xlat);
        }
        if r.change.reconfigure {
            self.changed(h);
        }
        self.status(h, r.change.state);
    }
}
impl Service for Data {
    const SERVICE: u32 = wds::SERVICE;
    fn state(&self) -> State {
        self.state
    }
    fn set<H: Diag + ?Sized>(&mut self, h: &H, value: State) {
        enter(h, &mut self.state, value);
    }
    fn forget(&mut self) {
        self.handle = None;
        self.network = None;
        self.bearer = None;
        self.xlat = None;
        self.end = wds::End::default();
        self.transition = None;
        self.changed = false;
        self.refreshing = false;
    }
    fn can_stop(&self) -> bool {
        self.handle.is_none()
    }
    fn published(&mut self) {
        self.transition = None;
        self.changed = false;
    }
    fn before_send(&self, id: u16) -> Result<()> {
        match id {
            wds::Start::ID if self.state != State::Ready => Err(STATE),
            wds::Stop::ID | wds::GetSettings::ID if self.handle.is_none() => Err(STATE),
            _ => Ok(()),
        }
    }
    fn rejected(&mut self, id: u16, failure: Failure<'_>) -> ServiceResult<()> {
        if id == wds::Start::ID {
            self.end = failure.detail()?;
            self.bearer = None;
            self.xlat = None;
        }
        Ok(())
    }
    fn malformed<H: Diag + ?Sized>(&mut self, h: &H, id: u16) {
        if matches!(
            id,
            wds::Start::ID
                | wds::Stop::ID
                | wds::Reset::ID
                | wds::BindMux::ID
                | wds::BindSubscription::ID
                | wds::BindPort::ID
                | wds::SetFamily::ID
        ) {
            self.network = None;
            self.set(h, State::Uncertain);
        }
    }
    fn deadline(id: u16, t: Timeouts) -> Bound {
        match id {
            wds::Start::ID => t.activate,
            wds::Stop::ID => t.deactivate,
            _ => t.control,
        }
    }
    fn observe<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        msg: Message<'_>,
        side: Option<Header>,
        notice: &mut impl FnMut(Event<'_>),
    ) -> ServiceResult<()> {
        if side.is_some_and(|key| msg.header.matches(key)) {
            notice(Event::Abort(qmi::status(msg, wds::Abort::ID)?));
            return Ok(());
        }
        if msg.header.kind != Kind::Indication {
            notice(Event::Other(msg));
            return Ok(());
        }
        let report;
        notice(match msg.header.id {
            wds::StatusChanged::ID => {
                let v = wds::StatusChanged.read(msg).inspect_err(|_| {
                    self.changed(h);
                })?;
                self.link(h, v);
                Event::Status(v)
            }
            wds::SettingsChanged::ID => {
                self.changed(h);
                Event::Settings(wds::SettingsChanged.read(msg)?)
            }
            wds::Event::ID => {
                report = wds::Event.read(msg)?;
                Event::Report(&report)
            }
            wds::AttachDone::ID => Event::Attach(wds::AttachDone.read(msg)?),
            wds::ProfileChanged::ID => Event::Profile(wds::ProfileChanged.read(msg)?),
            _ => Event::Other(msg),
        });
        Ok(())
    }
}

impl Operation<Data> for wds::BindSubscription {
    fn check(d: &Data, input: Bind) -> Result<()> {
        if d.state != State::Attached {
            return Err(STATE);
        }
        if d.config.subscription != Some(input.subscription) {
            return Err(CONFIG);
        }
        Ok(())
    }
    fn commit<H: Diag + ?Sized>(d: &mut Data, h: &H, _: &Self::Output<'_>) -> Result<()> {
        d.set(h, State::Selected);
        Ok(())
    }
}
impl Operation<Data> for wds::BindMux {
    fn check(d: &Data, input: wds::Mux) -> Result<()> {
        if !d.selected() {
            return Err(STATE);
        }
        let Binding::Mux(link, kind) = d.config.binding else {
            return Err(CONFIG);
        };
        if input.endpoint != Some(link.endpoint)
            || input.mux != Some(link.mux)
            || input.client != kind
        {
            return Err(CONFIG);
        }
        Ok(())
    }
    fn commit<H: Diag + ?Sized>(d: &mut Data, h: &H, _: &Self::Output<'_>) -> Result<()> {
        d.set(h, State::Bound);
        Ok(())
    }
}
impl Operation<Data> for wds::BindPort {
    fn check(d: &Data, input: wds::Port) -> Result<()> {
        if !d.selected() {
            return Err(STATE);
        }
        if d.config.binding != Binding::Port(input.port) {
            return Err(CONFIG);
        }
        Ok(())
    }
    fn commit<H: Diag + ?Sized>(d: &mut Data, h: &H, _: &Self::Output<'_>) -> Result<()> {
        d.set(h, State::Bound);
        Ok(())
    }
}
impl Operation<Data> for wds::SetFamily {
    fn check(d: &Data, input: wds::Family) -> Result<()> {
        if d.state != State::Bound && !(d.selected() && d.config.binding == Binding::Implicit) {
            return Err(STATE);
        }
        if input.family != d.config.family.code() {
            return Err(CONFIG);
        }
        Ok(())
    }
    fn commit<H: Diag + ?Sized>(d: &mut Data, h: &H, _: &Self::Output<'_>) -> Result<()> {
        d.set(h, State::Ready);
        Ok(())
    }
}
impl Operation<Data> for wds::Start {
    fn check(d: &Data, input: wds::StartSettings<'_>) -> Result<()> {
        if d.state != State::Ready || d.handle.is_some() {
            return Err(STATE);
        }
        if input.family.is_some_and(|f| f != d.config.family.code())
            || input.auth.is_some_and(|a| a & !3 != 0)
        {
            return Err(CONFIG);
        }
        Ok(())
    }
    fn commit<H: Diag + ?Sized>(d: &mut Data, h: &H, r: &wds::Started) -> Result<()> {
        if d.transition == Some(wds::DISCONNECTED) {
            d.disconnected(h);
            return Err(Error::Device(Fault::Disconnected));
        }
        d.end = wds::End::default();
        d.handle = Some(r.handle);
        d.network = None;
        d.sync(
            h,
            matches!(d.transition, Some(wds::SUSPENDED | wds::AUTHENTICATING)),
        );
        Ok(())
    }
}
impl Operation<Data> for wds::Stop {
    fn check(d: &Data, input: wds::StopSettings) -> Result<()> {
        if d.handle != Some(input.handle) {
            return Err(STATE);
        }
        Ok(())
    }
    fn commit<H: Diag + ?Sized>(d: &mut Data, h: &H, _: &Self::Output<'_>) -> Result<()> {
        d.disconnected(h);
        Ok(())
    }
}
impl Operation<Data> for wds::Reset {
    fn check(d: &Data, _: Self::Input<'_>) -> Result<()> {
        if d.handle.is_some() {
            return Err(STATE);
        }
        Ok(())
    }
    fn commit<H: Diag + ?Sized>(d: &mut Data, h: &H, _: &Self::Output<'_>) -> Result<()> {
        d.forget();
        d.set(h, State::Attached);
        Ok(())
    }
}
impl Operation<Data> for wds::GetStatus {
    fn commit<H: Diag + ?Sized>(d: &mut Data, h: &H, r: &wds::LinkStatus) -> Result<()> {
        if d.transition.is_none() {
            d.status(h, r.state);
        }
        Ok(())
    }
}
impl Operation<Data> for wds::GetSettings {
    fn check(d: &Data, _: Self::Input<'_>) -> Result<()> {
        if d.handle.is_none() {
            return Err(STATE);
        }
        Ok(())
    }
    fn queued(d: &mut Data, i: runtime::Requested) {
        d.refreshing = i
            .mask
            .is_some_and(|m| m & runtime::mask::IP == runtime::mask::IP);
    }
    fn commit<H: Diag + ?Sized>(d: &mut Data, h: &H, r: &runtime::Settings<'_>) -> Result<()> {
        if d.handle.is_none() {
            return Err(Error::Device(Fault::Disconnected));
        }
        if d.refreshing {
            if d.changed {
                return Err(Error::Device(Fault::Changed));
            }
            let suspended = d.state == State::Suspended;
            d.network = Some(Network::read(d.config.family, r).inspect_err(|_| d.changed(h))?);
            d.sync(h, suspended);
        }
        Ok(())
    }
}
impl Operation<Data> for wds::Configure {}
impl Operation<Data> for wds::Register {}
impl Operation<Data> for wds::GetSupported {}
impl Operation<Data> for wds::GetRates {}
impl Operation<Data> for wds::GetStatistics {}
impl Operation<Data> for wds::Dormant {}
impl Operation<Data> for wds::Active {}
impl Operation<Data> for wds::CreateProfile {}
impl Operation<Data> for wds::EditProfile {}
impl Operation<Data> for wds::DeleteProfile {}
impl Operation<Data> for wds::ListProfiles {}
impl Operation<Data> for wds::GetProfile {}
impl Operation<Data> for wds::GetDefaults {}
impl Operation<Data> for wds::GetDormancy {}
impl Operation<Data> for wds::GetAutoconnect {}
impl Operation<Data> for wds::GetTechnology {}
impl Operation<Data> for wds::GetBearer {}
impl Operation<Data> for wds::GetDefaultIndex {}
impl Operation<Data> for wds::SetDefaultIndex {}
impl Operation<Data> for wds::SetAutoconnect {}
impl Operation<Data> for wds::GetThrottle {}
impl Operation<Data> for wds::GetAttach {}
impl Operation<Data> for wds::ResetStatistics {}
impl Operation<Data> for wds::GetAttachLimit {}
impl Operation<Data> for wds::SetAttachList {}
impl Operation<Data> for wds::GetAttachList {}
impl Operation<Data> for wds::WatchProfiles {}
impl Operation<Data> for wds::GetSubscription {}

mod session;
