//! Network access service (NAS). The client records the latest observations.
//! A successful registration command alone cannot establish registration.
use crate::{
    Controller, Endpoint, Result, Timeouts,
    bits::Bits,
    controller::private::Service,
    error::{CONFLICT, STATE},
};
use hw::{Bound, Diag};
use ipc::Packet;
use qmi::{
    Header, Kind, Message, ServiceResult, Status,
    nas::{self, selection, serving, signal, subscription as sub, system},
    radio::{Failure, Method, Notice, Reply, Transaction},
};

/// A serving network observation. Radio identifiers retain their exact byte representation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Serving {
    /// Registration state.
    pub registration: u8,
    /// Circuit-switched service attachment.
    pub cs: u8,
    /// Packet-switched service attachment.
    pub ps: u8,
    /// Selected network family.
    pub family: u8,
    /// Serving network identity.
    pub network: Option<nas::Plmn>,
    /// Network code digit count when reported.
    pub three: Option<bool>,
    /// Roaming state.
    pub roaming: Option<u8>,
    /// Location area code.
    pub area: Option<u16>,
    /// Tracking area code.
    pub tracking: Option<u16>,
    /// Cell identification.
    pub cell: Option<u32>,
    radios: Bits,
}
impl Serving {
    fn from_status(v: serving::Status<'_>) -> Self {
        let mut radios = Bits::default();
        for radio in v.radios.iter() {
            radios.insert(radio.to_le_bytes()[0]);
        }
        Self {
            registration: v.registration,
            cs: v.cs,
            ps: v.ps,
            family: v.network,
            radios,
            network: None,
            three: None,
            roaming: None,
            area: None,
            tracking: None,
            cell: None,
        }
    }
    /// Registration has been confirmed on the serving system.
    pub const fn registered(self) -> bool {
        self.registration == nas::REGISTERED
    }
    /// Packet service is attached on a registered network.
    pub const fn packet_service(self) -> bool {
        self.registered() && self.ps == nas::ATTACHED
    }
    /// The service reported this access technology.
    pub fn uses(self, radio: i8) -> bool {
        self.radios.contains(radio.to_le_bytes()[0])
    }
}
macro_rules! serving {
    ($v:expr) => {{
        let mut seen = Serving::from_status($v.status);
        seen.network = $v
            .digits
            .map(|v| v.plmn)
            .or_else(|| $v.network.map(|n| n.plmn));
        seen.three = $v.digits.map(|v| v.three);
        seen.roaming = $v.roaming;
        seen.area = $v.lac;
        seen.tracking = $v.tac;
        seen.cell = $v.cell;
        seen
    }};
}
/// Availability by radio. Full service and cell records are available during dispatch.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Services {
    /// CDMA service.
    pub cdma: Option<system::Service>,
    /// EVDO service.
    pub hdr: Option<system::Service>,
    /// GSM service.
    pub gsm: Option<system::Status>,
    /// WCDMA service.
    pub wcdma: Option<system::Status>,
    /// TD-SCDMA service.
    pub td: Option<system::Status>,
    /// LTE service.
    pub lte: Option<system::Status>,
    /// NR service.
    pub nr: Option<system::Status>,
    /// Dual connectivity availability.
    pub endc: Option<u8>,
    /// NR restriction indicator.
    pub restriction_nr: Option<u8>,
    /// NR tracking area.
    pub tac_nr: Option<[u8; 3]>,
    /// LTE voice support.
    pub lte_voice: Option<u8>,
}
/// State of the most recent network discovery.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Scan {
    /// No operation recorded.
    #[default]
    Idle,
    /// Waiting for a complete response.
    Direct(Header),
    /// One or more incremental reports remain.
    Incremental(Header),
    /// Completed query and optional result code.
    Finished(Option<u32>),
    /// Terminal incremental report, including an aborted status.
    Terminal(u32),
    /// Command rejected by the service.
    Rejected(Status),
}
/// Network service observations.
#[derive(Clone, Copy)]
pub enum Event<'a> {
    /// Received complete or partial network discovery results.
    Scan(selection::Results<'a>),
    /// Serving system update.
    Serving(&'a serving::Update<'a>),
    /// Access technology status.
    Systems(&'a system::Update),
    /// Signal strength and band changes.
    Report(&'a signal::Event<'a>),
    /// Current radio metrics.
    Signal(signal::Info),
    /// Registration failure.
    Rejected(nas::Rejection),
    /// Operator names.
    Operator(&'a nas::operator::Names<'a>),
    /// Network time update.
    Time(serving::Time),
    /// Network selection preferences changed.
    Selection(&'a selection::Current<'a>),
    /// Standby configuration changed.
    Standby(sub::Changes),
    /// Updated subscription roles.
    Roles(sub::Roles),
    /// Selection policy changed.
    Mode(sub::Mode),
    /// Managed roaming.
    Roaming(sub::Roaming),
    /// Error rate report.
    Errors(sub::Errors),
    /// EVDO session closure.
    Closed(sub::Closed),
    /// EVDO terminal address change.
    Identity(sub::TemporaryId),
    /// Current network and display names.
    Names(sub::Names<'a>),
    /// Multimedia broadcast status.
    Broadcast(sub::Broadcast),
    /// Serving channel.
    Band(signal::Band),
    /// Runtime card availability.
    Runtime(sub::Runtime),
    /// IMS service preferences.
    Ims(sub::Access),
    /// Emergency mode transition ready.
    EmergencyReady,
    /// LTE broadcast time.
    TimeLte(sub::Sib16),
    /// Separate response to a scan cancellation request.
    Abort(Status),
    /// Unrecognized or stale packet.
    Other(Header),
}
/// Network access and subscription monitor.
#[derive(Default)]
pub struct Network {
    scan: Scan,
    selected: nas::Indications,
    next: nas::Indications,
    subscription: Option<u8>,
    next_subscription: u8,
    standby: sub::Standby,
    roles: sub::Info,
    serving: Option<Serving>,
    systems: Services,
    signal: signal::Info,
    errors: sub::Errors,
    ims: Option<sub::Access>,
    rejection: Option<nas::Rejection>,
    changed: Bits,
}
impl Network {
    /// Most recent serving system and registration.
    pub const fn serving(&self) -> Option<Serving> {
        self.serving
    }
    /// Access technology availability.
    pub const fn services(&self) -> Services {
        self.systems
    }
    /// Signal data in modem units, preserving unavailable sentinels.
    pub const fn signal(&self) -> signal::Info {
        self.signal
    }
    /// Latest bearer error rates.
    pub const fn errors(&self) -> sub::Errors {
        self.errors
    }
    /// Current scan or its most recent terminal status.
    pub const fn scan(&self) -> Scan {
        self.scan
    }
    /// Acknowledged event subscriptions.
    pub const fn subscriptions(&self) -> nas::Indications {
        self.selected
    }
    /// Current subscription association.
    pub const fn binding(&self) -> Option<u8> {
        self.subscription
    }
    /// Standby preferences.
    pub const fn standby(&self) -> sub::Standby {
        self.standby
    }
    /// Reported service roles for the bound client.
    pub const fn roles(&self) -> sub::Info {
        self.roles
    }
    /// Last IMS bearer preference.
    pub const fn ims(&self) -> Option<sub::Access> {
        self.ims
    }
    /// Most recent registration failure. Cleared on successful registration.
    pub const fn rejection(&self) -> Option<nas::Rejection> {
        self.rejection
    }
    fn registered(&mut self, v: Serving) {
        if v.registered() {
            self.rejection = None;
        }
        self.serving = Some(v);
    }
}
impl Endpoint for Network {
    const SERVICE: u32 = nas::SERVICE;
    type Event<'a> = Event<'a>;
}
impl Service for Network {
    fn reset(&mut self) {
        *self = Self::default();
    }
    fn draining(&self, t: Timeouts) -> Option<Bound> {
        matches!(self.scan, Scan::Incremental(_)).then_some(t.scan)
    }
    fn allows(&self, id: u16) -> bool {
        !matches!(self.scan, Scan::Incremental(_))
            || !matches!(
                id,
                nas::Scan::ID
                    | nas::IncrementalScan::ID
                    | nas::Reset::ID
                    | sub::Bind::ID
                    | nas::RegisterNetwork::ID
                    | nas::Search::ID
            )
    }
    fn sent(&mut self, request: Header) {
        self.changed = Bits::default();
        match request.id {
            nas::Scan::ID => self.scan = Scan::Direct(request),
            nas::IncrementalScan::ID => self.scan = Scan::Incremental(request),
            _ => (),
        }
    }
    fn rejected(&mut self, id: u16, f: Failure<'_>) -> Result<()> {
        if matches!(id, nas::Scan::ID | nas::IncrementalScan::ID) {
            if matches!(self.scan, Scan::Terminal(_)) {
                return Err(CONFLICT);
            }
            self.scan = Scan::Rejected(f.status);
        }
        Ok(())
    }
    fn observe(
        &mut self,
        msg: Message<'_>,
        side: Option<Header>,
        notify: &mut impl FnMut(Event<'_>),
    ) -> ServiceResult<()> {
        if side.is_some_and(|key| msg.header.matches(key)) {
            let status = match nas::Abort.reply(msg)? {
                Reply::Success(_) => Status::OK,
                Reply::Rejected(f) => f.status,
            };
            notify(Event::Abort(status));
            return Ok(());
        }
        if msg.header.kind != Kind::Indication {
            notify(Event::Other(msg.header));
            return Ok(());
        }
        match msg.header.id {
            nas::ScanResult::ID if matches!(self.scan, Scan::Incremental(_)) => {
                let r = nas::ScanResult.read(msg)?;
                if r.status != selection::PARTIAL {
                    self.scan = Scan::Terminal(r.status);
                }
                notify(Event::Scan(r));
            }
            nas::ServingChanged::ID => {
                let v = nas::ServingChanged.read(msg)?;
                self.registered(serving!(v));
                self.changed.insert(nas::GetServing::ID as u8);
                notify(Event::Serving(&v));
            }
            nas::SystemChanged::ID => {
                let v = nas::SystemChanged.read(msg)?;
                merge!(self.systems, v; cdma, hdr, gsm, wcdma, td, lte, nr, endc,
                    restriction_nr, tac_nr, lte_voice);
                self.changed.insert(nas::GetSystem::ID as u8);
                notify(Event::Systems(&v));
            }
            nas::SignalChanged::ID => {
                let v = nas::SignalChanged.read(msg)?;
                merge!(self.signal, v; cdma, hdr, gsm, wcdma, lte, td, td_ext, nr, nr_rsrq,
                    rscp);
                self.changed.insert(nas::GetSignal::ID as u8);
                notify(Event::Signal(v));
            }
            nas::Rejected::ID => {
                let v = nas::Rejected.read(msg)?;
                self.rejection = Some(v);
                self.changed.insert(nas::GetServing::ID as u8);
                notify(Event::Rejected(v));
            }
            nas::Event::ID => notify(Event::Report(&nas::Event.read(msg)?)),
            nas::TimeChanged::ID => notify(Event::Time(nas::TimeChanged.read(msg)?)),
            nas::OperatorChanged::ID => notify(Event::Operator(&nas::OperatorChanged.read(msg)?)),
            sub::SelectionChanged::ID => {
                notify(Event::Selection(&sub::SelectionChanged.read(msg)?));
            }
            sub::StandbyChanged::ID => {
                let v = sub::StandbyChanged.read(msg)?;
                if let Some(r) = v.info {
                    self.standby.mode = Some(r.mode);
                    self.standby.priority = Some(r.priority);
                    self.standby.active = Some(r.active);
                    self.standby.data = Some(r.data);
                }
                merge!(self.standby, v; voice);
                self.changed.insert(sub::GetStandby::ID as u8);
                notify(Event::Standby(v));
            }
            sub::RolesChanged::ID => {
                let v = sub::RolesChanged.read(msg)?;
                if let Some(index) = v.priority {
                    self.roles.priority = self.subscription.map(|s| s == index);
                }
                if let Some(active) = v.active {
                    self.roles.active = Some(active != 0);
                }
                merge!(self.roles, v; data, voice);
                self.changed.insert(sub::GetInfo::ID as u8);
                notify(Event::Roles(v));
            }
            sub::ErrorsChanged::ID => {
                let v = sub::ErrorsChanged.read(msg)?;
                merge!(self.errors, v; cdma, hdr, gsm, wcdma, td);
                self.changed.insert(sub::GetErrors::ID as u8);
                notify(Event::Errors(v));
            }
            sub::ImsChanged::ID => {
                let v = sub::ImsChanged.read(msg)?;
                self.ims = Some(v.preference);
                self.changed.insert(sub::GetIms::ID as u8);
                notify(Event::Ims(v.preference));
            }
            sub::ModeChanged::ID => notify(Event::Mode(sub::ModeChanged.read(msg)?)),
            sub::ManagedRoaming::ID => notify(Event::Roaming(sub::ManagedRoaming.read(msg)?)),
            sub::SessionClosed::ID => notify(Event::Closed(sub::SessionClosed.read(msg)?)),
            sub::TemporaryIdChanged::ID => {
                notify(Event::Identity(sub::TemporaryIdChanged.read(msg)?));
            }
            sub::NamesChanged::ID => notify(Event::Names(sub::NamesChanged.read(msg)?)),
            sub::BroadcastChanged::ID => notify(Event::Broadcast(sub::BroadcastChanged.read(msg)?)),
            sub::BandChanged::ID => notify(Event::Band(sub::BandChanged.read(msg)?.band)),
            sub::RuntimeChanged::ID => notify(Event::Runtime(sub::RuntimeChanged.read(msg)?)),
            sub::EmergencyReady::ID => {
                sub::EmergencyReady.read(msg)?;
                notify(Event::EmergencyReady);
            }
            sub::Sib16Changed::ID => notify(Event::TimeLte(sub::Sib16Changed.read(msg)?)),
            _ => notify(Event::Other(msg.header)),
        }
        Ok(())
    }
}
mod commands;

impl<T: AsMut<[u8]>, R: AsMut<[u8]>> Controller<Network, T, R> {
    /// Try to cancel an outstanding scan. The original request must still be
    /// completed. The separate response is delivered as [`Event::Abort`].
    pub fn abort_scan<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<Option<Header>> {
        self.checked(p, h)?;
        let header = self
            .pending()
            .filter(|k| matches!(k.id, nas::Scan::ID | nas::IncrementalScan::ID))
            .ok_or(STATE)?;
        if !self.published() {
            return Err(STATE);
        }
        let mut bytes = [0; 12];
        self.auxiliary(
            p,
            h,
            nas::Abort,
            Transaction {
                id: header.transaction,
            },
            &mut bytes,
        )
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(5)]
fn signed_radio_identity() {
    let radio = kani::any::<i8>();
    let other = kani::any::<i8>();
    let list = [radio];
    let registration = kani::any();
    let ps = kani::any();
    let state = Serving::from_status(serving::Status {
        registration,
        ps,
        cs: 0,
        network: 0,
        radios: qmi::packed::Sequence::new(&list),
    });
    assert!(state.uses(radio));
    assert_eq!(state.uses(other), other == radio);
    assert_eq!(
        state.packet_service(),
        registration == nas::REGISTERED && ps == nas::ATTACHED
    );
}
