//! WMS message storage and transport. Message bodies live in the
//! synthetic store until explicit deletion. Transmit history holds IDs only.
use crate::{Engine, Events, refuse};
use qmi::{
    Message, ServiceResult, code,
    packed::Sequence,
    radio::{Empty, Octets, Wide},
    wms::{self, extended as sms},
};
use std::collections::BTreeMap;

struct Record {
    storage: u8,
    format: u8,
    tag: u8,
    data: Vec<u8>,
}
#[derive(Default)]
struct Parameters {
    destination: Option<Vec<u8>>,
    protocol: Option<u8>,
    coding: Option<u8>,
    validity: Option<u8>,
}
/// Wireless messaging service with independent client and radio state.
#[derive(Default)]
pub struct Messages {
    records: BTreeMap<u32, Record>,
    routes: Vec<wms::Route>,
    report: Option<u8>,
    channels: Vec<wms::Range>,
    categories: Vec<sms::Category>,
    active: [bool; 2],
    center: Vec<u8>,
    kind: [u8; 3],
    preferences: sms::Domains,
    domain: u8,
    settings: BTreeMap<u8, Parameters>,
    primary: bool,
    memory: bool,
    waiting: Vec<sms::Count>,
    subscription: u8,
    /// Next message reference assigned to a successful transmission.
    pub reference: u16,
    /// Service result for deferred operations.
    pub result: u16,
    /// Optional network failure on a direct or deferred ACK.
    pub failure: Option<u8>,
    /// Acknowledgements sent to the modeled network.
    pub receipts: Vec<wms::Receipt>,
    /// Delivery report subscriptions.
    pub reports: wms::Reports,
    /// Transport report subscriptions.
    pub events: wms::Registration,
    /// Radio registration status.
    pub registration: Option<u8>,
    /// Transport bearer and status.
    pub layer: sms::Layer,
    /// Service readiness flags.
    pub ready: sms::Readiness,
}
const CAPACITY: u32 = 16;
impl Messages {
    fn free(&self, storage: u8) -> u32 {
        CAPACITY
            - self
                .records
                .values()
                .filter(|r| r.storage == storage)
                .count() as u32
    }
    fn valid(&self, l: wms::Location) -> bool {
        self.records
            .get(&l.index)
            .is_some_and(|r| r.storage == l.storage)
    }
    fn issue(&mut self) -> u16 {
        let id = self.reference;
        self.reference = self.reference.wrapping_add(1);
        id
    }
    fn outcome(&mut self, token: Option<u32>) -> sms::Outcome<'static> {
        sms::Outcome {
            result: self.result,
            id: (self.result == 0).then(|| self.issue()),
            cdma: None,
            class: None,
            gsm: None,
            failure: None,
            cause: None,
            alpha: None,
            token,
        }
    }
    fn broadcast(&self, mode: u8) -> sms::Broadcast<'_> {
        sms::Broadcast {
            mode,
            state: (mode == 1).then(|| wms::BroadcastState {
                enabled: self.active[1],
                channels: Wide(Sequence::new(&self.channels)),
            }),
            cdma: (mode == 0).then(|| sms::CdmaState {
                enabled: self.active[0],
                categories: Wide(Sequence::new(&self.categories)),
            }),
        }
    }
    fn center(&self) -> wms::Center<'_> {
        wms::Center {
            address: wms::Address {
                kind: self.kind,
                digits: Octets(&self.center),
            },
        }
    }
}
impl Engine for Messages {
    type Client = qcom_modem::Messages;
    fn respond(
        &mut self,
        msg: Message<'_>,
        dst: &mut [u8],
        events: &mut Events,
    ) -> ServiceResult<usize> {
        let list: Vec<_>;
        exchange!(msg, dst; supported wms::GetSupported;
            wms::Reset => |_| {
                self.events = wms::Registration::default();
                self.reports = wms::Reports::default();
                self.primary = false;
                Empty
            },
            wms::Configure => |v| {
                self.reports.enabled = v.enabled.or(self.reports.enabled);
                self.reports.control = v.control.or(self.reports.control);
                self.reports.waiting = v.waiting.or(self.reports.waiting);
                Empty
            },
            wms::Submit => |_| wms::Submitted { id: self.issue() },
            wms::Write => |v| {
                let storage = v.message.storage;
                if self.free(storage) == 0 {
                    return refuse(dst, msg.header, code::NO_MEMORY);
                }
                let index = (0..=self.records.len() as u32)
                    .find(|i| !self.records.contains_key(i))
                    .ok_or(qmi::ServiceError::Value(1))?;
                self.records.insert(
                    index,
                    Record {
                        storage,
                        format: v.message.pdu.format,
                        tag: 3,
                        data: v.message.pdu.data.0.to_vec(),
                    },
                );
                wms::Saved { index }
            },
            wms::ReadRaw => |v| {
                let Some(r) = self
                    .records
                    .get(&v.location.index)
                    .filter(|r| r.storage == v.location.storage)
                else {
                    return refuse(dst, msg.header, code::INVALID_ID);
                };
                wms::Content {
                    message: wms::Tagged {
                        tag: r.tag,
                        pdu: wms::Pdu {
                            format: r.format,
                            data: Octets(&r.data),
                        },
                    },
                }
            },
            wms::SetTag => |v| {
                let l = v.change.location;
                let Some(r) = self
                    .records
                    .get_mut(&l.index)
                    .filter(|r| r.storage == l.storage)
                else {
                    return refuse(dst, msg.header, code::INVALID_ID);
                };
                r.tag = v.change.tag;
                Empty
            },
            wms::Delete => |v| {
                self.records.retain(|index, r| {
                    v.storage != r.storage
                        || v.index.is_some_and(|i| i != *index)
                        || v.tag.is_some_and(|t| t != r.tag)
                });
                Empty
            },
            wms::GetProtocol => |_| wms::Protocol { protocol: 1 },
            wms::ListMessages => |v| {
                list = self
                    .records
                    .iter()
                    .filter_map(|(&index, r)| {
                        (v.storage == r.storage && v.tag.is_none_or(|t| t == r.tag))
                            .then_some(wms::Entry { index, tag: r.tag })
                    })
                    .collect();
                wms::List {
                    entries: wms::Entries(Sequence::new(&list)),
                }
            },
            wms::SetRoutes => |v| {
                self.routes = v.routes.0.iter().collect();
                self.report = v.reports;
                Empty
            },
            wms::GetRoutes => |_| wms::Routes {
                routes: Wide(Sequence::new(&self.routes)),
                reports: self.report,
            },
            wms::Acknowledge => |v| {
                self.receipts.push(v.receipt);
                wms::Acknowledged {
                    failure: self.failure,
                }
            },
            wms::Activate => |v| {
                let Some(active) = self.active.get_mut(usize::from(v.activation.mode)) else {
                    return refuse(dst, msg.header, code::INVALID_ID);
                };
                *active = v.activation.enabled;
                if self.events.channels == Some(true) {
                    events.post(sms::ChannelsChanged, self.broadcast(v.activation.mode))?;
                }
                Empty
            },
            wms::SetChannels => |v| {
                if let Some(ch) = v.channels {
                    self.channels = ch.0.iter().collect();
                }
                if let Some(cat) = v.categories {
                    self.categories = cat.0.iter().collect();
                }
                if self.events.channels == Some(true) {
                    events.post(sms::ChannelsChanged, self.broadcast(v.mode))?;
                }
                Empty
            },
            wms::GetChannels => |v| {
                let b = self.broadcast(v.mode);
                wms::Current {
                    state: b.state,
                    cdma: b.cdma,
                }
            },
            wms::SendStored => |v| {
                if !self.valid(v.source.location) {
                    return refuse(dst, msg.header, code::INVALID_ID);
                }
                wms::Result {
                    id: Some(self.issue()),
                    ..Default::default()
                }
            },
            wms::Register => |v| {
                self.events.layer = v.layer.or(self.events.layer);
                self.events.transport = v.transport.or(self.events.transport);
                self.events.calls = v.calls.or(self.events.calls);
                self.events.ready = v.ready.or(self.events.ready);
                self.events.channels = v.channels.or(self.events.channels);
                Empty
            },
            wms::GetRegistration => |_| wms::Registered {
                status: self.registration,
            },
            sms::GetCenter => |_| self.center(),
            sms::SetCenter => |v| {
                if let Some(kind) = v.kind {
                    let Ok(kind) = kind.try_into() else {
                        return refuse(dst, msg.header, code::MALFORMED_MSG);
                    };
                    self.kind = kind;
                }
                self.center = v.digits.to_vec();
                events.post(wms::CenterChanged, self.center())?;
                Empty
            },
            sms::GetCapacity => |v| sms::Capacity {
                max: CAPACITY,
                free: Some(self.free(v.storage)),
            },
            sms::SetMemory => |v| {
                self.memory = v.available;
                Empty
            },
            sms::GetDomain => |_| sms::Preference {
                domain: self.domain,
            },
            sms::SetDomain => |v| {
                self.domain = v.domain;
                Empty
            },
            sms::GetWaiting => |_| sms::Waiting {
                counts: Sequence::new(&self.waiting),
            },
            sms::SetPrimary => |v| {
                self.primary = v.primary;
                Empty
            },
            sms::GetLayer => |_| self.layer,
            sms::Bind => |v| {
                self.subscription = v.subscription;
                self.primary = false;
                Empty
            },
            sms::GetEvents => |_| self.events,
            sms::GetParameters => |v| {
                let s = self.settings.entry(v.mode).or_default();
                sms::Parameters {
                    destination: s.destination.as_deref().map(Octets),
                    protocol: s.protocol,
                    coding: s.coding,
                    validity: s.validity,
                }
            },
            sms::SetParameters => |v| {
                let s = self.settings.entry(v.mode).or_default();
                if let Some(d) = v.destination {
                    s.destination = Some(d.0.to_vec());
                }
                s.protocol = v.protocol.or(s.protocol);
                s.coding = v.coding.or(s.coding);
                s.validity = v.validity.or(s.validity);
                Empty
            },
            sms::GetDomains => |_| self.preferences,
            sms::SetDomains => |v| {
                self.preferences.lte = v.lte.or(self.preferences.lte);
                self.preferences.legacy = v.legacy.or(self.preferences.legacy);
                sms::DomainResult {
                    lte: v.lte.map(|_| 0),
                    legacy: v.legacy.map(|_| 0),
                }
            },
            sms::GetMemory => |_| sms::Memory {
                available: Some(self.memory),
            },
            sms::GetPrimary => |_| sms::Primary {
                primary: Some(self.primary),
            },
            sms::GetBinding => |_| sms::Binding {
                subscription: Some(self.subscription),
            },
            sms::Submit => |v| {
                events.post(sms::Submitted, self.outcome(v.token))?;
                Empty
            },
            sms::Acknowledge => |v| {
                self.receipts.push(v.receipt);
                events.post(
                    sms::Acknowledged,
                    sms::ReceiptStatus {
                        result: self.result,
                        failure: self.failure,
                        token: v.token,
                    },
                )?;
                Empty
            },
            sms::SendStored => |v| {
                if !self.valid(v.source.location) {
                    return refuse(dst, msg.header, code::INVALID_ID);
                }
                events.post(sms::StoredSent, self.outcome(v.token))?;
                Empty
            },
            sms::GetReady => |_| self.ready,
            sms::SetWaiting => |v| {
                self.waiting = v.counts.iter().collect();
                if self.reports.waiting == Some(true) {
                    events.post(sms::WaitingChanged, v)?;
                }
                Empty
            },
        )
    }
}
