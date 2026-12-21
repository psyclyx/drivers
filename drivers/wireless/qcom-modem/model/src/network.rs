//! Synthetic subscription, registration and network discovery.
use crate::{Engine, Events, refuse};
use qmi::{
    Header, Message, ServiceResult,
    nas::{self, cell, operator, selection as sel, serving, signal, subscription as sub, system},
    packed::Sequence,
    radio::{Empty, Octets, Wide},
};
/// Serving and scan state.
#[derive(Default)]
pub struct Network {
    /// Whether registration has succeeded.
    pub registered: bool,
    /// Whether packet service is attached.
    pub attached: bool,
    /// Return no scan result until an abort arrives.
    pub hold_scan: bool,
    /// Last network report selection.
    pub reports: nas::Indications,
    /// Bound subscription.
    pub subscription: u8,
    /// Last standby selection.
    pub standby: sub::Standby,
    /// Signal report.
    pub signal: signal::Info,
    /// Signal chains, exposed when requested.
    pub chains: signal::Chains,
    /// Reported RF bands.
    pub bands: Vec<signal::Band>,
    /// Optional cell identifier.
    pub cell: Option<u32>,
    /// Optional primary carrier details.
    pub primary: Option<cell::Primary>,
    /// DRX cycle in the service encoding.
    pub drx: Option<u32>,
    /// Network time sources.
    pub clocks: serving::Times,
    /// SIB16 UTC timing.
    pub timing: sub::Sib16,
    /// Reported legacy radio preference.
    pub technology: Option<sel::Legacy>,
    /// Last IMS registration supplied by the client.
    pub ims: Option<sub::Access>,
    /// Network-name reporting policy.
    pub all_names: bool,
    /// Last accepted signal and threshold messages, indexed by method.
    pub thresholds: std::collections::BTreeMap<u16, Vec<u8>>,
    /// Current radio selection, with acquisition order stored separately.
    pub selection: sel::Current<'static>,
    /// Current acquisition order.
    pub priority: Option<Vec<i8>>,
    /// Writable preferred PLMN list.
    pub preferred: Option<Vec<sel::Entry>>,
    /// Optional network code widths for preferred PLMNs.
    pub digits: Option<Vec<nas::Digits>>,
    /// A direct network scan awaiting its final status.
    pub scanning: Option<Header>,
}
const PLMN: nas::Plmn = nas::Plmn { mcc: 1, mnc: 2 };
impl Network {
    fn current(&self) -> sel::Current<'_> {
        sel::Current {
            priority: self.priority.as_deref().map(Sequence::new),
            ..self.selection
        }
    }
    fn select(&mut self, update: &sel::Set<'_>) {
        let s = &mut self.selection;
        s.emergency = update.emergency.or(s.emergency);
        s.modes = update.modes.or(s.modes);
        s.bands = update.bands.or(s.bands);
        s.prl = update.prl.or(s.prl);
        s.roaming = update.roaming.or(s.roaming);
        s.lte = update.lte.or(s.lte);
        s.domain = update.domain.or(s.domain);
        s.order = update.order.or(s.order);
        s.td = update.td.or(s.td);
        s.restriction = update.restriction.or(s.restriction);
        s.usage = update.usage.or(s.usage);
        s.voice = update.voice.or(s.voice);
        s.extended = update.extended.or(s.extended);
        s.standalone = update.standalone.or(s.standalone);
        s.anchored = update.anchored.or(s.anchored);
        if let Some(c) = update.selection {
            s.mode = Some(c.mode);
            s.manual = (c.mode == 1).then_some(nas::Digits {
                plmn: c.plmn,
                three: update.three.unwrap_or(c.plmn.mnc >= 100),
            });
        }
        if let Some(priority) = update.priority {
            self.priority = Some(priority.iter().collect());
        }
    }
    fn thresholds(&mut self, msg: Message<'_>) -> Empty {
        self.thresholds.insert(msg.header.id, msg.payload.to_vec());
        Empty
    }
    fn strength(&self) -> signal::Strengths<'static> {
        let lte = self.signal.lte;
        let value = lte.map_or(-97, |v| v.rssi);
        signal::Strengths {
            strength: signal::Level {
                value,
                radio: nas::LTE,
            },
            levels: None,
            rssi: None,
            ecio: None,
            io: None,
            sinr: None,
            errors: None,
            rsrq: lte.map(|v| signal::Level {
                value: v.rsrq,
                radio: nas::LTE,
            }),
            snr: lte.map(|v| v.snr),
            rsrp: lte.map(|v| v.rsrp),
        }
    }
    fn status(&self) -> serving::Status<'static> {
        serving::Status {
            registration: u8::from(self.registered),
            cs: 0,
            ps: u8::from(self.attached),
            network: 2,
            radios: Sequence::new(if self.registered {
                &[nas::LTE, nas::NR]
            } else {
                &[]
            }),
        }
    }
    fn network(&self) -> Option<nas::Network<'static>> {
        self.registered.then_some(nas::Network {
            plmn: PLMN,
            name: Octets(b"sample"),
        })
    }
    /// Synthetic serving system indication.
    pub fn update(&self) -> serving::Update<'static> {
        serving::Update {
            status: self.status(),
            roaming: None,
            capabilities: None,
            network: self.network(),
            cdma: None,
            base: None,
            indicators: None,
            default_roaming: None,
            cdma_zone: None,
            revision: None,
            names: None,
            offset: None,
            daylight: None,
            time: None,
            lac: None,
            cell: None,
            concurrent: None,
            prl: None,
            dtm: None,
            service: None,
            cdma_info: None,
            personality: None,
            tac: None,
            barring: None,
            unchanged: None,
            scrambling: None,
            digits: None,
            source: None,
        }
    }
}
impl Engine for Network {
    type Client = qcom_modem::Network;
    fn respond(
        &mut self,
        msg: Message<'_>,
        dst: &mut [u8],
        e: &mut Events,
    ) -> ServiceResult<usize> {
        let listed = [sel::Listed {
            plmn: PLMN,
            status: 1,
            name: Octets(b"sample"),
        }];
        exchange!(msg, dst; supported nas::GetSupported;
            nas::Reset => |_| {
                self.reports = nas::Indications::default();
                Empty
            },
            nas::Abort => |v| {
                if let Some(key) = self.scanning.filter(|k| k.transaction == v.id) {
                    self.scanning = None;
                    e.reject(key, 4)?;
                } else {
                    return refuse(dst, msg.header, 22);
                }
                Empty
            },
            nas::Configure => |_| self.thresholds(msg),
            nas::Register => |v| {
                self.reports = v;
                Empty
            },
            nas::GetServing => |_| serving::Current {
                status: self.status(),
                roaming: None,
                capabilities: None,
                network: self.network(),
                cdma: None,
                base: None,
                indicators: None,
                default_roaming: None,
                cdma_zone: None,
                revision: None,
                offset: None,
                daylight: None,
                lac: None,
                cell: None,
                concurrent: None,
                prl: None,
                dtm: None,
                service: None,
                cdma_info: None,
                personality: None,
                tac: None,
                barring: None,
                scrambling: None,
                digits: None,
                source: None,
            },
            nas::GetSystem => |_| system::Info {
                lte: Some(system::Status {
                    status: u8::from(self.registered),
                    actual: 1,
                    preferred: 1,
                }),
                ..Default::default()
            },
            nas::GetSignal => |_| self.signal,
            nas::SetSignal => |_| self.thresholds(msg),
            nas::SetSignalV2 => |_| self.thresholds(msg),
            nas::Search => |_| Empty,
            nas::SetPreferred => |v| {
                if v.clear == Some(true) {
                    self.preferred = None;
                    self.digits = None;
                }
                if let Some(list) = v.preferred {
                    self.preferred = Some(list.0.iter().collect());
                    self.digits = v.digits.map(|w| w.iter().collect());
                }
                Empty
            },
            nas::SetSelection => |v| {
                self.select(&v);
                if self.reports.selection == Some(true) {
                    e.post(sub::SelectionChanged, self.current())?;
                }
                Empty
            },
            nas::GetSelection => |_| self.current(),
            nas::GetPreferred => |_| sel::Preferred {
                preferred: self.preferred.as_deref().map(|v| Wide(Sequence::new(v))),
                digits: self.digits.as_deref().map(Sequence::new),
                ..Default::default()
            },
            nas::GetHome => |_| operator::Home {
                network: nas::Network {
                    plmn: PLMN,
                    name: Octets(b"sample"),
                },
                cdma: None,
                extended: None,
                width: Some(operator::Width {
                    gpp: true,
                    three: false,
                }),
                source: None,
            },
            nas::GetStrength => |_| self.strength(),
            nas::GetBands => |_| signal::Bands {
                bands: Sequence::new(&self.bands),
                extended: None,
                bandwidth: None,
            },
            nas::GetChains => |_| self.chains,
            nas::GetTime => |_| self.clocks,
            nas::GetDrx => |_| signal::Drx { info: self.drx },
            nas::SetTechnology => |v| {
                self.technology = Some(v.current);
                Empty
            },
            nas::GetTechnology => |_| sel::Technologies {
                active: self.technology.unwrap_or(sel::Legacy {
                    technologies: 0,
                    duration: 0,
                }),
                persistent: None,
            },
            nas::GetOperator => |_| operator::Names {
                operator: Some(b"sample"),
                ..Default::default()
            },
            nas::GetName => |v| {
                let text = operator::Text {
                    encoding: 0,
                    country: 0,
                    spare: 0,
                    name: Octets(b"sample"),
                };
                operator::Response {
                    enhanced: (v.plmn == PLMN).then_some(operator::Enhanced {
                        encoding: 0,
                        provider: text.name,
                        short: text,
                        long: text,
                    }),
                    ..Default::default()
                }
            },
            nas::GetCells => |_| cell::Location {
                cell: self.cell,
                ..Default::default()
            },
            nas::GetCdmaPosition => |_| cell::Position::default(),
            nas::GetAggregation => |_| cell::Aggregation {
                primary: self.primary,
                ..Default::default()
            },
            nas::GetEndc => |_| cell::Dual {
                enabled: Some(self.registered),
                release: Some(false),
            },
            nas::Scan => |_| {
                if self.hold_scan {
                    self.scanning = Some(msg.header);
                    return Ok(0);
                }
                sel::Networks {
                    listed: Some(Wide(Sequence::new(&listed))),
                    result: Some(0),
                    ..Default::default()
                }
            },
            nas::IncrementalScan => |_| {
                let entries = [sel::Found {
                    plmn: PLMN,
                    status: 1,
                    radio: nas::LTE,
                    three: false,
                    name: Octets(b"sample"),
                }];
                e.post(
                    nas::ScanResult,
                    sel::Results {
                        status: sel::PARTIAL,
                        entries: Some(Wide(Sequence::new(&entries))),
                    },
                )?;
                e.post(
                    nas::ScanResult,
                    sel::Results {
                        status: sel::COMPLETE,
                        entries: None,
                    },
                )?;
                Empty
            },
            nas::RegisterNetwork => |_| {
                self.registered = true;
                if self.reports.serving == Some(true) {
                    e.post(nas::ServingChanged, self.update())?;
                }
                Empty
            },
            nas::Attach => |v| {
                self.attached = v.action == Some(1);
                if self.reports.serving == Some(true) {
                    e.post(nas::ServingChanged, self.update())?;
                }
                Empty
            },
            sub::Bind => |v| {
                self.subscription = v.subscription;
                Empty
            },
            sub::GetInfo => |_| sub::Info {
                active: Some(true),
                priority: Some(self.subscription == 0),
                ..Default::default()
            },
            sub::SetStandby => |v| {
                self.standby = sub::Standby {
                    mode: v.mode,
                    priority: v.priority,
                    data: v.data,
                    voice: v.voice,
                    active: Some(self.subscription),
                };
                Empty
            },
            sub::GetStandby => |_| self.standby,
            sub::GetErrors => |_| sub::Errors::default(),
            sub::UpdateIms => |v| {
                let mut services = 0u64;
                for entry in v.states.iter() {
                    if entry.registered && entry.kind < 64 {
                        services |= 1u64 << entry.kind;
                    }
                }
                self.ims = Some(sub::Access {
                    radio: v.radio,
                    services,
                });
                Empty
            },
            sub::GetMode => |_| sub::Mode {
                restricted: Some(false),
            },
            sub::GetRuntime => |_| sub::Runtime {
                current: Some(self.subscription),
                preference: None,
            },
            sub::GetModes => |_| sub::Modes {
                primary: self.selection.modes,
                secondary: None,
                tertiary: None,
            },
            sub::GetBroadcast => |_| sub::Current {
                enabled: Some(false),
                trace: None,
            },
            sub::SetReporting => |v| {
                self.all_names = v.all;
                Empty
            },
            sub::GetIms => |_| sub::Ims {
                preference: self.ims.or(Some(sub::Access {
                    radio: 8,
                    services: 3,
                })),
            },
            sub::GetSib16 => |_| self.timing,
        )
    }
}
