//! Firmware behavior independently of the host controller state.
use ipc_model::radio::Service;
use qmi::{
    Builder, Header, Message, ServiceError, ServiceResult, Status,
    loc::{self, Done, assist, batch, fence, fix, gnss, inertial},
    packed::Sequence,
    radio::{Method, Notice, Octets, Supported},
};
use std::collections::{BTreeMap, VecDeque};

#[derive(Default)]
struct Endpoint {
    v4: Option<assist::Ipv4>,
    v6: Option<assist::Ipv6>,
    url: Option<Vec<u8>>,
}
fn value(value: u32) -> loc::Value {
    loc::Value {
        status: 0,
        value: Some(value),
    }
}
fn enabled(state: bool) -> loc::Enabled {
    loc::Enabled {
        status: 0,
        enabled: Some(state),
    }
}
fn ok() -> loc::Status {
    loc::Status { status: 0 }
}

/// One simulated QMI location engine. The host sees only encoded packets.
pub struct Engine {
    /// Pending deferred completion.
    pub done: Option<Vec<u8>>,
    /// Reject one deferred command in the service layer.
    pub failure: Option<u32>,
    /// Event mask.
    pub subscribed: u64,
    /// Active session ID and periodic flag.
    pub session: Option<(u8, bool)>,
    /// Current fix settings.
    pub criteria: fix::CriteriaReport<'static>,
    /// Current operation mode.
    pub mode: u32,
    /// Engine lock.
    pub lock: u32,
    /// NMEA selection.
    pub nmea: u32,
    /// Satellite augmentation.
    pub sbas: bool,
    /// Low power mode.
    pub low_power: bool,
    /// External power state.
    pub external: u32,
    /// Time assistance.
    pub utc: Option<assist::Utc>,
    /// Time zone.
    pub zone: Option<assist::Zone>,
    /// Supplied reference position.
    pub position: Option<(u64, u64)>,
    /// Orbit transfer limits.
    pub limits: assist::Limits,
    /// Orbit validity.
    pub validity: Option<assist::Window>,
    /// Supplied synthetic transfer.
    pub uploaded: Vec<u8>,
    /// Accepted part numbers.
    pub parts: Vec<u16>,
    /// XTRA version policy.
    pub version: u32,
    /// Time session control.
    pub xtra_time: bool,
    /// Last host response code.
    pub verification: Option<u32>,
    /// Connection outcome.
    pub connection: Option<(u32, u32, u32)>,
    /// Protocol settings.
    pub protocol: assist::ProtocolInfo,
    /// Sensor selection.
    pub sensors: inertial::Settings,
    /// Position engine settings.
    pub engine: assist::EngineInfo,
    /// Current stationary decision.
    pub stationary: Option<bool>,
    /// Last synchronization counter.
    pub reference: Option<u32>,
    /// Current motion state.
    pub motion: Option<u32>,
    /// Pedometer count.
    pub steps: u32,
    /// Available batch capacity.
    pub available: u32,
    /// Allocated batch capacity.
    pub capacity: u32,
    /// Batch collection active.
    pub batching: bool,
    /// Sampled positions.
    pub records: VecDeque<batch::Record>,
    /// Distance tracking request.
    pub distance: Option<u8>,
    /// Enabled satellite systems.
    pub constellations: gnss::Constellations,
    /// Active circular regions.
    pub fences: BTreeMap<u32, (fence::Circle, u32)>,
    next_fence: u32,
    servers: BTreeMap<u32, Endpoint>,
}
impl Default for Engine {
    fn default() -> Self {
        Self {
            done: None,
            failure: None,
            subscribed: 0,
            session: None,
            criteria: fix::CriteriaReport::default(),
            mode: 1,
            lock: 1,
            nmea: 0,
            sbas: false,
            low_power: false,
            external: 1,
            utc: None,
            zone: None,
            position: None,
            limits: assist::Limits {
                file: 1024 * 1024,
                part: 1024,
            },
            validity: None,
            uploaded: Vec::new(),
            parts: Vec::new(),
            version: 0,
            xtra_time: false,
            verification: None,
            connection: None,
            protocol: assist::ProtocolInfo {
                status: 0,
                supl_security: None,
                vx: None,
                supl: None,
                lpp: None,
                glonass: None,
                hash: None,
                tls: None,
                emergency: None,
                wifi_timeout: None,
            },
            sensors: inertial::Settings {
                status: 0,
                usage: None,
                provider: None,
            },
            engine: assist::EngineInfo {
                status: 0,
                injection: None,
                filter: None,
                store: None,
                fast: None,
            },
            stationary: None,
            reference: None,
            motion: None,
            steps: 0,
            available: 128,
            capacity: 0,
            batching: false,
            records: VecDeque::new(),
            distance: None,
            constellations: gnss::Constellations::default(),
            fences: BTreeMap::new(),
            next_fence: 9,
            servers: BTreeMap::new(),
        }
    }
}
impl Engine {
    fn clear_assistance(&mut self) {
        self.uploaded.clear();
        self.parts.clear();
        self.utc = None;
        self.position = None;
    }
    fn fragment(&mut self, v: assist::Fragment<'_>) -> ServiceResult<assist::Receipt> {
        if v.part == 1 {
            self.parts.clear();
            self.uploaded.clear();
        }
        if usize::from(v.part) != self.parts.len() + 1 || v.part > v.parts || v.bytes.0.is_empty() {
            return Err(ServiceError::Value(3));
        }
        self.parts.push(v.part);
        self.uploaded.extend_from_slice(v.bytes.0);
        if (v.part == v.parts) != (self.uploaded.len() == v.size as usize) {
            return Err(ServiceError::Value(1));
        }
        Ok(assist::Receipt {
            status: 0,
            part: Some(v.part),
        })
    }
    fn deferred(&mut self, m: Message<'_>) -> ServiceResult<()> {
        let mut out = vec![0; 4096];
        let drained;
        let len = if let Some(code) = self.failure.take() {
            let mut b = Builder::new(&mut out, Header::indication(m.header.id))?;
            b.u32(1, code)?;
            b.finish()?
        } else {
            match m.header.id {
                loc::Revision::ID => {
                    let _ = loc::Revision.request(m)?;
                    let fields = loc::Version {
                        status: 0,
                        revision: 0x2034,
                        measurement: Some(b"test"),
                        host: None,
                        software: None,
                    };
                    Done(loc::Revision).write(&mut out, 0, fields)?
                }
                loc::GetCriteria::ID => {
                    let _ = loc::GetCriteria.request(m)?;
                    let fields = self.criteria;
                    Done(loc::GetCriteria).write(&mut out, 0, fields)?
                }
                loc::Respond::ID => {
                    let v = loc::Respond.request(m)?;
                    let fields = {
                        self.verification = Some(v.response);
                        ok()
                    };
                    Done(loc::Respond).write(&mut out, 0, fields)?
                }
                loc::Orbits::ID => {
                    let v = loc::Orbits.request(m)?;
                    let fields = self.fragment(v)?;
                    Done(loc::Orbits).write(&mut out, 0, fields)?
                }
                loc::Source::ID => {
                    let _ = loc::Source.request(m)?;
                    let fields = assist::OrbitSource {
                        status: 0,
                        limits: Some(self.limits),
                        servers: None,
                    };
                    Done(loc::Source).write(&mut out, 0, fields)?
                }
                loc::Validity::ID => {
                    let _ = loc::Validity.request(m)?;
                    let fields = assist::Validity {
                        status: 0,
                        window: self.validity,
                    };
                    Done(loc::Validity).write(&mut out, 0, fields)?
                }
                loc::InjectUtc::ID => {
                    let v = loc::InjectUtc.request(m)?;
                    let fields = {
                        self.utc = Some(v);
                        ok()
                    };
                    Done(loc::InjectUtc).write(&mut out, 0, fields)?
                }
                loc::InjectPosition::ID => {
                    let v = loc::InjectPosition.request(m)?;
                    let fields = {
                        self.position = v.latitude.zip(v.longitude);
                        ok()
                    };
                    Done(loc::InjectPosition).write(&mut out, 0, fields)?
                }
                loc::SetLock::ID => {
                    let v = loc::SetLock.request(m)?;
                    let fields = {
                        self.lock = v.value;
                        ok()
                    };
                    Done(loc::SetLock).write(&mut out, 0, fields)?
                }
                loc::GetLock::ID => {
                    let _ = loc::GetLock.request(m)?;
                    let fields = value(self.lock);
                    Done(loc::GetLock).write(&mut out, 0, fields)?
                }
                loc::SetSbas::ID => {
                    let v = loc::SetSbas.request(m)?;
                    let fields = {
                        self.sbas = v.enabled;
                        ok()
                    };
                    Done(loc::SetSbas).write(&mut out, 0, fields)?
                }
                loc::GetSbas::ID => {
                    let _ = loc::GetSbas.request(m)?;
                    let fields = enabled(self.sbas);
                    Done(loc::GetSbas).write(&mut out, 0, fields)?
                }
                loc::SetNmea::ID => {
                    let v = loc::SetNmea.request(m)?;
                    let fields = {
                        self.nmea = v.value;
                        ok()
                    };
                    Done(loc::SetNmea).write(&mut out, 0, fields)?
                }
                loc::GetNmea::ID => {
                    let _ = loc::GetNmea.request(m)?;
                    let fields = value(self.nmea);
                    Done(loc::GetNmea).write(&mut out, 0, fields)?
                }
                loc::SetLowPower::ID => {
                    let v = loc::SetLowPower.request(m)?;
                    let fields = {
                        self.low_power = v.enabled;
                        ok()
                    };
                    Done(loc::SetLowPower).write(&mut out, 0, fields)?
                }
                loc::GetLowPower::ID => {
                    let _ = loc::GetLowPower.request(m)?;
                    let fields = enabled(self.low_power);
                    Done(loc::GetLowPower).write(&mut out, 0, fields)?
                }
                loc::SetServer::ID => {
                    let v = loc::SetServer.request(m)?;
                    let fields = {
                        self.servers.insert(
                            v.kind,
                            Endpoint {
                                v4: v.v4,
                                v6: v.v6,
                                url: v.url.map(<[u8]>::to_vec),
                            },
                        );
                        ok()
                    };
                    Done(loc::SetServer).write(&mut out, 0, fields)?
                }
                loc::GetServer::ID => {
                    let v = loc::GetServer.request(m)?;
                    let fields = {
                        let ep = self.servers.get(&v.kind);
                        assist::ServerInfo {
                            status: 0,
                            kind: v.kind,
                            v4: ep.and_then(|e| e.v4),
                            v6: ep.and_then(|e| e.v6),
                            url: ep.and_then(|e| e.url.as_deref()),
                        }
                    };
                    Done(loc::GetServer).write(&mut out, 0, fields)?
                }
                loc::Delete::ID => {
                    let v = loc::Delete.request(m)?;
                    let fields = {
                        if v.all {
                            self.clear_assistance();
                        }
                        ok()
                    };
                    Done(loc::Delete).write(&mut out, 0, fields)?
                }
                loc::SetXtraTime::ID => {
                    let v = loc::SetXtraTime.request(m)?;
                    let fields = {
                        self.xtra_time = v.enabled;
                        ok()
                    };
                    Done(loc::SetXtraTime).write(&mut out, 0, fields)?
                }
                loc::GetXtraTime::ID => {
                    let _ = loc::GetXtraTime.request(m)?;
                    let fields = enabled(self.xtra_time);
                    Done(loc::GetXtraTime).write(&mut out, 0, fields)?
                }
                loc::GetEvents::ID => {
                    let _ = loc::GetEvents.request(m)?;
                    let fields = loc::Events {
                        status: 0,
                        mask: Some(self.subscribed),
                    };
                    Done(loc::GetEvents).write(&mut out, 0, fields)?
                }
                loc::SetMode::ID => {
                    let v = loc::SetMode.request(m)?;
                    let fields = {
                        self.mode = v.mode;
                        ok()
                    };
                    Done(loc::SetMode).write(&mut out, 0, fields)?
                }
                loc::GetMode::ID => {
                    let _ = loc::GetMode.request(m)?;
                    let fields = value(self.mode);
                    Done(loc::GetMode).write(&mut out, 0, fields)?
                }
                loc::SetStationary::ID => {
                    let v = loc::SetStationary.request(m)?;
                    let fields = {
                        self.stationary = Some(v.stationary);
                        ok()
                    };
                    Done(loc::SetStationary).write(&mut out, 0, fields)?
                }
                loc::InjectSensors::ID => {
                    let v = loc::InjectSensors.request(m)?;
                    let fields = inertial::Accepted {
                        status: 0,
                        token: v.token,
                        acceleration: v.acceleration.map(|s| s.samples.len() as u8),
                        rotation: v.rotation.map(|s| s.samples.len() as u8),
                        acceleration_temp: v.acceleration_temp.map(|s| s.samples.len() as u8),
                        rotation_temp: v.rotation_temp.map(|s| s.samples.len() as u8),
                        field: v.field.map(|s| s.samples.len() as u8),
                    };
                    Done(loc::InjectSensors).write(&mut out, 0, fields)?
                }
                loc::Sync::ID => {
                    let v = loc::Sync.request(m)?;
                    let fields = {
                        self.reference = Some(v.counter);
                        ok()
                    };
                    Done(loc::Sync).write(&mut out, 0, fields)?
                }
                loc::SetExternalPower::ID => {
                    let v = loc::SetExternalPower.request(m)?;
                    let fields = {
                        self.external = v.value;
                        ok()
                    };
                    Done(loc::SetExternalPower).write(&mut out, 0, fields)?
                }
                loc::GetExternalPower::ID => {
                    let _ = loc::GetExternalPower.request(m)?;
                    let fields = value(self.external);
                    Done(loc::GetExternalPower).write(&mut out, 0, fields)?
                }
                loc::Connection::ID => {
                    let v = loc::Connection.request(m)?;
                    let fields = {
                        self.connection = Some((v.handle, v.action, v.outcome));
                        ok()
                    };
                    Done(loc::Connection).write(&mut out, 0, fields)?
                }
                loc::SetProtocol::ID => {
                    let v = loc::SetProtocol.request(m)?;
                    let fields = {
                        self.protocol = assist::ProtocolInfo {
                            status: 0,
                            supl_security: v.supl_security,
                            vx: v.vx,
                            supl: v.supl,
                            lpp: v.lpp,
                            glonass: v.glonass,
                            hash: v.hash,
                            tls: v.tls,
                            emergency: v.emergency,
                            wifi_timeout: v.wifi_timeout,
                        };
                        assist::ProtocolResult {
                            status: 0,
                            failed: None,
                        }
                    };
                    Done(loc::SetProtocol).write(&mut out, 0, fields)?
                }
                loc::GetProtocol::ID => {
                    let _ = loc::GetProtocol.request(m)?;
                    let fields = self.protocol;
                    Done(loc::GetProtocol).write(&mut out, 0, fields)?
                }
                loc::SetSensors::ID => {
                    let v = loc::SetSensors.request(m)?;
                    let fields = {
                        self.sensors = inertial::Settings {
                            status: 0,
                            usage: v.usage,
                            provider: v.provider,
                        };
                        ok()
                    };
                    Done(loc::SetSensors).write(&mut out, 0, fields)?
                }
                loc::GetSensors::ID => {
                    let _ = loc::GetSensors.request(m)?;
                    let fields = self.sensors;
                    Done(loc::GetSensors).write(&mut out, 0, fields)?
                }
                loc::SetEngine::ID => {
                    let v = loc::SetEngine.request(m)?;
                    let fields = {
                        self.engine = assist::EngineInfo {
                            status: 0,
                            injection: v.injection,
                            filter: v.filter,
                            store: v.store,
                            fast: v.fast,
                        };
                        assist::EngineResult {
                            status: 0,
                            failed: None,
                        }
                    };
                    Done(loc::SetEngine).write(&mut out, 0, fields)?
                }
                loc::GetEngine::ID => {
                    let _ = loc::GetEngine.request(m)?;
                    let fields = self.engine;
                    Done(loc::GetEngine).write(&mut out, 0, fields)?
                }
                loc::AddFence::ID => {
                    let v = loc::AddFence.request(m)?;
                    let fields = {
                        let id = self.next_fence;
                        self.next_fence = self.next_fence.wrapping_add(1);
                        self.fences.insert(id, (v.area, 1));
                        fence::Added {
                            status: 0,
                            token: Some(v.token),
                            id: Some(id),
                        }
                    };
                    Done(loc::AddFence).write(&mut out, 0, fields)?
                }
                loc::DeleteFence::ID => {
                    let v = loc::DeleteFence.request(m)?;
                    let fields = fence::Deleted {
                        status: if self.fences.remove(&v.id).is_some() {
                            0
                        } else {
                            3
                        },
                        token: Some(v.token),
                        id: Some(v.id),
                    };
                    Done(loc::DeleteFence).write(&mut out, 0, fields)?
                }
                loc::QueryFence::ID => {
                    let v = loc::QueryFence.request(m)?;
                    let fields = {
                        let region = self.fences.get(&v.id);
                        fence::Info {
                            status: if region.is_some() { 0 } else { 3 },
                            token: Some(v.token),
                            id: Some(v.id),
                            area: region.map(|r| r.0),
                            state: region.map(|r| r.1),
                            ..Default::default()
                        }
                    };
                    Done(loc::QueryFence).write(&mut out, 0, fields)?
                }
                loc::EditFence::ID => {
                    let v = loc::EditFence.request(m)?;
                    let fields = {
                        let status = if let Some(r) = self.fences.get_mut(&v.id) {
                            if let Some(s) = v.state {
                                r.1 = s;
                            }
                            0
                        } else {
                            3
                        };
                        fence::Updated {
                            status,
                            token: Some(v.token),
                            id: Some(v.id),
                            failed: None,
                        }
                    };
                    Done(loc::EditFence).write(&mut out, 0, fields)?
                }
                loc::Best::ID => {
                    let v = loc::Best.request(m)?;
                    let fields = fix::Best {
                        status: 0,
                        token: Some(v.value),
                        latitude: self.position.map(|p| p.0),
                        longitude: self.position.map(|p| p.1),
                        utc: self.utc.map(|u| u.millis),
                        ..Default::default()
                    };
                    Done(loc::Best).write(&mut out, 0, fields)?
                }
                loc::Motion::ID => {
                    let v = loc::Motion.request(m)?;
                    let fields = {
                        self.motion = Some(v.motion.state);
                        ok()
                    };
                    Done(loc::Motion).write(&mut out, 0, fields)?
                }
                loc::Steps::ID => {
                    let v = loc::Steps.request(m)?;
                    let fields = {
                        self.steps = v.count;
                        ok()
                    };
                    Done(loc::Steps).write(&mut out, 0, fields)?
                }
                loc::Reserve::ID => {
                    let v = loc::Reserve.request(m)?;
                    let fields = {
                        self.capacity = v.count.min(self.available);
                        batch::Reserved {
                            status: 0,
                            token: v.token,
                            count: self.capacity,
                        }
                    };
                    Done(loc::Reserve).write(&mut out, 0, fields)?
                }
                loc::StartBatch::ID => {
                    let v = loc::StartBatch.request(m)?;
                    let fields = {
                        self.batching = true;
                        batch::Started {
                            status: 0,
                            request: v.request,
                        }
                    };
                    Done(loc::StartBatch).write(&mut out, 0, fields)?
                }
                loc::ReadBatch::ID => {
                    let v = loc::ReadBatch.request(m)?;
                    let fields = {
                        let count = self.records.len().min(v.count as usize);
                        drained = self.records.drain(..count).collect::<Vec<_>>();
                        batch::Records {
                            status: 0,
                            token: v.token,
                            count: Some(count as u32),
                            records: Some(Sequence::new(&drained)),
                        }
                    };
                    Done(loc::ReadBatch).write(&mut out, 0, fields)?
                }
                loc::StopBatch::ID => {
                    let v = loc::StopBatch.request(m)?;
                    let fields = {
                        self.batching = false;
                        batch::Stopped {
                            status: 0,
                            token: v.token,
                            request: v.request,
                        }
                    };
                    Done(loc::StopBatch).write(&mut out, 0, fields)?
                }
                loc::Release::ID => {
                    let v = loc::Release.request(m)?;
                    let fields = {
                        self.capacity = 0;
                        self.records.clear();
                        batch::Released {
                            status: 0,
                            token: v.value,
                        }
                    };
                    Done(loc::Release).write(&mut out, 0, fields)?
                }
                loc::XtraVersion::ID => {
                    let v = loc::XtraVersion.request(m)?;
                    let fields = {
                        self.version = v.value;
                        ok()
                    };
                    Done(loc::XtraVersion).write(&mut out, 0, fields)?
                }
                loc::Constellations::ID => {
                    let v = loc::Constellations.request(m)?;
                    let fields = {
                        self.constellations = v;
                        ok()
                    };
                    Done(loc::Constellations).write(&mut out, 0, fields)?
                }
                loc::StartDistance::ID => {
                    let v = loc::StartDistance.request(m)?;
                    let fields = {
                        self.distance = Some(v.request);
                        batch::Progress {
                            status: 0,
                            request: self.distance,
                        }
                    };
                    Done(loc::StartDistance).write(&mut out, 0, fields)?
                }
                loc::StopDistance::ID => {
                    let v = loc::StopDistance.request(m)?;
                    let fields = {
                        self.distance = None;
                        batch::Progress {
                            status: 0,
                            request: Some(v.request),
                        }
                    };
                    Done(loc::StopDistance).write(&mut out, 0, fields)?
                }
                loc::InjectLocalTime::ID => {
                    let v = loc::InjectLocalTime.request(m)?;
                    let fields = {
                        self.zone = Some(v.zone);
                        ok()
                    };
                    Done(loc::InjectLocalTime).write(&mut out, 0, fields)?
                }
                loc::DeleteGnss::ID => {
                    let v = loc::DeleteGnss.request(m)?;
                    let fields = {
                        if v.all {
                            self.clear_assistance();
                        }
                        ok()
                    };
                    Done(loc::DeleteGnss).write(&mut out, 0, fields)?
                }
                loc::Xtra::ID => {
                    let v = loc::Xtra.request(m)?;
                    let fields = self.fragment(v)?;
                    Done(loc::Xtra).write(&mut out, 0, fields)?
                }
                _ => return Err(ServiceError::Unexpected(m.header)),
            }
        };
        out.truncate(len);
        self.done = Some(out);
        Ok(())
    }
}
impl Service for Engine {
    fn respond(&mut self, m: Message<'_>, dst: &mut [u8]) -> ServiceResult<usize> {
        self.done = None;
        match m.header.id {
            loc::SupportedMessages::ID => {
                loc::SupportedMessages.request(m)?;
                let mut bits = [0u8; 21];
                for id in [
                    0x1eu8, 0x20, 0x21, 0x22, 0x23, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39,
                    0x3a, 0x3b, 0x3c, 0x3d, 0x3e, 0x3f, 0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46,
                    0x49, 0x4a, 0x4b, 0x4c, 0x4d, 0x4e, 0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57,
                    0x5e, 0x5f, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x6f, 0x75, 0x76, 0x79, 0x7a,
                    0x7b, 0x85, 0x88, 0x92, 0x95, 0x99, 0xa6, 0xa7,
                ] {
                    bits[usize::from(id / 8)] |= 1 << (id % 8);
                }
                return loc::SupportedMessages.success(
                    dst,
                    m.header,
                    Supported {
                        bits: Some(Octets(&bits)),
                    },
                );
            }
            loc::Inform::ID => {
                loc::Inform.request(m)?;
            }
            loc::Register::ID => {
                self.subscribed = loc::Register.request(m)?.mask;
            }
            loc::Start::ID => {
                let q = loc::Start.request(m)?;
                // The modem of SM4350 says this while its lock is on.
                if matches!(self.lock, 2 | 4) {
                    return qmi::respond(dst, m.header, Status::failure(0x2e));
                }
                if self.session.is_some() {
                    return qmi::respond(dst, m.header, Status::failure(0x1a));
                }
                self.session = Some((q.session, q.recurrence == Some(loc::PERIODIC)));
                self.criteria = fix::CriteriaReport {
                    status: 0,
                    accuracy: q.accuracy,
                    intermediate: q.intermediate,
                    interval: q.interval,
                    application: None,
                    altitude: q.altitude,
                    period: q.period,
                    timeout: q.timeout,
                    share: q.share,
                };
            }
            loc::Stop::ID => {
                let id = loc::Stop.request(m)?.session;
                if self.session.is_none_or(|s| s.0 != id) {
                    return qmi::respond(dst, m.header, Status::failure(0x30));
                }
                self.session = None;
            }
            _ => self.deferred(m)?,
        }
        qmi::respond(dst, m.header, Status::OK)
    }
}
