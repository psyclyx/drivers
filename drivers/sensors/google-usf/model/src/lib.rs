//! Stateful USF peer with dynamically supplied sensors, report generation,
//! registry operations, ordered fragments and packet failure injection.
#![forbid(unsafe_code)]
use core::ffi::CStr;
use flatbuffers::{Builder, Field as F, Offset, Table};
use google_usf::{
    Binary32, Sensor, Uuid, uuid,
    wire::{self, Call, Fragment, Frame, Key, Reply},
};
use hw::Kind;
use ipc::Packet;
use std::collections::{BTreeMap, VecDeque};
use std::ffi::CString;

type Result<T> = core::result::Result<T, Kind>;
const BAD: Kind = Kind::Device;
fn invalid<T>(_: T) -> Kind {
    BAD
}

/// One discovered sensor.
#[derive(Clone, Debug)]
pub struct Descriptor {
    /// Handle and type.
    pub sensor: Sensor,
    /// Sensor name.
    pub name: CString,
    /// Manufacturer.
    pub vendor: CString,
    /// Registry path.
    pub path: CString,
    /// Position among descriptors of this type.
    pub index: u32,
    /// Smallest period in nanoseconds.
    pub period: u64,
}
impl Descriptor {
    /// Create an independent sensor identity.
    pub fn new(handle: u32, kind: u32, name: &CStr) -> Self {
        Self {
            sensor: Sensor { handle, kind },
            name: name.to_owned(),
            vendor: c"Example".into(),
            path: c"/example".into(),
            index: 0,
            period: 1_000_000,
        }
    }
    fn build(&self, b: &mut Builder<'_>) -> flatbuffers::Result<Offset> {
        let name = b.bytes(self.name.as_bytes_with_nul())?;
        let vendor = b.bytes(self.vendor.as_bytes_with_nul())?;
        let path = b.bytes(self.path.as_bytes_with_nul())?;
        b.table(&[
            name.into(),
            F::U32(self.sensor.kind),
            F::U32(0x4180_0000),
            F::U64(self.period),
            F::U32(3),
            F::U32(32),
            F::U64(1_000_000_000),
            vendor.into(),
            F::Bool(true),
            F::U32(0x3e00_0000),
            path.into(),
            F::U32(self.index),
            F::U64(self.period),
            F::Bool(false),
        ])
    }
}
/// Active model reporter.
#[derive(Clone, Copy, Debug)]
pub struct Reporter {
    /// Sensor identity.
    pub sensor: Sensor,
    /// Caller ID, including the word omitted from compact reports.
    pub client: u64,
    /// Sampling period.
    pub period: u64,
    /// Non-wake delivery requested.
    pub quiet: bool,
}
/// One generated sample.
#[derive(Clone, Copy, Debug)]
pub struct Row<'a> {
    /// Timestamp in nanoseconds.
    pub stamp: u64,
    /// Raw four-bit accuracy.
    pub accuracy: u8,
    /// All components in order.
    pub values: &'a [Binary32],
}
/// Make a compact report body independently of the driver's parser.
pub fn report(client: u32, id: u32, kind: u16, rows: &[Row<'_>]) -> Vec<u8> {
    let n = rows.first().map_or(0, |r| r.values.len());
    assert!(n < 1024 && rows.len() < 1024);
    let mut data = Vec::new();
    let format = if n > 63 { 2u32 } else { 1 };
    data.extend_from_slice(&format.to_le_bytes());
    data.extend_from_slice(&client.to_le_bytes());
    data.extend_from_slice(&id.to_le_bytes());
    let sizes = u64::from(kind) | ((rows.len() as u64) << 16) | ((n as u64) << 26);
    data.extend_from_slice(&sizes.to_le_bytes()[..if n > 63 { 5 } else { 4 }]);
    for row in rows {
        assert_eq!(row.values.len(), n);
        assert!(row.accuracy < 16 && row.stamp < 1 << 60);
        data.extend_from_slice(&(row.stamp | (u64::from(row.accuracy) << 60)).to_le_bytes());
        for value in row.values {
            data.extend_from_slice(&value.to_bits().to_le_bytes());
        }
    }
    data
}
/// Model transport policy.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Largest physical packet.
    pub mtu: usize,
    /// Largest complete request accepted.
    pub maximum: usize,
    /// Initial send attempts reporting backpressure.
    pub busy: usize,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            mtu: wire::MTU,
            maximum: 128 * 1024,
            busy: 0,
        }
    }
}
/// One remote client namespace.
pub struct Model {
    /// Transport policy and remaining blocked sends.
    pub cfg: ModelConfig,
    /// Runtime server directory.
    pub directory: BTreeMap<Uuid, u32>,
    /// Enumerated sensors.
    pub sensors: BTreeMap<u32, Descriptor>,
    /// Active reporters.
    pub reporters: BTreeMap<u32, Reporter>,
    /// Registry node paths and properties.
    pub registry: BTreeMap<CString, BTreeMap<CString, CString>>,
    /// Loaded script bytes, CDT and MLB filters.
    pub scripts: Vec<(Vec<u8>, u32, u32)>,
    /// Last panel telemetry payload.
    pub display: Option<Vec<u8>>,
    /// Last host and hub clock pair.
    pub sync: Option<(u64, u64)>,
    /// Firmware clock for time queries.
    pub clock: u64,
    /// Published datagrams before reassembly.
    pub sent: Vec<Vec<u8>>,
    /// Datagrams delivered to the host.
    pub delivered: Vec<Vec<u8>>,
    /// Complete logical request history.
    pub requests: Vec<Vec<u8>>,
    /// Replies received from the host.
    pub replies: Vec<Vec<u8>>,
    /// Next request returns this error without a side effect.
    pub status: Option<u32>,
    /// Suppress automatic replies, retaining the operation's effects.
    pub silent: bool,
    /// Transport accesses.
    pub accesses: usize,
    gone: Option<usize>,
    next: u32,
    assembly: Vec<u8>,
    total: usize,
    inbound: VecDeque<Vec<u8>>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Empty sensor list and a populated directory.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            directory: [
                (uuid::SENSORS, 2),
                (uuid::TIME, 3),
                (uuid::REGISTRY, 4),
                (uuid::DISPLAY, 5),
            ]
            .into(),
            sensors: BTreeMap::new(),
            reporters: BTreeMap::new(),
            registry: BTreeMap::new(),
            scripts: vec![],
            display: None,
            sync: None,
            clock: 0,
            sent: vec![],
            delivered: vec![],
            requests: vec![],
            replies: vec![],
            status: None,
            silent: false,
            accesses: 0,
            gone: None,
            next: 1,
            assembly: vec![],
            total: 0,
            inbound: VecDeque::new(),
        }
    }
    /// Register a sensor at its runtime handle.
    pub fn add(&mut self, desc: Descriptor) {
        self.sensors.insert(desc.sensor.handle, desc);
    }
    /// Remove on the given one-based transport access.
    pub fn vanish_at(&mut self, at: usize) {
        self.gone = Some(at);
    }
    /// Queue a raw physical datagram.
    pub fn raw(&mut self, packet: &[u8]) {
        self.inbound.push_back(packet.to_vec());
    }
    /// Queue a complete frame, automatically fragmenting to the configured MTU.
    pub fn inject(&mut self, frame: &[u8]) -> Result<()> {
        if frame.len() <= self.cfg.mtu {
            self.raw(frame);
            return Ok(());
        }
        let mut offset = 0;
        while offset < frame.len() {
            let part = Fragment::next(frame, offset, self.cfg.mtu).map_err(invalid)?;
            let mut dst = vec![0; self.cfg.mtu];
            let n = part.encode(&mut dst).map_err(invalid)?;
            self.raw(&dst[..n]);
            offset += part.bytes.len();
        }
        Ok(())
    }
    /// Queue an automatic or injected response.
    pub fn respond(&mut self, key: Key, status: u32, payload: Option<&[u8]>) -> Result<()> {
        let mut bytes = vec![0; 128 + payload.map_or(0, <[u8]>::len)];
        let n = Reply {
            key,
            status,
            payload,
        }
        .encode(&mut bytes)
        .map_err(invalid)?;
        self.inject(&bytes[..n])
    }
    /// Post a sample matrix to an active reporter.
    pub fn samples(&mut self, id: u32, rows: &[Row<'_>]) -> Result<()> {
        let r = self.reporters.get(&id).ok_or(BAD)?;
        let data = report(r.client as u32, id, r.sensor.kind as u16, rows);
        let mut bytes = vec![0; 64 + data.len()];
        let n = wire::compact(&mut bytes, &data).map_err(invalid)?;
        self.inject(&bytes[..n])
    }
    fn access(&mut self) -> Result<()> {
        self.accesses += 1;
        if self.gone.is_some_and(|n| self.accesses >= n) {
            Err(Kind::Gone)
        } else {
            Ok(())
        }
    }
    fn serve(&mut self, packet: &[u8]) -> Result<()> {
        let call = match Frame::parse(packet).map_err(invalid)? {
            Frame::Request(c) => c,
            Frame::Response(_) => {
                self.replies.push(packet.to_vec());
                return Ok(());
            }
            _ => return Err(BAD),
        };
        self.requests.push(packet.to_vec());
        let (status, data) = if let Some(status) = self.status.take() {
            (status, None)
        } else {
            self.payload(call)?
        };
        if !self.silent {
            self.respond(call.key, status, data.as_deref())?;
        }
        Ok(())
    }
    fn payload(&mut self, call: Call<'_>) -> Result<(u32, Option<Vec<u8>>)> {
        let server = call.server;
        let table = || Table::root(call.payload.ok_or(BAD)?).map_err(invalid);
        let field = |slot| table()?.required_bytes(slot).map_err(invalid);
        let service = |uuid| self.directory.get(&uuid) == Some(&server);
        let mut data = vec![0; self.cfg.maximum];
        let mut builder = Builder::new(&mut data);
        let root = match call.key.opcode {
            1 => {
                let value = builder.bytes(field(0)?).map_err(invalid)?;
                builder.table(&[value.into()])
            }
            3 if server == wire::MANAGER => {
                let id: Uuid = field(0)?.try_into().map_err(invalid)?;
                let Some(handle) = self.directory.get(&id) else {
                    return Ok((wire::NOT_FOUND, None));
                };
                builder.table(&[F::U32(*handle)])
            }
            4 => {
                let Some(d) = self.sensors.get(&server) else {
                    return Ok((wire::NOT_FOUND, None));
                };
                d.build(&mut builder)
            }
            5 if service(uuid::SENSORS) => {
                let handles = builder
                    .vector(&self.sensors.keys().copied().collect::<Vec<_>>())
                    .map_err(invalid)?;
                builder.table(&[handles.into()])
            }
            8 => {
                let Some(sensor) = self.sensors.get(&server) else {
                    return Ok((wire::NOT_FOUND, None));
                };
                let p = table()?;
                let mut id = p.scalar(16, 0).map_err(invalid)?;
                if id == 0 {
                    id = self.next;
                    self.next = self.next.checked_add(1).ok_or(BAD)?;
                } else if self
                    .reporters
                    .get(&id)
                    .is_none_or(|r| r.sensor.handle != server)
                {
                    return Ok((wire::NOT_FOUND, None));
                }
                let r = Reporter {
                    sensor: sensor.sensor,
                    client: p.scalar(10, 0).map_err(invalid)?,
                    period: p.scalar(1, 0).map_err(invalid)?,
                    quiet: p.scalar(5, false).map_err(invalid)?,
                };
                self.reporters.insert(id, r);
                builder.table(&[F::U32(id)])
            }
            9 => {
                let id = table()?.scalar(0, 0).map_err(invalid)?;
                if self
                    .reporters
                    .get(&id)
                    .is_none_or(|r| r.sensor.handle != server)
                {
                    return Ok((wire::NOT_FOUND, None));
                }
                self.reporters.remove(&id);
                return Ok((0, None));
            }
            11 if service(uuid::TIME) => {
                let p = table()?;
                self.sync = Some((
                    p.scalar(0, 0).map_err(invalid)?,
                    p.scalar(1, 0).map_err(invalid)?,
                ));
                return Ok((0, None));
            }
            21 if service(uuid::REGISTRY) => {
                let path = CStr::from_bytes_with_nul(field(0)?).map_err(invalid)?;
                let mut entries = vec![];
                if let Some(props) = self.registry.get(path) {
                    for (name, value) in props {
                        let k = builder.bytes(name.as_bytes_with_nul()).map_err(invalid)?;
                        let v = builder.bytes(value.as_bytes_with_nul()).map_err(invalid)?;
                        entries.push(builder.table(&[k.into(), v.into()]).map_err(invalid)?);
                    }
                }
                let vector = builder.offsets(&entries).map_err(invalid)?;
                builder.table(&[vector.into()])
            }
            22 if service(uuid::REGISTRY) => {
                let path = CString::from_vec_with_nul(field(0)?.to_vec()).map_err(invalid)?;
                let props = self.registry.entry(path).or_default();
                for item in table()?.tables(1).map_err(invalid)?.ok_or(BAD)?.iter() {
                    let p = item.map_err(invalid)?;
                    let string = |slot| {
                        CString::from_vec_with_nul(
                            p.required_bytes(slot).map_err(invalid)?.to_vec(),
                        )
                        .map_err(invalid)
                    };
                    props.insert(string(0)?, string(1)?);
                }
                return Ok((0, None));
            }
            24 if service(uuid::REGISTRY) => {
                let p = table()?;
                self.scripts.push((
                    field(0)?.to_vec(),
                    p.scalar(1, 0).map_err(invalid)?,
                    p.scalar(2, 0).map_err(invalid)?,
                ));
                return Ok((0, None));
            }
            25 if service(uuid::TIME) => builder.table(&[F::U64(self.clock)]),
            37 if self.sensors.contains_key(&server) => builder.table(&[
                F::U32(server),
                F::U32(u32::from(
                    self.reporters.values().any(|r| r.sensor.handle == server),
                )),
            ]),
            1001 if service(uuid::DISPLAY) => {
                self.display = Some(call.payload.ok_or(BAD)?.to_vec());
                return Ok((0, None));
            }
            _ => return Ok((wire::UNSUPPORTED, None)),
        }
        .map_err(invalid)?;
        let n = builder.finish_into(root).map_err(invalid)?;
        data.truncate(n);
        Ok((0, Some(data)))
    }
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool> {
        self.access()?;
        if self.cfg.busy != 0 {
            self.cfg.busy -= 1;
            return Ok(false);
        }
        if bytes.len() > self.cfg.mtu {
            return Err(Kind::Invalid);
        }
        if let Frame::Fragment(part) = Frame::parse(bytes).map_err(invalid)? {
            if part.offset == 0 {
                self.assembly.clear();
                self.total = part.total as usize;
            }
            if self.total > self.cfg.maximum
                || part.offset as usize != self.assembly.len()
                || part.total as usize != self.total
            {
                return Err(BAD);
            }
            self.assembly.extend_from_slice(part.bytes);
            if self.assembly.len() == self.total {
                let frame = core::mem::take(&mut self.assembly);
                self.serve(&frame)?;
            }
        } else {
            self.serve(bytes)?;
        }
        self.sent.push(bytes.to_vec());
        Ok(true)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>> {
        self.access()?;
        let Some(msg) = self.inbound.front() else {
            return Ok(None);
        };
        let n = msg.len();
        dst.get_mut(..n).ok_or(Kind::Invalid)?.copy_from_slice(msg);
        self.delivered.push(self.inbound.pop_front().unwrap());
        Ok(Some(n))
    }
}
