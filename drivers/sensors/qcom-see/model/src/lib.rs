//! Synthetic sensor service for packet and GLINK integration tests.
//! Reads client requests independently of the driver encoder.
#![forbid(unsafe_code)]
pub mod direct;
mod frames;
use ::protobuf::{Message, Value, Writer};
use binary32::Binary32;
use frames::{Frame, decode, encode, protobuf};
use hw::Kind;
use ipc::Packet;
use qcom_see::{Protocol, Suid, event, request, wire};
use qmi::Status;
use std::collections::VecDeque;

type Result<T> = core::result::Result<T, Kind>;
fn invalid<T>(_: T) -> Kind {
    Kind::Invalid
}

/// Synthetic physical sensor.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Sensor {
    /// Sensor identifier.
    pub suid: Suid,
    /// Advertised data type.
    pub data_type: String,
    /// Display name.
    pub name: String,
    /// Advertised sampling rates.
    pub rates: Vec<Binary32>,
}

impl Sensor {
    /// Create a synthetic sensor with one supported sampling rate.
    pub fn new(suid: Suid, data_type: &str) -> Self {
        Self {
            suid,
            data_type: data_type.into(),
            name: data_type.into(),
            rates: vec![Binary32::from_bits(0x42c8_0000)],
        }
    }
    fn attributes(&self) -> Result<Vec<u8>> {
        fn attribute(
            w: &mut Writer<'_>,
            id: i64,
            f: impl FnOnce(&mut Writer<'_>) -> ::protobuf::Result<()>,
        ) -> ::protobuf::Result<()> {
            w.message(1, |w| {
                w.int(1, id)?;
                w.message(2, f)
            })
        }
        protobuf(|w| {
            attribute(w, 0, |w| w.message(1, |w| w.text(2, &self.name)))?;
            attribute(w, 1, |w| w.message(1, |w| w.text(2, "Synthetic")))?;
            attribute(w, 2, |w| w.message(1, |w| w.text(2, &self.data_type)))?;
            attribute(w, 3, |w| w.message(1, |w| w.boolean(5, true)))?;
            attribute(w, 6, |w| {
                for rate in &self.rates {
                    w.message(1, |w| w.fixed32(3, rate.to_bits()))?;
                }
                Ok(())
            })?;
            attribute(w, 11, |w| {
                w.message(1, |w| {
                    w.message(1, |w| {
                        w.message(1, |w| w.fixed32(3, 0xbf80_0000))?;
                        w.message(1, |w| w.fixed32(3, 0x3f80_0000))
                    })
                })
            })?;
            attribute(w, 18, |w| w.message(1, |w| w.fixed64(4, self.suid.low)))
        })
    }
}
/// Recorded subscription.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stream {
    /// Selected sensor.
    pub suid: Suid,
    /// None for on-change.
    pub rate: Option<Binary32>,
    /// Requested batch period.
    pub batch: Option<u32>,
    /// Wake-capable delivery.
    pub wake: bool,
}

/// Peer behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Wire protocol.
    pub protocol: Protocol,
    /// QMI client ID or direct handle.
    pub client: u64,
    /// Direct maximum request and indication sizes.
    pub limits: Option<(u32, u32)>,
    /// Send indications before acknowledgement.
    pub early: bool,
    /// Initial blocked sends.
    pub busy: usize,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            protocol: Protocol::Qmi { jumbo: true },
            client: 0x3456,
            limits: None,
            early: false,
            busy: 0,
        }
    }
}
/// Injected fault for one request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Drop all replies to one sent packet.
    Silent,
    /// Reject a command.
    Rejected(u32),
    /// QMI result error.
    Service(u16),
    /// Suppress a flush event.
    MissingFlush,
    /// Error instead of a flush event.
    FlushError(u32),
    /// Corrupt the next response.
    Malformed,
    /// Remove the remote immediately.
    Gone,
}

/// Synthetic sensor client traffic. Injection bypasses subscription checks
/// for stale, malformed and out-of-order event tests.
pub struct Model {
    cfg: ModelConfig,
    /// Registered sensors.
    pub sensors: Vec<Sensor>,
    /// Subscriptions accepted by the service.
    pub streams: Vec<Stream>,
    /// Lookup subscriptions paired with default-only preference.
    pub lookups: Vec<(String, bool)>,
    /// Successfully received host datagrams.
    pub sent: Vec<Vec<u8>>,
    /// Outbound responses and indications.
    pub queue: VecDeque<Vec<u8>>,
    /// Number of port accesses.
    pub accesses: usize,
    /// Whether the direct connection is established.
    pub connected: bool,
    /// Use the large report type once negotiated.
    pub jumbo: bool,
    /// Defer the one-time discovery indication until finish_discovery.
    pub defer_discovery: bool,
    discovered: bool,
    fault: Option<Fault>,
    removal: Option<usize>,
}
impl Model {
    /// Start with an empty sensor directory.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            sensors: Vec::new(),
            streams: Vec::new(),
            lookups: Vec::new(),
            sent: Vec::new(),
            queue: VecDeque::new(),
            accesses: 0,
            connected: !cfg.protocol.direct(),
            jumbo: false,
            defer_discovery: false,
            discovered: false,
            fault: None,
            removal: None,
        }
    }
    /// Current peer settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Arrange a one-shot response or persistent removal.
    pub fn inject(&mut self, fault: Fault) {
        if fault == Fault::Gone {
            self.vanish_at(self.accesses);
        } else {
            self.fault = Some(fault);
        }
    }
    /// Remove after a given number of successful accesses.
    pub fn vanish_at(&mut self, after: usize) {
        self.removal = Some(after);
    }
    fn access(&mut self) -> Result<()> {
        if self.removal.is_some_and(|n| self.accesses >= n) {
            return Err(Kind::Gone);
        }
        self.accesses += 1;
        Ok(())
    }
    /// Register a sensor and notify matching continuous directory clients.
    pub fn register(&mut self, sensor: Sensor) -> Result<()> {
        let data_type = sensor.data_type.clone();
        if self.sensors.iter().any(|s| s.suid == sensor.suid) {
            return Err(Kind::Invalid);
        }
        self.sensors.push(sensor);
        self.changed(&data_type)
    }
    /// Withdraw a sensor and notify clients, including an empty final list.
    pub fn unregister(&mut self, id: Suid) -> Result<()> {
        let row = self
            .sensors
            .iter()
            .position(|s| s.suid == id)
            .ok_or(Kind::Invalid)?;
        let removed = self.sensors.remove(row);
        self.streams.retain(|s| s.suid != id);
        self.changed(&removed.data_type)
    }
    fn changed(&mut self, data_type: &str) -> Result<()> {
        for (name, default) in self.lookups.clone() {
            if name == data_type || name.is_empty() {
                self.found(data_type, default)?;
            }
        }
        Ok(())
    }
    /// Inject one or more firmware events for a single SUID. The third
    /// tuple element is the complete nested sensor payload.
    pub fn events(&mut self, suid: Suid, events: &[(u32, u64, &[u8])]) -> Result<()> {
        let msg = protobuf(|w| {
            suid.encode(w, 1)?;
            for (id, time, payload) in events {
                w.message(2, |w| {
                    w.fixed32(1, *id)?;
                    w.fixed64(2, *time)?;
                    w.bytes(3, payload)
                })?;
            }
            Ok(())
        })?;
        self.queue
            .push_back(frames::indication(self.cfg, self.jumbo, &msg)?);
        Ok(())
    }
    /// Send a sample if a stream is active.
    pub fn sample(&mut self, suid: Suid, tick: u64, values: &[Binary32]) -> Result<bool> {
        if !self.streams.iter().any(|s| s.suid == suid) {
            return Ok(false);
        }
        let payload = protobuf(|w| {
            for v in values {
                w.fixed32(1, v.to_bits())?;
            }
            w.uint(2, 3)
        })?;
        self.events(suid, &[(event::SAMPLE, tick, &payload)])?;
        Ok(true)
    }
    fn found(&mut self, data_type: &str, default_only: bool) -> Result<()> {
        let msg = protobuf(|w| {
            w.text(1, data_type)?;
            for s in self
                .sensors
                .iter()
                .filter(|s| s.data_type == data_type || data_type.is_empty())
            {
                s.suid.encode(w, 2)?;
                if default_only {
                    break;
                }
            }
            Ok(())
        })?;
        if self.discovered || self.defer_discovery {
            return self.events(Suid::DIRECTORY, &[(event::CONFIG, 1, &msg)]);
        }
        self.events(
            Suid::DIRECTORY,
            &[(event::CONFIG, 1, &msg), (event::DISCOVERY, 2, &[])],
        )?;
        self.discovered = true;
        Ok(())
    }
    /// Publish the discovery timestamp at most once per client.
    pub fn finish_discovery(&mut self, timestamp: u64) -> Result<bool> {
        if self.discovered {
            return Ok(false);
        }
        self.events(Suid::DIRECTORY, &[(event::DISCOVERY, timestamp, &[])])?;
        self.discovered = true;
        Ok(true)
    }
    fn command(&mut self, data: &[u8], fault: Option<Fault>) -> Result<u32> {
        let m = Message::parse(data).map_err(invalid)?;
        let sub = |slot| m.required(slot).and_then(Value::message).map_err(invalid);
        let suid = Suid::parse(sub(1)?).map_err(invalid)?;
        let id = m.required(2).and_then(Value::fixed32).map_err(invalid)?;
        let suspend = sub(3)?;
        suspend
            .required(1)
            .and_then(Value::uint32)
            .map_err(invalid)?;
        let wake = suspend
            .required(2)
            .and_then(Value::uint32)
            .map_err(invalid)?
            == 0;
        let request = sub(4)?;
        let payload = request
            .get(2)
            .map(Value::bytes)
            .transpose()
            .map_err(invalid)?
            .unwrap_or(&[]);
        let nested = || Message::parse(payload).map_err(invalid);
        let batch = request
            .get(1)
            .map(|v| v.message()?.required(1)?.uint32())
            .transpose()
            .map_err(invalid)?;
        if suid == Suid::DIRECTORY {
            if id == request::DISABLE {
                self.lookups.clear();
                return Ok(0);
            }
            if id != request::LOOKUP {
                return Ok(2);
            }
            let lookup = nested()?;
            let data_type = lookup.required(1).and_then(Value::text).map_err(invalid)?;
            let updates = lookup
                .get(2)
                .map(Value::boolean)
                .transpose()
                .map_err(invalid)?
                .unwrap_or(false);
            let default = lookup
                .get(3)
                .map(Value::boolean)
                .transpose()
                .map_err(invalid)?
                .unwrap_or(true);
            if updates {
                self.lookups.push((data_type.into(), default));
            }
            self.found(data_type, default)?;
            return Ok(0);
        }
        let Some(s) = self.sensors.iter().find(|s| s.suid == suid) else {
            return Ok(6);
        };
        match id {
            request::ATTR => {
                let p = s.attributes()?;
                self.events(suid, &[(event::ATTR, 1, &p)])?;
            }
            request::LOOKUP
                if matches!(
                    s.data_type.as_str(),
                    "hinge_angle" | "human_presence_detect"
                ) =>
            {
                let data = nested()?;
                if s.data_type == "hinge_angle" {
                    let ids = data
                        .values(1)
                        .map(Value::int32)
                        .collect::<::protobuf::Result<Vec<_>>>()
                        .map_err(invalid)?;
                    if ids.len() != 2 {
                        return Ok(5);
                    }
                } else if data
                    .get(1)
                    .map(Value::fixed32)
                    .transpose()
                    .map_err(invalid)?
                    .is_some_and(|bits| bits >= 0x7f80_0000)
                {
                    return Ok(5);
                }
                self.streams.retain(|s| s.suid != suid);
                self.streams.push(Stream {
                    suid,
                    rate: None,
                    batch,
                    wake,
                });
            }
            request::STREAM | request::GATED | request::ON_CHANGE => {
                let rate = if id == request::ON_CHANGE {
                    None
                } else {
                    let bits = nested()?
                        .required(1)
                        .and_then(Value::fixed32)
                        .map_err(invalid)?;
                    if !(1..0x7f80_0000).contains(&bits) {
                        return Ok(5);
                    }
                    Some(Binary32::from_bits(bits))
                };
                self.streams.retain(|s| s.suid != suid);
                self.streams.push(Stream {
                    suid,
                    rate,
                    batch,
                    wake,
                });
            }
            request::DISABLE => self.streams.retain(|s| s.suid != suid),
            request::FLUSH => {
                if !self.streams.iter().any(|s| s.suid == suid) {
                    return Ok(4);
                }
                match fault {
                    Some(Fault::MissingFlush) => {}
                    Some(Fault::FlushError(n)) => {
                        let p = protobuf(|w| w.uint(1, u64::from(n)))?;
                        self.events(suid, &[(event::ERROR, 3, &p)])?;
                    }
                    _ => self.events(suid, &[(event::FLUSH, 3, &[])])?,
                }
            }
            request::TEST => {
                let k = nested()?
                    .required(1)
                    .and_then(Value::uint)
                    .map_err(invalid)?;
                let p = protobuf(|w| {
                    w.boolean(1, true)?;
                    w.uint(2, k)
                })?;
                self.events(suid, &[(event::TEST, 1, &p)])?;
            }
            request::DEBUG => {
                let p = protobuf(|w| w.text(2, "running"))?;
                self.events(suid, &[(event::DEBUG, 4, &p)])?;
            }
            _ => {}
        }
        Ok(0)
    }
    /// Execute an application packet for use with an external framed link.
    /// Replies accumulate in [`Self::queue`].
    pub fn process(&mut self, data: &[u8]) -> Result<()> {
        let frame = decode(self.cfg, data)?;
        self.sent.push(data.to_vec());
        let fault = self.fault.take();
        match fault {
            Some(Fault::Silent) => return Ok(()),
            Some(Fault::Malformed) => {
                self.queue.push_back(vec![0x80]);
                return Ok(());
            }
            _ => {}
        }
        let index = self.queue.len();
        let mut status = Status::OK;
        let mut result = 0;
        match frame {
            Frame::Connect => self.connected = self.cfg.client != 0,
            Frame::Disconnect => {
                self.connected = false;
                self.discovered = false;
                self.streams.clear();
                self.lookups.clear();
                return Ok(());
            }
            Frame::Command { payload, jumbo, .. } => {
                if !self.connected {
                    return Err(Kind::Invalid);
                }
                self.jumbo = jumbo;
                match fault {
                    Some(Fault::Rejected(n)) => result = n,
                    Some(Fault::Service(n)) => status = Status::failure(n),
                    _ => result = self.command(payload, fault)?,
                }
            }
            Frame::Version(_) => {}
        }
        let out = encode(self.cfg, frame, status, result)?;
        if self.cfg.early {
            self.queue.push_back(out);
        } else {
            self.queue.insert(index, out);
        }
        Ok(())
    }
    /// Decode a retained command for inspection.
    pub fn request(&self, index: usize) -> Message<'_> {
        let Frame::Command { payload, .. } = decode(self.cfg, &self.sent[index]).unwrap() else {
            panic!("expected command");
        };
        Message::parse(payload).unwrap()
    }
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, data: &[u8]) -> Result<bool> {
        self.access()?;
        if self.cfg.busy > 0 {
            self.cfg.busy -= 1;
            return Ok(false);
        }
        self.process(data)?;
        Ok(true)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>> {
        self.access()?;
        let Some(frame) = self.queue.front() else {
            return Ok(None);
        };
        let n = frame.len();
        dst.get_mut(..n)
            .ok_or(Kind::Invalid)?
            .copy_from_slice(frame);
        self.queue.pop_front();
        Ok(Some(n))
    }
}
