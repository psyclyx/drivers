//! TS and TMD remote service models. Adjustable temperatures and
//! independent thermal constraints produce real QMI indications.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use binary32::Binary32;
use hw::Kind;
use ipc::Packet;
use qcom_qmi_thermal::{Action, Cause, Service};
use qmi::{
    Header, Message, Status,
    thermal::{self, cooling, sensor},
};
use sim::Presence;
use std::collections::VecDeque;
/// Peer behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Service instance type.
    pub service: Service,
    /// Send indications before command responses.
    pub indication_first: bool,
    /// Echo the solicited temperature sequence.
    pub echo: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            service: Service::Sensor,
            indication_first: false,
            echo: true,
        }
    }
}
/// One-shot failure mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Suppress the response.
    Missing,
    /// Reject a request without changing configuration.
    Reject(u16),
    /// Return a truncated response.
    Short,
    /// Also send an old transaction before replying.
    Stale,
    /// Omit a solicited indication.
    NoReading,
    /// Omit the inventory.
    NoList,
    /// Echo a different sequence.
    WrongSequence,
}

/// One synthetic remote device.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Device {
    /// Device identifier.
    pub name: Vec<u8>,
    /// Raw binary32 temperature, or millidegrees for version two.
    pub temperature: u32,
    /// Low threshold bits.
    pub low: Option<u32>,
    /// High threshold bits.
    pub high: Option<u32>,
    /// Maximum mitigation level.
    pub maximum: Option<u8>,
    /// Other clients' minimum mitigation level.
    pub floor: u8,
    /// Current client vote.
    pub vote: u8,
    /// Level events enabled.
    pub subscribed: bool,
}

impl Device {
    /// Effective level considering peer votes.
    pub fn current(&self) -> u8 {
        self.vote.max(self.floor)
    }
}
/// Remote thermal service with independently adjustable devices.
pub struct Model {
    config: ModelConfig,
    present: Presence,
    gone_at: Option<usize>,
    fault: Option<Fault>,
    /// Synthetic device table.
    pub devices: Vec<Device>,
    /// Delay this many sends.
    pub busy: usize,
    /// Transport accesses.
    pub accesses: usize,
    /// Published requests in order.
    pub history: Vec<Header>,
    /// Ready messages, available for delayed delivery and reordering.
    pub queue: VecDeque<Vec<u8>>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Bind an empty remote endpoint.
    #[must_use]
    pub fn new(config: ModelConfig) -> Self {
        Self {
            config,
            present: Presence::new(0),
            gone_at: None,
            fault: None,
            devices: Vec::new(),
            busy: 0,
            accesses: 0,
            history: Vec::new(),
            queue: VecDeque::new(),
        }
    }
    /// Creation parameters.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Change the next response.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Remove the service.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
    /// Remove on a one-based transport access.
    pub fn vanish_at(&mut self, access: usize) {
        self.gone_at = Some(access);
    }
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.gone_at == Some(self.accesses) {
            self.vanish();
        }
        if self.present.is_present() {
            Ok(())
        } else {
            Err(Kind::Gone)
        }
    }

    /// Add a synthetic sensor. Temperature is given as binary32 Celsius, or
    /// in millidegrees for version two.
    pub fn sensor(&mut self, name: &[u8], temperature: u32) {
        assert_ne!(self.config.service, Service::Cooling);
        self.devices.push(Device {
            name: name.to_vec(),
            temperature,
            ..Device::default()
        });
    }
    /// Add a mitigation device.
    pub fn cooler(&mut self, name: &[u8], maximum: u8) {
        assert_eq!(self.config.service, Service::Cooling);
        self.devices.push(Device {
            name: name.to_vec(),
            maximum: Some(maximum),
            ..Device::default()
        });
    }
    /// Change a temperature and signal a threshold crossing.
    pub fn temperature(&mut self, index: usize, temperature: u32) {
        let v2 = self.config.service == Service::SensorV2;
        let dev = &mut self.devices[index];
        let scaled = |v: u32| {
            if v2 {
                i64::from(v.cast_signed())
            } else {
                Binary32::from_bits(v).scaled(1000).unwrap()
            }
        };
        let old = scaled(dev.temperature);
        let new = scaled(temperature);
        dev.temperature = temperature;
        let cause = if dev.high.map(scaled).is_some_and(|v| old < v && new >= v) {
            Cause::High
        } else if dev.low.map(scaled).is_some_and(|v| old > v && new <= v) {
            Cause::Low
        } else {
            return;
        };
        let report = report(v2, &dev.name, cause, Some(temperature), None);
        self.queue.push_back(report);
    }
    /// Adjust the applied minimum from another thermal client.
    pub fn floor(&mut self, index: usize, value: u8) {
        let dev = &mut self.devices[index];
        assert!(value <= dev.maximum.unwrap());
        let old = dev.current();
        dev.floor = value;
        if dev.subscribed && old != dev.current() {
            self.queue.push_back(level(&dev.name, dev.current()));
        }
    }
    fn index(&self, name: &[u8]) -> Result<usize, Kind> {
        self.devices
            .iter()
            .position(|d| d.name == name)
            .ok_or(Kind::Invalid)
    }
    fn register(
        &mut self,
        msg: Message<'_>,
        fault: Option<Fault>,
    ) -> Result<Option<Vec<u8>>, Kind> {
        let req = sensor::Registration::parse(msg).map_err(|_| Kind::Invalid)?;
        let index = self.index(req.name)?;
        let v2 = self.config.service == Service::SensorV2;
        let dev = &mut self.devices[index];
        if req.current {
            if fault == Some(Fault::NoReading) {
                return Ok(None);
            }
            let sequence = if !self.config.echo {
                None
            } else if fault == Some(Fault::WrongSequence) {
                req.sequence.map(|s| s.wrapping_add(1))
            } else {
                req.sequence
            };
            Ok(Some(report(
                v2,
                &dev.name,
                Cause::Current,
                Some(dev.temperature),
                sequence,
            )))
        } else {
            dev.high = req.high;
            dev.low = req.low;
            Ok(None)
        }
    }
    fn control(
        &mut self,
        msg: Message<'_>,
        reply: &mut cooling::Response,
    ) -> Result<Option<Vec<u8>>, Kind> {
        let req = cooling::Request::parse(msg).map_err(|_| Kind::Invalid)?;
        let index = self.index(req.name)?;
        let dev = &mut self.devices[index];
        match req.action {
            Action::Get => {
                reply.current = Some(dev.current());
                reply.requested = Some(dev.vote);
            }
            Action::Set(value) => {
                if value > dev.maximum.ok_or(Kind::Invalid)? {
                    reply.status = Status::failure(1);
                    return Ok(None);
                }
                let old = dev.current();
                dev.vote = value;
                if old != dev.current() && dev.subscribed {
                    return Ok(Some(level(req.name, dev.current())));
                }
            }
            Action::Subscribe(enabled) => dev.subscribed = enabled,
        }
        Ok(None)
    }
    /// Service one request and enqueue replies and indications. Also
    /// suitable as the remote peer in QRTR integration tests.
    pub fn process(&mut self, raw: &[u8]) -> Result<(), Kind> {
        let msg = Message::parse(raw).map_err(|_| Kind::Invalid)?;
        let header = msg.header;
        self.history.push(header);
        let fault = self.fault.take();
        let status = if let Some(Fault::Reject(code)) = fault {
            Status::failure(code)
        } else {
            Status::OK
        };
        let service = self.config.service;
        let mut bytes = vec![0; cooling::MAX_EXTENDED];
        let mut notice = None;
        let n = if service == Service::SensorV2 && header.id == sensor::v2::TOTAL {
            sensor::v2::counted(&mut bytes, header, status, self.devices.len() as u32)
        } else if header.id == service.list_id() {
            let skip = if service == Service::SensorV2 {
                let page = sensor::v2::page(msg).map_err(|_| Kind::Invalid)?;
                page as usize * sensor::v2::PAGE
            } else {
                Service::query(msg).map_err(|_| Kind::Invalid)?;
                0
            };
            let entries = self
                .devices
                .iter()
                .skip(skip)
                .take(service.capacity())
                .map(|d| thermal::Device {
                    name: &d.name,
                    maximum: d.maximum,
                })
                .collect::<Vec<_>>();
            let list =
                (status.is_ok() && fault != Some(Fault::NoList)).then_some(entries.as_slice());
            service.write(&mut bytes, header, status, list)
        } else if service != Service::Cooling {
            if (header.id == sensor::v2::REGISTER) != (service == Service::SensorV2) {
                return Err(Kind::Invalid);
            }
            if status.is_ok() {
                notice = self.register(msg, fault)?;
            }
            sensor::reply(&mut bytes, header, status)
        } else {
            let mut reply = cooling::Response {
                status,
                current: None,
                requested: None,
            };
            if status.is_ok() {
                notice = self.control(msg, &mut reply)?;
            }
            reply.write(&mut bytes, header)
        }
        .map_err(|_| Kind::Invalid)?;
        bytes.truncate(n);
        if self.config.indication_first {
            self.queue.extend(notice.take());
        }
        if fault == Some(Fault::Stale) {
            let mut stale = bytes.clone();
            stale[1..3].copy_from_slice(&header.transaction.wrapping_sub(1).to_le_bytes());
            self.queue.push_back(stale);
        }
        if fault == Some(Fault::Short) {
            bytes.pop();
        }
        if fault != Some(Fault::Missing) {
            self.queue.push_back(bytes);
        }
        self.queue.extend(notice);
        Ok(())
    }
}
/// Create an unsolicited TS report.
#[must_use]
pub fn sample(
    name: &[u8],
    cause: Cause,
    temperature: Option<u32>,
    sequence: Option<u32>,
) -> Vec<u8> {
    report(false, name, cause, temperature, sequence)
}
fn report(
    v2: bool,
    name: &[u8],
    cause: Cause,
    temperature: Option<u32>,
    sequence: Option<u32>,
) -> Vec<u8> {
    let mut bytes = vec![0; 64];
    let report = sensor::Report {
        name,
        cause,
        temperature,
        sequence,
    };
    let n = if v2 {
        report.write_v2(&mut bytes, 9)
    } else {
        report.write(&mut bytes, 9)
    }
    .unwrap();
    bytes.truncate(n);
    bytes
}
/// Create a TMD report.
#[must_use]
pub fn level(name: &[u8], current: u8) -> Vec<u8> {
    let mut bytes = vec![0; cooling::MAX_REQUEST];
    let n = cooling::Report { name, current }
        .write(&mut bytes, 9)
        .unwrap();
    bytes.truncate(n);
    bytes
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.access()?;
        if self.busy > 0 {
            self.busy -= 1;
            return Ok(false);
        }
        self.process(bytes)?;
        Ok(true)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.access()?;
        let Some(bytes) = self.queue.front() else {
            return Ok(None);
        };
        let n = bytes.len();
        dst.get_mut(..n)
            .ok_or(Kind::Invalid)?
            .copy_from_slice(bytes);
        self.queue.pop_front();
        Ok(Some(n))
    }
}
