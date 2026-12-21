//! Simulated RMNET data, control and QMI ports.
//!
//! Uplink checksum seeds and MAP offsets are checked before emulating
//! device completion. Raw inputs and generated responses remain accessible
//! for truncation, reordering and delayed-delivery tests.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod data;
mod service;
pub use data::{Sent, downlink};
use hw::Kind;
use ipc::Packet;
use qmap::{Mode, dfc};
use qmi::{data::Endpoint, wda};
use rmnet::{Direction, Format, Key, Service};
use sim::Presence;
use std::collections::VecDeque;
/// Endpoint type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Port {
    /// Uplink and downlink data.
    Data,
    /// Modem command channel.
    Control,
    /// One bound QMI service.
    Service(Service),
}

/// Initial transport behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Endpoint role.
    pub port: Port,
    /// Negotiated MAP data framing.
    pub format: Format,
    /// Loop completed uplink packets back to downlink.
    pub loopback: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        let d = Direction {
            mode: Mode::V5,
            bytes: 16384,
            datagrams: 16,
        };
        Self {
            port: Port::Data,
            format: Format {
                up: d,
                down: d,
                alignment: 4,
            },
            loopback: false,
        }
    }
}
/// One response fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Withhold one reply.
    Missing,
    /// Truncate a reply.
    Short,
    /// Deliver a stale response before the correct one.
    Stale,
    /// Reject a QMI operation without applying it.
    Reject(u16),
    /// Return a temporary endpoint error.
    Busy,
}

/// Modem-side grant shared by both DFC protocols.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Grant {
    /// MAP interface and bearer.
    pub key: Key,
    /// Subscription selector.
    pub subscription: u8,
    /// DFC sequence number.
    pub sequence: u16,
    /// Byte count and ancillary flags.
    pub value: dfc::Grant,
}

/// One synthetic endpoint. Use independent objects per channel.
pub struct Model {
    config: ModelConfig,
    present: Presence,
    fault: Option<Fault>,
    gone_at: Option<usize>,
    /// Endpoint accesses including failed attempts.
    pub accesses: usize,
    /// Send attempts to block before publication.
    pub busy: usize,
    /// Every accepted outgoing transfer.
    pub history: Vec<Vec<u8>>,
    /// Queued inbound transfers.
    pub queue: VecDeque<Vec<u8>>,
    /// IP packets after completing requested transport checksums.
    pub packets: VecDeque<Sent>,
    /// DFC grants returned from queries.
    pub grants: Vec<Grant>,
    /// Last accepted physical endpoint.
    pub bound: Option<Endpoint>,
    /// Last registration.
    pub registration: qmi::dfc::Registration,
    /// WDA power state.
    pub sleeping: bool,
    /// DPM registration state.
    pub opened: bool,
    /// Most recently negotiated WDA format.
    pub current: wda::Current,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
fn aggregate(d: Direction) -> wda::Aggregation {
    let protocol = match d.mode {
        Mode::Plain => wda::QMAP,
        Mode::UplinkV4 | Mode::DownlinkV4 => wda::V4,
        Mode::V5 => wda::V5,
    };
    wda::Aggregation {
        protocol: Some(protocol),
        packets: Some(u32::from(d.datagrams)),
        bytes: Some(d.bytes),
    }
}
impl Model {
    /// Attach an endpoint using the specified format.
    #[must_use]
    pub fn new(config: ModelConfig) -> Self {
        let format = wda::Format::raw(aggregate(config.format.up), aggregate(config.format.down));
        Self {
            config,
            present: Presence::new(0),
            fault: None,
            gone_at: None,
            accesses: 0,
            busy: 0,
            history: Vec::new(),
            queue: VecDeque::new(),
            packets: VecDeque::new(),
            grants: Vec::new(),
            bound: None,
            registration: qmi::dfc::Registration::default(),
            sleeping: false,
            opened: false,
            current: wda::Current {
                format,
                padding: Some(0),
                flow: Some(true),
            },
        }
    }
    /// Create a QMI endpoint.
    #[must_use]
    pub fn service(service: Service) -> Self {
        Self::new(ModelConfig {
            port: Port::Service(service),
            ..ModelConfig::default()
        })
    }
    /// Create a standalone MAP control endpoint.
    #[must_use]
    pub fn control() -> Self {
        Self::new(ModelConfig {
            port: Port::Control,
            ..ModelConfig::default()
        })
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

    /// Queue one modem response with the selected fault.
    fn deliver(&mut self, mut b: Vec<u8>, fault: Option<Fault>) {
        match fault {
            Some(Fault::Missing) => return,
            Some(Fault::Short) => {
                b.pop();
            }
            Some(Fault::Stale) => {
                let mut stale = b.clone();
                let offset = if self.config.port == Port::Control {
                    11
                } else {
                    1
                };
                if let Some(v) = stale.get_mut(offset) {
                    *v = v.wrapping_sub(1);
                }
                self.queue.push_back(stale);
            }
            _ => {}
        }
        self.queue.push_back(b);
    }
    /// Process a request directly, including from a QRTR responder.
    pub fn process(&mut self, bytes: &[u8]) -> Result<(), Kind> {
        let fault = self.fault.take();
        if fault == Some(Fault::Busy) {
            return Err(Kind::Device);
        }
        self.history.push(bytes.to_vec());
        let reply = match self.config.port {
            Port::Data => {
                self.uplink(bytes)?;
                None
            }
            Port::Control => Some(self.control_packet(bytes)?),
            Port::Service(service) => Some(self.request(service, bytes, fault)?),
        };
        if let Some(reply) = reply {
            self.deliver(reply, fault);
        }
        Ok(())
    }
    /// Queue a typed incoming command.
    pub fn command(&mut self, p: dfc::Packet) -> Result<(), Kind> {
        let mut b = vec![0; dfc::MAX];
        let n = p.write(&mut b).map_err(|_| Kind::Invalid)?;
        b.truncate(n);
        self.queue.push_back(b);
        Ok(())
    }
    /// Queue a QMI DFC indication.
    pub fn indicate(&mut self, i: qmi::dfc::Indication<'_>, transaction: u16) -> Result<(), Kind> {
        let mut b = vec![0; 1024];
        let n = i.write(&mut b, transaction).map_err(|_| Kind::Invalid)?;
        b.truncate(n);
        self.queue.push_back(b);
        Ok(())
    }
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
