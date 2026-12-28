//! Simulated CDSP resource manager, ADSP vote service and local vote
//! provider. Messages are validated independently of controller state.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hw::{ByteSource, Kind};
use ipc::Packet;
use qcom_dsprm::{
    Corner, Resources, Thermal,
    stats::{self, Power},
    wire::{self, Latency, Message},
};
use qmi::{
    Status,
    pgs::{self, Vote},
};
use sim::Presence;
use std::collections::VecDeque;
/// Peer selected by the transport binding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Service {
    /// Compute resource manager.
    Compute,
    /// ADSP low-power vote.
    Power,
}
/// Peer behavior.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Active service.
    pub service: Service,
    /// Optional initial version message on the compute endpoint.
    pub version: Option<u32>,
    /// First unaccepted send attempts.
    pub busy: usize,
    /// Limit on accepted NPU corners.
    pub allowed: Corner,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            service: Service::Compute,
            version: Some(2),
            busy: 0,
            allowed: Corner::TurboL1,
        }
    }
}
/// One-shot response fault.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Lose the acknowledgement after applying the command.
    Missing,
    /// Shorten the next response.
    Short,
    /// Fail a VTCM command or power vote with a service code.
    Reject(u16),
    /// Wrong PGS transaction before the correct response.
    Stale,
}
/// Firmware state on one channel.
pub struct Model {
    /// Encoded commands in publication order.
    pub received: Vec<Vec<u8>>,
    /// Pending remote packets.
    pub queue: VecDeque<Vec<u8>>,
    /// Latest thermal levels.
    pub thermal: Thermal,
    /// Configured priority index.
    pub priority: Option<u32>,
    /// Last corner accepted by firmware.
    pub corner: Corner,
    /// NPU enabled.
    pub active: bool,
    /// Camera enabled.
    pub camera: bool,
    /// Last acknowledged corner limit.
    pub limit_ack: Option<Corner>,
    /// Enabled VTCM partition table bytes.
    pub partition: Option<Vec<u8>>,
    /// May end processes.
    pub kill: Option<bool>,
    /// Inhibited low-power entry.
    pub voted: bool,
    /// Attempted transport accesses.
    pub accesses: usize,
    config: ModelConfig,
    fault: Option<Fault>,
    gone_at: Option<usize>,
    present: Presence,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create a fresh endpoint.
    #[must_use]
    pub fn new(config: ModelConfig) -> Self {
        let mut m = Self {
            received: Vec::new(),
            queue: VecDeque::new(),
            thermal: Thermal::default(),
            priority: None,
            corner: Corner::Off,
            active: false,
            camera: false,
            limit_ack: None,
            partition: None,
            kill: None,
            voted: false,
            accesses: 0,
            config,
            fault: None,
            gone_at: None,
            present: Presence::new(0),
        };
        if config.service == Service::Compute
            && let Some(v) = config.version
        {
            m.post(Message::Version(v));
        }
        m
    }
    /// Create an ADSP power service.
    #[must_use]
    pub fn power() -> Self {
        Self::new(ModelConfig {
            service: Service::Power,
            ..ModelConfig::default()
        })
    }
    /// Current endpoint configuration.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Delay the next n outbound commands.
    pub fn busy(&mut self, n: usize) {
        self.config.busy = n;
    }
    /// Affect the next command.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Remove the service endpoint.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
    /// Surprise removal at a one-based access number.
    pub fn vanish_at(&mut self, k: usize) {
        self.gone_at = Some(k);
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
    /// Generate an unsolicited resource request.
    pub fn post(&mut self, msg: Message) {
        self.queue.push_back(inbound(msg).to_vec());
    }
    fn command(&mut self, raw: &[u8]) -> Result<Option<Message>, Kind> {
        if raw.len() != wire::TX || raw.u32_at(8) != wire::TX as u32 {
            return Err(Kind::Invalid);
        }
        let value = raw.u32_at(4);
        let parse = || Corner::parse(value).map_err(|_| Kind::Invalid);
        match raw.u32_at(0) {
            3 if (1..=5).contains(&value) => self.priority = Some(value),
            4 => self.limit_ack = Some(parse()?),
            6 if value <= 1 => {
                self.active = value == 1;
                if self.active {
                    return Ok(Some(Message::Activity));
                }
            }
            8 => {
                let requested = parse()?;
                let ack = value == 0 || value > self.corner as u32;
                self.corner = if value > self.config.allowed as u32 {
                    self.config.allowed
                } else {
                    requested
                };
                if ack {
                    return Ok(Some(Message::Corner(self.corner)));
                }
            }
            10 => {
                let levels = Thermal {
                    hvx: raw.u16_at(4),
                    cdsp: raw.u16_at(6),
                };
                if !levels.valid() {
                    return Err(Kind::Invalid);
                }
                self.thermal = levels;
            }
            11 if value <= 1 => self.camera = value != 0,
            _ => return Err(Kind::Invalid),
        }
        Ok(None)
    }
    fn extended(&mut self, raw: &[u8], status: u16) -> Result<Option<Message>, Kind> {
        if raw.u32_at(8) != 16 {
            return self.table(raw, status);
        }
        let on = raw.u32_at(12);
        if raw.u32_at(0) != wire::EXTENDED as u32
            || raw.u32_at(4) != 2
            || on > 1
            || raw[16..].iter().any(|b| *b != 0)
            || self.config.version.is_none_or(|v| v < 3)
        {
            return Err(Kind::Invalid);
        }
        if status == 0 {
            self.kill = Some(on == 1);
        }
        Ok(Some(Message::Kill(u32::from(status))))
    }
    fn table(&mut self, raw: &[u8], status: u16) -> Result<Option<Message>, Kind> {
        if raw.len() != wire::EXTENDED
            || raw.u32_at(0) != wire::EXTENDED as u32
            || raw.u32_at(4) != 2
            || raw.u32_at(8) != 13
        {
            return Err(Kind::Invalid);
        }
        let op = raw.u32_at(12);
        let n = usize::from(raw[16]);
        let m = usize::from(raw[17]);
        if op > 2 || n > 16 || m > 32 || n == 0 || raw[18..20] != [0, 0] {
            return Err(Kind::Invalid);
        }
        for i in 0..n {
            let at = 20 + 12 * i;
            if raw[at + 1..at + 4] != [0; 3] || usize::from(raw[at]) >= n {
                return Err(Kind::Invalid);
            }
        }
        if raw[20 + 12 * n..wire::MAP_START]
            .iter()
            .chain(&raw[wire::MAP_START + 2 * m..])
            .any(|&b| b != 0)
        {
            return Err(Kind::Invalid);
        }
        if op == 2 {
            return Ok(Some(Message::Test(u32::from(status))));
        }
        if status == 0 {
            self.partition = (op == 1).then(|| raw.to_vec());
        }
        Ok(Some(Message::Partition(u32::from(status))))
    }
    fn vote(&mut self, raw: &[u8], status: u16) -> Result<Vec<u8>, Kind> {
        let message = qmi::Message::parse(raw).map_err(|_| Kind::Invalid)?;
        let v = Vote::parse(message).map_err(|_| Kind::Invalid)?;
        let result = if status == 0 {
            self.voted = v.0;
            Status::OK
        } else {
            Status::failure(status)
        };
        let mut bytes = vec![0; pgs::REPLY];
        pgs::respond(&mut bytes, message.header, result).map_err(|_| Kind::Invalid)?;
        Ok(bytes)
    }
    /// Process a published command and queue its response, if any.
    pub fn process(&mut self, raw: &[u8]) -> Result<(), Kind> {
        let fault = self.fault.take();
        let code = if let Some(Fault::Reject(n)) = fault {
            n
        } else {
            0
        };
        let response = match self.config.service {
            Service::Compute => {
                let msg = if raw.len() == wire::EXTENDED {
                    self.extended(raw, code)?
                } else {
                    self.command(raw)?
                };
                msg.map(|v| inbound(v).to_vec())
            }
            Service::Power => Some(self.vote(raw, code)?),
        };
        self.received.push(raw.to_vec());
        if let Some(mut bytes) = response {
            match fault {
                Some(Fault::Missing) => return Ok(()),
                Some(Fault::Short) => bytes.truncate(4),
                Some(Fault::Stale) => {
                    let mut old = bytes.clone();
                    old[1] ^= 1;
                    self.queue.push_back(old);
                }
                _ => (),
            }
            self.queue.push_back(bytes);
        }
        Ok(())
    }
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.access()?;
        if self.config.busy != 0 {
            self.config.busy -= 1;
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
/// Build one incoming resource-manager frame.
pub fn inbound(msg: Message) -> [u8; wire::RX] {
    let mut frame = [0; wire::RX];
    let (feature, value): (u32, u32) = match msg {
        Message::L3(khz) => (1, khz),
        Message::Kill(status) => (17, status),
        Message::Latency(q) => {
            let flag = match q {
                Latency::Enable(end) => {
                    frame[8..16].copy_from_slice(&end.to_le_bytes());
                    1
                }
                Latency::Disable => 2,
                Latency::Ignore => 0,
            };
            (2, flag)
        }
        Message::Limit(c) => (5, c as u32),
        Message::Activity => (7, 1),
        Message::Corner(c) => (9, c as u32),
        Message::Version(v) => (12, v),
        Message::Partition(n) => (14, n),
        Message::Test(n) => (15, n),
    };
    frame[..4].copy_from_slice(&feature.to_le_bytes());
    frame[4..8].copy_from_slice(&value.to_le_bytes());
    frame[16..].copy_from_slice(&(wire::RX as u32).to_le_bytes());
    frame
}
/// Generate a valid system monitor power feature.
pub fn feature(power: Power) -> [u8; stats::BYTES] {
    let mut data = [0; stats::BYTES];
    let header = (u32::from(stats::FEATURE) << 28)
        | ((stats::BYTES as u32) << 16)
        | u32::from(power.version);
    let words = core::iter::once(header)
        .chain(power.clocks)
        .chain(power.active)
        .chain([power.collapse, power.island]);
    for (dst, value) in data.as_chunks_mut::<4>().0.iter_mut().zip(words) {
        dst.copy_from_slice(&value.to_le_bytes());
    }
    data
}
/// Local resources and vote history.
#[derive(Default)]
pub struct Host {
    /// Free-running shared counter, set by the simulation.
    pub tick: u64,
    /// Applied latency requests.
    pub latency: Vec<Option<u32>>,
    /// L3 clock requests.
    pub l3: Vec<Option<u32>>,
    /// Applied NPU limits.
    pub limit: Vec<Option<Corner>>,
    /// Fail the next vote.
    pub fail: Option<Kind>,
}
impl Host {
    fn check(&mut self) -> Result<(), Kind> {
        if let Some(k) = self.fail.take() {
            Err(k)
        } else {
            Ok(())
        }
    }
}
impl Resources for Host {
    type Error = Kind;
    fn counter(&self) -> u64 {
        self.tick
    }
    fn latency(&mut self, value: Option<u32>) -> Result<(), Kind> {
        self.check()?;
        self.latency.push(value);
        Ok(())
    }
    fn l3(&mut self, value: Option<u32>) -> Result<(), Kind> {
        self.check()?;
        self.l3.push(value);
        Ok(())
    }
    fn limit(&mut self, value: Option<Corner>) -> Result<(), Kind> {
        self.check()?;
        self.limit.push(value);
        Ok(())
    }
}
