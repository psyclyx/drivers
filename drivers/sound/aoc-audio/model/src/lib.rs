//! In-memory AoC audio service. Firmware-side controls use a queue.
//! Each DMA ring can also be exercised independently through [`Ring`].
#![forbid(unsafe_code)]
use aoc_audio::{
    Command, Service,
    command::{input as i, output as o},
};
use aoc_command::{HEADER, Kind as Type, Packet as Message};
use hw::Kind;
use ipc::{Occupancy, Packet, Stream};
use sim::Presence;
use std::collections::{BTreeMap, VecDeque};
mod detector;
mod firmware;
mod paths;
mod processing;
pub use detector::{Detector, Input};
pub use paths::{Paths, Usb};

/// One service endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Queue identity.
    pub service: Service,
    /// Host send attempts rejected initially.
    pub busy: usize,
    /// Empty polls before each response.
    pub latency: usize,
}

impl ModelConfig {
    /// Uncontended queue for immediate command processing.
    pub const fn new(service: Service) -> Self {
        Self {
            service,
            busy: 0,
            latency: 0,
        }
    }
}
/// One-shot firmware condition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Command rejected without applying it.
    Status(i16),
    /// Four-byte firmware error.
    Short(i32),
    /// Process the command but drop the reply.
    Missing,
    /// Send a stale response before the real response.
    Stale,
    /// Change the response ID.
    WrongId,
    /// Corrupt the first payload byte.
    Selector,
    /// Flip reply payload bits at one offset (for full-width selector tests).
    Corrupt(usize, u8),
    /// Truncate the payload without updating the header.
    Length,
    /// Return an acknowledgement without a body.
    Empty,
    /// Remove the service at send time.
    Gone,
    /// Malformed request on the transport.
    Before,
}

/// Control request history.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Request {
    /// Request type.
    pub cmd: Command,
    /// Sequence number.
    pub counter: u8,
    /// Packed payload.
    pub body: Vec<u8>,
}
/// One audio control queue. Uses independent state for dynamic source
/// masks and keyed parameter storage. Unmodeled controls are logged and
/// acknowledged.
pub struct Model {
    cfg: ModelConfig,
    present: Presence,
    pending: VecDeque<Vec<u8>>,
    busy: usize,
    latency: usize,
    fault: Option<(Option<Command>, Fault)>,
    /// Received commands in order.
    pub history: Vec<Request>,
    /// Independent signal paths and processing controls.
    pub paths: Paths,
    /// Running playback sources as a bitmask.
    pub sources: u16,
    /// Bound source masks by sink.
    pub sinks: [u16; 5],
    /// Enabled PDM channels.
    pub power: u8,
    /// Sidetone volume, stage count and mic selector in wire order.
    pub sidetone: [i8; 3],
    /// Selected left and right linear gains.
    pub gains: [i32; 2],
    /// Recording processor source.
    pub input: Option<u8>,
    /// Ultrasonic processor active.
    pub ultrasonic: bool,
    /// AP normal, raw and mmap tap state.
    pub taps: u8,
    /// Gapless session state.
    pub gapless: bool,
    /// Call bitmask for modem, VoIP and RTP.
    pub calls: u8,
    /// Decoded frames.
    pub frames: u64,
    /// Total rendered samples.
    pub samples: u64,
    /// Samples currently queued.
    pub queued: u64,
    /// Firmware-visible microphone clock.
    pub clock_hz: u32,
    /// Ambient, hotword and media recognition state.
    pub recognition: Input,
    /// Exposure monitoring state.
    pub monitoring: bool,
    /// Current MEL timestamp.
    pub timestamp: u64,
    /// IEEE binary32 values reported in the next MEL query.
    pub levels: Vec<u32>,
    /// Raw DSP identifier.
    pub identity: [u8; 64],
    parameters: BTreeMap<(u8, u8, u32), u8>,
    params: BTreeMap<[u8; 6], [u8; 4]>,
    values: BTreeMap<(u16, u8), Vec<u8>>,
}
impl Model {
    /// Create a newly available service.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            present: Presence::new(0),
            pending: VecDeque::new(),
            busy: cfg.busy,
            latency: 0,
            fault: None,
            history: Vec::new(),
            paths: Paths::default(),
            sources: 0,
            sinks: [0; 5],
            power: 0,
            sidetone: [-96, 1, 0],
            gains: [0; 2],
            input: None,
            ultrasonic: false,
            taps: 0,
            gapless: false,
            calls: 0,
            frames: 0,
            samples: 0,
            queued: 0,
            clock_hz: 3_072_000,
            recognition: Input::default(),
            monitoring: false,
            timestamp: 0,
            levels: Vec::new(),
            identity: [0; 64],
            parameters: BTreeMap::new(),
            params: BTreeMap::new(),
            values: BTreeMap::new(),
        }
    }
    /// Configuration supplied at creation.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject at the next command.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some((None, fault));
    }
    /// Inject at the next matching command.
    pub fn inject_on(&mut self, cmd: Command, fault: Fault) {
        self.fault = Some((Some(cmd), fault));
    }
    /// Add unsolicited data to the receive queue.
    pub fn push(&mut self, bytes: &[u8]) {
        self.pending.push_back(bytes.to_vec());
    }
    /// Remove this service.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
    fn check(&self) -> Result<(), Kind> {
        if self.present.is_present() {
            Ok(())
        } else {
            Err(Kind::Gone)
        }
    }
}
impl Model {
    /// Transmit a command with access to the remote DMA view. Required
    /// for out-of-band processing parameter commands.
    pub fn send_on(&mut self, bus: &mut sim::Bus, bytes: &[u8]) -> Result<bool, Kind> {
        self.submit(bytes, Some(bus))
    }
    fn submit(&mut self, bytes: &[u8], bus: Option<&mut sim::Bus>) -> Result<bool, Kind> {
        self.check()?;
        if self.busy != 0 {
            self.busy -= 1;
            return Ok(false);
        }
        let p = Message::parse(bytes).map_err(|_| Kind::Invalid)?;
        if p.header.kind != Type::Command || p.header.reply != 0 {
            return Err(Kind::Invalid);
        }
        let cmd = Command::lookup(self.cfg.service, p.header.id).ok_or(Kind::Unsupported)?;
        let cmd = if cmd == i::MIC_LOOPBACK_STOP && p.payload.len() == 1 {
            i::MIC_LOOPBACK_STOP_RATE
        } else {
            cmd
        };
        if p.payload.len() != usize::from(cmd.size) {
            return Err(Kind::Invalid);
        }
        let fault = if self
            .fault
            .is_some_and(|(target, _)| target.is_none_or(|k| k == cmd))
        {
            self.fault.take().map(|(_, v)| v)
        } else {
            None
        };
        match fault {
            Some(Fault::Gone) => {
                self.vanish();
                return Err(Kind::Gone);
            }
            Some(Fault::Before) => return Err(Kind::Device),
            _ => {}
        }
        self.history.push(Request {
            cmd,
            counter: p.header.counter,
            body: p.payload.to_vec(),
        });
        self.latency = self.cfg.latency;
        let mut b = bytes.to_vec();
        match fault {
            Some(Fault::Status(n)) => b[6..8].copy_from_slice(&n.to_le_bytes()),
            Some(Fault::Short(n)) => b = n.to_le_bytes().to_vec(),
            _ => {
                if !self.process(cmd, &mut b[HEADER..], bus) {
                    b[6..8].copy_from_slice(&(-22_i16).to_le_bytes());
                }
                match fault {
                    Some(Fault::Missing) => return Ok(true),
                    Some(Fault::Stale) => {
                        let mut old = b.clone();
                        old[1] = old[1].wrapping_sub(1);
                        self.pending.push_back(old);
                    }
                    Some(Fault::WrongId) => b[4] ^= 0x80,
                    Some(Fault::Selector) if b.len() > HEADER => b[HEADER] ^= 1,
                    Some(Fault::Corrupt(at, mask)) => {
                        if let Some(byte) = b[HEADER..].get_mut(at) {
                            *byte ^= mask;
                        }
                    }
                    Some(Fault::Length) => {
                        b.pop();
                    }
                    Some(Fault::Empty) => {
                        b.truncate(HEADER);
                        b[2..4].copy_from_slice(&(HEADER as u16).to_le_bytes());
                    }
                    _ => {}
                }
            }
        }
        self.pending.push_back(b);
        Ok(true)
    }
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.submit(bytes, None)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.check()?;
        if self.latency != 0 {
            self.latency -= 1;
            return Ok(None);
        }
        let Some(b) = self.pending.front() else {
            return Ok(None);
        };
        let n = b.len();
        bytes.get_mut(..n).ok_or(Kind::Invalid)?.copy_from_slice(b);
        self.pending.pop_front();
        Ok(Some(n))
    }
}
/// Duplex PCM rings with explicit firmware production and consumption.
pub struct Ring {
    present: Presence,
    cap: usize,
    input: VecDeque<u8>,
    output: VecDeque<u8>,
    lost: u32,
    /// Maximum bytes per transport call.
    pub limit: usize,
    /// Output consumed on each occupancy query.
    pub advance: usize,
}
impl Ring {
    /// Empty rings of equal capacity.
    pub fn new(capacity: usize) -> Self {
        Self {
            present: Presence::new(0),
            cap: capacity,
            input: VecDeque::new(),
            output: VecDeque::new(),
            lost: 0,
            limit: usize::MAX,
            advance: 0,
        }
    }
    /// Add a capture period, replacing unread bytes on overrun.
    pub fn produce(&mut self, bytes: &[u8]) {
        self.input.extend(bytes);
        let extra = self.input.len().saturating_sub(self.cap);
        self.input.drain(..extra);
        self.lost = self
            .lost
            .saturating_add(u32::try_from(extra).unwrap_or(u32::MAX));
    }
    /// Decode the next requested playback bytes.
    pub fn consume(&mut self, n: usize) -> Vec<u8> {
        self.output.drain(..n.min(self.output.len())).collect()
    }
    /// Disappear from service discovery.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
    fn check(&self) -> Result<(), Kind> {
        if self.present.is_present() {
            Ok(())
        } else {
            Err(Kind::Gone)
        }
    }
}
impl Stream for Ring {
    type Error = Kind;
    fn occupancy(&mut self) -> Result<Occupancy, Kind> {
        self.check()?;
        self.output.drain(..self.advance.min(self.output.len()));
        Ok(Occupancy {
            readable: self.input.len(),
            writable: self.cap - self.output.len(),
            lost: self.lost,
        })
    }
    fn try_write(&mut self, bytes: &[u8]) -> Result<usize, Kind> {
        self.check()?;
        let n = bytes
            .len()
            .min(self.cap - self.output.len())
            .min(self.limit);
        self.output.extend(&bytes[..n]);
        Ok(n)
    }
    fn try_read(&mut self, bytes: &mut [u8]) -> Result<usize, Kind> {
        self.check()?;
        let n = bytes.len().min(self.input.len()).min(self.limit);
        if n != 0 {
            self.lost = 0;
        }
        for (dst, byte) in bytes.iter_mut().zip(self.input.drain(..n)) {
            *dst = byte;
        }
        Ok(n)
    }
}
