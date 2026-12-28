//! In-process ADSP audio services on a simulated DMA bus. The packet
//! adapter can inject delay, loss, stale messages, reordering, explicit
//! rejection, malformed responses and asynchronous subsystem reset.
//! Modeled memory must come from the same [`Sim`] as the service.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use apr::{Header, Kind as Message, Packet as Frame, domain, service};
use hw::Kind;
use ipc::Packet;
use q6::{
    Direction, Service, afe, asm, avcs,
    memory::{Region, opcodes},
};
use sim::{Ctx, Device, Presence, Sim, Width};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
mod bluetooth;
mod device;
mod digital;
mod matrix;
pub use matrix::Mixer;
mod proxy;
pub use proxy::Playing;
mod serial;
mod stream;
pub use stream::{Phase, Remote};
/// Independent synthetic clock IDs and a pair of hardware blocks for
/// tests with the LPASS manager. Override physical aliases or rate IDs
/// in the returned array for providers that share sources.
pub fn clock_sources() -> [(lpass_clock::Clock, q6audio::Source); lpass_clock::Clock::ORDER.len()] {
    use lpass_clock::Clock;
    use q6audio::Source;
    Clock::ORDER.map(|clock| {
        let source = match clock {
            Clock::Macro => Source::Hardware(afe::Block::Macro),
            Clock::Audio => Source::Hardware(afe::Block::Digital),
            _ => Source::Rate(afe::Clock::internal(clock as u32, 12_288_000)),
        };
        (clock, source)
    })
}
/// Audio firmware and transport behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Initial rejected send attempts.
    pub busy: usize,
    /// Empty receive polls before each reply.
    pub latency: usize,
    /// State requests before readiness.
    pub starting: usize,
    /// Ready state word.
    pub state: u32,
    /// Answer state requests with an event, like SM4350 firmware.
    pub events: bool,
    /// Emit RSP_ACCEPTED before each result.
    pub accepted: bool,
    /// Hold DMA notifications for explicit release.
    pub hold_data: bool,
    /// Delay EOS render completions independently from DMA handbacks.
    pub hold_rendered: bool,
    /// ADSP version returned by AVCS.
    pub build: avcs::Build,
    /// AVCS API level. Version five loads modules dynamically.
    pub core_api: u32,
    /// Audio front end API. Version three adds 32-channel maps.
    pub afe_api: u32,
    /// Audio stream manager API.
    pub asm_api: u32,
    /// Audio device manager API.
    pub adm_api: u32,
    /// Voice processor API.
    pub cvp_api: u32,
    /// Listen stream manager API.
    pub lsm_api: u32,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            busy: 0,
            latency: 0,
            starting: 0,
            state: 5,
            events: false,
            accepted: false,
            hold_data: false,
            hold_rendered: false,
            build: avcs::Build {
                major: 4,
                minor: 2,
                branch: 0,
                subbranch: 1,
            },
            core_api: 5,
            afe_api: 3,
            asm_api: 2,
            adm_api: 3,
            cvp_api: 2,
            lsm_api: 3,
        }
    }
}
/// One-shot condition applied to a matching command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Reject with an APR basic result before execution.
    Reject(u32),
    /// Process but lose the response.
    Missing,
    /// Emit a mismatched token and then the correct reply.
    Stale,
    /// Return an all-zero service payload.
    Zero,
    /// Shorten the packet after framing.
    Length,
    /// Return an empty service response.
    Payload,
    /// Corrupt an address in a DMA completion.
    Address,
    /// Corrupt the capture sequence.
    Sequence,
    /// Report a capture larger than the submitted buffer.
    Size,
    /// Signal a restart instead of a reply.
    Reset,
    /// Backpressure on one matching transmission without execution.
    Blocked,
    /// Remove the transport during send.
    Gone,
}

/// Published request history item.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Request {
    /// Decoded APR header.
    pub header: Header,
    /// Exact AVS bytes.
    pub payload: Vec<u8>,
}

const INVALID: u32 = 2;
const UNSUPPORTED: u32 = 3;
const NOT_READY: u32 = 10;
const BUSY: u32 = 12;
type Response<T> = Result<T, u32>;
fn get<const N: usize>(b: &[u8], off: usize) -> Response<[u8; N]> {
    b.get(off..)
        .and_then(<[u8]>::first_chunk::<N>)
        .copied()
        .ok_or(INVALID)
}
fn half(b: &[u8], off: usize) -> Response<u16> {
    Ok(u16::from_le_bytes(get(b, off)?))
}
fn word(b: &[u8], off: usize) -> Response<u32> {
    Ok(u32::from_le_bytes(get(b, off)?))
}
fn addr(b: &[u8], off: usize) -> Response<u64> {
    Ok(u64::from_le_bytes(get(b, off)?))
}
fn words(v: &[u32]) -> Vec<u8> {
    v.iter().flat_map(|n| n.to_le_bytes()).collect()
}
fn encode(h: Header, data: &[u8]) -> Vec<u8> {
    let mut b = vec![0; apr::HEADER + data.len()];
    h.encode(&mut b, data).expect("bounded AVS packet");
    b
}
enum Answer {
    Basic,
    Reply(u32, Vec<u8>),
    Event(u32, Vec<u8>),
}
fn basic(h: Header, status: u32) -> Vec<u8> {
    let mut response = vec![0; apr::HEADER + 8];
    h.result(&mut response, status).expect("basic response");
    response
}
fn answer(h: Header, reply: Response<Answer>) -> Vec<u8> {
    match reply {
        Err(status) => basic(h, status),
        Ok(Answer::Basic) => basic(h, 0),
        Ok(Answer::Reply(op, data)) => encode(h.response(op), &data),
        Ok(Answer::Event(op, data)) => encode(
            Header {
                kind: Message::Event,
                ..h.response(op)
            },
            &data,
        ),
    }
}
type ParameterKey = (u8, u16, u32, u16, u32);
/// ADSP endpoint with inspectable clocks, maps, routes and DMA output.
pub struct Model {
    config: ModelConfig,
    present: Presence,
    gone_at: Option<usize>,
    fault: Option<(Option<u32>, usize, Fault)>,
    replies: VecDeque<Vec<u8>>,
    held: Vec<Vec<u8>>,
    delay: usize,
    next: u32,
    parameters: BTreeMap<ParameterKey, Vec<u8>>,
    /// Total send and receive attempts.
    pub accesses: usize,
    /// Well-formed reply and event headers consumed by the host.
    pub responses: Vec<Header>,
    /// Commands accepted in transmission order.
    pub requests: Vec<Request>,
    /// Map handle to service and regions.
    pub maps: BTreeMap<u32, (u8, Vec<Region>)>,
    /// Physical LPASS block ID and active vote handle.
    pub votes: BTreeMap<u32, u32>,
    /// Clock ID to frequency in hertz.
    pub clocks: BTreeMap<u32, u32>,
    clock_users: BTreeMap<u32, u32>,
    /// Legacy port clock requests in hertz.
    pub legacy_clocks: BTreeMap<u16, u32>,
    /// Last AFE device configuration for each physical port.
    pub configured: BTreeMap<u16, Vec<u8>>,
    modules: BTreeMap<u64, (u32, u32)>,
    /// Ordered global codec field records for the current setup.
    pub codec_fields: Vec<[u8; 20]>,
    /// The codec enumeration and register initialization completed.
    pub codec_initialized: bool,
    /// Active microphone detection controls, by port and source.
    pub detection: BTreeSet<(u16, u16)>,
    /// Current AFE proxy subscriptions.
    pub proxies: BTreeSet<u16>,
    /// DTMF generation on active playback ports.
    pub tones: BTreeMap<u16, Playing>,
    /// AFE source and destination to active loopback mode.
    pub paths: BTreeMap<(u16, u16), u16>,
    /// Last gain per TX and RX port pair.
    pub gains: BTreeMap<(u16, u16), u16>,
    events: BTreeMap<(u16, u32), Header>,
    sampled: BTreeSet<u16>,
    /// Measured drift injected by port, in microseconds.
    pub drift: BTreeMap<u16, i32>,
    /// S/PDIF status on channels A and B after applying all masks.
    pub statuses: BTreeMap<u16, [[u8; 24]; 2]>,
    /// Active AFE devices.
    pub running: BTreeSet<u16>,
    /// COPP ID to owning AFE port.
    pub processors: BTreeMap<u16, u16>,
    /// Matrix and session to associated COPP IDs.
    pub routes: BTreeMap<(u32, u16), Vec<u16>>,
    levels: BTreeMap<u16, Vec<u32>>,
    /// Live ASM streams indexed by APR port.
    pub streams: BTreeMap<u16, Remote>,
    /// Deterministic capture source. Zero-fill if no input was provided.
    pub input: VecDeque<u8>,
    /// Audio bytes consumed by simulated playback.
    pub output: Vec<u8>,
}
impl Model {
    /// Construct a newly available service.
    pub fn new(config: ModelConfig) -> Self {
        Self {
            config,
            present: Presence::new(0),
            gone_at: None,
            fault: None,
            replies: VecDeque::new(),
            held: Vec::new(),
            delay: 0,
            next: 1,
            parameters: BTreeMap::new(),
            accesses: 0,
            responses: Vec::new(),
            requests: Vec::new(),
            maps: BTreeMap::new(),
            votes: BTreeMap::new(),
            clocks: BTreeMap::new(),
            clock_users: BTreeMap::new(),
            legacy_clocks: BTreeMap::new(),
            modules: BTreeMap::new(),
            configured: BTreeMap::new(),
            codec_fields: Vec::new(),
            codec_initialized: false,
            detection: BTreeSet::new(),
            proxies: BTreeSet::new(),
            tones: BTreeMap::new(),
            paths: BTreeMap::new(),
            gains: BTreeMap::new(),
            events: BTreeMap::new(),
            sampled: BTreeSet::new(),
            drift: BTreeMap::new(),
            statuses: BTreeMap::new(),
            running: BTreeSet::new(),
            processors: BTreeMap::new(),
            routes: BTreeMap::new(),
            streams: BTreeMap::new(),
            levels: BTreeMap::new(),
            input: VecDeque::new(),
            output: Vec::new(),
        }
    }
    /// Simulate a complete subsystem reset and transport reconnection.
    pub fn reset(&mut self) {
        *self = Self::new(self.config);
    }
    /// Current transport behavior.
    pub fn config(&mut self) -> &mut ModelConfig {
        &mut self.config
    }
    /// Inject a condition into the next request.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some((None, 0, fault));
    }
    /// Inject a condition into the next command with this opcode.
    pub fn inject_on(&mut self, opcode: u32, fault: Fault) {
        self.inject_after(opcode, 0, fault);
    }
    /// Apply a fault after skipping this many matching commands.
    pub fn inject_after(&mut self, opcode: u32, skip: usize, fault: Fault) {
        self.fault = Some((Some(opcode), skip, fault));
    }
    /// Vanish on a one-based transport access.
    pub fn vanish_at(&mut self, access: usize) {
        self.gone_at = Some(access);
    }
    /// Remove the packet endpoint.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
    /// Prepend a foreign or malformed datagram to the next response.
    pub fn push(&mut self, packet: &[u8]) {
        self.replies.push_back(packet.to_vec());
    }
    /// Number of held completion events.
    pub fn held(&self) -> usize {
        self.held.len()
    }
    /// Make one held DMA response visible, in any desired order.
    pub fn release(&mut self, index: usize) {
        self.replies.push_back(self.held.remove(index));
    }
    /// Generate an unsolicited ASM notification.
    pub fn notify(&mut self, id: asm::Stream, opcode: u32, payload: &[u8]) {
        let h = Header::adsp(service::ASM, id.port(), id.port(), 0, 0).response(opcode);
        self.replies.push_back(encode(
            Header {
                kind: Message::Event,
                ..h
            },
            payload,
        ));
    }
    /// Read a stored module parameter.
    pub fn parameter(&self, service: u8, port: u16, id: q6::Id) -> Option<&[u8]> {
        self.parameters
            .get(&(service, port, id.module, id.instance, id.parameter))
            .map(Vec::as_slice)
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
    fn handle(&mut self) -> u32 {
        let n = self.next;
        self.next = self.next.wrapping_add(1).max(1);
        n
    }
    /// Firmware descriptors returned by the model.
    pub fn firmware(&self) -> q6audio::Firmware {
        q6audio::Firmware {
            build: self.config.build,
            core: self.config.core_api,
            afe: self.config.afe_api,
            adm: self.config.adm_api,
            asm: self.config.asm_api,
            cvp: self.config.cvp_api,
            lsm: self.config.lsm_api,
        }
    }
    /// Synchronous single-reply adapter on an external DMA bus. Use
    /// with default transport limits and no queued unsolicited events.
    pub fn exchange(&mut self, cx: &mut Ctx, bytes: &[u8]) -> Option<Vec<u8>> {
        self.send(cx, bytes)
            .ok()?
            .then(|| self.replies.pop_front())?
    }
    /// Process one APR message using a caller-provided bus. This lets
    /// a remote transport model run the DSP on its own DMA aperture.
    pub fn send(&mut self, cx: &mut Ctx, data: &[u8]) -> Result<bool, Kind> {
        self.access()?;
        if self.config.busy > 0 {
            self.config.busy -= 1;
            return Ok(false);
        }
        let frame = Frame::parse(data).map_err(|_| Kind::Invalid)?;
        let h = frame.header;
        if h.source.domain != domain::APPS
            || h.destination.domain != domain::ADSP
            || h.source.service != h.destination.service
            || !matches!(h.kind, Message::Sequential | Message::NonSequential)
        {
            return Err(Kind::Invalid);
        }
        let fault = match self.fault {
            Some((op, skip, f)) if op.is_none_or(|o| o == h.opcode) => {
                if skip == 0 {
                    self.fault = None;
                    Some(f)
                } else {
                    self.fault = Some((op, skip - 1, f));
                    None
                }
            }
            _ => None,
        };
        if fault == Some(Fault::Blocked) {
            return Ok(false);
        }
        if fault == Some(Fault::Gone) {
            self.vanish();
            return Err(Kind::Gone);
        }
        self.requests.push(Request {
            header: h,
            payload: frame.payload.to_vec(),
        });
        if self.config.accepted {
            let accepted = encode(h.response(apr::RSP_ACCEPTED), &h.opcode.to_le_bytes());
            self.replies.push_back(accepted);
        }
        let response = if let Some(Fault::Reject(code)) = fault {
            Err(code)
        } else {
            self.execute(cx, h, frame.payload)
        };
        let mut b = answer(h, response);
        let capture = h.opcode == asm::ASM_DATA_CMD_READ_V2;
        let dma = capture
            || matches!(
                h.opcode,
                asm::ASM_DATA_CMD_WRITE_V2
                    | afe::AFE_PORT_DATA_CMD_RT_PROXY_PORT_READ_V2
                    | afe::AFE_PORT_DATA_CMD_RT_PROXY_PORT_WRITE_V2
            );
        match fault {
            Some(Fault::Missing) => return Ok(true),
            Some(Fault::Stale) => {
                let mut stale = b.clone();
                stale[12] ^= 0x80;
                self.replies.push_back(stale);
            }
            Some(Fault::Length) => {
                b.pop();
            }
            Some(Fault::Payload) => {
                b.truncate(apr::HEADER);
                b[2..4].copy_from_slice(&(apr::HEADER as u16).to_le_bytes());
            }
            Some(Fault::Zero) => b[apr::HEADER..].fill(0),
            Some(Fault::Address) if dma && b.len() >= apr::HEADER + 16 => {
                b[apr::HEADER + usize::from(capture) * 4] ^= 32;
            }
            Some(Fault::Size) if capture && b.len() >= apr::HEADER + 44 => {
                b[apr::HEADER + 16..apr::HEADER + 20].fill(0xff);
            }
            Some(Fault::Sequence) if capture && b.len() >= apr::HEADER + 44 => {
                b[apr::HEADER + 40] ^= 1;
            }
            Some(Fault::Reset) => {
                b = encode(
                    Header {
                        kind: Message::Event,
                        ..h.response(apr::RESET_EVENTS)
                    },
                    &[],
                );
            }
            _ => {}
        }
        if dma && self.config.hold_data
            || self.config.hold_rendered
                && matches!(h.opcode, asm::ASM_DATA_CMD_EOS | asm::ASM_DATA_CMD_EOS_V2)
        {
            self.held.push(b);
        } else {
            self.replies.push_back(b);
        }
        self.delay = self.config.latency;
        Ok(true)
    }
    /// Return one queued datagram, preserving it on a short buffer.
    pub fn receive(&mut self, b: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.access()?;
        if self.delay > 0 {
            self.delay -= 1;
            return Ok(None);
        }
        let Some(reply) = self.replies.front() else {
            return Ok(None);
        };
        let n = reply.len();
        b.get_mut(..n).ok_or(Kind::Invalid)?.copy_from_slice(reply);
        if let Ok(packet) = Frame::parse(reply) {
            self.responses.push(packet.header);
        }
        self.replies.pop_front();
        self.delay = self.config.latency;
        Ok(Some(n))
    }
    fn execute(&mut self, cx: &mut Ctx, h: Header, b: &[u8]) -> Response<Answer> {
        let svc = match h.destination.service {
            service::CORE => Service::Core,
            service::AFE => Service::Afe,
            service::ADM => Service::Adm,
            service::ASM => Service::Asm,
            service::LSM => Service::Lsm,
            _ => return Err(UNSUPPORTED),
        };
        let [map, response, unmap] = opcodes(svc);
        if h.opcode == map {
            let count = usize::from(half(b, 2)?);
            if count == 0 || b.len() != 8 + 12 * count {
                return Err(INVALID);
            }
            let mut regions = Vec::new();
            for r in b[8..].as_chunks::<12>().0 {
                let range = Region {
                    address: addr(r, 0)?,
                    bytes: word(r, 8)?,
                };
                range.check().map_err(|_| INVALID)?;
                regions.push(range);
            }
            let handle = self.handle();
            self.maps.insert(handle, (svc.id(), regions));
            return Ok(Answer::Reply(response, words(&[handle])));
        }
        if h.opcode == unmap {
            let handle = word(b, 0)?;
            if self.maps.get(&handle).is_none_or(|(s, _)| *s != svc.id()) {
                return Err(INVALID);
            }
            self.maps.remove(&handle);
            return Ok(Answer::Basic);
        }
        if let Some(response) = self.parameter_cmd(cx, h, b) {
            return response;
        }
        match (svc, h.opcode) {
            (Service::Core, avcs::modules::LOAD | avcs::modules::UNLOAD) => {
                self.dynamic(h.opcode, b)
            }
            (Service::Core, avcs::AVCS_CMD_ADSP_EVENT_GET_STATE) => {
                let value = if self.config.starting > 0 {
                    self.config.starting -= 1;
                    0
                } else {
                    self.config.state
                };
                let answer = if self.config.events {
                    Answer::Event
                } else {
                    Answer::Reply
                };
                Ok(answer(
                    avcs::AVCS_CMDRSP_ADSP_EVENT_GET_STATE,
                    words(&[value]),
                ))
            }
            (Service::Core, avcs::AVCS_CMD_GET_FWK_VERSION) => {
                let f = self.firmware();
                let build = f.build;
                Ok(Answer::Reply(
                    avcs::AVCS_CMDRSP_GET_FWK_VERSION,
                    words(&[
                        build.major,
                        build.minor,
                        build.branch,
                        build.subbranch,
                        6,
                        3,
                        f.core,
                        0,
                        4,
                        f.afe,
                        1,
                        7,
                        f.asm,
                        0,
                        8,
                        f.adm,
                        0,
                        u32::from(service::CVP),
                        f.cvp,
                        0,
                        u32::from(service::LSM),
                        f.lsm,
                        0,
                    ]),
                ))
            }
            (Service::Core, 0x0001_2923 | 0x0001_292a)
            | (Service::Afe, 0x0001_00f8)
            | (Service::Adm, 0x0001_0335)
            | (Service::Asm, 0x0001_0dbe) => {
                if word(b, 12)? != 0 {
                    self.range(svc.id(), word(b, 8)?, addr(b, 0)?, word(b, 12)?)?;
                }
                Ok(Answer::Basic)
            }
            (Service::Afe, _) => self.frontend(cx, h, b),
            (Service::Adm, _) => self.device(h, b),
            (Service::Asm, _) => self.stream(cx, h, b),
            _ => Err(UNSUPPORTED),
        }
    }
    fn range(&self, svc: u8, handle: u32, address: u64, bytes: u32) -> Response<()> {
        let (owner, regions) = self.maps.get(&handle).ok_or(INVALID)?;
        if *owner == svc
            && regions
                .iter()
                .any(|r| r.contains(Region { address, bytes }))
        {
            Ok(())
        } else {
            Err(INVALID)
        }
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Device for Model {
    fn tick(&mut self, cx: &mut Ctx) -> Option<hw::Instant> {
        self.expire(cx.now())
    }
    fn mmio_read(&mut self, _: &mut Ctx, _: usize, width: Width) -> u64 {
        width.mask()
    }
    fn mmio_write(&mut self, _: &mut Ctx, _: usize, _: Width, _: u64) {}
    fn irq_asserted(&self) -> bool {
        self.present.is_present() && !self.replies.is_empty()
    }
}
/// A packet endpoint backed by one simulator and its DMA bus.
pub struct Port<'a>(pub &'a Sim<Model>);
impl Packet for Port<'_> {
    type Error = Kind;
    fn try_send(&mut self, data: &[u8]) -> Result<bool, Kind> {
        self.0.with_device(|m, cx| m.send(cx, data))
    }
    fn try_recv(&mut self, b: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.0.with_device(|m, _| m.receive(b))
    }
}
