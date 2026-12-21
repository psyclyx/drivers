//! In-process CVD firmware peer. Each host APR port has its own
//! dynamic handles, module configuration and DMA windows. Memory must
//! be allocated in the same simulator bus passed to [`Model::send`].
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod service;
use apr::Header;
use hw::Kind;
use ipc::Packet;
use q6::voice::{Packet as Media, Service, Version, opcode as op};
pub use qcom_apr_model::service::Fault;
use qcom_apr_model::service::{Peer, Response, event};
pub use service::Session;
use sim::{Ctx, Device, Sim, Width};
use std::collections::BTreeMap;
/// CVD API revision and APR service link.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Reported firmware version.
    pub version: Version,
    /// APR acknowledgment and timing profile.
    pub link: qcom_apr_model::service::ModelConfig,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: Version::V24,
            link: qcom_apr_model::service::ModelConfig::default(),
        }
    }
}
/// Simulated CVD link and remote sessions.
pub struct Model {
    /// Negotiated firmware revision.
    pub version: Version,
    /// Timing, fault injection and request history.
    pub link: Peer,
    sessions: BTreeMap<u16, Session>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Start a CVD endpoint with no sessions.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            version: cfg.version,
            link: Peer::new(cfg.link),
            sessions: BTreeMap::new(),
        }
    }
    /// Current service version, acknowledgments and remaining stalls.
    pub const fn config(&self) -> ModelConfig {
        ModelConfig {
            version: self.version,
            link: self.link.config(),
        }
    }
    /// Affect the next command carrying this opcode.
    pub fn inject(&mut self, opcode: u32, fault: Fault) {
        self.link.inject(opcode, fault);
    }
    /// Permanently remove this endpoint through the APR peer’s [`sim::Presence`].
    pub fn vanish(&mut self) {
        self.link.vanish();
    }
    /// Firmware state for one application port.
    pub fn session(&self, port: u16) -> &Session {
        &self.sessions[&port]
    }
    /// Emit a notification from the live remote service.
    pub fn event(&mut self, port: u16, service: Service, opcode: u32, body: &[u8]) {
        let handle = self.sessions[&port].handle(service);
        let req = Header::adsp(service as u8, port, handle, 0, opcode);
        self.link.push(&event(req, opcode, body));
    }
    /// Deliver an uplink packet using the active exchange mode.
    pub fn encode(&mut self, cx: &mut Ctx, port: u16, packet: Media<'_>) {
        let (opcode, body) = self.sessions.get_mut(&port).unwrap().encode(cx, packet);
        self.event(port, Service::Stream, opcode, &body);
    }
    /// Ask for a downlink packet.
    pub fn request(&mut self, port: u16) {
        let opcode = if self.sessions[&port].shared() {
            op::OOB_REQUEST
        } else {
            op::REQUEST
        };
        self.event(port, Service::Stream, opcode, &[]);
    }
    /// Emit a first host PCM tick. Subsequent ticks accompany buffer returns.
    pub fn tick_pcm(&mut self, port: u16, path: q6::voice::Direction, rate: u16, bytes: u16) {
        let mut body = vec![0; 32];
        body[..4].copy_from_slice(&path.tap().to_le_bytes());
        body[4] = 4;
        body[26..28].copy_from_slice(&bytes.to_le_bytes());
        body[28..30].copy_from_slice(&rate.to_le_bytes());
        body[30] = 1;
        self.event(port, Service::Processor, op::NOTIFY, &body);
    }
    /// Receive one request. The supplied bus owns all referenced areas.
    pub fn send(&mut self, cx: &mut Ctx, data: &[u8]) -> Result<bool, Kind> {
        self.link.send(data, |packet| {
            self.sessions
                .entry(packet.header.source.port)
                .or_default()
                .execute(cx, packet, self.version)
        })
    }
    /// Receive the next datagram.
    pub fn receive(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.link.receive(dst)
    }
    /// Synchronous one-response adapter for external transport models.
    pub fn exchange(&mut self, cx: &mut Ctx, bytes: &[u8]) -> Option<Vec<u8>> {
        self.send(cx, bytes).ok()?.then(|| self.link.pop())?
    }
}
impl Device for Model {
    fn mmio_read(&mut self, _: &mut Ctx, _: usize, width: Width) -> u64 {
        width.mask()
    }
    fn mmio_write(&mut self, _: &mut Ctx, _: usize, _: Width, _: u64) {}
    fn irq_asserted(&self) -> bool {
        self.link.ready()
    }
}
/// A packet endpoint over the same simulator that allocated the DMA buffers.
pub struct Port<'a>(pub &'a Sim<Model>);
impl Packet for Port<'_> {
    type Error = Kind;
    fn try_send(&mut self, data: &[u8]) -> Result<bool, Kind> {
        self.0.with_device(|m, cx| m.send(cx, data))
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.0.with_device(|m, _| m.receive(dst))
    }
}
