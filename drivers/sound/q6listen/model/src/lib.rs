//! LSM firmware peer with session-local module parameters and mapped
//! DMA capture. Allocate windows on the same simulator bus as [`Port`].
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod remote;
use apr::Header;
use hw::Kind;
use ipc::Packet;
use q6::lsm::{Session, opcode};
pub use qcom_apr_model::service::{Fault, ModelConfig};
use qcom_apr_model::service::{Peer, event};
pub use remote::{Audio, Remote};
use sim::{Ctx, Device, Sim, Width};
/// Synthetic firmware and APR endpoint.
pub struct Model {
    /// Request log, response timing and fault injection.
    pub link: Peer,
    /// Last custom topology bytes submitted to the common service.
    pub topologies: Vec<u8>,
    sessions: [Remote; Session::COUNT as usize],
    next: u32,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Start a listening service with no active sessions.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            link: Peer::new(cfg),
            sessions: core::array::from_fn(|_| Remote::default()),
            topologies: Vec::new(),
            next: 1,
        }
    }
    /// Current APR acknowledgments and remaining stalls.
    pub const fn config(&self) -> ModelConfig {
        self.link.config()
    }
    /// Affect the next command carrying this opcode.
    pub fn inject(&mut self, opcode: u32, fault: Fault) {
        self.link.inject(opcode, fault);
    }
    /// Permanently remove this endpoint through the APR peer’s [`sim::Presence`].
    pub fn vanish(&mut self) {
        self.link.vanish();
    }
    /// Inspect the selected remote session.
    pub fn session(&self, s: Session) -> &Remote {
        &self.sessions[usize::from(s.id() - 1)]
    }
    /// Select the handle returned by the next map command.
    pub fn next_handle(&mut self, handle: u32) {
        self.next = handle;
    }
    /// Add a sample block to the remote look-ahead FIFO.
    pub fn audio(&mut self, s: Session, audio: Audio) {
        self.sessions[usize::from(s.id() - 1)]
            .audio
            .push_back(audio);
    }
    /// Queue a timestamped positive detection event for a running session.
    pub fn detect(&mut self, s: Session, timestamp: u64, metadata: &[u8]) {
        let remote = &mut self.sessions[usize::from(s.id() - 1)];
        assert!(remote.active);
        remote.detected = true;
        let mut body = timestamp.to_le_bytes().to_vec();
        body.extend([2, u8::try_from(metadata.len()).unwrap()]);
        body.extend(metadata);
        self.event(s, opcode::DETECTION_V3, &body);
    }
    /// Queue an arbitrary service notification.
    pub fn event(&mut self, s: Session, op: u32, body: &[u8]) {
        let request = Header::adsp(apr::service::LSM, s.port(), s.port(), 0, op);
        self.link.push(&event(request, op, body));
    }
    /// Serve one request using the supplied DMA bus.
    pub fn send(&mut self, cx: &mut Ctx, bytes: &[u8]) -> Result<bool, Kind> {
        self.link.send(bytes, |packet| {
            let s = remote::route(packet.header)?;
            self.sessions[usize::from(s.id() - 1)].execute(
                cx,
                packet,
                &mut self.next,
                &mut self.topologies,
            )
        })
    }
    /// Synchronous single-reply adapter for GLINK transport tests.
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
/// APR endpoint bound to the same simulator as the DMA windows.
pub struct Port<'a>(pub &'a Sim<Model>);
impl Packet for Port<'_> {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.0.with_device(|m, cx| m.send(cx, bytes))
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.0.with_device(|m, _| m.link.receive(dst))
    }
}
