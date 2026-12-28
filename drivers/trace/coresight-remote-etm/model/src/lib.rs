//! Remote ETM firmware behind the common QMI test peer.
#![forbid(unsafe_code)]
use hw::Kind;
use ipc::Packet;
pub use ipc_model::radio::Mode as Fault;
use ipc_model::radio::{Peer, Service};
use qmi::{
    Message, ServiceResult, Status,
    coresight::{self, AssignEtr, AssignIds, SetEtm},
};

/// Initial firmware state.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// ETM output at service discovery.
    pub enabled: bool,
    /// Attempts blocked before the first request can be accepted.
    pub busy: usize,
}
/// Service-specific state.
pub struct Firmware {
    /// Last requested output applied by firmware.
    pub enabled: bool,
    /// Successfully applied commands.
    pub changes: Vec<bool>,
    /// Router assignments in order.
    pub routers: Vec<AssignEtr>,
    /// Source names with their trace IDs.
    pub ids: Vec<(Vec<u8>, Vec<u8>)>,
}
impl Service for Firmware {
    fn respond(&mut self, request: Message<'_>, dst: &mut [u8]) -> ServiceResult<usize> {
        let len = coresight::respond(dst, request.header, Status::OK)?;
        match request.header.id {
            coresight::ASSIGN_ETR => {
                self.routers.push(AssignEtr::parse(request)?);
                return Ok(len);
            }
            coresight::ASSIGN_IDS => {
                let v = AssignIds::parse(request)?;
                self.ids.push((v.name.to_vec(), v.ids.to_vec()));
                return Ok(len);
            }
            _ => {}
        }
        let SetEtm(enabled) = SetEtm::parse(request)?;
        self.enabled = enabled;
        self.changes.push(enabled);
        Ok(len)
    }
}
/// A dedicated packet endpoint.
pub struct Model {
    cfg: ModelConfig,
    /// Common QMI transport including its request history.
    pub peer: Peer<Firmware>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create the firmware and connected packet endpoint.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut peer = Peer::new(
            Firmware {
                enabled: cfg.enabled,
                changes: Vec::new(),
                routers: Vec::new(),
                ids: Vec::new(),
            },
            coresight::REPLY,
        );
        peer.busy = cfg.busy;
        Self { cfg, peer }
    }
    /// Initial configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject a transport or service fault.
    pub fn inject(&mut self, f: Fault) {
        self.peer.next = f;
    }
    /// Disconnect this session.
    pub fn vanish(&mut self) {
        self.peer.vanish_at = Some(self.peer.accesses.saturating_add(1));
    }
    /// Deliver a packet over a modeled lower layer and take one response.
    pub fn exchange(&mut self, raw: &[u8]) -> ServiceResult<Option<Vec<u8>>> {
        self.peer.process(raw)?;
        Ok(self.peer.incoming.pop_front())
    }
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.peer.try_send(bytes)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.peer.try_recv(bytes)
    }
}
