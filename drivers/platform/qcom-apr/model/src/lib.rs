//! APR transport peer with bounded queues and arbitrary host and remote
//! port numbers. It can acknowledge commands or hold them for a separate
//! service model.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod service;
use apr::Header;
use hw::Kind;
use ipc::Packet;
use ipc_model::Queue;
use sim::Presence;
/// Transport capacities and automatic response policy.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Maximum accepted packet length.
    pub mtu: usize,
    /// Number of pending transmissions in each direction.
    pub depth: usize,
    /// Consume commands and generate generic replies on send.
    pub automatic: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            mtu: 1024,
            depth: 16,
            automatic: true,
        }
    }
}
/// One-shot faults.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Fail a single transport attempt.
    Transport(Kind),
    /// Reject the next automatic command.
    Status(u32),
    /// Corrupt a reply's transaction token.
    Stale,
    /// Announce one byte more than the transmitted response.
    Short,
    /// Suppress an automatic response.
    Drop,
}
/// Simulated transport between a host and one DSP.
pub struct Model {
    cfg: ModelConfig,
    present: Presence,
    remove: Option<usize>,
    next: Option<Fault>,
    queue: Queue,
    accesses: usize,
    /// Successfully transmitted headers, in order.
    pub sent: Vec<Header>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// New online transport.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            present: Presence::new(0),
            remove: None,
            next: None,
            queue: Queue::new(cfg.depth, cfg.mtu),
            accesses: 0,
            sent: Vec::new(),
        }
    }
    /// Current configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Completed and failed access attempts.
    pub const fn accesses(&self) -> usize {
        self.accesses
    }
    /// Inject one transport error or change the next automatic response.
    pub fn inject(&mut self, fault: Fault) {
        self.next = Some(fault);
    }
    /// Remove immediately.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
    /// Remove at a one-based access number.
    pub fn vanish_at(&mut self, index: usize) {
        self.remove = Some(index);
    }
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.remove == Some(self.accesses) {
            self.vanish();
        }
        if !self.present.is_present() {
            return Err(Kind::Gone);
        }
        if let Some(Fault::Transport(k)) = self.next {
            self.next = None;
            return Err(k);
        }
        Ok(())
    }
    /// Queue a complete datagram including any deliberate malformed bytes.
    pub fn post(&mut self, bytes: &[u8]) -> bool {
        if self.queue.incoming.len() >= self.cfg.depth || bytes.len() > self.cfg.mtu {
            return false;
        }
        self.queue.incoming.push_back(bytes.to_vec());
        true
    }
    /// Encode and queue a service event.
    pub fn event(&mut self, request: Header, opcode: u32, body: &[u8]) -> bool {
        let header = Header {
            kind: apr::Kind::Event,
            ..request.response(opcode)
        };
        let mut bytes = vec![0; self.cfg.mtu];
        let Ok(len) = header.encode(&mut bytes, body) else {
            return false;
        };
        self.post(&bytes[..len])
    }
    /// Pop a transmitted packet for explicit peer processing.
    pub fn take(&mut self) -> Option<Vec<u8>> {
        self.queue.outgoing.pop_front()
    }
}
/// Generic APR command acknowledgement for simulated GLINK peers.
pub fn reply(bytes: &[u8], status: u32) -> Option<Vec<u8>> {
    let msg = apr::Packet::parse(bytes).ok()?;
    if !matches!(
        msg.header.kind,
        apr::Kind::Sequential | apr::Kind::NonSequential
    ) {
        return None;
    }
    let mut response = vec![0; apr::HEADER + 8];
    msg.header.result(&mut response, status).ok()?;
    Some(response)
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.access()?;
        let msg = apr::Packet::parse(bytes).map_err(|_| Kind::Invalid)?;
        let command = matches!(
            msg.header.kind,
            apr::Kind::Sequential | apr::Kind::NonSequential
        );
        if self.cfg.automatic && command && self.queue.incoming.len() >= self.cfg.depth {
            return Ok(false);
        }
        if !self.queue.try_send(bytes)? {
            return Ok(false);
        }
        self.sent.push(msg.header);
        if self.cfg.automatic {
            let request = self.take().ok_or(Kind::Device)?;
            if command {
                let fault = self.next.take();
                let status = if let Some(Fault::Status(code)) = fault {
                    code
                } else {
                    0
                };
                let mut bytes = reply(&request, status).ok_or(Kind::Device)?;
                match fault {
                    Some(Fault::Short) => {
                        bytes.pop();
                    }
                    Some(Fault::Stale) => bytes[12] ^= 0x40,
                    Some(Fault::Drop) => return Ok(true),
                    _ => (),
                }
                if !self.post(&bytes) {
                    return Err(Kind::Device);
                }
            }
        }
        Ok(true)
    }
    fn try_recv(&mut self, out: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.access()?;
        self.queue.try_recv(out)
    }
}
