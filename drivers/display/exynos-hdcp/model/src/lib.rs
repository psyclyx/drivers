//! Synthetic service and receiver for exercising HDCP sequencing.
//!
//! No cryptography, protected data, real identifiers, secrets or key
//! material. Tagged synthetic bytes allow the model to check lengths,
//! offsets, byte order, stage ordering and mandatory verification.
//! This model is solely for tests and simulation.
#![forbid(unsafe_code)]
mod protocol;
mod sink;
use dp::hdcp::Version;
use exynos_hdcp::wire::{Command, Operation};
use hw::Kind;
use ipc::Packet;
use protocol::{Service, decode, put};
pub use sink::Sink;
use std::collections::BTreeMap;

/// Synthetic service policy and initial state.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModelConfig {
    /// Trusted minimum level on the simulated connection.
    pub demand: u32,
    /// Respond to a pairing lookup with a stored pairing.
    pub stored: bool,
    /// A stale active cipher, for takeover and reconciliation tests.
    pub previous: Option<Version>,
}
/// One injected service failure or delay.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Number of publication attempts that report no space.
    Busy(usize),
    /// Number of empty polls after the command was published.
    Late(usize),
    /// Refusal before executing the request.
    Reject(u32),
    /// Override one scalar return value.
    Argument(u32),
    /// Override the response length.
    Length(usize),
    /// Change the command identity.
    WrongCommand,
    /// Alter one HCI result byte.
    Corrupt(usize, u8),
    /// Delivery may have completed but the send returns a failure.
    Lost(Kind),
    /// Transport failure while awaiting a reply.
    Receive(Kind),
    /// Disconnect before publication.
    Gone,
}
/// Single-channel Trusty service with no cryptographic implementation.
pub struct Model {
    cfg: ModelConfig,
    service: Service,
    /// Accepted command history, without exchanged payloads.
    pub calls: Vec<Command>,
    /// Current trusted demand.
    pub demand: u32,
    /// Detected protocol violations.
    pub violations: usize,
    faults: BTreeMap<usize, Fault>,
    gone: bool,
    waiting: Option<Vec<u8>>,
    polls: usize,
    receive: Option<Kind>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Construct a service instance.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            service: Service::new(cfg),
            calls: vec![],
            demand: cfg.demand,
            violations: 0,
            faults: BTreeMap::new(),
            gone: false,
            waiting: None,
            polls: 0,
            receive: None,
        }
    }
    /// Initial configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject an effect at an absolute, zero-based accepted request index.
    pub fn inject(&mut self, index: usize, effect: Fault) {
        self.faults.insert(index, effect);
    }
    /// Disconnect permanently.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    /// Whether the service currently sees a connected link.
    pub const fn connected(&self) -> bool {
        self.service.connected
    }
    /// Last encryption level accepted by the service.
    pub const fn encryption(&self) -> Option<Version> {
        self.service.encryption
    }
    /// Execute a synthetic request synchronously, returning its encoded
    /// response. Useful for a transport model driving the same endpoint.
    pub fn respond(&mut self, bytes: &[u8]) -> Result<Vec<u8>, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        let cmd = decode(bytes).ok_or(Kind::Invalid)?;
        let fault = self.faults.remove(&self.calls.len());
        if fault == Some(Fault::Gone) {
            self.vanish();
            return Err(Kind::Gone);
        }
        self.calls.push(cmd);
        let mut response = vec![0; bytes.len() + 4];
        response[..4].copy_from_slice(&bytes[..4]);
        response[3] |= 0x80;
        response[12..].copy_from_slice(&bytes[8..]);
        if let Some(Fault::Reject(status)) = fault {
            put(&mut response, 4, status.max(1));
        } else if let Some(arg) = self.service.execute(cmd, self.demand, &mut response[12..]) {
            put(&mut response, 8, arg);
        } else {
            self.violations += 1;
            put(&mut response, 4, 0xffff_fffb);
        }
        match fault {
            Some(Fault::Argument(v)) => put(&mut response, 8, v),
            Some(Fault::Length(n)) => response.resize(n.min(4096), 0),
            Some(Fault::Late(n)) => self.polls = n,
            Some(Fault::WrongCommand) => response[0] ^= 1,
            Some(Fault::Corrupt(off, v)) => {
                let byte = response[12..].get_mut(off).ok_or(Kind::Invalid)?;
                *byte = v;
            }
            Some(Fault::Lost(k)) => return Err(k),
            Some(Fault::Receive(k)) => self.receive = Some(k),
            _ => {}
        }
        Ok(response)
    }
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if self.waiting.is_some() {
            self.violations += 1;
            return Err(Kind::Device);
        }
        if let Some(Fault::Busy(n)) = self.faults.get_mut(&self.calls.len())
            && *n > 0
        {
            *n -= 1;
            return Ok(false);
        }
        self.waiting = Some(self.respond(bytes)?);
        Ok(true)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if let Some(k) = self.receive.take() {
            return Err(k);
        }
        if self.polls != 0 {
            self.polls -= 1;
            return Ok(None);
        }
        let Some(reply) = &self.waiting else {
            return Ok(None);
        };
        let n = reply.len();
        bytes
            .get_mut(..n)
            .ok_or(Kind::Invalid)?
            .copy_from_slice(reply);
        self.waiting = None;
        Ok(Some(n))
    }
}
