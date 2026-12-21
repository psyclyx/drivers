//! Stateful secure media service fixture.
#![forbid(unsafe_code)]
use google_tzprot::{
    Request,
    wire::{REPLY, RESPONSE},
};
use ipc::Packet;
use sim::Presence;
use std::collections::BTreeSet;
/// Service timing and input histogram.
#[derive(Clone)]
pub struct ModelConfig {
    /// Attempts without TX space.
    pub busy: u32,
    /// Number of empty receive polls before each reply.
    pub latency: u32,
    /// Bins returned by a histogram operation.
    pub bins: [u16; 256],
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            busy: 0,
            latency: 0,
            bins: core::array::from_fn(|i| i as u16),
        }
    }
}
/// One-shot response or endpoint failures.
#[derive(Clone, Copy, Debug)]
pub enum Injection {
    /// Reject without applying the change.
    Refuse(i32),
    /// Corrupt the echoed command.
    Command,
    /// Return an incomplete response.
    Short,
    /// No response for this operation.
    Drop,
}
/// One connected Trusty channel.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    pending: Option<Vec<u8>>,
    busy: u32,
    latency: u32,
    injection: Option<Injection>,
    /// Requests published by the client.
    pub requests: Vec<Request>,
    /// Engines for which the service has acknowledged protection.
    pub protected: BTreeSet<u32>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Connected service.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            busy: cfg.busy,
            cfg,
            presence: Presence::new(1),
            pending: None,
            latency: 0,
            injection: None,
            protected: BTreeSet::new(),
            requests: vec![],
        }
    }
    /// Active parameters.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Change the next response.
    pub fn inject(&mut self, x: Injection) {
        self.injection = Some(x);
    }
    /// Disconnect.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Produce an independently encoded reply for a request. A packet
    /// transport model can use this without attaching a second channel.
    pub fn respond(&mut self, request: Request) -> Option<Vec<u8>> {
        self.requests.push(request);
        let mut data = vec![0; RESPONSE];
        let mut number = match request {
            Request::Protection { .. } => 0,
            Request::Histogram { .. } => 1,
        };
        let fail = self.injection.take();
        if let Some(Injection::Refuse(status)) = fail {
            data[4..8].copy_from_slice(&status.to_le_bytes());
        } else {
            match request {
                Request::Protection { id, enabled } => {
                    if enabled {
                        self.protected.insert(id);
                    } else {
                        self.protected.remove(&id);
                    }
                }
                Request::Histogram { .. } => {
                    for (chunk, v) in data[8..]
                        .as_chunks_mut::<2>()
                        .0
                        .iter_mut()
                        .zip(self.cfg.bins)
                    {
                        *chunk = v.to_le_bytes();
                    }
                }
            }
            match fail {
                Some(Injection::Command) => number ^= 1,
                Some(Injection::Short) => data.truncate(8),
                Some(Injection::Drop) => return None,
                _ => {}
            }
        }
        data[..4].copy_from_slice(&(REPLY | number).to_le_bytes());
        Some(data)
    }
}
impl Packet for Model {
    type Error = hw::Kind;
    fn try_send(&mut self, b: &[u8]) -> Result<bool, Self::Error> {
        if !self.presence.is_present() {
            return Err(hw::Kind::Gone);
        }
        if self.busy != 0 {
            self.busy -= 1;
            return Ok(false);
        }
        if self.pending.is_some() {
            return Ok(false);
        }
        let request = Request::read(b).ok_or(hw::Kind::Invalid)?;
        self.pending = self.respond(request);
        self.latency = self.cfg.latency;
        Ok(true)
    }
    fn try_recv(&mut self, b: &mut [u8]) -> Result<Option<usize>, Self::Error> {
        if !self.presence.is_present() {
            return Err(hw::Kind::Gone);
        }
        if self.latency != 0 {
            self.latency -= 1;
            return Ok(None);
        }
        let Some(bytes) = self.pending.as_ref() else {
            return Ok(None);
        };
        let n = bytes.len();
        b.get_mut(..n)
            .ok_or(hw::Kind::Invalid)?
            .copy_from_slice(bytes);
        self.pending = None;
        Ok(Some(n))
    }
}
