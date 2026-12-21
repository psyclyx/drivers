//! Firmware peer for the numbered AoC channel queues.
#![forbid(unsafe_code)]
pub mod fixture;
use aoc_channel::{Control, Endpoint, Id, MAX_PACKET, wire::Message};
use hw::{ByteSource, Kind};
use ipc::Packet;
use std::collections::{BTreeMap, VecDeque};
/// Remote channel state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Binding {
    /// Queue used to open the channel.
    pub endpoint: Endpoint,
    /// Host requested backpressure.
    pub blocked: bool,
}
/// Per-AoC model configuration.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModelConfig {
    /// Echo complete host payloads on the same queue.
    pub echo: bool,
    /// Initial publication backpressure.
    pub busy: usize,
}
/// Six independent physical queues and one global handle table.
#[derive(Default)]
pub struct Model {
    /// Transport configuration.
    pub cfg: ModelConfig,
    /// Complete control history.
    pub controls: Vec<(Endpoint, Control)>,
    /// Complete data history without the prefix.
    pub sent: Vec<(Endpoint, Id, Vec<u8>)>,
    /// Open channels.
    pub channels: BTreeMap<Id, Binding>,
    /// Most recent USF power notification.
    pub suspended: bool,
    /// Number of packet accesses.
    pub accesses: usize,
    incoming: [VecDeque<Vec<u8>>; 6],
    scripted: VecDeque<Vec<u8>>,
    gone: Option<usize>,
}
impl Model {
    /// Construct a model with all endpoints available.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            ..Self::default()
        }
    }
    /// Queue accessible by the host.
    pub fn link(&mut self, endpoint: Endpoint) -> Port<'_> {
        Port {
            model: self,
            endpoint,
        }
    }
    /// Remove the peer on the given one-based access.
    pub fn vanish_at(&mut self, n: usize) {
        self.gone = Some(n);
    }
    /// Deliver the supplied logical payload as a reply to the next
    /// ordinary data packet on its opening queue.
    pub fn reply(&mut self, payload: &[u8]) {
        self.scripted.push_back(payload.to_vec());
    }
    /// Reset remote channels and queues, retaining the echo policy.
    pub fn reset(&mut self) {
        *self = Self::new(ModelConfig {
            busy: 0,
            ..self.cfg
        });
    }
    /// Inject an unvalidated frame, including packets already in flight
    /// when flow control was applied.
    pub fn raw(&mut self, ep: Endpoint, packet: &[u8]) {
        self.incoming[ep.index()].push_back(packet.to_vec());
    }
    /// Enqueue a packet when the peer has an open, unblocked channel.
    pub fn deliver(&mut self, endpoint: Endpoint, id: Id, non_wake: bool, payload: &[u8]) -> bool {
        let Some(binding) = self.channels.get(&id) else {
            return false;
        };
        if binding.endpoint.service != endpoint.service || binding.blocked {
            return false;
        }
        let mut buf = [0; MAX_PACKET];
        let Ok(n) = (Message {
            id,
            non_wake,
            payload,
        })
        .encode(&mut buf) else {
            return false;
        };
        self.raw(endpoint, &buf[..n]);
        true
    }
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.gone.is_some_and(|at| at <= self.accesses) {
            return Err(Kind::Gone);
        }
        Ok(())
    }
    fn control(&mut self, endpoint: Endpoint, c: Control) -> Result<(), Kind> {
        match c {
            Control::Open(id) => {
                if self.channels.contains_key(&id) {
                    return Err(Kind::Device);
                }
                self.channels.insert(
                    id,
                    Binding {
                        endpoint,
                        blocked: false,
                    },
                );
            }
            Control::Close(id) => {
                if self
                    .channels
                    .get(&id)
                    .is_some_and(|b| b.endpoint.service == endpoint.service)
                {
                    self.channels.remove(&id);
                }
            }
            Control::Block(id) | Control::Unblock(id) => {
                let entry = self.channels.get_mut(&id).ok_or(Kind::Device)?;
                if entry.endpoint.service != endpoint.service {
                    return Err(Kind::Device);
                }
                entry.blocked = matches!(c, Control::Block(_));
            }
            Control::Suspend | Control::Resume => {
                if endpoint != Endpoint::USF {
                    return Err(Kind::Device);
                }
                self.suspended = c == Control::Suspend;
            }
        }
        self.controls.push((endpoint, c));
        Ok(())
    }
    /// One complete physical transmission from the host.
    pub fn send(&mut self, endpoint: Endpoint, packet: &[u8]) -> Result<bool, Kind> {
        self.access()?;
        if self.cfg.busy != 0 {
            self.cfg.busy -= 1;
            return Ok(false);
        }
        if packet.len() < 4 {
            return Err(Kind::Invalid);
        }
        if packet.u32_at(0) == 0 {
            self.control(endpoint, Control::parse(packet).map_err(|_| Kind::Invalid)?)?;
        } else {
            let m = Message::parse(packet).map_err(|_| Kind::Invalid)?;
            let binding = self.channels.get(&m.id).ok_or(Kind::Device)?;
            if binding.endpoint != endpoint || m.non_wake {
                return Err(Kind::Invalid);
            }
            self.sent.push((endpoint, m.id, m.payload.to_vec()));
            if let Some(reply) = self.scripted.pop_front() {
                self.deliver(endpoint, m.id, false, &reply);
            } else if self.cfg.echo {
                self.deliver(endpoint, m.id, false, m.payload);
            }
        }
        Ok(true)
    }
    /// Read one complete firmware message without truncation.
    pub fn receive(&mut self, ep: Endpoint, out: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.access()?;
        let q = &mut self.incoming[ep.index()];
        let Some(frame) = q.front() else {
            return Ok(None);
        };
        let n = frame.len();
        out.get_mut(..n)
            .ok_or(Kind::Invalid)?
            .copy_from_slice(frame);
        q.pop_front();
        Ok(Some(n))
    }
}
/// Exclusive host access to one endpoint.
pub struct Port<'a> {
    model: &'a mut Model,
    endpoint: Endpoint,
}
impl Packet for Port<'_> {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.model.send(self.endpoint, bytes)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.model.receive(self.endpoint, bytes)
    }
}
