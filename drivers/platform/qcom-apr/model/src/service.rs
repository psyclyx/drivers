//! Reusable ADSP service transport for stateful firmware peers.
//! Services implement command-specific replies in a closure passed to
//! [`Peer::send`]. The transport supplies APR framing, delayed delivery,
//! stale and held replies and packet-level removal.
use apr::{Header, Kind as Message, Packet, domain};
use hw::Kind;
use std::collections::VecDeque;
/// One-shot condition for a selected request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Reject before changing firmware state.
    Reject(u32),
    /// Omit the completion after executing the command.
    Missing,
    /// Prepend a completion with a stale token.
    Stale,
    /// Truncate the final packet.
    Short,
    /// Replace the assigned service or mapping handle by zero.
    Zero,
    /// Defer delivery of the final reply.
    Hold,
    /// Remove the endpoint.
    Gone,
}

/// One accepted command or event from the host.
#[derive(Debug, Clone)]
pub struct Request {
    /// APR fields.
    pub header: Header,
    /// Service payload.
    pub payload: Vec<u8>,
}
/// Firmware response before APR framing.
pub enum Response {
    /// Basic success.
    Done,
    /// No response.
    Silent,
    /// Return a new session handle on the source port.
    Opened(u16),
    /// Service-specific response.
    Service(u32, Vec<u8>),
    /// Unsolicited event without a command token.
    Event(u32, Vec<u8>),
    /// Transfer event retaining the command token.
    Transfer(u32, Vec<u8>),
}
/// Frame an APR response or notification.
pub fn packet(header: Header, body: &[u8]) -> Vec<u8> {
    let mut b = vec![0; apr::HEADER + body.len()];
    header.encode(&mut b, body).unwrap();
    b
}
/// Reverse command addresses for an unsolicited notification.
pub fn event(request: Header, opcode: u32, body: &[u8]) -> Vec<u8> {
    let mut h = request.response(opcode);
    h.kind = Message::Event;
    h.token = 0;
    packet(h, body)
}
fn basic(request: Header, code: u32) -> Vec<u8> {
    let mut b = vec![0; apr::HEADER + 8];
    request.result(&mut b, code).unwrap();
    b
}
/// APR response sequencing and backpressure.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModelConfig {
    /// Prepend RSP_ACCEPTED to commands.
    pub accepted: bool,
    /// Return a basic acknowledgment before transfer events.
    pub transfer_ack: bool,
    /// Send attempts to defer.
    pub busy: usize,
    /// Empty receive attempts before each response.
    pub delay: usize,
}
/// Shared APR flow control and test instrumentation.
pub struct Peer {
    /// Prepend an accepted message for each command.
    pub accepted: bool,
    /// Prepend basic success to a matching transfer event.
    pub transfer_ack: bool,
    /// Number of initial send stalls.
    pub busy: usize,
    /// Empty receive attempts before each response.
    pub delay: usize,
    /// Accepted requests excluding send stalls.
    pub requests: Vec<Request>,
    /// All link attempts including stalls and receives.
    pub accesses: usize,
    replies: VecDeque<Vec<u8>>,
    held: VecDeque<Vec<u8>>,
    delay_left: usize,
    fault: Option<(u32, usize, Fault)>,
    gone: Option<usize>,
    present: sim::Presence,
}
impl Default for Peer {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Peer {
    /// Start a service endpoint with the given transport behavior.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            accepted: cfg.accepted,
            transfer_ack: cfg.transfer_ack,
            busy: cfg.busy,
            delay: cfg.delay,
            requests: Vec::new(),
            accesses: 0,
            replies: VecDeque::new(),
            held: VecDeque::new(),
            delay_left: 0,
            fault: None,
            gone: None,
            present: sim::Presence::new(0),
        }
    }
    /// Current timing and response behavior, including any remaining stalls.
    pub const fn config(&self) -> ModelConfig {
        ModelConfig {
            accepted: self.accepted,
            transfer_ack: self.transfer_ack,
            busy: self.busy,
            delay: self.delay,
        }
    }
    /// Affect the next request with a matching opcode.
    pub fn inject(&mut self, opcode: u32, fault: Fault) {
        self.inject_after(opcode, 0, fault);
    }
    /// Skip a number of matching opcodes before applying the fault.
    pub fn inject_after(&mut self, opcode: u32, skip: usize, fault: Fault) {
        self.fault = Some((opcode, skip, fault));
    }
    fn take_fault(&mut self, opcode: u32) -> Option<Fault> {
        if let Some((op, left, _)) = &mut self.fault
            && *op == opcode
        {
            if *left == 0 {
                return self.fault.take().map(|(_, _, fault)| fault);
            }
            *left -= 1;
        }
        None
    }
    /// Remove on a one-based access.
    pub fn vanish_at(&mut self, n: usize) {
        self.gone = Some(n);
    }
    /// Remove now and reject subsequent accesses.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
    /// True if the endpoint has pending data and is present.
    pub fn ready(&self) -> bool {
        !self.replies.is_empty() && self.present.is_present()
    }
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.gone == Some(self.accesses) {
            self.vanish();
        }
        if !self.present.is_present() {
            return Err(Kind::Gone);
        }
        Ok(())
    }
    /// Queue an arbitrary inbound datagram.
    pub fn push(&mut self, bytes: &[u8]) {
        self.replies.push_back(bytes.to_vec());
    }
    /// Pop a reply without simulating a host receive attempt.
    pub fn pop(&mut self) -> Option<Vec<u8>> {
        self.replies.pop_front()
    }
    /// Count completions deferred by [`Fault::Hold`].
    pub fn held(&self) -> usize {
        self.held.len()
    }
    /// Release the specified deferred reply.
    pub fn release(&mut self, index: usize) {
        self.replies.push_back(self.held.remove(index).unwrap());
    }
    /// Accept a command and carry out the service-specific operation after
    /// validating the basic host and remote endpoint fields.
    pub fn send(
        &mut self,
        bytes: &[u8],
        execute: impl FnOnce(Packet<'_>) -> Result<Response, u32>,
    ) -> Result<bool, Kind> {
        self.access()?;
        if self.busy > 0 {
            self.busy -= 1;
            return Ok(false);
        }
        let frame = Packet::parse(bytes).map_err(|_| Kind::Invalid)?;
        let h = frame.header;
        if h.kind != Message::Sequential
            || h.source.service != h.destination.service
            || h.source.domain != domain::APPS
            || h.destination.domain != domain::ADSP
        {
            return Err(Kind::Invalid);
        }
        let fault = self.take_fault(h.opcode);
        if fault == Some(Fault::Gone) {
            self.vanish();
            return Err(Kind::Gone);
        }
        self.requests.push(Request {
            header: h,
            payload: frame.payload.to_vec(),
        });
        if self.accepted && h.token != 0 {
            self.replies.push_back(packet(
                h.response(apr::RSP_ACCEPTED),
                &h.opcode.to_le_bytes(),
            ));
        }
        let response = match fault {
            Some(Fault::Reject(status)) => Err(status),
            _ => execute(frame),
        };
        let mut body = match response {
            Err(code) => basic(h, code),
            Ok(Response::Done) => basic(h, 0),
            Ok(Response::Silent) => return Ok(true),
            Ok(Response::Event(op, data)) => event(h, op, &data),
            Ok(Response::Transfer(op, data)) => {
                if self.transfer_ack {
                    self.replies.push_back(basic(h, 0));
                }
                let mut reply = h.response(op);
                reply.kind = Message::Event;
                packet(reply, &data)
            }
            Ok(Response::Opened(handle)) => {
                let mut req = h;
                req.destination.port = if fault == Some(Fault::Zero) {
                    0
                } else {
                    handle
                };
                basic(req, 0)
            }
            Ok(Response::Service(op, mut data)) => {
                if fault == Some(Fault::Zero) {
                    data.fill(0);
                }
                packet(h.response(op), &data)
            }
        };
        match fault {
            Some(Fault::Stale) => {
                let mut stale = body.clone();
                stale[12] ^= 1;
                self.replies.push_back(stale);
            }
            Some(Fault::Short) => {
                body.pop();
            }
            Some(Fault::Missing) => return Ok(true),
            Some(Fault::Hold) => {
                self.held.push_back(body);
                return Ok(true);
            }
            _ => {}
        }
        self.replies.push_back(body);
        self.delay_left = self.delay;
        Ok(true)
    }
    /// Receive the next inbound datagram, retaining it if `dst` is too small.
    pub fn receive(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.access()?;
        if self.delay_left > 0 {
            self.delay_left -= 1;
            return Ok(None);
        }
        let Some(next) = self.replies.front() else {
            return Ok(None);
        };
        let n = next.len();
        dst.get_mut(..n).ok_or(Kind::Invalid)?.copy_from_slice(next);
        self.replies.pop_front();
        self.delay_left = self.delay;
        Ok(Some(n))
    }
}
