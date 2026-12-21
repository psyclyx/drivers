//! Coprocessor endpoint and two-line GPIO handshake models.
//! The endpoint can sit directly behind an IPC packet lease or be
//! pumped from the peer side of an AoC queue.
#![forbid(unsafe_code)]
use google_tbn::{Event, Gesture, Owner, Pins, Request, Response, wire::MAX_EVENT};
use gpio::{Gpio, Line};
use hw::Kind;
use ipc::Packet;
use std::collections::VecDeque;

/// Response behavior for the next published command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Reply with a negative status and retain ownership.
    Reject(i32),
    /// Commit the ownership change and lose the response.
    Missing,
    /// Precede the response with an older sequence number.
    Stale,
    /// Precede the response with a different operation on the same sequence.
    Operation,
    /// Truncate the result.
    Length,
    /// Reset to hub ownership instead of acknowledging.
    Reset,
    /// Remove the service during publication.
    Gone,
}

/// Firmware side of an AoC touch bus service.
pub struct Model {
    /// Last confirmed physical owner.
    pub owner: Owner,
    /// Publication backpressure remaining.
    pub busy: usize,
    /// Additional polls before each new response.
    pub latency: usize,
    /// Wake flag on the next successful host acquisition.
    pub woke: bool,
    /// Original commands, including negative results.
    pub requests: Vec<Request>,
    /// Packets consumed by the client, including stale responses.
    pub deliveries: Vec<Vec<u8>>,
    /// Number of link accesses.
    pub accesses: usize,
    fault: Option<Fault>,
    gone_at: Option<usize>,
    pending: VecDeque<Vec<u8>>,
    remaining: usize,
}
impl Model {
    /// Start with specified physical ownership.
    pub const fn new(owner: Owner) -> Self {
        Self {
            owner,
            busy: 0,
            latency: 0,
            woke: false,
            requests: Vec::new(),
            deliveries: Vec::new(),
            accesses: 0,
            fault: None,
            gone_at: None,
            pending: VecDeque::new(),
            remaining: 0,
        }
    }
    /// Configure the next publication.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Remove the service at the given one-based access.
    pub fn vanish_at(&mut self, index: usize) {
        self.gone_at = Some(index);
    }
    /// Queue an unsolicited packet.
    pub fn post(&mut self, event: Event) {
        let mut buf = [0; MAX_EVENT];
        let n = event.encode(&mut buf);
        self.pending.push_back(buf[..n].to_vec());
    }
    /// Post a wake event and set the next AP acquisition flag.
    pub fn gesture(&mut self, g: Gesture) {
        self.woke = g.status == 0;
        self.post(Event::Gesture(g));
    }
    /// Reset peer-side state and post a notification.
    pub fn reset(&mut self) {
        self.owner = Owner::Hub;
        self.pending.clear();
        self.remaining = 0;
        self.fault = None;
        self.woke = false;
        self.gone_at = None;
        self.post(Event::Reset(0, 0));
    }
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.gone_at.is_some_and(|i| i <= self.accesses) {
            return Err(Kind::Gone);
        }
        Ok(())
    }
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.access()?;
        if self.busy > 0 {
            self.busy -= 1;
            return Ok(false);
        }
        let request = Request::parse(bytes).map_err(|_| Kind::Invalid)?;
        let fault = self.fault.take();
        if fault == Some(Fault::Gone) {
            self.vanish_at(self.accesses);
            return Err(Kind::Gone);
        }
        self.requests.push(request);
        self.remaining = self.latency;
        let mut result = Response {
            request,
            status: 0,
            woke: false,
        };
        match fault {
            Some(Fault::Reject(status)) => {
                assert_ne!(status, 0);
                result.status = status;
                self.post(Event::Response(result));
                return Ok(true);
            }
            Some(Fault::Reset) => {
                self.reset();
                return Ok(true);
            }
            Some(Fault::Stale) => {
                let mut old = result;
                old.request.id = old.request.id.wrapping_sub(1);
                self.post(Event::Response(old));
            }
            Some(Fault::Operation) => {
                let mut wrong = result;
                wrong.request.owner = match request.owner {
                    Owner::Hub => Owner::Host,
                    Owner::Host => Owner::Hub,
                };
                self.post(Event::Response(wrong));
            }
            _ => {}
        }
        self.owner = request.owner;
        if request.owner == Owner::Host {
            result.woke = self.woke;
            self.woke = false;
        }
        if fault != Some(Fault::Missing) {
            self.post(Event::Response(result));
            if fault == Some(Fault::Length) {
                self.pending.back_mut().unwrap().truncate(12);
            }
        }
        Ok(true)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.access()?;
        if self.remaining > 0 {
            self.remaining -= 1;
            return Ok(None);
        }
        let Some(packet) = self.pending.front() else {
            return Ok(None);
        };
        let n = packet.len();
        bytes
            .get_mut(..n)
            .ok_or(Kind::Invalid)?
            .copy_from_slice(packet);
        self.deliveries.push(self.pending.pop_front().unwrap());
        Ok(Some(n))
    }
}

/// Handshake direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pin {
    /// AP output.
    Request,
    /// Coprocessor response.
    Acknowledge,
}

/// Digital line pair with selectable inversion and acknowledgement loss.
pub struct Pair {
    /// Output voltage history.
    pub driven: Vec<bool>,
    /// Leave the response level unchanged across writes.
    pub hold: bool,
    /// Reject pin accesses.
    pub fault: Option<Kind>,
    input: bool,
    output: bool,
    request_low: bool,
    reply_low: bool,
}
impl Pair {
    /// Select initial owner and the independent active-low flags.
    pub fn new(owner: Owner, request_low: bool, reply_low: bool) -> Self {
        Self {
            driven: Vec::new(),
            hold: false,
            fault: None,
            input: owner.level() ^ reply_low,
            output: owner.level() ^ request_low,
            request_low,
            reply_low,
        }
    }
    /// Borrow configured lines for a negotiation.
    pub fn pins(&mut self) -> Pins<'_, Self> {
        Pins {
            request: Line {
                pin: Pin::Request,
                active_low: self.request_low,
            },
            acknowledge: Line {
                pin: Pin::Acknowledge,
                active_low: self.reply_low,
            },
            gpio: self,
        }
    }
    /// Manually acknowledge the most recent request.
    pub fn respond(&mut self) {
        self.input = self.output ^ self.request_low ^ self.reply_low;
    }
}
impl Gpio for Pair {
    type Pin = Pin;
    type Error = Kind;
    fn get(&self, pin: Pin) -> Result<bool, Kind> {
        if let Some(e) = self.fault {
            return Err(e);
        }
        Ok(match pin {
            Pin::Request => self.output,
            Pin::Acknowledge => self.input,
        })
    }
    fn set(&mut self, pin: Pin, high: bool) -> Result<(), Kind> {
        if let Some(e) = self.fault {
            return Err(e);
        }
        if pin != Pin::Request {
            return Err(Kind::Invalid);
        }
        self.output = high;
        self.driven.push(high);
        if !self.hold {
            self.respond();
        }
        Ok(())
    }
}
