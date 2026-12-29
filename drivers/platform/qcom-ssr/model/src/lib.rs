//! Packet peers for SSCTL, legacy RPMsg and GLINK SSR. The models
//! consume only published bytes and can deliver indications in either
//! order, withhold them, or simulate a failed endpoint.
#![forbid(unsafe_code)]
use hw::Kind;
use ipc::Packet;
use qcom_ssr::{Driven, Request, Stage, wire};
use qmi::{
    Message, Status,
    ssctl::{self, Response},
};
use std::collections::VecDeque;
/// Remote service on this channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Service {
    /// SSCTL v2.
    Ssctl,
    /// Legacy system monitor.
    Legacy,
    /// GLINK SSR cleanup.
    Cleanup,
}
/// Readiness relative to an ordinary shutdown response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ready {
    /// No automatic indication.
    Manual,
    /// Indication precedes the response.
    Early,
    /// Indication follows the response.
    Late,
}
/// Remotely observed host command.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Command {
    /// Shutdown request.
    Shutdown,
    /// Query a failure reason.
    Reason,
    /// Peer lifecycle transition.
    Event(Vec<u8>, Stage, Option<Driven>),
    /// The same with the count of stops.
    Counted(Vec<u8>, Stage, Option<Driven>, u32),
    /// GLINK cleanup, including its sequence.
    Cleanup(Vec<u8>, u32),
}
/// One peer and its fault controls.
pub struct Model {
    /// Endpoint binding.
    pub service: Service,
    /// Published requests observed by the remote.
    pub requests: Vec<Command>,
    /// Bytes awaiting host reception.
    pub queue: VecDeque<Vec<u8>>,
    /// Reply status for SSCTL.
    pub status: Status,
    /// Optional SSCTL failure reason.
    pub reason: Option<Vec<u8>>,
    /// Indication policy.
    pub ready: Ready,
    /// Suppress ordinary replies, leaving independent indications enabled.
    pub silent: bool,
    /// No transmit space.
    pub blocked: bool,
    /// Inject an error on the next access.
    pub fault: Option<Kind>,
}
impl Model {
    /// A responsive endpoint. Shutdown sends just the command response.
    pub fn new(service: Service) -> Self {
        Self {
            service,
            requests: Vec::new(),
            queue: VecDeque::new(),
            status: Status::OK,
            reason: None,
            ready: Ready::Manual,
            silent: false,
            blocked: false,
            fault: None,
        }
    }
    /// Post a shutdown indication without changing the request history.
    pub fn indicate(&mut self) {
        let mut bytes = [0; qmi::HEADER];
        ssctl::ready(&mut bytes).unwrap();
        self.queue.push_back(bytes.to_vec());
    }
    fn observe(&mut self, req: Request<'_>) {
        self.requests.push(match req {
            Request::Shutdown => Command::Shutdown,
            Request::FailureReason => Command::Reason,
            Request::Event(e) => Command::Event(e.name.to_vec(), e.stage, e.driven),
            Request::Counted(e, n) => Command::Counted(e.name.to_vec(), e.stage, e.driven, n),
        });
    }
    fn ssctl(&mut self, bytes: &[u8]) -> Result<Vec<u8>, Kind> {
        let msg = Message::parse(bytes).map_err(|_| Kind::Invalid)?;
        let req = Request::parse(msg).map_err(|_| Kind::Invalid)?;
        self.observe(req);
        let reason = if req == Request::FailureReason {
            self.reason.as_deref()
        } else {
            None
        };
        let mut response = [0; ssctl::MAX_RESPONSE];
        let n = Response {
            status: self.status,
            reason,
        }
        .write(&mut response, msg.header)
        .map_err(|_| Kind::Invalid)?;
        Ok(response[..n].to_vec())
    }
    /// Consume a published request and queue replies according to the
    /// endpoint configuration. Also suitable for a GLINK model responder.
    pub fn process(&mut self, bytes: &[u8]) -> Result<(), Kind> {
        let reply = match self.service {
            Service::Legacy => {
                let req = wire::parse_legacy(bytes).map_err(|_| Kind::Invalid)?;
                self.observe(req);
                b"ssr:ack\0".to_vec()
            }
            Service::Ssctl => self.ssctl(bytes)?,
            Service::Cleanup => {
                let msg = wire::Cleanup::parse(bytes).map_err(|_| Kind::Invalid)?;
                self.requests
                    .push(Command::Cleanup(msg.name.to_vec(), msg.sequence));
                wire::done(msg.sequence).to_vec()
            }
        };
        let shutdown = self.service == Service::Ssctl
            && self.status.is_ok()
            && self.requests.last() == Some(&Command::Shutdown);
        if shutdown && self.ready == Ready::Early {
            self.indicate();
        }
        if !self.silent {
            self.queue.push_back(reply);
        }
        if shutdown && self.ready == Ready::Late {
            self.indicate();
        }
        Ok(())
    }
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        if let Some(error) = self.fault.take() {
            return Err(error);
        }
        if self.blocked {
            return Ok(false);
        }
        self.process(bytes)?;
        Ok(true)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        if let Some(error) = self.fault.take() {
            return Err(error);
        }
        let Some(message) = self.queue.front() else {
            return Ok(None);
        };
        let n = message.len();
        dst.get_mut(..n)
            .ok_or(Kind::Invalid)?
            .copy_from_slice(message);
        self.queue.pop_front();
        Ok(Some(n))
    }
}
