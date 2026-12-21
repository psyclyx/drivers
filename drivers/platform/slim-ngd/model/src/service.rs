//! DSP role selection and QMI power votes, including asynchronous
//! deferred status and either ordering of the two responses.
use hw::Kind;
use ipc::Packet;
use qmi::{
    Header, Message, Status,
    slimbus::{self, Mode, Power, Request, Response},
};
use std::collections::VecDeque;

/// One request fault. Rejections leave the previous selection and vote.
#[derive(Debug, Clone, Copy)]
pub enum ServiceFault {
    /// Reject the indexed request with the given QMI error code.
    Reject(usize, u16),
    /// Suppress one response after executing the request.
    Lost(usize),
    /// Disconnect at the indexed request.
    Gone(usize),
    /// Return a well-framed response with a missing result TLV.
    Malformed(usize),
}
/// Recorded request and correlation key.
#[derive(Debug, Clone, Copy)]
pub struct Call {
    /// Original transaction header.
    pub header: Header,
    /// Service operation.
    pub request: Request,
}
/// Single-client service.
#[derive(Default)]
pub struct Service {
    /// Selected controller instance.
    pub selected: Option<u32>,
    /// Current vote.
    pub active: bool,
    /// Return the status response ahead of the deferred power response.
    pub status_first: bool,
    /// Apply send backpressure.
    pub blocked: bool,
    /// Hold queued responses.
    pub held: bool,
    /// Accepted requests.
    pub calls: Vec<Call>,
    /// Queued replies. Tests can insert delayed messages here.
    pub replies: VecDeque<Vec<u8>>,
    fault: Option<ServiceFault>,
    deferred: Option<Vec<u8>>,
    gone: bool,
}
impl Service {
    /// Next fault relative to the next accepted request.
    pub fn inject(&mut self, f: ServiceFault) {
        self.fault = Some(f);
    }
    /// Simulate disconnection.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    fn process(&mut self, q: Request) -> Status {
        match q {
            Request::Select {
                instance,
                mode: Some(Mode::Master),
            } => {
                self.selected = Some(instance);
            }
            Request::Select { .. } => return Status::failure(0x30),
            _ if self.selected.is_none() => return Status::failure(0x29),
            Request::Power { power, .. } => self.active = power == Power::Active,
            Request::CheckFramer if !self.active => return Status::failure(0x29),
            Request::CheckFramer | Request::DeferredStatus => {}
        }
        Status::OK
    }
    fn next(&mut self, q: Request) -> Result<(Status, bool, bool), Kind> {
        match self.fault.take() {
            Some(ServiceFault::Reject(0, error)) => {
                return Ok((Status::failure(error), false, false));
            }
            Some(ServiceFault::Lost(0)) => return Ok((self.process(q), true, false)),
            Some(ServiceFault::Gone(0)) => {
                self.vanish();
                return Err(Kind::Gone);
            }
            Some(ServiceFault::Malformed(0)) => return Ok((self.process(q), false, true)),
            Some(ServiceFault::Reject(n, e)) => self.inject(ServiceFault::Reject(n - 1, e)),
            Some(ServiceFault::Lost(n)) => self.inject(ServiceFault::Lost(n - 1)),
            Some(ServiceFault::Gone(n)) => self.inject(ServiceFault::Gone(n - 1)),
            Some(ServiceFault::Malformed(n)) => self.inject(ServiceFault::Malformed(n - 1)),
            None => {}
        }
        Ok((self.process(q), false, false))
    }
    /// Single-reply request adapter for a QRTR fixture.
    pub fn respond(&mut self, bytes: &[u8]) -> Option<Vec<u8>> {
        if self.try_send(bytes).ok()? {
            self.replies.pop_front()
        } else {
            None
        }
    }
}
impl Packet for Service {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if self.blocked {
            return Ok(false);
        }
        let m = Message::parse(bytes).map_err(|_| Kind::Invalid)?;
        let q = Request::parse(m).map_err(|_| Kind::Invalid)?;
        let (status, lost, malformed) = self.next(q)?;
        self.calls.push(Call {
            header: m.header,
            request: q,
        });
        let mut out = vec![0; slimbus::REPLY];
        let n = slimbus::respond(&mut out, m.header, status).map_err(|_| Kind::Invalid)?;
        out.truncate(n);
        if malformed {
            out[5..7].fill(0);
            out.truncate(7);
        }
        if matches!(
            q,
            Request::Power {
                response: Some(Response::Deferred),
                ..
            }
        ) {
            if !lost {
                self.deferred = Some(out);
            }
            return Ok(true);
        }
        if q == Request::DeferredStatus && !self.status_first {
            self.replies.extend(self.deferred.take());
        }
        if !lost {
            self.replies.push_back(out);
        }
        if q == Request::DeferredStatus && self.status_first {
            self.replies.extend(self.deferred.take());
        }
        Ok(true)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if self.held {
            return Ok(None);
        }
        let Some(first) = self.replies.front() else {
            return Ok(None);
        };
        let n = first.len();
        bytes
            .get_mut(..n)
            .ok_or(Kind::Invalid)?
            .copy_from_slice(first);
        self.replies.pop_front();
        Ok(Some(n))
    }
}
