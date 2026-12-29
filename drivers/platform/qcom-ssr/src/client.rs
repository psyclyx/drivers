//! One exchange per bound monitor or GLINK cleanup endpoint.
use crate::{
    Error, Fault, Invalid, Protocol, Result, Timeouts, Wait,
    error::{FRAME, STATE, transport},
    wire::{self, Cleanup},
};
use hw::{Bound, Diag, Sleep, lifecycle::enter, wait::Paced};
use ipc::{
    Packet,
    qmi::{Channel, Step},
};
use qmi::{
    Kind,
    ssctl::{self, Request, Response},
};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Exchange {
    /// No operation outstanding.
    Idle,
    /// Encoded but unpublished.
    Queued,
    /// Waiting for the response.
    Waiting,
    /// SSCTL response phase ended, waiting for a shutdown indication or IRQ.
    Ack,
    /// Peer state uncertain, reconnect and reset.
    Failed,
}
hw::staged! {
    Exchange {
        Idle => Configured,
        Queued => Configured,
        Waiting => Running,
        Ack => Running,
        Failed => Failed,
    }
}
/// Counted binary-safe failure description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reason {
    bytes: [u8; ssctl::MAX_REASON as usize],
    len: u8,
}
impl Reason {
    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut out = Self {
            bytes: [0; ssctl::MAX_REASON as usize],
            len: bytes.len() as u8,
        };
        out.bytes
            .get_mut(..bytes.len())
            .ok_or(FRAME)?
            .copy_from_slice(bytes);
        Ok(out)
    }
    /// The exact bytes as reported by SSCTL, without UTF-8 assumptions.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }
}
/// Monitor or cleanup result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Acknowledged.
    Ack,
    /// Response to a failure reason query, possibly without a reason.
    Failure(Option<Reason>),
}

/// Result of one transport step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Progress {
    /// Nothing ready.
    Pending,
    /// Published exactly once.
    Sent,
    /// Unmatched response or unrelated indication.
    Stale,
    /// Received shutdown readiness.
    Indication,
    /// Response accepted, waiting for shutdown acknowledgment.
    WaitAck,
    /// Transaction completed.
    Complete(Outcome),
}

fn failed(h: &(impl Diag + ?Sized), state: &mut Exchange, e: Error) -> Error {
    enter(h, state, Exchange::Failed);
    e
}
fn raw_step(
    p: &mut (impl Packet + ?Sized),
    h: &(impl Diag + ?Sized),
    state: &mut Exchange,
    tx: &[u8],
    sequence: Option<u32>,
) -> Result<Progress> {
    if *state == Exchange::Queued && p.try_send(tx).map_err(|e| failed(h, state, transport(e)))? {
        enter(h, state, Exchange::Waiting);
        return Ok(Progress::Sent);
    }
    let mut buf = [0; wire::REPLY];
    let Some(n) = p
        .try_recv(&mut buf)
        .map_err(|e| failed(h, state, transport(e)))?
    else {
        return Ok(Progress::Pending);
    };
    let bytes = buf.get(..n).ok_or_else(|| failed(h, state, FRAME))?;
    if *state == Exchange::Queued {
        return Ok(Progress::Stale);
    }
    if let Some(sequence) = sequence {
        if wire::completed(bytes).map_err(|e| failed(h, state, e))? != sequence {
            return Ok(Progress::Stale);
        }
    } else if bytes != wire::ACK {
        return Err(failed(h, state, FRAME));
    }
    enter(h, state, Exchange::Idle);
    Ok(Progress::Complete(Outcome::Ack))
}
/// GLINK SSR client for one peer. Rebind before sequence rollover if
/// replies can survive that long.
#[must_use]
pub struct CleanupClient {
    tx: [u8; wire::REQUEST],
    sequence: u32,
    boot: ipc::Binding,
    state: Exchange,
    timeout: Bound,
}
impl CleanupClient {
    /// Bind to one cleanup channel, initially at sequence zero.
    pub const fn new(timeout: Bound) -> Self {
        Self {
            tx: [0; wire::REQUEST],
            sequence: 0,
            boot: ipc::Binding::new(),
            state: Exchange::Idle,
            timeout,
        }
    }
    /// Current exchange phase.
    pub const fn state(&self) -> Exchange {
        self.state
    }
    /// Retire a failed exchange after disconnecting the old peer.
    pub fn reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.boot.reset();
        enter(h, &mut self.state, Exchange::Idle);
    }
    /// Encode one request. Return its sequence number.
    pub fn begin(&mut self, h: &(impl Diag + ?Sized), name: &[u8]) -> Result<u32> {
        if self.state != Exchange::Idle {
            return Err(STATE);
        }
        let sequence = self.sequence.wrapping_add(1);
        self.tx = Cleanup { sequence, name }.bytes()?;
        self.sequence = sequence;
        enter(h, &mut self.state, Exchange::Queued);
        Ok(sequence)
    }
    /// Publish or receive a single message without sleeping.
    pub fn step(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
    ) -> Result<Progress> {
        if !matches!(self.state, Exchange::Queued | Exchange::Waiting) {
            return Err(STATE);
        }
        if !self.boot.bind(p.generation()) {
            return Err(failed(h, &mut self.state, Error::Gone));
        }
        raw_step(p, h, &mut self.state, &self.tx, Some(self.sequence))
    }
    /// Wait for the matching acknowledgment. A timeout retains pending state.
    pub async fn finish(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + Sleep + ?Sized),
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Cleanup, self.timeout);
        loop {
            match self.step(p, h)? {
                Progress::Complete(_) => return wait.ready(Ok(())),
                Progress::Sent => (),
                _ => wait.not_yet(self.sequence).await?,
            }
        }
    }
    /// Begin and finish one GLINK cleanup exchange.
    pub async fn execute(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + Sleep + ?Sized),
        name: &[u8],
    ) -> Result<()> {
        self.begin(h, name)?;
        self.finish(p, h).await
    }
}
type Monitor = Channel<[u8; ssctl::MAX_REQUEST], [u8; ssctl::MAX_RESPONSE]>;
/// SSCTL or RPMsg system monitor on one connected endpoint.
#[must_use]
pub struct Sysmon {
    protocol: Protocol,
    bounds: Timeouts,
    state: Exchange,
    channel: Monitor,
    legacy: [u8; wire::MAX_LEGACY],
    length: usize,
    id: u16,
    ack: bool,
}
impl Sysmon {
    /// Allocate the client state in caller memory. Discovery and addresses
    /// remain with the transport.
    pub fn new(protocol: Protocol, bounds: Timeouts) -> Result<Self> {
        let channel = Channel::new([0; ssctl::MAX_REQUEST], [0; ssctl::MAX_RESPONSE])
            .map_err(|_| Error::Invalid(Invalid::Storage))?;
        Ok(Self {
            protocol,
            bounds,
            state: Exchange::Idle,
            channel,
            legacy: [0; wire::MAX_LEGACY],
            length: 0,
            id: 0,
            ack: false,
        })
    }
    /// Current exchange phase.
    pub const fn state(&self) -> Exchange {
        self.state
    }
    /// Drop old state after disconnect or confirmed peer quiescence. Drain
    /// the shutdown IRQ latch before issuing a new shutdown request.
    pub fn reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.channel.reset(h);
        self.ack = false;
        enter(h, &mut self.state, Exchange::Idle);
    }
    /// Start an exchange. This copies all request data.
    pub fn begin(&mut self, h: &(impl Diag + ?Sized), request: Request<'_>) -> Result<()> {
        if self.state != Exchange::Idle {
            return Err(STATE);
        }
        if self.protocol == Protocol::Legacy {
            self.length = wire::legacy(&mut self.legacy, request)?;
        } else {
            self.channel
                .begin(h, |dst, txn| request.write(dst, txn))
                .map_err(|_| Error::Invalid(Invalid::Request))?;
        }
        self.id = request.id();
        self.ack = false;
        enter(h, &mut self.state, Exchange::Queued);
        Ok(())
    }
    fn waiting_for_ack(&self) -> bool {
        matches!(self.protocol, Protocol::Confirmed | Protocol::Acknowledged)
            && self.id == ssctl::SHUTDOWN
            && matches!(self.state, Exchange::Waiting | Exchange::Ack)
    }
    /// Latch a fresh shutdown-ack IRQ. Return false for unrequested,
    /// pre-publication, late or duplicate acknowledgments.
    pub fn acknowledge(&mut self) -> bool {
        if !self.waiting_for_ack() || self.ack {
            return false;
        }
        self.ack = true;
        true
    }
    fn accepted(&mut self, h: &(impl Diag + ?Sized), out: Outcome) -> Progress {
        if self.waiting_for_ack() && !self.ack {
            enter(h, &mut self.state, Exchange::Ack);
            Progress::WaitAck
        } else {
            enter(h, &mut self.state, Exchange::Idle);
            Progress::Complete(out)
        }
    }
    fn response(&mut self, h: &(impl Diag + ?Sized)) -> Result<Progress> {
        let message = self.channel.complete(h).map_err(transport)?;
        let response = Response::parse(message).map_err(|e| Error::Device(Fault::Service(e)))?;
        if !response.status.is_ok() {
            let status = response.status;
            if self.protocol == Protocol::Acknowledged && self.waiting_for_ack() {
                return Ok(self.accepted(h, Outcome::Ack));
            }
            enter(h, &mut self.state, Exchange::Idle);
            return Err(Error::Device(Fault::Status(status)));
        }
        let out = if self.id == ssctl::GET_FAILURE_REASON {
            Outcome::Failure(response.reason.map(Reason::from_bytes).transpose()?)
        } else {
            Outcome::Ack
        };
        Ok(self.accepted(h, out))
    }
    fn ssctl_step(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
    ) -> Result<Progress> {
        if self.state == Exchange::Ack && self.ack {
            return Ok(self.accepted(h, Outcome::Ack));
        }
        let mut ready = None;
        let result = self
            .channel
            .step(p, h, &mut |m| {
                if m.header.kind == Kind::Indication && m.header.id == ssctl::SHUTDOWN {
                    ready = Some(ssctl::shutdown_ready(m));
                }
            })
            .map_err(transport)?;
        match result {
            Step::Idle | Step::Blocked => Ok(Progress::Pending),
            Step::Sent => {
                enter(h, &mut self.state, Exchange::Waiting);
                Ok(Progress::Sent)
            }
            Step::Reply => self.response(h),
            Step::Notice => {
                if let Some(indication) = ready
                    && self.waiting_for_ack()
                {
                    indication.map_err(|e| Error::Device(Fault::Service(e)))?;
                    self.ack = true;
                    if self.state == Exchange::Ack {
                        return Ok(self.accepted(h, Outcome::Ack));
                    }
                    return Ok(Progress::Indication);
                }
                Ok(Progress::Stale)
            }
        }
    }
    /// Publish a request or receive one response or indication. Malformed
    /// data and uncertain transport outcomes require peer recovery.
    pub fn step(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
    ) -> Result<Progress> {
        if matches!(self.state, Exchange::Idle | Exchange::Failed) {
            return Err(STATE);
        }
        self.channel
            .verify_transport(p.generation(), h)
            .map_err(|e| failed(h, &mut self.state, transport(e)))?;
        if self.protocol == Protocol::Legacy {
            return raw_step(p, h, &mut self.state, &self.legacy[..self.length], None);
        }
        self.ssctl_step(p, h).map_err(|e| {
            if self.state == Exchange::Idle {
                e
            } else {
                failed(h, &mut self.state, e)
            }
        })
    }
    /// If a published shutdown times out before the ordinary response, SSCTL
    /// can still confirm through its independent IRQ or readiness indication.
    /// linux: drivers/soc/qcom/sysmon-qmi.c, sysmon_send_shutdown.
    pub fn response_expired(&mut self, h: &(impl Diag + ?Sized)) -> Result<Progress> {
        if !self.waiting_for_ack() || self.state != Exchange::Waiting {
            return Err(STATE);
        }
        self.channel.abandon(h).map_err(transport)?;
        Ok(self.accepted(h, Outcome::Ack))
    }
    /// Finish an exchange. A dropped future leaves it resumable. For a
    /// confirmed shutdown, service a physical IRQ with [Self::acknowledge]
    /// between manual [Self::step] calls or deliver the SSCTL indication.
    pub async fn finish(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + Sleep + ?Sized),
    ) -> Result<Outcome> {
        let bound = if self.protocol == Protocol::Legacy {
            self.bounds.legacy
        } else {
            self.bounds.monitor
        };
        if self.state != Exchange::Ack {
            let mut response = Paced::start(h, Wait::Monitor, bound);
            loop {
                match self.step(p, h)? {
                    Progress::Complete(out) => return response.ready(Ok(out)),
                    Progress::WaitAck => break response.ready(()),
                    Progress::Sent => (),
                    _ => {
                        if let Err(timeout) = response.not_yet(self.id).await {
                            self.channel
                                .verify_transport(p.generation(), h)
                                .map_err(|e| failed(h, &mut self.state, transport(e)))?;
                            if !self.waiting_for_ack() {
                                return Err(timeout.into());
                            }
                            if let Progress::Complete(out) = self.response_expired(h)? {
                                return Ok(out);
                            }
                            break;
                        }
                    }
                }
            }
        }
        let mut wait = Paced::start(h, Wait::Shutdown, self.bounds.shutdown);
        loop {
            if let Progress::Complete(out) = self.step(p, h)? {
                return wait.ready(Ok(out));
            }
            wait.not_yet(self.id).await?;
        }
    }
    /// Start and finish one command.
    pub async fn execute(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + Sleep + ?Sized),
        request: Request<'_>,
    ) -> Result<Outcome> {
        self.begin(h, request)?;
        self.finish(p, h).await
    }
}
