//! Single-packet Trusty exchanges backed by caller-provided storage.
use crate::{
    Error, Fault, Invalid, Result, Wait,
    wire::{self, Command, Header, MAX_PACKET, Operation, REQUEST, RESPONSE},
};
use dp::hdcp::legacy::MAX_LIST;
use gsa::{Exchange, Phase};
use hw::{Bound, Diag, Sleep};
use ipc::Packet;

/// Scratch for one service request or response and a legacy selector
/// list. The list is read once from a destructive FIFO. A new response
/// can be verified without draining it twice. No secret keys are stored.
pub struct Scratch {
    frame: [u8; MAX_PACKET],
    pub(crate) selectors: [u8; MAX_LIST],
}
impl Scratch {
    /// Initially empty storage.
    pub const EMPTY: Self = Self {
        frame: [0; MAX_PACKET],
        selectors: [0; MAX_LIST],
    };
    pub(crate) fn prepare(&mut self, operation: Operation) -> &mut [u8] {
        self.frame.fill(0);
        let body = &mut self.frame[REQUEST..REQUEST + wire::HCI];
        wire::put(body, 0, operation as u32);
        body
    }
    pub(crate) fn prepare_legacy(&mut self, info: [u8; 2], n: usize, v: [u8; 20]) {
        self.prepare(Operation::VerifyV);
        let body = &mut self.frame[REQUEST..REQUEST + wire::HCI];
        wire::put(body, 4, n as u32);
        body[8..10].copy_from_slice(&info);
        body[10..10 + n].copy_from_slice(&self.selectors[..n]);
        body[10 + MAX_LIST..30 + MAX_LIST].copy_from_slice(&v);
    }
    pub(crate) fn response(&self) -> &[u8] {
        &self.frame[RESPONSE..]
    }
    pub(crate) fn clear(&mut self) {
        self.frame.fill(0);
        self.selectors.fill(0);
    }
}

pub(crate) struct Channel<'a, P> {
    port: P,
    pub(crate) exchange: Exchange<Header>,
    pub(crate) scratch: &'a mut Scratch,
}
fn fail(cmd: Command, e: gsa::Error) -> Error {
    match e {
        gsa::Error::Gone => Error::Gone,
        gsa::Error::Timeout {
            waiting_for,
            timeout,
        } => Error::Timeout {
            waiting_for: match waiting_for {
                gsa::Wait::Send => Wait::Send,
                gsa::Wait::Reply => Wait::Reply,
            },
            timeout,
        },
        gsa::Error::Device(gsa::Fault::Transport(k)) => Fault::Port(k).into(),
        gsa::Error::Device(gsa::Fault::Status(status)) => Fault::Status {
            command: cmd,
            status,
        }
        .into(),
        gsa::Error::Device(gsa::Fault::Reply) => Fault::Reply(cmd).into(),
        gsa::Error::Invalid(_) | gsa::Error::Unsupported(_) => Invalid::State.into(),
    }
}
impl<'a, P: Packet> Channel<'a, P> {
    pub(crate) fn new(port: P, scratch: &'a mut Scratch, bound: Bound) -> Result<Self> {
        let exchange = Exchange::new(Header, bound).map_err(|_| Invalid::Timing)?;
        scratch.clear();
        Ok(Self {
            port,
            exchange,
            scratch,
        })
    }
    pub(crate) fn release(self) -> P {
        self.scratch.clear();
        self.port
    }
    async fn receive(&mut self, h: &(impl Sleep + Diag + ?Sized), cmd: Command) -> Result<u32> {
        let frame = &mut self.scratch.frame;
        self.exchange
            .recv(h, |prefix| {
                let Some(n) = self.port.try_recv(frame)? else {
                    return Ok::<_, P::Error>(None);
                };
                // Only an exact scalar or scalar + full union can provide
                // a legal header. Zero means a malformed frame to Exchange.
                let keep = wire::prefix_len(n);
                prefix[..keep].copy_from_slice(&frame[..keep]);
                Ok(Some(keep))
            })
            .await
            .map_err(|e| fail(cmd, e))
    }
    // linux: teeif.c hdcp_tee_comm_xchg_internal. The channel has no
    // transaction identifier. Never retransmit an accepted packet.
    pub(crate) async fn call(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        cmd: Command,
    ) -> Result<u32> {
        match self.exchange.phase() {
            Phase::Failed => return Err(Fault::Channel.into()),
            Phase::Ready => self.exchange.begin(h, cmd).map_err(|e| fail(cmd, e))?,
            _ if self.exchange.pending() != Some(cmd) => return Err(Invalid::State.into()),
            _ => {}
        }
        if self.exchange.phase() == Phase::Queued {
            let frame = &mut self.scratch.frame;
            if let Command::Protocol(op) = cmd
                && wire::get(frame, REQUEST) != op as u32
            {
                return Err(Invalid::State.into());
            }
            self.exchange
                .send(h, |header| {
                    frame[..REQUEST].copy_from_slice(header);
                    self.port.try_send(&frame[..cmd.request_len()])
                })
                .await
                .map_err(|e| fail(cmd, e))?;
        }
        self.receive(h, cmd).await
    }
    pub(crate) async fn protocol(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: Operation,
    ) -> Result<&[u8]> {
        self.call(h, Command::Protocol(op)).await?;
        Ok(self.scratch.response())
    }
    pub(crate) async fn drain(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        match self.exchange.phase() {
            Phase::Failed => return Err(Fault::Channel.into()),
            Phase::Ready => {}
            Phase::Queued => {
                self.exchange.cancel_unsent(h).map_err(|_| Invalid::State)?;
            }
            Phase::Waiting => {
                let cmd = self.exchange.pending().ok_or(Invalid::State)?;
                match self.receive(h, cmd).await {
                    // linux: auth-control.c DP_DISCONNECT proceeds with
                    // teardown even after a rejected authentication.
                    Err(e @ Error::Device(Fault::Status { .. })) => {
                        hw::ignore(h, Wait::Release, Err::<(), _>(e));
                    }
                    r => {
                        r?;
                    }
                }
            }
        }
        Ok(())
    }
}
