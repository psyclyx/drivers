//! One in-flight hardware-manager exchange. linux: gsa_tz.c,
//! gsa_core.c gsa_tz_send_hwmgr_state_cmd and its unload counterpart.
use crate::{Error, Fault, Image, Invalid, Reply, Request, Result, Wait, error::transport};
use hw::{Bound, Diag, Sleep, error::BusError, lifecycle::enter, time::ms, wait};

/// Single-request channel state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// No request or unread response.
    Ready,
    /// No send has succeeded. Submission can be retried or cancelled.
    Queued,
    /// One packet was accepted. Only receive can advance this request.
    Waiting,
    /// Rebind before any further use.
    Failed,
}
hw::staged! {Phase{
    Ready=>Configured,Queued=>Configured,Waiting=>Running,Failed=>Failed,
}}

/// One of the services carried by the GSA Trusty request channel.
/// Each protocol defines its fixed scratch size and validates replies.
/// A remote refusal is represented by [`Fault::Status`], which consumes
/// the response without invalidating the connection.
pub trait Protocol: Copy {
    /// Request retained until the response is accepted.
    type Request: Copy;
    /// Service-specific result.
    type Reply;
    /// Encoded request. Only the bytes in the AsRef slice are sent.
    type Message: AsRef<[u8]>;
    /// Scratch storage used on one synchronous receive attempt.
    type Buffer: AsMut<[u8]>;
    /// Validate and encode a request.
    fn encode(self, request: Self::Request) -> Result<Self::Message>;
    /// Allocate a private response area.
    fn buffer() -> Self::Buffer;
    /// Check the response direction, command, status and payload.
    fn decode(self, request: Self::Request, packet: &[u8]) -> Result<Self::Reply>;
}
impl AsRef<[u8]> for crate::Message {
    fn as_ref(&self) -> &[u8] {
        self.bytes()
    }
}
impl Protocol for Image {
    type Request = Request;
    type Reply = Reply;
    type Message = crate::Message;
    type Buffer = [u8; 12];
    fn encode(self, request: Request) -> Result<Self::Message> {
        request.encode(self)
    }
    fn buffer() -> Self::Buffer {
        [0; 12]
    }
    fn decode(self, request: Request, packet: &[u8]) -> Result<Reply> {
        request.decode(self, packet)
    }
}
/// A single hardware manager channel.
pub type Session = Exchange<Image>;
impl Exchange<Image> {
    /// Firmware recipient.
    #[inline]
    pub const fn image(&self) -> Image {
        self.protocol
    }
}
/// Request and publication state for one authenticated connection.
/// Upon disconnection, discard this value and create a fresh session
/// for the new connection after reconciling remote ownership.
pub struct Exchange<P: Protocol> {
    protocol: P,
    bound: Bound,
    phase: Phase,
    pending: Option<P::Request>,
}
impl<P: Protocol> Exchange<P> {
    /// Linux has separate 10-second buffer and message waits.
    pub const LINUX: Bound = Bound::new(ms(10_000), ms(1));

    /// Attach an empty session. The transport must already be connected
    /// to the matching service with no outstanding messages.
    pub const fn new(protocol: P, bound: Bound) -> Result<Self> {
        if bound.poll.is_zero() {
            return Err(Error::Invalid(Invalid::Timing));
        }
        Ok(Self {
            protocol,
            bound,
            phase: Phase::Ready,
            pending: None,
        })
    }
    /// Budget for each send or receive attempt.
    #[inline]
    pub const fn bound(&self) -> Bound {
        self.bound
    }
    /// Current publication phase.
    #[inline]
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Pending operation. Preserved on protocol or transport failure.
    #[inline]
    pub const fn pending(&self) -> Option<P::Request> {
        self.pending
    }
    fn request(&self, phase: Phase) -> Result<P::Request> {
        if self.phase != phase {
            return Err(Invalid::State.into());
        }
        self.pending.ok_or_else(|| Invalid::State.into())
    }

    /// Validate and queue one operation without accessing the endpoint.
    pub fn begin(&mut self, h: &(impl Diag + ?Sized), request: P::Request) -> Result<()> {
        if self.phase != Phase::Ready {
            return Err(Invalid::State.into());
        }
        self.protocol.encode(request)?;
        self.pending = Some(request);
        enter(h, &mut self.phase, Phase::Queued);
        Ok(())
    }
    /// Drop an operation which has never reached the endpoint.
    pub fn cancel_unsent(&mut self, h: &(impl Diag + ?Sized)) -> Result<P::Request> {
        let request = self.request(Phase::Queued)?;
        self.pending = None;
        enter(h, &mut self.phase, Phase::Ready);
        Ok(request)
    }

    /// Poll one transmit attempt. A false return means the packet
    /// was not queued. Transport errors leave delivery uncertain.
    #[inline]
    pub fn try_send<E: BusError>(
        &mut self,
        h: &(impl Diag + ?Sized),
        send: impl FnOnce(&[u8]) -> core::result::Result<bool, E>,
    ) -> Result<bool> {
        let m = self.protocol.encode(self.request(Phase::Queued)?)?;
        match send(m.as_ref()) {
            Ok(false) => Ok(false),
            Ok(true) => {
                enter(h, &mut self.phase, Phase::Waiting);
                Ok(true)
            }
            Err(e) => {
                enter(h, &mut self.phase, Phase::Failed);
                Err(transport(e))
            }
        }
    }

    /// Receive and validate at most one packet. A rejected operation
    /// consumes its response, a malformed one requires rebinding.
    #[inline]
    pub fn try_recv<E: BusError>(
        &mut self,
        h: &(impl Diag + ?Sized),
        recv: impl FnOnce(&mut [u8]) -> core::result::Result<Option<usize>, E>,
    ) -> Result<Option<P::Reply>> {
        let request = self.request(Phase::Waiting)?;
        let mut scratch = P::buffer();
        let data = scratch.as_mut();
        let result = match recv(data) {
            Ok(None) => return Ok(None),
            Ok(Some(n)) => data
                .get(..n)
                .ok_or(Error::Device(Fault::Reply))
                .and_then(|bytes| self.protocol.decode(request, bytes)),
            Err(e) => Err(transport(e)),
        };
        if matches!(result, Ok(_) | Err(Error::Device(Fault::Status(_)))) {
            self.pending = None;
            enter(h, &mut self.phase, Phase::Ready);
        } else {
            enter(h, &mut self.phase, Phase::Failed);
        }
        result.map(Some)
    }

    /// Wait for a single successful enqueue. Retry after a timeout
    /// while [Phase::Queued] or call [Self::cancel_unsent].
    pub async fn send<H: Sleep + Diag + ?Sized, E: BusError>(
        &mut self,
        h: &H,
        mut send: impl FnMut(&[u8]) -> core::result::Result<bool, E>,
    ) -> Result<()> {
        wait::until(h, Wait::Send, self.bound, || {
            match self.try_send(h, &mut send) {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    /// Wait for a response. Resume the same wait after cancellation
    /// or timeout, keeping the original endpoint alive.
    pub async fn recv<H: Sleep + Diag + ?Sized, E: BusError>(
        &mut self,
        h: &H,
        mut recv: impl FnMut(&mut [u8]) -> core::result::Result<Option<usize>, E>,
    ) -> Result<P::Reply> {
        wait::until(h, Wait::Reply, self.bound, || {
            self.try_recv(h, &mut recv).transpose()
        })
        .await?
    }
}
