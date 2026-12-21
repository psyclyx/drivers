//! GSA hardware manager over a bound Trusty packet endpoint.
//!
//! A [Channel] pairs a transaction with exactly one [ipc::Packet].
//! Bind to [Image::port] first. Use [Channel::command] to query or
//! transition the processor and [Channel::unload] to release loaded
//! firmware. After a timeout or cancellation inspect [Channel::phase]
//! and resume with [Channel::finish]. The peer has no transaction ID.
//! After transport failure or a malformed reply, discard the connection,
//! bind a new one and query state before touching image memory.
use crate::Image;
pub use gsa::{Command, Error, Fault, Invalid, Phase, Reply, Request, Result, Status, Wait};
use gsa::{Manager, Session};
use hw::{Bound, Diag, Sleep};
use ipc::Packet;

/// Linux transmit buffer and response budget.
pub const LINUX: Bound = Session::LINUX;

/// One connection with room for exactly one outstanding request.
pub struct Channel<P> {
    session: Session,
    port: P,
}
impl<P: Packet> Channel<P> {
    /// Connect a fresh packet endpoint for `image`. Send and receive
    /// are bounded separately, as in Linux gsa_tz.c.
    pub fn new(port: P, image: Image, bound: Bound) -> Result<Self> {
        Ok(Self {
            port,
            session: Session::new(image, bound)?,
        })
    }
    /// Firmware recipient.
    #[inline]
    pub const fn image(&self) -> Image {
        self.session.image()
    }
    /// Current transaction phase.
    #[inline]
    pub const fn phase(&self) -> Phase {
        self.session.phase()
    }
    /// Request retained during a timeout or failed delivery.
    #[inline]
    pub const fn pending(&self) -> Option<Request> {
        self.session.pending()
    }
    /// Return the endpoint to the caller. Disconnect it before reusing
    /// a port with outstanding work or failed delivery.
    pub fn into_port(self) -> P {
        self.port
    }
    /// Queue one request without sending it.
    pub fn begin(&mut self, h: &(impl Diag + ?Sized), request: Request) -> Result<()> {
        self.session.begin(h, request)
    }
    /// Drop a request that was never accepted by the endpoint.
    pub fn cancel_unsent(&mut self, h: &(impl Diag + ?Sized)) -> Result<Request> {
        self.session.cancel_unsent(h)
    }
    /// Make a single nonblocking attempt to transmit a queued packet.
    #[inline]
    pub fn try_send(&mut self, h: &(impl Diag + ?Sized)) -> Result<bool> {
        self.session.try_send(h, |bytes| self.port.try_send(bytes))
    }
    /// Make a single nonblocking attempt to consume the response.
    #[inline]
    pub fn try_recv(&mut self, h: &(impl Diag + ?Sized)) -> Result<Option<Reply>> {
        self.session.try_recv(h, |bytes| self.port.try_recv(bytes))
    }
    /// Continue the current request without replaying a sent command.
    pub async fn finish<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Reply> {
        if self.phase() == Phase::Queued {
            self.session
                .send(h, |bytes| self.port.try_send(bytes))
                .await?;
        }
        self.session
            .recv(h, |bytes| self.port.try_recv(bytes))
            .await
    }
    /// Return the service's state after a query or transition.
    pub async fn command<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        command: Command,
    ) -> Result<Status> {
        Manager::command(self, h, command).await
    }
    /// Release the loaded firmware, including a partially loaded DSP set.
    pub async fn unload<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        Manager::unload(self, h).await
    }
}
impl<P: Packet> Manager for Channel<P> {
    #[inline]
    fn image(&self) -> Image {
        self.image()
    }
    #[inline]
    fn phase(&self) -> Phase {
        self.phase()
    }
    #[inline]
    fn pending(&self) -> Option<Request> {
        self.pending()
    }
    async fn exchange<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        request: Request,
    ) -> Result<Reply> {
        self.begin(h, request)?;
        self.finish(h).await
    }
    async fn finish<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Reply> {
        self.finish(h).await
    }
}
