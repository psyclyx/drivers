//! Serialized service operations with a resumable publication point.
use crate::{Invalid, Phase, Reply, Request, Result, wire::Media};
use gsa::Exchange;
use hw::{Bound, Diag, Sleep};
use ipc::Packet;
/// Upper limits for a single channel exchange.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Independent budgets for acquiring space and awaiting a reply.
    pub packet: Bound,
}
impl Timeouts {
    /// linux: gsa_tz.c TZ_BUF_TIMEOUT and TZ_MSG_TIMEOUT.
    pub const LINUX: Self = Self {
        packet: Exchange::<Media>::LINUX,
    };
}
/// Media transport settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Channel deadlines.
    pub timeouts: Timeouts,
}
impl Config {
    /// Linux service limits.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
    };
}
/// A single request channel to the trusted application.
pub struct Controller<P> {
    port: P,
    exchange: Exchange<Media>,
}
impl<P: Packet> Controller<P> {
    /// Attach an idle channel already connected to [`crate::PORT`].
    pub fn new(port: P, cfg: Config) -> Result<Self> {
        let exchange = Exchange::new(Media, cfg.timeouts.packet)?;
        Ok(Self { port, exchange })
    }
    /// Publication stage.
    pub const fn phase(&self) -> Phase {
        self.exchange.phase()
    }
    /// Pending or uncertain request.
    pub const fn pending(&self) -> Option<Request> {
        self.exchange.pending()
    }
    /// Recover the channel. Close a failed or interrupted channel before
    /// allowing an unrelated request to use the same port.
    pub fn into_port(self) -> P {
        self.port
    }
    /// Enqueue one command locally.
    pub fn begin(&mut self, h: &(impl Diag + ?Sized), r: Request) -> Result<()> {
        self.exchange.begin(h, r)
    }
    /// Withdraw a command before submission.
    pub fn cancel_unsent(&mut self, h: &(impl Diag + ?Sized)) -> Result<Request> {
        self.exchange.cancel_unsent(h)
    }
    /// Make one attempt to publish.
    #[inline]
    pub fn try_send(&mut self, h: &(impl Diag + ?Sized)) -> Result<bool> {
        self.exchange.try_send(h, |b| self.port.try_send(b))
    }
    /// Make one attempt to consume a response.
    #[inline]
    pub fn try_recv(&mut self, h: &(impl Diag + ?Sized)) -> Result<Option<Reply>> {
        self.exchange.try_recv(h, |b| self.port.try_recv(b))
    }
    /// Wait for an unsubmitted or outstanding operation. A lost wakeup or
    /// cancelled wait never causes the same operation to be published twice.
    pub async fn finish<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Reply> {
        if self.phase() == Phase::Queued {
            self.exchange.send(h, |b| self.port.try_send(b)).await?;
        }
        self.exchange.recv(h, |b| self.port.try_recv(b)).await
    }
    /// Issue a request, or resume an identical pending request.
    pub async fn call<H: Sleep + Diag + ?Sized>(&mut self, h: &H, r: Request) -> Result<Reply> {
        match self.pending() {
            None => self.begin(h, r)?,
            Some(current) if current == r => {}
            Some(_) => return Err(Invalid::State.into()),
        }
        self.finish(h).await
    }
    /// Request the configured media engine protection mode.
    pub async fn protect<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: u32,
        enabled: bool,
    ) -> Result<()> {
        self.call(h, Request::Protection { id, enabled }).await?;
        Ok(())
    }
    /// Obtain the complete set of bins. On error the output is unchanged.
    pub async fn histogram<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        dqe: u8,
        channel: u8,
        out: &mut [u16; 256],
    ) -> Result<()> {
        let reply = self.call(h, Request::Histogram { dqe, channel }).await?;
        out.copy_from_slice(reply.bins().ok_or(Invalid::State)?);
        Ok(())
    }
}
