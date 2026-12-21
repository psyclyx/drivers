//! Borrowed data path and bounded channel operations.
use super::{
    Channel, Device, Message, Status, Timeouts,
    ctrl::STATE,
    device::OFFLINE,
    wire::{Object, Response},
};
use crate::error::{Error, Fault, Result, Wait};
use hw::{Barrier, Diag, DmaBuffer, Hal, wait};
use trusty::Trusty;
/// Exclusive access to one running IPC device. The table borrow prevents
/// shutdown during a send or receive. A caller may drop this view between
/// operations. Channel state and notification progress stay in the device.
pub struct Session<
    'a,
    D,
    S,
    H: ?Sized,
    const R: usize,
    const T: usize,
    const C: usize,
    const L: usize,
> {
    pub(super) d: &'a mut Device<D, R, T, C, L>,
    pub(super) t: &'a mut S,
    pub(super) h: &'a H,
    pub(super) timeouts: Timeouts,
}
impl<
    D: DmaBuffer,
    S: Trusty,
    H: Barrier + Diag + ?Sized,
    const R: usize,
    const T: usize,
    const C: usize,
    const L: usize,
> Session<'_, D, S, H, R, T, C, L>
{
    /// Check for used buffers after any secure monitor return. This is also
    /// the polling path. One call processes at most one ring of completions.
    #[inline]
    pub fn pump(&mut self) -> Result<()> {
        self.d.service(self.t, self.h)
    }
    /// Submit coalesced notifications. A false result means that a worker
    /// must retry. A transport error leaves the notification pending.
    #[inline]
    pub fn flush(&mut self) -> Result<bool> {
        self.d.flush(self.t, self.h)
    }
    /// The last reported online state.
    pub const fn online(&self) -> bool {
        self.d.online
    }
    /// Allocate a local address before sending a connection request.
    pub fn allocate(&mut self) -> Result<Channel> {
        self.d.allocate()
    }
    /// Return the latest state without polling.
    pub fn status(&self, ch: Channel) -> Result<Status> {
        self.d.status(ch)
    }
    /// Submit one connection attempt. False means the ring is full.
    pub fn try_connect(&mut self, ch: Channel, name: &[u8]) -> Result<bool> {
        self.pump()?;
        let sent = self.d.connect(self.h, ch, name)?;
        if sent {
            self.flush()?;
        }
        Ok(sent)
    }
    /// Send a disconnect if needed and release this channel's retained RX
    /// pages. False leaves the channel open.
    pub fn try_close(&mut self, ch: Channel) -> Result<bool> {
        self.pump()?;
        let sent = self.d.close(self.h, ch)?;
        if sent {
            self.flush()?;
        }
        Ok(sent)
    }
    /// Submit a data message. Grants for all attached objects stay with
    /// the caller until [`Device::take_release`] reports them. A notification
    /// error after posting must be retried with [`Self::flush`], without
    /// resubmitting the message.
    #[inline]
    pub fn try_send(&mut self, ch: Channel, data: &[u8], objects: &[Object]) -> Result<bool> {
        self.pump()?;
        let sent = self.d.send(self.h, ch, data, objects)?;
        if sent {
            self.flush()?;
        }
        Ok(sent)
    }
    /// Inspect the next message and required capacities without consuming it.
    #[inline]
    pub fn peek(&mut self, ch: Channel) -> Result<Option<Message>> {
        self.pump()?;
        self.d.peek(ch)
    }
    /// Receive one complete frame and recycle its page. Insufficient
    /// capacity leaves the frame pending. Call [`Self::flush`] before sleeping
    /// to notify the peer of the newly posted receive buffer.
    #[inline]
    pub fn try_recv(
        &mut self,
        ch: Channel,
        out: &mut [u8],
        objects: &mut [Object],
    ) -> Result<Option<Message>> {
        self.pump()?;
        self.d.recv(self.h, ch, out, objects)
    }
    /// A byte-message channel for an [`ipc::Packet`] client. Polls drive
    /// both queues. Use the session API for frames carrying objects.
    pub fn port(&mut self, ch: Channel) -> impl ipc::Packet<Error = Error> + '_ {
        Port {
            session: self,
            channel: ch,
        }
    }
}
impl<
    D: DmaBuffer,
    S: Trusty,
    H: Hal + ?Sized,
    const R: usize,
    const T: usize,
    const C: usize,
    const L: usize,
> Session<'_, D, S, H, R, T, C, L>
{
    /// Wait for GO_ONLINE, processing notifications during the wait.
    pub async fn wait_online(&mut self) -> Result<()> {
        wait::until(
            self.h,
            Wait::TrustyOnline,
            self.timeouts.online,
            || match self.pump() {
                Err(e) => Some(Err(e)),
                Ok(()) if self.online() => Some(Ok(())),
                Ok(()) => None,
            },
        )
        .await?
    }
    /// Wait for the response to an already posted connection attempt.
    /// This also resumes a cancelled [`Self::connect`] after submission.
    pub async fn wait_connected(&mut self, ch: Channel) -> Result<Response> {
        wait::until(
            self.h,
            Wait::TrustyConnect,
            self.timeouts.connect,
            || match self.pump().and_then(|()| self.status(ch)) {
                Err(e) => Some(Err(e)),
                Ok(Status::Connecting) => None,
                Ok(Status::Connected(r)) => Some(Ok(r)),
                Ok(Status::Disconnected) => Some(Err(OFFLINE)),
                Ok(Status::Rejected(v)) => Some(Err(Error::Device(Fault::TrustyRejected(v)))),
                Ok(Status::Available) => Some(Err(STATE)),
            },
        )
        .await?
    }
    /// Connect an allocated channel. The address remains valid on timeout
    /// and may be explicitly closed.
    pub async fn connect(&mut self, ch: Channel, name: &[u8]) -> Result<Response> {
        wait::until(
            self.h,
            Wait::TrustySpace,
            self.timeouts.space,
            || match self.try_connect(ch, name) {
                Ok(true) => Some(Ok(())),
                Ok(false) => None,
                Err(e) => Some(Err(e)),
            },
        )
        .await??;
        self.wait_connected(ch).await
    }
    /// Wait for TX space if a disconnect packet is needed.
    pub async fn close(&mut self, ch: Channel) -> Result<()> {
        wait::until(
            self.h,
            Wait::TrustySpace,
            self.timeouts.space,
            || match self.try_close(ch) {
                Ok(true) => Some(Ok(())),
                Ok(false) => None,
                Err(e) => Some(Err(e)),
            },
        )
        .await?
    }
}
struct Port<'a, 'b, D, S, H: ?Sized, const R: usize, const T: usize, const C: usize, const L: usize>
{
    session: &'a mut Session<'b, D, S, H, R, T, C, L>,
    channel: Channel,
}
impl<
    D: DmaBuffer,
    S: Trusty,
    H: Barrier + Diag + ?Sized,
    const R: usize,
    const T: usize,
    const C: usize,
    const L: usize,
> ipc::Packet for Port<'_, '_, D, S, H, R, T, C, L>
{
    type Error = Error;
    #[inline]
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool> {
        self.session.try_send(self.channel, bytes, &[])
    }
    #[inline]
    fn try_recv(&mut self, out: &mut [u8]) -> Result<Option<usize>> {
        Ok(self
            .session
            .try_recv(self.channel, out, &mut [])?
            .map(|m| m.bytes))
    }
}
