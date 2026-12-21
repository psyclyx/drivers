//! Serialized UCI requests with interleaved application and diagnostic
//! traffic. A timed-out wait resumes without republishing the command.
//!
//! linux: qm35-spi.c uci_write and uci_read, hsspi_uci.c uci_received.
//! UCI has no transaction ID. Only one control request is in flight.
use crate::{Block, Controller, Fault, Invalid, Layer, Link, Result, Wait};
use hw::{Diag, Sleep, wait::Paced};
use uci::{Frame, Frames, Id, Kind, Message, Response};

mod data;
pub use data::{DataOptions, Sender, Status};

/// Unrelated traffic observed while a command is in progress.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Incoming<'a> {
    /// One complete wire packet, possibly part of a larger message.
    Packet(Frame<'a>),
    /// A block on a different upper layer.
    Other(Block<'a>),
}
/// Request ownership.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// No pending request.
    Idle,
    /// Transmission in progress or interrupted.
    Sending(Id),
    /// Published, waiting for a complete reply.
    Waiting(Id),
    /// Complete response stored.
    Ready(Id),
    /// Invalid response or interrupted write. Reset before reusing.
    Failed(Id),
}
/// One serialized UCI client. All storage is borrowed. Use a separate
/// [`uci::Assembler`] per interleaved stream in the event consumer.
pub struct Client<'a> {
    tx: &'a mut [u8],
    rx: &'a mut [u8],
    reply: &'a mut [u8],
    pos: usize,
    phase: Phase,
}
impl<'a> Client<'a> {
    /// Supply space for one TX packet, a packed RX transport block and
    /// one complete response without its wire headers.
    pub fn new(tx: &'a mut [u8], rx: &'a mut [u8], reply: &'a mut [u8]) -> Result<Self> {
        if tx.len() <= uci::HEADER || rx.len() < uci::HEADER || reply.is_empty() {
            return Err(Invalid::Buffer.into());
        }
        Ok(Self {
            tx,
            rx,
            reply,
            pos: 0,
            phase: Phase::Idle,
        })
    }
    /// Inspect request ownership.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Forget a pending request once the host has reset or drained all
    /// outstanding replies and stale fragments.
    pub fn after_reset(&mut self) {
        self.phase = Phase::Idle;
        self.pos = 0;
    }
    /// Drain one unsolicited block while idle. Deliver complete wire
    /// packets in order, even if a block contains several UCI packets.
    pub async fn pump<L: Link + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<L::Pin>,
        l: &mut L,
        h: &H,
        event: &mut impl FnMut(Incoming<'_>),
    ) -> Result<bool> {
        if self.phase != Phase::Idle {
            return Err(Invalid::Pending.into());
        }
        let Some(block) = c.poll(l, h, self.rx).await? else {
            return Ok(false);
        };
        if block.layer() == Some(Layer::Uci) {
            for packet in Frames::new(block.bytes).map_err(Fault::Uci)? {
                event(Incoming::Packet(packet));
            }
        } else {
            event(Incoming::Other(block));
        }
        Ok(true)
    }
    /// Send a logical command or a single application packet for which
    /// the host already reserved a credit and checked the device limit.
    /// A successful data send returns to idle. Observe transfer status
    /// separately in the incoming stream. [`Self::sender`] tracks credits,
    /// fragments a send and collects its matching transfer notification.
    pub async fn begin<L: Link + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<L::Pin>,
        l: &mut L,
        h: &H,
        m: Message<'_>,
    ) -> Result<()> {
        if self.phase != Phase::Idle || c.pending().is_some() {
            return Err(Invalid::Pending.into());
        }
        c.running()?;
        if !matches!(m.id.kind, Kind::Command | Kind::Data) {
            return Err(Invalid::Packet.into());
        }
        let limit = self.tx.len().min(usize::from(u16::MAX)) - uci::HEADER;
        let parts = m.fragments(limit).map_err(|_| Invalid::Packet)?;
        if m.id.kind == Kind::Data && parts.len() != 1 {
            return Err(Invalid::Length.into());
        }
        self.phase = Phase::Sending(m.id);
        self.pos = 0;
        for packet in parts {
            let len = packet.encode(self.tx).map_err(|_| Invalid::Packet)?;
            if let Err(e) = c
                .write(l, h, Layer::Uci, &self.tx[..len], !packet.more)
                .await
            {
                self.phase = Phase::Failed(m.id);
                return Err(e);
            }
        }
        self.phase = if m.id.kind == Kind::Data {
            Phase::Idle
        } else {
            Phase::Waiting(m.id)
        };
        Ok(())
    }
    fn accept(
        id: Id,
        pos: &mut usize,
        reply: &mut [u8],
        block: Block<'_>,
        event: &mut impl FnMut(Incoming<'_>),
    ) -> Result<bool> {
        if block.layer() != Some(Layer::Uci) {
            event(Incoming::Other(block));
            return Ok(false);
        }
        let packets = Frames::new(block.bytes).map_err(Fault::Uci)?;
        let mut done = false;
        for part in packets {
            if part.id.matches(id) && !done {
                let end = pos.checked_add(part.payload.len()).ok_or(Invalid::Length)?;
                reply
                    .get_mut(*pos..end)
                    .ok_or(Invalid::Buffer)?
                    .copy_from_slice(part.payload);
                *pos = end;
                done = !part.more;
            } else {
                event(Incoming::Packet(part));
            }
        }
        Ok(done)
    }
    /// Service at most one block. Returns true once the expected reply
    /// is complete. Notifications and unrelated replies are delivered
    /// even when packed with the matching response.
    pub async fn step<L: Link + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<L::Pin>,
        l: &mut L,
        h: &H,
        event: &mut impl FnMut(Incoming<'_>),
    ) -> Result<bool> {
        let id = match self.phase {
            Phase::Ready(_) => return Ok(true),
            Phase::Waiting(id) => id,
            _ => return Err(Invalid::State.into()),
        };
        let Some(block) = c.poll(l, h, self.rx).await? else {
            return Ok(false);
        };
        match Self::accept(id, &mut self.pos, self.reply, block, event) {
            Ok(done) => {
                if done {
                    self.phase = Phase::Ready(id);
                }
                Ok(done)
            }
            Err(e) => {
                self.phase = Phase::Failed(id);
                Err(e)
            }
        }
    }
    fn response(&self, request: Id) -> Result<Response<'_>> {
        let message = Message {
            id: request.response(),
            payload: &self.reply[..self.pos],
        };
        Response::parse(message, request).map_err(|e| Fault::Uci(e).into())
    }
    /// Take a complete response, preserving its device status.
    pub fn complete(&mut self) -> Result<Response<'_>> {
        let Phase::Ready(request) = self.phase else {
            return Err(Invalid::State.into());
        };
        self.phase = Phase::Idle;
        self.response(request)
    }
    /// Continue the outstanding wait. A timeout retains [`Phase::Waiting`].
    pub async fn finish<L: Link + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<L::Pin>,
        l: &mut L,
        h: &H,
        event: &mut impl FnMut(Incoming<'_>),
    ) -> Result<Response<'_>> {
        let mut wait = Paced::start(h, Wait::Response, c.config().timeouts.reply);
        loop {
            if self.step(c, l, h, event).await? {
                return wait.ready(self.complete());
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Send a command with a bounded allowance for explicit UCI packet
    /// retries. Drain unrelated traffic first using [`Self::pump`]. A
    /// CORE_GENERIC_ERROR_NTF has no transaction ID, so serialize all
    /// requests, including data. A late or contradictory retry after a
    /// partial reply requires reset. Only status 10 can repeat a command.
    /// A response timeout leaves [`Phase::Waiting`] for [`Self::finish`].
    ///
    /// AOSP uwb_core/src/uci/uci_manager.rs, retry_uci_cmd.
    pub async fn call_retry<L: Link + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<L::Pin>,
        l: &mut L,
        h: &H,
        m: Message<'_>,
        mut retries: u8,
        event: &mut impl FnMut(Incoming<'_>),
    ) -> Result<Response<'_>> {
        if m.id.kind != Kind::Command {
            return Err(Invalid::Packet.into());
        }
        if self.phase != Phase::Idle || c.available(l)? {
            return Err(Invalid::Pending.into());
        }
        self.begin(c, l, h, m).await?;
        let mut wait = Paced::start(h, Wait::Response, c.config().timeouts.reply);
        loop {
            let mut retry = false;
            let done = self
                .step(c, l, h, &mut |incoming| {
                    if let Incoming::Packet(f) = incoming
                        && f.id.kind == Kind::Notification
                        && (f.id.group, f.id.opcode) == (0, 7)
                        && !f.more
                        && f.payload == [10]
                    {
                        retry = true;
                    }
                    event(incoming);
                })
                .await?;
            if retry && (done || self.pos != 0) {
                self.phase = Phase::Failed(m.id);
                return Err(Fault::Uci(uci::Error::Mismatch).into());
            }
            if done && (self.response(m.id)?.status != 10 || retries == 0) {
                return wait.ready(self.complete());
            }
            if done || retry {
                self.phase = Phase::Idle;
                if retries == 0 {
                    return Err(Fault::Uci(uci::Error::Status(10)).into());
                }
                if c.available(l)? {
                    self.phase = Phase::Failed(m.id);
                    return Err(Fault::Uci(uci::Error::Mismatch).into());
                }
                retries -= 1;
                self.begin(c, l, h, m).await?;
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Send a command and collect its response.
    pub async fn call<L: Link + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<L::Pin>,
        l: &mut L,
        h: &H,
        m: Message<'_>,
        event: &mut impl FnMut(Incoming<'_>),
    ) -> Result<Response<'_>> {
        if m.id.kind != Kind::Command {
            return Err(Invalid::Packet.into());
        }
        self.begin(c, l, h, m).await?;
        self.finish(c, l, h, event).await
    }
}
