//! One outstanding request and one notification per channel.
//! linux: exynos-adv-tracer.c adv_tracer_ipc_send_data_polling_timeout,
//! adv_tracer_ipc_irq_handler and adv_tracer_ipc_send_data_async.
use crate::{
    Channel, Controller, Error, Fault, Invalid, Message, Mode, Result, State, Wait,
    error::mailbox,
    wire::{
        BOOT_DBGC, BUSY, CH_CLEAR, COUNT, EXCEPTION_DBGC, ONE_WAY, RESPONSE, SJTAG_STATUS,
        SJTAG_TIME,
    },
};
use gs_mailbox::{Config as Geometry, Half, Mailbox};
use hw::{Barrier, Diag, Fence, Hal, Mmio, Sleep, lifecycle::enter, wait};

/// Software handle to a posted request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ticket {
    channel: Channel,
    serial: u64,
    command: u16,
    mode: Mode,
}
impl Ticket {
    /// Target endpoint.
    #[must_use]
    pub const fn channel(self) -> Channel {
        self.channel
    }
    /// Service operation.
    #[must_use]
    pub const fn command(self) -> u16 {
        self.command
    }
    /// Completion path.
    #[must_use]
    pub const fn mode(self) -> Mode {
        self.mode
    }
}
/// Firmware notification. The platform owns recovery policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Notice {
    /// DBGC booted.
    Boot,
    /// Remote exception words.
    Exception([u32; 3]),
    /// Plugin-originated event.
    Plugin(Message),
}
#[derive(Clone, Copy)]
pub(crate) struct Slot {
    pub(crate) channel: Option<Channel>,
    pub(crate) pending: Option<Ticket>,
    reply: Option<Message>,
    pub(crate) notice: Option<Notice>,
}
impl Slot {
    pub(crate) const EMPTY: Self = Self {
        channel: None,
        pending: None,
        reply: None,
        notice: None,
    };
    pub(crate) const fn new(ch: Channel) -> Self {
        Self {
            channel: Some(ch),
            ..Self::EMPTY
        }
    }
}

/// Snapshot of one frame taken before the interrupt acknowledgment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// Assignment in effect when the handler was installed.
    pub channel: Channel,
    /// All words of the message.
    pub message: Message,
}
/// Thread-independent interrupt view for a fixed set of assignments.
#[derive(Clone)]
pub struct IrqHandle<M> {
    regs: M,
    half: Half,
    channels: [Option<Channel>; COUNT],
}
fn capture(m: &impl Mmio, ch: Channel, header: u32) -> Message {
    let mut frame = Message::empty(ch.words());
    frame.data[0] = header;
    for (i, word) in frame
        .data
        .iter_mut()
        .enumerate()
        .take(usize::from(ch.words()))
        .skip(1)
    {
        *word = m.read(ch.reg(i));
    }
    frame
}
fn take(m: &impl Mmio, half: Half, channel: Channel) -> Result<Option<Irq>> {
    let mut p = Mailbox::with_receive_half(m, Geometry::DBGC, half).map_err(mailbox)?;
    if p.pending().map_err(mailbox)? & channel.bit() == 0 {
        return Ok(None);
    }
    let msg = capture(m, channel, m.read(channel.reg(0)));
    p.ack(channel.bit()).map_err(mailbox)?;
    Ok(Some(Irq {
        channel,
        message: msg,
    }))
}
impl<M: Mmio> IrqHandle<M> {
    /// Snapshot the lowest pending owned channel. Repeat until empty.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        let mail =
            Mailbox::with_receive_half(&self.regs, Geometry::DBGC, self.half).map_err(mailbox)?;
        let pending = mail.pending().map_err(mailbox)? & mail.enabled().map_err(mailbox)?;
        for ch in self.channels.iter().flatten() {
            if pending & ch.bit() != 0 {
                return take(&self.regs, self.half, *ch);
            }
        }
        Ok(None)
    }
}

impl<M: Mmio> Controller<M> {
    pub(crate) fn slot(&self, ch: Channel) -> Result<&Slot> {
        self.slots
            .get(usize::from(ch.index()))
            .filter(|s| s.channel == Some(ch))
            .ok_or_else(|| Invalid::Channel.into())
    }
    /// Preserve the exact handle across cancellation or timeout.
    pub fn pending(&self, ch: Channel) -> Result<Option<Ticket>> {
        Ok(self.slot(ch)?.pending)
    }
    /// Consume a previously captured notification.
    pub fn notice(&mut self, ch: Channel) -> Result<Option<Notice>> {
        self.slot(ch)?;
        Ok(self.slots[usize::from(ch.index())].notice.take())
    }
    /// Install while assignments are stable. Drain before release.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.mail.registers().clone(),
            half: self.cfg.half,
            channels: core::array::from_fn(|i| self.slots[i].channel),
        }
    }
    /// Route one hardware snapshot. Read a notification with [Self::notice].
    pub fn on_irq(&mut self, h: &(impl Diag + ?Sized), irq: Irq) -> Result<()> {
        let ch = irq.channel;
        let msg = irq.message;
        self.slot(ch)?;
        if msg.len != ch.words() {
            return Err(Fault::Event.into());
        }
        let slot = &mut self.slots[usize::from(ch.index())];
        match msg.header() & (RESPONSE | ONE_WAY) {
            RESPONSE
                if slot.pending.is_some_and(|t| t.mode != Mode::OneWay) && slot.reply.is_none() =>
            {
                slot.reply = Some(msg);
            }
            ONE_WAY => {
                let notice = match (ch.index(), msg.command()) {
                    (0, BOOT_DBGC) => Notice::Boot,
                    (0, EXCEPTION_DBGC) => {
                        enter(h, &mut self.state, State::Failed);
                        Notice::Exception([msg.data[1], msg.data[2], msg.data[3]])
                    }
                    _ => Notice::Plugin(msg),
                };
                if slot.notice.is_some() && !matches!(notice, Notice::Exception(_)) {
                    return Err(Invalid::Notice.into());
                }
                slot.notice = Some(notice);
            }
            _ => return Err(Fault::Event.into()),
        }
        Ok(())
    }
    /// Publish once on a live plugin. A busy remote doorbell returns
    /// `Ok(None)`. A pending software request must be finished first.
    #[inline]
    pub fn submit(
        &mut self,
        b: &(impl Barrier + ?Sized),
        ch: Channel,
        mode: Mode,
        words: &[u32],
    ) -> Result<Option<Ticket>> {
        self.check_client(ch)?;
        self.issue(b, ch, mode, words)
    }
    pub(crate) fn issue(
        &mut self,
        b: &(impl Barrier + ?Sized),
        ch: Channel,
        mode: Mode,
        words: &[u32],
    ) -> Result<Option<Ticket>> {
        if words.len() != usize::from(ch.words()) || words[0] > u32::from(u16::MAX) {
            return Err(Invalid::Message.into());
        }
        if self.slot(ch)?.pending.is_some() {
            return Err(Invalid::Busy.into());
        }
        if self.mail.pending().map_err(mailbox)? & ch.bit() != 0 {
            return Err(Invalid::Notice.into());
        }
        if self.mail.outgoing().map_err(mailbox)? & ch.bit() != 0 {
            return Ok(None);
        }
        let command = words[0] as u16;
        let serial = self.serial()?;
        let ticket = Ticket {
            channel: ch,
            serial,
            command,
            mode,
        };
        let header = match (ch.index(), command) {
            (0, CH_CLEAR) => words[0],
            // These framework commands set the size nibble to one.
            (0, SJTAG_STATUS | SJTAG_TIME) => mode.header(command) | (1 << 28),
            _ => mode.header(command),
        };
        let regs = self.mail.registers();
        for (i, v) in words.iter().copied().enumerate().skip(1) {
            regs.write(ch.reg(i), v);
        }
        regs.write(ch.reg(0), header);
        self.mail.notify(b, ch.bit()).map_err(mailbox)?;
        self.slots[usize::from(ch.index())].pending = Some(ticket);
        Ok(Some(ticket))
    }
    /// One completion probe, with inline interrupt service if a split
    /// handler has not already claimed the reply.
    #[inline]
    pub fn poll(
        &mut self,
        h: &(impl Diag + ?Sized),
        b: &(impl Barrier + ?Sized),
        ticket: Ticket,
    ) -> Result<Option<Message>> {
        let ch = ticket.channel;
        let index = usize::from(ch.index());
        if self.slot(ch)?.pending != Some(ticket) {
            return Err(Invalid::Ticket.into());
        }
        if self.state == State::Failed {
            return Err(Invalid::State.into());
        }
        if ticket.mode == Mode::OneWay {
            if self.mail.outgoing().map_err(mailbox)? & ch.bit() != 0 {
                return Ok(None);
            }
            self.slots[index].pending = None;
            b.fence(Fence::DmaRead);
            return Ok(Some(Message::empty(0)));
        }
        if self.slots[index].reply.is_none()
            && let Some(irq) = take(self.mail.registers(), self.cfg.half, ch)?
        {
            self.on_irq(h, irq)?;
            if self.state == State::Failed {
                return Err(Invalid::State.into());
            }
        }
        let reply = if let Some(frame) = self.slots[index].reply.take() {
            frame
        } else if ticket.mode == Mode::Polling {
            let m = self.mail.registers();
            let header = m.read(ch.reg(0));
            if header == u32::MAX {
                return Err(Error::Gone);
            }
            if header & (RESPONSE | BUSY) != RESPONSE {
                return Ok(None);
            }
            let msg = capture(m, ch, header);
            self.mail.pending().map_err(mailbox)?;
            msg
        } else {
            return Ok(None);
        };
        b.fence(Fence::DmaRead);
        self.slots[index].pending = None;
        reply.validate(ticket.mode)?;
        // BCM uses the high three command bits for its service status.
        let mask = if ch.plugin().name == *b"BCM\0" {
            0x1fff
        } else {
            u16::MAX
        };
        if (reply.command() ^ ticket.command) & mask != 0 {
            return Err(Fault::Reply(reply.header()).into());
        }
        Ok(Some(reply))
    }
    /// Bounded wait. Cancellation leaves the ticket discoverable.
    pub async fn finish(&mut self, h: &(impl Hal + ?Sized), ticket: Ticket) -> Result<Message> {
        self.complete(h, h, ticket).await
    }
    pub(crate) async fn complete(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        b: &(impl Barrier + ?Sized),
        ticket: Ticket,
    ) -> Result<Message> {
        let time = self.cfg.timeouts;
        let (label, bound) = match ticket.mode {
            Mode::Polling => (Wait::Reply, time.poll),
            Mode::Interrupt => (Wait::Reply, time.irq),
            Mode::OneWay => (Wait::Consumed, time.space),
        };
        wait::until(h, label, bound, || self.poll(h, b, ticket).transpose()).await?
    }
    pub(crate) async fn post(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        b: &(impl Barrier + ?Sized),
        ch: Channel,
        mode: Mode,
        words: &[u32],
    ) -> Result<Ticket> {
        wait::until(h, Wait::Space, self.cfg.timeouts.space, || {
            self.issue(b, ch, mode, words).transpose()
        })
        .await?
    }
    /// Issue one new request and await its reply. No implicit retry or
    /// consumption of responses to an earlier request.
    pub async fn request(
        &mut self,
        h: &(impl Hal + ?Sized),
        ch: Channel,
        mode: Mode,
        words: &[u32],
    ) -> Result<Message> {
        self.check_client(ch)?;
        let ticket = self.post(h, h, ch, mode, words).await?;
        self.complete(h, h, ticket).await
    }
    /// Bind the polling RPC interface with the negotiated message width.
    pub fn port<'a, B: Barrier + ?Sized, const N: usize>(
        &'a mut self,
        b: &'a B,
        ch: Channel,
    ) -> Result<Port<'a, M, B, N>> {
        self.check_client(ch)?;
        if usize::from(ch.words()) != N {
            return Err(Invalid::Message.into());
        }
        Ok(Port {
            controller: self,
            barrier: b,
            channel: ch,
        })
    }
}
/// Borrowed polling channel, with a separate barrier implementation
/// because [ipc::Rpc] callers supply only a timer and diagnostics.
pub struct Port<'a, M, B: ?Sized, const N: usize> {
    controller: &'a mut Controller<M>,
    barrier: &'a B,
    channel: Channel,
}
impl<M: Mmio, B: Barrier + ?Sized, const N: usize> ipc::Rpc<N> for Port<'_, M, B, N> {
    type Error = Error;
    async fn call<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        command: [u32; N],
    ) -> Result<[u32; N]> {
        let ticket = self
            .controller
            .post(h, self.barrier, self.channel, Mode::Polling, &command)
            .await?;
        self.controller
            .complete(h, self.barrier, ticket)
            .await?
            .service()
    }
}
