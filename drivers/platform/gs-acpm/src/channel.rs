//! Per-channel ring ownership and six-bit reply correlation.
//! linux: acpm_ipc.c (__acpm_ipc_send_data and check_response).
use crate::{
    Error, Fault, Invalid, Result, Timeouts, Unsupported, Wait,
    error::mailbox,
    sram::{Info, Kind, Region, Ring},
};
use gs_mailbox::Mailbox;
use hw::{Barrier, Diag, Fence, Mmio, Reg, Sleep, wait};

/// Sequence bits of the command header.
pub const SEQUENCE: u32 = 0x003f_0000;
/// Exclusive bidirectional latest-value channel. See [`ipc::StateTable`].
pub struct Table<'a, M, S, B: ?Sized> {
    pub(crate) m: &'a M,
    pub(crate) s: &'a S,
    pub(crate) barrier: &'a B,
    pub(crate) local: Region,
    pub(crate) remote: Region,
    pub(crate) mask: u16,
}
impl<M: Mmio, S: Mmio, B: Barrier + ?Sized> Table<'_, M, S, B> {
    fn port(&self) -> Result<Mailbox<&M>> {
        Mailbox::new(self.m, gs_mailbox::Config::ACPM).map_err(mailbox)
    }
    fn reg(region: Region, index: u32) -> Result<Reg<u32>> {
        if index >= region.bytes() / 4 {
            return Err(Error::Invalid(Invalid::Size));
        }
        Ok(Reg::new(region.index(index * 4, 4)?))
    }
    fn sample(&self, region: Region, index: u32) -> Result<u32> {
        let reg = Self::reg(region, index)?;
        self.barrier.fence(Fence::DmaRead);
        let data = self.s.read(reg);
        self.port()?.pending().map_err(mailbox)?;
        Ok(data)
    }
}
impl<M: Mmio, S: Mmio, B: Barrier + ?Sized> ipc::StateTable for Table<'_, M, S, B> {
    type Error = Error;
    fn words(&self) -> u32 {
        self.local.bytes() / 4
    }
    fn remote(&self, index: u32) -> Result<u32> {
        self.sample(self.remote, index)
    }
    fn local(&self, index: u32) -> Result<u32> {
        self.sample(self.local, index)
    }
    fn stage(&mut self, index: u32, value: u32) -> Result<()> {
        let reg = Self::reg(self.local, index)?;
        self.port()?.pending().map_err(mailbox)?;
        self.s.write(reg, value);
        Ok(())
    }
    fn publish(&mut self) -> Result<()> {
        self.port()?
            .notify(self.barrier, self.mask)
            .map_err(mailbox)
    }
}
/// Nonzero sequence number, valid only on its originating channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tag(u8);
impl Tag {
    /// Recover the six-bit correlation field. Zero denotes an event.
    #[must_use]
    pub const fn parse(header: u32) -> Option<Self> {
        let v = ((header & SEQUENCE) >> 16) as u8;
        if v == 0 { None } else { Some(Self(v)) }
    }
    /// Sequence number before shifting.
    #[must_use]
    pub const fn number(self) -> u8 {
        self.0
    }
    const fn bit(self) -> u64 {
        1 << self.0
    }
    const fn apply(self, header: u32) -> u32 {
        (header & !SEQUENCE) | ((self.0 as u32) << 16)
    }
}
/// Received words and their original routing tag.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message<const N: usize> {
    /// Present for a response to a locally submitted command.
    pub tag: Option<Tag>,
    /// All received words, with correlation bits preserved.
    pub words: [u32; N],
}
pub(crate) const fn advance(index: u32, len: u32) -> u32 {
    if index + 1 == len { 0 } else { index + 1 }
}
pub(crate) const fn next_tag(last: u8, busy: u64) -> Option<Tag> {
    let free = !busy & !1;
    if free == 0 {
        return None;
    }
    let after = if last < 63 {
        free & (!0u64 << (last + 1))
    } else {
        0
    };
    Some(Tag(if after == 0 {
        free.trailing_zeros()
    } else {
        after.trailing_zeros()
    } as u8))
}
pub(crate) struct Slot {
    pub info: Info,
    pub ready: bool,
    pub busy: u64,
    manual: u64,
    last: u8,
}
impl Slot {
    pub(crate) const fn new(info: Info) -> Self {
        Self {
            info,
            ready: false,
            busy: 0,
            manual: 0,
            last: 0,
        }
    }
}
/// Borrowed endpoint. `N` is checked against the firmware element size.
pub struct Channel<'a, M, S, B: ?Sized, const N: usize> {
    pub(crate) m: &'a M,
    pub(crate) s: &'a S,
    pub(crate) barrier: &'a B,
    pub(crate) slot: &'a mut Slot,
    pub(crate) timeouts: Timeouts,
}
impl<M: Mmio, S: Mmio, B: Barrier + ?Sized, const N: usize> Channel<'_, M, S, B, N> {
    /// Layout of the selected channel.
    #[must_use]
    pub const fn info(&self) -> Info {
        self.slot.info
    }
    /// Number of issued commands still awaiting replies.
    #[must_use]
    pub const fn outstanding(&self) -> u32 {
        self.slot.busy.count_ones()
    }
    fn port(&self) -> Result<Mailbox<&M>> {
        Mailbox::new(self.m, gs_mailbox::Config::ACPM).map_err(mailbox)
    }
    fn issue(&mut self, words: &[u32; N], manual: bool) -> Result<Option<Tag>> {
        let info = self.info();
        let Some((tx, rx)) = info.outgoing.zip(info.incoming) else {
            return Err(Error::Unsupported(Unsupported::ReceiveOnly));
        };
        if info.entries < 3 {
            return Err(Error::Unsupported(Unsupported::ReceiveOnly));
        }
        if words[0] & SEQUENCE != 0 {
            return Err(Error::Invalid(Invalid::Tag));
        }
        let Some(tag) = next_tag(self.slot.last, self.slot.busy) else {
            return Ok(None);
        };
        let front = Ring::cursor(self.s, tx.front, info.entries)?;
        let next = advance(front, info.entries);
        let reply = Ring::cursor(self.s, rx.front, info.entries)?;
        // ACPM needs one free command slot and one further slot for
        // responses still being produced, even when TX is empty.
        if advance(next, info.entries) == reply
            || next == Ring::cursor(self.s, tx.rear, info.entries)?
        {
            return Ok(None);
        }
        let base = tx.at(front, info.size)?;
        self.barrier.fence(Fence::DmaRead);
        for (i, &word) in words.iter().enumerate() {
            self.s.write(
                Reg::new(base + i * 4),
                if i == 0 { tag.apply(word) } else { word },
            );
        }
        // Record publication before ringing the peer. Failure to observe a
        // doorbell does not prove that the firmware missed the command.
        self.slot.busy |= tag.bit();
        self.slot.last = tag.0;
        if manual {
            self.slot.manual |= tag.bit();
        }
        self.barrier.fence(Fence::DmaWrite);
        self.s.write(Reg::new(tx.front.start() as usize), next);
        self.port()?
            .notify(self.barrier, info.mask())
            .map_err(mailbox)?;
        Ok(Some(tag))
    }
    /// Submit without waiting. A full queue leaves the request with the caller.
    /// Drain every response through [Self::take], in any order.
    #[inline]
    pub fn submit(&mut self, words: &[u32; N]) -> Result<Option<Tag>> {
        self.issue(words, true)
    }
    fn data(&self, base: usize) -> [u32; N] {
        self.barrier.fence(Fence::DmaRead);
        core::array::from_fn(|i| self.s.read(Reg::new(base + i * 4)))
    }
    /// Dequeue one message, preserving the raw first word for events.
    /// Call until empty on each queued-channel interrupt.
    #[inline]
    pub fn take(&mut self) -> Result<Option<Message<N>>> {
        let info = self.info();
        if let Some(r) = info.buffer {
            let mut port = self.port()?;
            if !self.slot.ready && port.pending().map_err(mailbox)? & info.mask() == 0 {
                return Ok(None);
            }
            port.ack(info.mask()).map_err(mailbox)?;
            let words = self.data(r.start() as usize);
            port.pending().map_err(mailbox)?;
            self.slot.ready = false;
            return Ok(Some(Message { tag: None, words }));
        }
        let rx = info.incoming.ok_or(Error::Device(Fault::Directory))?;
        let rear = Ring::cursor(self.s, rx.rear, info.entries)?;
        let front = Ring::cursor(self.s, rx.front, info.entries)?;
        if rear == front {
            return Ok(None);
        }
        let words = self.data(rx.at(rear, info.size)?);
        let tag = Tag::parse(words[0]).filter(|t| t.bit() & self.slot.busy != 0);
        self.barrier.fence(Fence::Full);
        self.s.write(
            Reg::new(rx.rear.start() as usize),
            advance(rear, info.entries),
        );
        if info.polling {
            self.port()?.ack(info.mask()).map_err(mailbox)?;
        } else {
            self.port()?.pending().map_err(mailbox)?;
        }
        if let Some(t) = tag {
            self.slot.busy &= !t.bit();
            self.slot.manual &= !t.bit();
        }
        Ok(Some(Message { tag, words }))
    }
    /// Re-ring a previously published queue without repeating its command.
    pub fn notify(&self) -> Result<()> {
        self.port()?
            .notify(self.barrier, self.info().mask())
            .map_err(mailbox)
    }
    /// Bounded single-call service for dedicated request/reply queues.
    /// An abandoned call keeps its sequence number until the late reply
    /// arrives. Do not use this on a channel carrying unsolicited events.
    pub async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        words: [u32; N],
    ) -> Result<[u32; N]> {
        if self.slot.manual != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        if self.info().kind == Kind::Buffer {
            return Err(Error::Unsupported(Unsupported::ReceiveOnly));
        }
        let tag = wait::until(h, Wait::Space, self.timeouts.space, || {
            // Retire at most one late response per bounded probe.
            match self.take() {
                Err(e) => return Some(Err(e)),
                Ok(Some(m)) if m.tag.is_none() => return Some(Err(unexpected(m.words[0]))),
                Ok(Some(_)) => return None,
                Ok(None) => {}
            }
            self.issue(&words, false).transpose()
        })
        .await??;
        wait::until(h, Wait::Response, self.timeouts.response, || {
            match self.take() {
                Ok(Some(m)) if m.tag == Some(tag) => {
                    let mut reply = m.words;
                    reply[0] &= !SEQUENCE;
                    Some(Ok(reply))
                }
                Ok(Some(m)) if m.tag.is_none() => Some(Err(unexpected(m.words[0]))),
                Ok(_) => None,
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
}
fn unexpected(word: u32) -> Error {
    Error::Device(Fault::Sequence(((word & SEQUENCE) >> 16) as u8))
}
impl<M: Mmio, S: Mmio, B: Barrier + ?Sized, const N: usize> ipc::Rpc<N>
    for Channel<'_, M, S, B, N>
{
    type Error = Error;
    async fn call<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        command: [u32; N],
    ) -> Result<[u32; N]> {
        self.request(h, command).await
    }
}
