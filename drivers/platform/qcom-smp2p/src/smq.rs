//! Shared SMQ v1 message queues signaled over SMP2P.
//!
//! Linux reference: `drivers/char/rdbg.c`, smq_ctor, smq_alloc_send,
//! smq_receive, smq_free, smq_check_queue_reset. Only use a queue that
//! firmware makes available to the client. The caller owns authorization,
//! payload formats, deadlines and the exclusive use of one outbound word.
//! No allocation or waiting happens here.
//!
//! Obtain an existing uncached item with `qcom_smem::Controller::get`.
//! After the SMP2P handshake, call [`Queue::open`]. Retry a blocked send
//! on progress, with a deadline. After an incoming edge, drain messages
//! until empty. The peer publishes a block count, so the upper layer must
//! determine the logical length. Stop before releasing either SMEM item.

use crate::{Controller, Error, Fault, Invalid, Result, error::smem};
use hw::{Barrier, DmaBuffer, Fence, Mmio};
use qcom_smem::Item;

mod pool;
mod wire;
use pool::Pool;
pub use pool::Slot;
use wire::{FREE, Half, SENT, Span, node};

/// Bytes per payload block.
pub const BLOCK: usize = 128;

const BAD: Error = Error::Device(Fault::Queue);
const CONFIG: Error = Error::Invalid(Invalid::Config);
const OFFLINE: Error = Error::Device(Fault::Offline);

/// Scratch entries required by an item of this many bytes, including
/// both halves. Each half has an eight-byte-aligned header.
pub fn slots(bytes: usize) -> Result<usize> {
    Ok(Half::pair(bytes)?[0].count)
}

/// Outcome of a nonblocking send.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SendResult {
    /// The message and its edge are published.
    Sent,
    /// The previous epoch needs acknowledgement or the ring or pool is full.
    Blocked,
    /// The peer changed epochs. No message was sent.
    Reset,
}

/// Outcome of a nonblocking read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Receive {
    /// No message is available.
    Empty,
    /// The caller needs this many bytes. The descriptor is still queued.
    Need(usize),
    /// The peer has to drain the return ring.
    Blocked,
    /// The peer changed epochs. Reconcile upper-layer state before retrying.
    Reset,
    /// Number of bytes copied, including block padding.
    Message(usize),
}

/// A single local producer and consumer. The peer owns the complementary
/// fields. Cache maintenance may not write back a peer's adjacent fields.
pub struct Queue<'a> {
    item: Item,
    signal: Item,
    entry: u8,
    bit: u8,
    tx: Half,
    rx: Half,
    fresh: bool,
    tx_epoch: u32,
    rx_epoch: u32,
    pool: Pool<'a>,
    received: usize,
}

impl<'a> Queue<'a> {
    /// Claim the local halves after checking both mappings, the peer's
    /// consumer advertisement, scratch capacity and SMP2P endpoint.
    pub fn open(
        c: &Controller<impl Mmio>,
        h: &(impl Barrier + ?Sized),
        memory: &mut impl DmaBuffer,
        entry: u8,
        item: Item,
        scratch: &'a mut [Slot],
    ) -> Result<Self> {
        let signal = c.queue_output(entry)?;
        if item.overlaps(signal) || c.items().1.is_some_and(|other| item.overlaps(other)) {
            return Err(Fault::Alias.into());
        }
        if !signal.valid_for(memory) || item.cached() || !item.bus_addr().0.is_multiple_of(8) {
            return Err(Invalid::Memory.into());
        }
        let [tx, rx] = Half::pair(item.len())?;
        let slots = scratch.get_mut(..tx.count).ok_or(CONFIG)?;
        let mut view = item.view(memory).map_err(smem)?;
        tx.ready(&view, h, false)?.ok_or(OFFLINE)?;
        let rx_epoch = rx.ready(&view, h, true)?.unwrap_or(0);
        let tx_epoch = if wire::read(&view, tx.producer) == wire::PRODUCER {
            wire::read(&view, tx.producer + 4).wrapping_add(1)
        } else {
            1
        };
        tx.initialize(&mut view, h, true, tx_epoch);
        rx.initialize(&mut view, h, false, rx_epoch);
        Ok(Self {
            item,
            signal,
            entry,
            bit: 0,
            tx,
            rx,
            fresh: true,
            tx_epoch,
            rx_epoch,
            pool: Pool::new(slots),
            received: 0,
        })
    }

    fn check(&self, c: &Controller<impl Mmio>, memory: &impl DmaBuffer) -> Result<()> {
        if c.queue_output(self.entry)? != self.signal
            || !self.signal.valid_for(memory)
            || c.items().1.is_some_and(|input| self.item.overlaps(input))
        {
            return Err(Invalid::Memory.into());
        }
        Ok(())
    }

    fn synchronize(
        &mut self,
        mem: &mut impl DmaBuffer,
        h: &(impl Barrier + ?Sized),
    ) -> Result<bool> {
        if self.tx.ready(mem, h, true)? != Some(self.tx_epoch)
            || self.rx.ready(mem, h, false)? != Some(self.rx_epoch)
        {
            return Err(BAD);
        }
        let Some(epoch) = self.rx.ready(mem, h, true)? else {
            return Ok(false);
        };
        if epoch == self.rx_epoch {
            return Ok(false);
        }
        self.rx_epoch = epoch;
        self.received = 0;
        if self.tx_epoch != epoch {
            self.pool.reset();
            self.fresh = true;
            self.tx_epoch = epoch;
            self.tx.initialize(mem, h, true, epoch);
        }
        self.rx.initialize(mem, h, false, epoch);
        Ok(true)
    }

    /// Send one opaque frame and toggle the next of 32 notification
    /// bits. The final block's unused tail is always zero.
    pub fn send(
        &mut self,
        c: &Controller<impl Mmio>,
        h: &(impl Barrier + ?Sized),
        memory: &mut impl DmaBuffer,
        bytes: &[u8],
    ) -> Result<SendResult> {
        self.check(c, memory)?;
        let count = bytes.len().div_ceil(BLOCK);
        if count == 0 || count >= self.tx.count {
            return Err(Invalid::Count.into());
        }
        let tx = self.tx;
        {
            let mut view = self.item.view(memory).map_err(smem)?;
            let ack = tx.ready(&view, h, false)?.ok_or(OFFLINE)?;
            if self.synchronize(&mut view, h)? {
                return Ok(SendResult::Reset);
            }
            if self.tx_epoch == ack {
                self.pool.reclaim(tx, &mut view, h)?;
            } else if !self.fresh {
                // The first edge wakes the peer to acknowledge a new epoch.
                return Ok(SendResult::Blocked);
            }
            let Some(span) = self.pool.find(tx, count) else {
                return Ok(SendResult::Blocked);
            };
            let start = tx.data + span.start * BLOCK;
            view.write_bytes(start, bytes);
            view.zero(start + bytes.len(), count * BLOCK - bytes.len());
            view.sync_for_device(start, count * BLOCK);
            wire::write(&mut view, node(tx.producer, self.pool.sent), span.encode());
            self.pool.post(tx, span);
            self.fresh = false;
            wire::publish(&mut view, h, tx.producer + SENT, self.pool.sent as u32);
        }
        h.fence(Fence::DmaWrite);
        let bit = 1u32 << self.bit;
        let old = wire::read(
            &self.signal.view(memory).map_err(smem)?,
            crate::wire::value_offset(self.entry),
        );
        c.update(h, memory, self.entry, bit, !old)?;
        self.bit = (self.bit + 1) % 32;
        Ok(SendResult::Sent)
    }

    /// Copy and release a whole incoming frame. The caller may pass an
    /// empty buffer to find the required length. If the peer resets during
    /// the copy, the copied range is cleared and no buffer is returned.
    pub fn receive(
        &mut self,
        c: &Controller<impl Mmio>,
        h: &(impl Barrier + ?Sized),
        memory: &mut impl DmaBuffer,
        out: &mut [u8],
    ) -> Result<Receive> {
        self.check(c, memory)?;
        let mut view = self.item.view(memory).map_err(smem)?;
        if self.synchronize(&mut view, h)? {
            return Ok(Receive::Reset);
        }
        let rx = self.rx;
        if rx.ready(&view, h, true)?.is_none() {
            return Ok(Receive::Empty);
        }
        if rx.cursor(&view, rx.producer + SENT)? == self.received {
            return Ok(Receive::Empty);
        }
        h.fence(Fence::DmaRead);
        let next = rx.next(self.received);
        if next == rx.cursor(&view, rx.producer + FREE)? {
            return Ok(Receive::Blocked);
        }
        let desc = wire::read(&view, node(rx.producer, self.received));
        let span = Span::decode(desc, rx.count)?;
        let bytes = span.count * BLOCK;
        let Some(dst) = out.get_mut(..bytes) else {
            return Ok(Receive::Need(bytes));
        };
        let start = rx.data + span.start * BLOCK;
        view.sync_for_cpu(start, bytes);
        view.read_bytes(start, dst);
        h.fence(Fence::DmaRead);
        let peer = rx.ready(&view, h, true);
        if peer != Ok(Some(self.rx_epoch)) {
            dst.fill(0);
            peer?;
            self.synchronize(&mut view, h)?;
            return Ok(Receive::Reset);
        }
        wire::publish(&mut view, h, rx.consumer + SENT, next as u32);
        wire::write(
            &mut view,
            node(rx.consumer, self.received),
            span.start as u32,
        );
        wire::publish(&mut view, h, rx.consumer + FREE, next as u32);
        self.received = next;
        Ok(Receive::Message(bytes))
    }

    /// Withdraw only local ownership. Call before taking down the
    /// underlying controller. An invalid mapping leaves the item intact.
    pub fn close(self, h: &(impl Barrier + ?Sized), memory: &mut impl DmaBuffer) -> Result<()> {
        let mut view = self.item.view(memory).map_err(smem)?;
        if self.tx.ready(&view, h, true)? != Some(self.tx_epoch)
            || self.rx.ready(&view, h, false)? != Some(self.rx_epoch)
        {
            return Err(BAD);
        }
        wire::publish(&mut view, h, self.tx.producer, 0);
        wire::publish(&mut view, h, self.rx.consumer, 0);
        Ok(())
    }
}
