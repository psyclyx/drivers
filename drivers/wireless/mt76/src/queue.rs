//! The WFDMA rings (`dma.c`): a ring of [`Desc`]s in a caller
//! [`DmaBuffer`] plus its register block (`struct mt76_queue_regs`).
//!
//! Every ring is host-produced: the host fills descriptors from its
//! producer index and publishes it in `cpu_idx` (`mt76_dma_kick_queue()`:
//! `wmb()` then the store); the engine consumes up to it and reports its
//! position in `dma_idx`. A transmit ring's descriptors come back when
//! `dma_idx` passes them (`mt76_dma_tx_cleanup()`); a receive ring's when
//! the engine sets `DMA_DONE` in them (`mt76_dma_dequeue()`). Both are a
//! [`DescRing`]: head = the oldest descriptor the engine has not returned,
//! tail = the host's next, the doorbell = `cpu_idx`.
//!
//! | Type | Ring | Buffers | Context |
//! |------|------|---------|---------|
//! | [`TxRing`] | a data transmit ring | the caller's [`Segment`]s, two per descriptor | data |
//! | [`RxRing`] | a data receive ring | the caller's [`Segment`]s, one per descriptor | data |
//! | [`McuRing`] | an MCU command or firmware download ring | a staging buffer the ring owns, one slot per descriptor | control |
//! | [`EventRing`] | an MCU event ring | event buffers the ring owns, one per descriptor | control |
//! | [`Band1`] | band 1's transmit and receive rings (MT7915 family, DBDC) | the caller's | band 1's data |
//!
//! All synchronous, `#[inline]`, never waiting or formatting. Every method
//! that hands memory to the engine issues [`Fence::DmaWrite`] before the
//! `cpu_idx` store; every read of engine-written memory is preceded by
//! `sync_for_cpu` and, after the `DMA_DONE` check, [`Fence::DmaRead`].

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Segment, Slot};

use crate::error::{Error, Invalid, Result};
use crate::regs::RingRegs;
use crate::wire::desc::{self, DESC_SHIFT, DESC_SIZE, Desc, RESET_DESC, RxDone, SegError};

/// The largest ring the 12-bit index registers address.
pub const MAX_RING: u32 = 4096;

/// A ring's index state (`state()`/`from_parts`), so a ring can move
/// between contexts as its buffer plus three numbers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingState {
    /// The oldest descriptor the engine has not returned.
    pub head: u32,
    /// The last value stored to `cpu_idx`.
    pub rung: u32,
    /// The host's next descriptor.
    pub tail: u32,
}

/// The ring core: descriptors, indices, the register block. Methods take
/// the register handle, so the controller's rings share its handle.
#[derive(Debug)]
struct Core<D> {
    ring: DescRing<D, ConstShift<DESC_SHIFT>>,
    rr: RingRegs,
}

impl<D: DmaBuffer> Core<D> {
    fn new(buf: D, rr: RingRegs, count: u32) -> Result<Self> {
        if !(2..=MAX_RING).contains(&count) {
            return Err(Invalid::Ring.into());
        }
        // `desc_base` is one 32-bit register.
        if buf.bus_addr().0 + (count as u64) * DESC_SIZE as u64 > 1 << 32 {
            return Err(Invalid::Address {
                addr: buf.bus_addr().0,
            }
            .into());
        }
        let ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, DESC_SIZE as u64)
            .map_err(|_| Error::from(Invalid::Ring))?;
        Ok(Self { ring, rr })
    }

    #[inline]
    fn write_desc(&mut self, slot: Slot, d: &Desc) {
        self.ring.write(slot, &d.to_bytes());
    }

    #[inline]
    fn read_desc(&self, slot: Slot) -> Desc {
        let off = self.ring.offset(slot);
        let mut b = [0u8; DESC_SIZE];
        self.ring.buffer().read_bytes(off, &mut b);
        Desc::from_bytes(&b)
    }

    /// `mt76_dma_queue_reset(q, true)` + `mt76_dma_sync_idx()`: every
    /// descriptor `DMA_DONE`, both indices zero, size and base programmed,
    /// and the host's indices taken from `dma_idx`.
    fn program<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, m: &M) -> Result<()> {
        let n = self.ring.size();
        for i in 0..n {
            self.write_desc(Slot(i), &RESET_DESC);
        }
        b.fence(Fence::DmaWrite);
        m.write(self.rr.cpu_idx, 0);
        m.write(self.rr.dma_idx, 0);
        self.sync_idx(m)
    }

    /// `mt76_dma_sync_idx()`.
    fn sync_idx<M: Mmio>(&mut self, m: &M) -> Result<()> {
        let n = self.ring.size();
        m.write(self.rr.ring_size, n);
        m.write(self.rr.desc_base, self.ring.bus_addr().0 as u32);
        let idx = m.read(self.rr.dma_idx);
        if idx == u32::MAX {
            return Err(Error::Gone);
        }
        // mt76_dma_read_dma_idx(): an out-of-range index falls back to 0.
        let idx = if idx < n { idx } else { 0 };
        let _ = self.ring.restore(idx, idx, idx);
        Ok(())
    }

    #[inline]
    fn kick<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, m: &M) {
        self.ring.ring_doorbell(b, m, self.rr.cpu_idx);
    }

    fn state(&self) -> RingState {
        RingState {
            head: self.ring.head().0,
            rung: self.ring.rung_tail().0,
            tail: self.ring.tail().0,
        }
    }
}

/// What a transmit reclaim released (`mt76_dma_tx_cleanup()`): the
/// descriptors `from..to` (ring order, wrapping) are the host's again.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reclaimed {
    /// The first released descriptor (the old head).
    pub from: u32,
    /// One past the last (the new head).
    pub to: u32,
    /// How many.
    pub count: u32,
    /// The ring size, for [`covers`](Self::covers).
    size: u32,
}

impl Reclaimed {
    /// A release of `count` descriptors from `from` on a ring of `size`.
    #[cfg(kani)]
    pub(crate) const fn for_proof(from: u32, count: u32, size: u32) -> Self {
        Self {
            from,
            to: (from + count) % size,
            count,
            size,
        }
    }

    /// Was descriptor `slot` released?
    #[must_use]
    pub const fn covers(&self, slot: Slot) -> bool {
        let d = (slot.0 + self.size - self.from) % self.size;
        d < self.count
    }
}

fn reclaim<D: DmaBuffer, M: Mmio>(core: &mut Core<D>, m: &M) -> Result<Reclaimed> {
    let size = core.ring.size();
    let from = core.ring.head().0;
    let idx = m.read(core.rr.dma_idx);
    if idx == u32::MAX {
        return Err(Error::Gone);
    }
    // mt76_dma_tx_cleanup(): an out-of-range dma_idx reads as -1, which
    // the cleanup loop never meets, so everything queued is released.
    let to = if idx < size { idx } else { core.ring.tail().0 };
    let count = core.ring.ring().distance(from, to);
    if count > core.ring.len() || !core.ring.set_head(to) {
        // An index outside the in-flight range is not a release.
        return Ok(Reclaimed {
            from,
            to: from,
            count: 0,
            size,
        });
    }
    Ok(Reclaimed {
        from,
        to,
        count,
        size,
    })
}

// ---------------------------------------------------------------------
// Data transmit
// ---------------------------------------------------------------------

/// What a frame used, kept by the caller until [`Reclaimed::covers`] its
/// `last` descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxToken {
    /// The first descriptor.
    pub first: Slot,
    /// The last (the frame is done when the engine passes it).
    pub last: Slot,
    /// Descriptors used.
    pub count: u32,
}

/// A data transmit ring (`MT_TXQ_BE` etc.). The frame's buffers (the
/// TXD/TXP the MAC layer builds, then the payload) are the caller's
/// [`Segment`]s; the driver never touches them.
#[derive(Debug)]
pub struct TxRing<M, D> {
    core: Core<D>,
    regs: M,
}

impl<M: Mmio, D: DmaBuffer> TxRing<M, D> {
    /// A ring of `count` descriptors (`2..=4096`) over `buf` (16-byte
    /// aligned, below 4 GiB) whose registers are `rr`. Touches nothing:
    /// the controller programs it ([`Controller::dma_init`](crate::Controller::dma_init)).
    pub fn new(buf: D, regs: M, rr: RingRegs, count: u32) -> Result<Self> {
        Ok(Self {
            core: Core::new(buf, rr, count)?,
            regs,
        })
    }

    /// `mt76_dma_add_buf()`: queue one frame of `segs` (two buffers per
    /// descriptor). The engine does not see it until [`kick`](Self::kick).
    /// Linux's room check (`queued + descriptors >= ndesc - 1` refuses)
    /// keeps one descriptor more free than the ring needs.
    #[inline]
    pub fn push(&mut self, segs: &[Segment]) -> Result<TxToken> {
        let n = segs.len();
        if n == 0 || n > 2 * MAX_RING as usize {
            return Err(Invalid::Segments { count: n }.into());
        }
        for s in segs {
            match desc::check_segment(s) {
                Ok(()) => {}
                Err(SegError::Length(len)) => return Err(Invalid::SegmentLength { len }.into()),
                Err(SegError::Address(addr)) => return Err(Invalid::Address { addr }.into()),
            }
        }
        let need = desc::descs_for(n) as u32;
        let free = self.core.ring.free();
        if need >= free {
            return Err(Invalid::RingFull { need, free }.into());
        }
        let first = self.core.ring.tail();
        let mut last = first;
        for i in 0..need as usize {
            let d = desc::tx_desc(segs, i);
            // Room was checked above.
            let slot = self.core.ring.claim().unwrap_or(first);
            self.core.write_desc(slot, &d);
            last = slot;
        }
        Ok(TxToken {
            first,
            last,
            count: need,
        })
    }

    /// `mt76_dma_kick_queue()`: [`Fence::DmaWrite`], then `cpu_idx`.
    #[inline]
    pub fn kick<B: Barrier + ?Sized>(&mut self, b: &B) {
        self.core.kick(b, &self.regs);
    }

    /// `mt76_dma_tx_cleanup(q, false)`: release what the engine has
    /// consumed (`dma_idx`). One register read.
    #[inline]
    pub fn reclaim(&mut self) -> Result<Reclaimed> {
        reclaim(&mut self.core, &self.regs)
    }

    /// Descriptors in flight.
    #[must_use]
    pub const fn len(&self) -> u32 {
        self.core.ring.len()
    }
    /// Nothing in flight?
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.core.ring.is_empty()
    }
    /// Free descriptors.
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.core.ring.free()
    }
    /// The register block.
    #[must_use]
    pub const fn ring_regs(&self) -> RingRegs {
        self.core.rr
    }
    /// The index state.
    #[must_use]
    pub fn state(&self) -> RingState {
        self.core.state()
    }
    /// Rebuild from a buffer and a reported state (`false` if the state
    /// is inconsistent; the ring is then empty).
    pub fn from_parts(
        buf: D,
        regs: M,
        rr: RingRegs,
        count: u32,
        s: RingState,
    ) -> Result<(Self, bool)> {
        let mut r = Self::new(buf, regs, rr, count)?;
        let ok = r.core.ring.restore(s.head, s.rung, s.tail);
        Ok((r, ok))
    }
    /// Give the descriptor buffer back.
    pub fn into_buffer(self) -> D {
        self.core.ring.into_buffer()
    }

    pub(crate) fn program<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<()> {
        self.core.program(b, &self.regs)
    }
    /// `mt76_dma_tx_cleanup(q, true)`: drop everything queued (the
    /// caller's buffers are its own again), re-sync the indices and kick.
    pub(crate) fn flush<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<u32> {
        let n = self.core.ring.len();
        let t = self.core.ring.tail().0;
        let _ = self.core.ring.restore(t, t, t);
        self.core.sync_idx(&self.regs)?;
        self.core.kick(b, &self.regs);
        Ok(n)
    }
}

// ---------------------------------------------------------------------
// Data receive
// ---------------------------------------------------------------------

/// One receive buffer the engine handed back (`mt76_dma_dequeue()` +
/// `mt76_dma_get_buf()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxFrag {
    /// The descriptor (the caller maps it to the buffer it posted there).
    pub slot: Slot,
    /// The buffer's bus address as the descriptor carries it.
    pub addr: BusAddr,
    /// What the engine reported.
    pub done: RxDone,
}

/// A data receive ring (`MT_RXQ_MAIN`). The caller posts its buffers
/// ([`post`](Self::post)) and gets them back filled ([`take`](Self::take));
/// it syncs them for the CPU before reading, as for any DMA buffer.
#[derive(Debug)]
pub struct RxRing<M, D> {
    core: Core<D>,
    regs: M,
}

impl<M: Mmio, D: DmaBuffer> RxRing<M, D> {
    /// A ring of `count` descriptors over `buf` whose registers are `rr`.
    /// Touches nothing.
    pub fn new(buf: D, regs: M, rr: RingRegs, count: u32) -> Result<Self> {
        Ok(Self {
            core: Core::new(buf, rr, count)?,
            regs,
        })
    }

    /// `mt76_dma_add_rx_buf()`: offer `buf`. `None` when the ring holds
    /// `count - 1` buffers already (Linux fills `while queued < ndesc - 1`).
    #[inline]
    pub fn post(&mut self, buf: Segment) -> Result<Option<Slot>> {
        if let Err(e) = desc::check_segment(&buf) {
            return Err(match e {
                SegError::Length(len) => Invalid::SegmentLength { len }.into(),
                SegError::Address(addr) => Invalid::Address { addr }.into(),
            });
        }
        let Some(slot) = self.core.ring.claim() else {
            return Ok(None);
        };
        self.core.write_desc(slot, &desc::rx_desc(buf));
        Ok(Some(slot))
    }

    /// `mt76_dma_kick_queue()`.
    #[inline]
    pub fn kick<B: Barrier + ?Sized>(&mut self, b: &B) {
        self.core.kick(b, &self.regs);
    }

    /// `mt76_dma_dequeue()`: the oldest posted buffer if the engine has
    /// set its `DMA_DONE`. Reads only memory.
    #[inline]
    pub fn take<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<RxFrag> {
        take(&mut self.core, b)
    }

    /// Buffers posted and not yet taken.
    #[must_use]
    pub const fn len(&self) -> u32 {
        self.core.ring.len()
    }
    /// None posted?
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.core.ring.is_empty()
    }
    /// Room for more buffers.
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.core.ring.free()
    }
    /// The register block.
    #[must_use]
    pub const fn ring_regs(&self) -> RingRegs {
        self.core.rr
    }
    /// The index state.
    #[must_use]
    pub fn state(&self) -> RingState {
        self.core.state()
    }
    /// Rebuild from a buffer and a reported state (`false` if the state
    /// is inconsistent; the ring is then empty).
    pub fn from_parts(
        buf: D,
        regs: M,
        rr: RingRegs,
        count: u32,
        s: RingState,
    ) -> Result<(Self, bool)> {
        let mut r = Self::new(buf, regs, rr, count)?;
        let ok = r.core.ring.restore(s.head, s.rung, s.tail);
        Ok((r, ok))
    }
    /// Give the descriptor buffer back.
    pub fn into_buffer(self) -> D {
        self.core.ring.into_buffer()
    }

    /// `mt76_dma_rx_reset()`: every descriptor back to `DMA_DONE`, every
    /// posted buffer returned (the slots `head..tail` the caller posted
    /// are its own again), indices re-programmed. Returns the released
    /// state.
    pub(crate) fn reset<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<RingState> {
        let s = self.core.state();
        self.core.program(b, &self.regs)?;
        Ok(s)
    }
}

#[inline]
fn take<D: DmaBuffer, B: Barrier + ?Sized>(core: &mut Core<D>, b: &B) -> Option<RxFrag> {
    if core.ring.is_empty() {
        return None;
    }
    let slot = core.ring.head();
    let off = core.ring.offset(slot);
    core.ring.buffer().sync_for_cpu(off, DESC_SIZE);
    let ctrl = core.ring.buffer().read_u32_le(off + 4);
    if ctrl & (1 << 31) == 0 {
        return None;
    }
    b.fence(Fence::DmaRead);
    let d = core.read_desc(slot);
    let _ = core.ring.pop();
    Some(RxFrag {
        slot,
        addr: desc::rx_addr(&d),
        done: desc::rx_done(&d),
    })
}

// ---------------------------------------------------------------------
// MCU command / download
// ---------------------------------------------------------------------

/// An MCU transmit ring (`MT_MCUQ_WM`, `MT_MCUQ_FWDL`): each descriptor
/// carries one message from a staging buffer the ring owns (`slot` bytes
/// per descriptor), so a message is the caller's bytes copied, never a
/// caller buffer the engine reads later.
#[derive(Debug)]
pub struct McuRing<D> {
    core: Core<D>,
    msgs: D,
    slot: usize,
}

impl<D: DmaBuffer> McuRing<D> {
    /// A ring of `count` descriptors over `ring` with `msgs` holding
    /// `count` staging slots of `slot` bytes (a multiple of 4, at most
    /// 16383: one descriptor buffer).
    pub fn new(ring: D, msgs: D, rr: RingRegs, count: u32, slot: usize) -> Result<Self> {
        let core = Core::new(ring, rr, count)?;
        let need = slot * count as usize;
        if slot == 0 || !slot.is_multiple_of(4) || slot > desc::MAX_LEN as usize {
            return Err(Invalid::Ring.into());
        }
        if msgs.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: msgs.len(),
            }
            .into());
        }
        if msgs.bus_addr().0 + need as u64 > desc::MAX_ADDR {
            return Err(Invalid::Address {
                addr: msgs.bus_addr().0,
            }
            .into());
        }
        Ok(Self { core, msgs, slot })
    }

    /// The largest message.
    #[must_use]
    pub const fn slot_len(&self) -> usize {
        self.slot
    }
    /// Can a message be queued (`mt76_dma_tx_queue_skb_raw()`:
    /// `queued + 1 >= ndesc - 1` refuses)?
    #[must_use]
    pub const fn has_room(&self) -> bool {
        self.core.ring.free() > 1
    }

    /// `mt76_dma_tx_queue_skb_raw()`: copy `head` then `body` into the
    /// next slot, point a descriptor at it and kick.
    pub fn send<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        m: &M,
        head: &[u8],
        body: &[u8],
    ) -> Result<Slot> {
        let len = head.len() + body.len();
        if len > self.slot || len == 0 {
            return Err(Invalid::MessageTooLong {
                len,
                max: self.slot,
            }
            .into());
        }
        if !self.has_room() {
            return Err(Invalid::RingFull {
                need: 1,
                free: self.core.ring.free(),
            }
            .into());
        }
        let slot = self.core.ring.tail();
        let off = slot.0 as usize * self.slot;
        self.msgs.write_bytes(off, head);
        self.msgs.write_bytes(off + head.len(), body);
        self.msgs.sync_for_device(off, len);
        let seg = Segment::new(self.msgs.bus_addr_at(off), len as u32);
        let _ = self.core.ring.claim();
        self.core.write_desc(slot, &desc::tx_desc(&[seg], 0));
        self.core.kick(b, m);
        Ok(slot)
    }

    /// `mt76_dma_tx_cleanup(q, false)`.
    pub fn reclaim<M: Mmio>(&mut self, m: &M) -> Result<Reclaimed> {
        reclaim(&mut self.core, m)
    }
    /// Messages in flight.
    #[must_use]
    pub const fn len(&self) -> u32 {
        self.core.ring.len()
    }
    /// Nothing in flight?
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.core.ring.is_empty()
    }
    /// The register block.
    #[must_use]
    pub const fn ring_regs(&self) -> RingRegs {
        self.core.rr
    }
    /// Give both buffers back: `(ring, msgs)`.
    pub fn into_buffers(self) -> (D, D) {
        (self.core.ring.into_buffer(), self.msgs)
    }

    pub(crate) fn program<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, m: &M) -> Result<()> {
        self.core.program(b, m)
    }
    pub(crate) fn flush<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, m: &M) -> Result<()> {
        let t = self.core.ring.tail().0;
        let _ = self.core.ring.restore(t, t, t);
        self.core.sync_idx(m)?;
        self.core.kick(b, m);
        Ok(())
    }
}

// ---------------------------------------------------------------------
// MCU events
// ---------------------------------------------------------------------

/// An MCU event ring (`MT_RXQ_MCU`, `MT_RXQ_MCU_WA`): descriptor `i`
/// always offers buffer `i` of `bufs` (`buf` bytes each). An event is
/// copied out as it is taken and its buffer offered again, so the ring is
/// always full.
#[derive(Debug)]
pub struct EventRing<D> {
    core: Core<D>,
    bufs: D,
    buf: usize,
}

/// What [`EventRing::next`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// An event of this many bytes was copied out.
    Copied(usize),
    /// A buffer the engine marked for dropping, or a fragment of an event
    /// longer than one buffer (`!LAST_SEC0`), or longer than the caller's
    /// buffer: discarded.
    Dropped(usize),
}

impl<D: DmaBuffer> EventRing<D> {
    /// A ring of `count` descriptors over `ring`, offering `count` buffers
    /// of `buf` bytes from `bufs`.
    pub fn new(ring: D, bufs: D, rr: RingRegs, count: u32, buf: usize) -> Result<Self> {
        let core = Core::new(ring, rr, count)?;
        let need = buf * count as usize;
        if buf == 0 || buf > desc::MAX_LEN as usize {
            return Err(Invalid::Ring.into());
        }
        if bufs.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: bufs.len(),
            }
            .into());
        }
        if bufs.bus_addr().0 + need as u64 > desc::MAX_ADDR {
            return Err(Invalid::Address {
                addr: bufs.bus_addr().0,
            }
            .into());
        }
        Ok(Self { core, bufs, buf })
    }

    /// The buffer size.
    #[must_use]
    pub const fn buf_len(&self) -> usize {
        self.buf
    }

    /// `mt76_dma_rx_fill()`: offer every free descriptor its buffer and
    /// kick if any was offered.
    pub fn fill<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, m: &M) {
        let mut any = false;
        while let Some(slot) = self.core.ring.claim() {
            let off = slot.0 as usize * self.buf;
            let seg = Segment::new(self.bufs.bus_addr_at(off), self.buf as u32);
            self.core.write_desc(slot, &desc::rx_desc(seg));
            any = true;
        }
        if any {
            self.core.kick(b, m);
        }
    }

    /// Take the oldest event into `out`, offer its buffer again and kick.
    /// `None` when the engine has returned nothing. Reads memory, then
    /// (when a buffer was taken) one register store.
    pub fn next<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        m: &M,
        out: &mut [u8],
    ) -> Option<Event> {
        let f = take(&mut self.core, b)?;
        let len = f.done.len as usize;
        let ev = if f.done.drop || f.done.more || len > out.len() || len > self.buf {
            Event::Dropped(len)
        } else {
            let off = f.slot.0 as usize * self.buf;
            self.bufs.sync_for_cpu(off, len);
            self.bufs.read_bytes(off, &mut out[..len]);
            Event::Copied(len)
        };
        self.fill(b, m);
        Some(ev)
    }

    /// The register block.
    #[must_use]
    pub const fn ring_regs(&self) -> RingRegs {
        self.core.rr
    }
    /// Give both buffers back: `(ring, bufs)`.
    pub fn into_buffers(self) -> (D, D) {
        (self.core.ring.into_buffer(), self.bufs)
    }

    /// `mt76_dma_rx_reset()` + fill.
    pub(crate) fn reset<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, m: &M) -> Result<()> {
        self.core.program(b, m)?;
        self.fill(b, m);
        Ok(())
    }

    /// Point the ring at another register block (band 1's WA ring moves
    /// to the second PCIe function's copy of its engine once one is
    /// paired). Only before [`reset`](Self::reset) programs it.
    pub(crate) const fn retarget(&mut self, rr: RingRegs) {
        self.core.rr = rr;
    }
}

// ---------------------------------------------------------------------
// Band 1
// ---------------------------------------------------------------------

/// Band 1's data rings on a DBDC chip of the MT7915 family (`phy2`'s
/// `MT_TXQ_BAND1` and `MT_RXQ_BAND1`), owned by band 1's data context
/// and lent to bring-up, reset, SER and stop as band 0's are. Build them
/// at [`Controller::band1_layout`](crate::Controller::band1_layout)'s
/// register blocks.
#[derive(Debug)]
pub struct Band1<M, D> {
    /// Band 1's transmit ring.
    pub tx: TxRing<M, D>,
    /// Band 1's receive ring.
    pub rx: RxRing<M, D>,
}

impl<M: Mmio, D: DmaBuffer> Band1<M, D> {
    /// Give both descriptor buffers back: `(tx, rx)`.
    pub fn into_buffers(self) -> (D, D) {
        (self.tx.into_buffer(), self.rx.into_buffer())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};

    fn seg(a: u64, l: u32) -> Segment {
        Segment::new(BusAddr(a), l)
    }

    #[test]
    fn tx_push_reclaim() {
        let regs = ArrayMmio::<64>::new();
        let rr = RingRegs::at(0x40);
        let mut q = TxRing::new(
            HostDma::new(vec![0u8; 16 * 8], BusAddr(0x1000)),
            &regs,
            rr,
            8,
        )
        .unwrap();
        let hal = NopHal::new();
        q.program(&hal).unwrap();
        let t = q
            .push(&[seg(0x10_0000, 64), seg(0x20_0000, 1500), seg(0x30_0000, 8)])
            .unwrap();
        assert_eq!((t.first, t.last, t.count), (Slot(0), Slot(1), 2));
        q.kick(&hal);
        assert_eq!(regs.read(rr.cpu_idx), 2);
        // Room: 7 free - 2 = 5; Linux wants one more than needed.
        assert!(matches!(
            q.push(&[seg(0x1000, 1); 10]),
            Err(Error::Invalid(Invalid::RingFull { need: 5, free: 5 }))
        ));
        regs.write(rr.dma_idx, 1);
        let r = q.reclaim().unwrap();
        assert_eq!((r.from, r.to, r.count), (0, 1, 1));
        assert!(r.covers(Slot(0)) && !r.covers(t.last));
        regs.write(rr.dma_idx, 2);
        assert!(q.reclaim().unwrap().covers(t.last));
        assert!(q.is_empty());
        // A corrupt index outside the ring releases everything queued.
        let _ = q.push(&[seg(0x1000, 4)]).unwrap();
        regs.write(rr.dma_idx, 99);
        assert_eq!(q.reclaim().unwrap().count, 1);
        regs.write(rr.dma_idx, u32::MAX);
        assert_eq!(q.reclaim(), Err(Error::Gone));
    }

    #[test]
    fn rx_take_needs_dma_done() {
        let regs = ArrayMmio::<64>::new();
        let hal = NopHal::new();
        let mut q = RxRing::new(
            HostDma::new(vec![0u8; 64], BusAddr(0x2000)),
            &regs,
            RingRegs::at(0xc0),
            4,
        )
        .unwrap();
        q.reset(&hal).unwrap();
        assert_eq!(q.post(seg(0x9000, 2048)).unwrap(), Some(Slot(0)));
        assert!(q.take(&hal).is_none());
        // The engine fills slot 0.
        let d = Desc {
            buf0: 0x9000,
            ctrl: desc::Ctrl((100 << 16) | (1 << 30) | (1 << 31)),
            buf1: 0,
            info: 7,
        };
        q.core.ring.buffer_mut().write_bytes(0, &d.to_bytes());
        let f = q.take(&hal).unwrap();
        assert_eq!(
            (f.slot, f.addr, f.done.len, f.done.more, f.done.info),
            (Slot(0), BusAddr(0x9000), 100, false, 7)
        );
        assert!(q.is_empty());
        for _ in 0..3 {
            assert!(q.post(seg(0x9000, 64)).unwrap().is_some());
        }
        assert_eq!(q.post(seg(0x9000, 64)).unwrap(), None);
    }

    #[test]
    fn mcu_ring_stages_messages() {
        let regs = ArrayMmio::<64>::new();
        let hal = NopHal::new();
        let rr = RingRegs::at(0x80);
        let mut q = McuRing::new(
            HostDma::new(vec![0u8; 16 * 4], BusAddr(0x1000)),
            HostDma::new(vec![0u8; 4 * 64], BusAddr(0x8000)),
            rr,
            4,
            64,
        )
        .unwrap();
        q.program(&hal, &regs).unwrap();
        let s = q.send(&hal, &regs, b"head", b"body").unwrap();
        assert_eq!(s, Slot(0));
        assert_eq!(regs.read(rr.cpu_idx), 1);
        let d = q.core.read_desc(Slot(0));
        assert_eq!(desc::tx_buffer(&d, 0), Some(seg(0x8000, 8)));
        assert!(desc::tx_last(&d));
        assert!(matches!(
            q.send(&hal, &regs, &[0; 60], &[0; 8]),
            Err(Error::Invalid(Invalid::MessageTooLong { len: 68, max: 64 }))
        ));
        q.send(&hal, &regs, b"a", b"").unwrap();
        // ndesc 4: two queued means `queued + 1 >= ndesc - 1`.
        assert!(!q.has_room());
    }

    #[test]
    fn geometry_checks() {
        let regs = ArrayMmio::<64>::new();
        assert!(
            TxRing::new(
                HostDma::new(vec![0u8; 16], BusAddr(0)),
                &regs,
                RingRegs::at(0x40),
                1
            )
            .is_err()
        );
        assert!(
            TxRing::new(
                HostDma::new(vec![0u8; 64], BusAddr(0x8)),
                &regs,
                RingRegs::at(0x40),
                4
            )
            .is_err()
        );
        assert!(
            TxRing::new(
                HostDma::new(vec![0u8; 64], BusAddr(0xffff_fff0)),
                &regs,
                RingRegs::at(0x40),
                4
            )
            .is_err()
        );
        assert!(
            EventRing::new(
                HostDma::new(vec![0u8; 64], BusAddr(0)),
                HostDma::new(vec![0u8; 100], BusAddr(0x1000)),
                RingRegs::at(0xc0),
                4,
                64
            )
            .is_err()
        );
    }

    /// A ring moves between contexts as its buffer and three indices.
    #[test]
    fn state_round_trips_through_from_parts() {
        let regs = ArrayMmio::<64>::new();
        let hal = NopHal::new();
        let rr = RingRegs::at(0x40);
        let mut q = TxRing::new(
            HostDma::new(vec![0u8; 16 * 8], BusAddr(0x1000)),
            &regs,
            rr,
            8,
        )
        .unwrap();
        q.program(&hal).unwrap();
        q.push(&[seg(0x1000, 4)]).unwrap();
        q.kick(&hal);
        q.push(&[seg(0x2000, 4), seg(0x3000, 4), seg(0x4000, 4)])
            .unwrap();
        let s = q.state();
        assert_eq!(
            s,
            RingState {
                head: 0,
                rung: 1,
                tail: 3
            }
        );
        let (mut q, ok) = TxRing::from_parts(q.into_buffer(), &regs, rr, 8, s).unwrap();
        assert!(ok);
        assert_eq!(q.state(), s);
        q.kick(&hal);
        assert_eq!(regs.read(rr.cpu_idx), 3);
        let bad = RingState {
            head: 2,
            rung: 1,
            tail: 3,
        };
        let (q, ok) = TxRing::from_parts(q.into_buffer(), &regs, rr, 8, bad).unwrap();
        assert!(!ok && q.is_empty());
        let rx = RxRing::new(
            HostDma::new(vec![0u8; 64], BusAddr(0x2000)),
            &regs,
            RingRegs::at(0xc0),
            4,
        )
        .unwrap();
        let (rx, ok) = RxRing::from_parts(
            rx.into_buffer(),
            &regs,
            RingRegs::at(0xc0),
            4,
            RingState {
                head: 1,
                rung: 3,
                tail: 3,
            },
        )
        .unwrap();
        assert!(ok);
        assert_eq!(rx.len(), 2);
    }

    use std::vec;
}
