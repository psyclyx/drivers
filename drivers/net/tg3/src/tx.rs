//! The transmit data path: the host send ring (`GRC_MODE_HOST_SENDBDS`,
//! 512 BDs in host memory) filled from caller segments and published
//! through the send producer mailbox (Linux `tg3_start_xmit()`,
//! `tg3_tx_frag_set()`, `tg3_tx()`, `tg3_tx_avail()`).
//!
//! The chip says how far it has sent through the status block's
//! `tx_consumer`; [`TxQueue::complete`] takes that index (from the poll
//! owner's [`Status`](crate::wire::Status) snapshot), so this queue never
//! reads the status block and never reads a descriptor back.
//!
//! Synchronous, `#[inline]`, no waiting, no formatting. The caller owns
//! the frames: it maps them, hands in [`Segment`]s, and keeps the
//! [`TxHandle`] of each transmit until [`TxQueue::done`] says the chip
//! has sent it.
//!
//! ## Memory ordering
//!
//! [`enqueue`](TxQueue::enqueue) writes the BDs (each `sync_for_device`);
//! [`ring_doorbell`](TxQueue::ring_doorbell) issues
//! [`Fence::DmaWrite`](hw::Fence) (Linux: "Sync BD data before updating
//! mailbox", `wmb()`) and then the one mailbox store.

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Mmio, Reg, Slot};

pub use hw::Segment;

use crate::error::{Error, Invalid};
use crate::regs::MAILBOX_SNDHOST_PROD_IDX_0;
use crate::ring;
use crate::wire::tx::{
    TX_RING_SIZE, TXD_SHIFT, TXD_SIZE, TxBd, TxCaps, TxOpts, flag, hits_dma_bug, split_count,
    split_len,
};

/// Alignment the queue asks of its ring memory.
pub const RING_ALIGN: u64 = 64;

/// What one transmit used, kept by the caller until [`TxQueue::done`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxHandle {
    /// The first BD.
    pub first: Slot,
    /// BDs used.
    pub count: u32,
}

/// Why a transmit was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxError {
    /// Not enough BDs free (`tg3_tx_avail()`): complete and retry.
    RingFull {
        /// BDs the frame needs.
        need: u32,
        /// BDs free.
        free: u32,
    },
    /// A segment hits a DMA bug: copy the frame into one buffer and
    /// retry (Linux `tigon3_dma_hwbug_workaround()`).
    HwBug,
    /// The frame or its options are invalid.
    Invalid(Invalid),
}

impl From<Invalid> for TxError {
    fn from(i: Invalid) -> Self {
        TxError::Invalid(i)
    }
}

impl From<TxError> for Error {
    fn from(e: TxError) -> Self {
        match e {
            TxError::RingFull { need, free } => Invalid::RingFull { need, free }.into(),
            TxError::HwBug => Invalid::DmaHwBug.into(),
            TxError::Invalid(i) => Error::Invalid(i),
        }
    }
}

/// The host send ring and the register handle for its mailbox.
pub struct TxQueue<D, M> {
    ring: DescRing<D, ConstShift<TXD_SHIFT>>,
    regs: M,
    mbox: Reg<u32>,
    mbox_twice: bool,
    caps: TxCaps,
    pending: u32,
}

impl<D: DmaBuffer, M: Mmio> TxQueue<D, M> {
    /// Bytes of ring memory a send ring needs (`TG3_TX_RING_BYTES`).
    pub const BYTES: usize = TX_RING_SIZE as usize * TXD_SIZE;

    /// The 512-BD send ring over `buf` (64-byte aligned, [`Self::BYTES`]
    /// long), allowing at most `pending` BDs in flight (`tp->tx_pending`;
    /// Linux uses [`DEF_TX_PENDING`](crate::wire::tx::DEF_TX_PENDING) and
    /// accepts `MAX_SKB_FRAGS + 1 < pending < 512`). Zeroes the BDs
    /// (`tg3_init_rings()`).
    pub fn new(buf: D, regs: M, caps: TxCaps, pending: u32) -> Result<Self, Error> {
        if pending <= crate::wire::tx::STOP_THRESHOLD || pending >= TX_RING_SIZE {
            return Err(Invalid::Pending(pending).into());
        }
        let mut ring = DescRing::new(buf, TX_RING_SIZE, ConstShift::<TXD_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        ring.zero();
        Ok(Self {
            ring,
            regs,
            mbox: MAILBOX_SNDHOST_PROD_IDX_0,
            mbox_twice: false,
            caps,
            pending,
        })
    }

    /// Bus address of BD 0 (the send ring control block's host address).
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.ring.bus_addr()
    }
    /// BDs handed to the chip and not completed.
    #[inline(always)]
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.ring.len()
    }
    /// `tg3_tx_avail()`: BDs that may still be claimed.
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.pending.saturating_sub(self.ring.len())
    }
    /// `netif_tx_stop_queue()`'s condition: `MAX_SKB_FRAGS + 1` or fewer free.
    #[inline(always)]
    #[must_use]
    pub const fn should_stop(&self) -> bool {
        self.free() <= crate::wire::tx::STOP_THRESHOLD
    }
    /// `TG3_TX_WAKEUP_THRESH()`: wake a stopped queue above a quarter of `pending`.
    #[inline(always)]
    #[must_use]
    pub const fn should_wake(&self) -> bool {
        self.free() > self.pending / 4
    }
    /// The producer index (`tnapi->tx_prod`).
    #[inline(always)]
    #[must_use]
    pub const fn producer(&self) -> Slot {
        self.ring.tail()
    }
    /// The consumer index the queue last accepted (`tnapi->tx_cons`).
    #[inline(always)]
    #[must_use]
    pub const fn consumer(&self) -> Slot {
        self.ring.head()
    }
    /// Has the producer moved since the last mailbox store?
    #[inline(always)]
    #[must_use]
    pub const fn needs_doorbell(&self) -> bool {
        self.ring.needs_doorbell()
    }
    /// The rules in force.
    #[inline(always)]
    #[must_use]
    pub const fn caps(&self) -> &TxCaps {
        &self.caps
    }

    /// Write the BDs of one frame (`tg3_start_xmit()` up to the mailbox,
    /// the `xmit_more` path): each segment is one BD, or several where the
    /// chip's `dma_limit` splits it; every BD carries `opts`, the last
    /// `TXD_FLAG_END`. Refuses a segment that hits a DMA hardware bug
    /// ([`TxError::HwBug`]) before writing anything. `segments` is walked
    /// twice, hence `Clone`.
    #[inline]
    pub fn enqueue<I>(&mut self, segments: I, opts: TxOpts) -> Result<TxHandle, TxError>
    where
        I: Iterator<Item = Segment> + Clone,
    {
        let limit = self.caps.dma_limit;
        let mut need = 0u32;
        let mut any = false;
        for seg in segments.clone() {
            if seg.len == 0 {
                return Err(Invalid::EmptyFrame.into());
            }
            if seg.len > 0xffff {
                return Err(Invalid::SegmentTooLong(seg.len).into());
            }
            if hits_dma_bug(&self.caps, seg.addr.0, seg.len, u32::from(opts.mss)) {
                return Err(TxError::HwBug);
            }
            need += split_count(seg.len, limit);
            any = true;
        }
        if !any {
            return Err(Invalid::EmptyFrame.into());
        }
        let free = self.free();
        if need > free {
            return Err(TxError::RingFull { need, free });
        }
        let first = self.ring.tail();
        let mut written = 0u32;
        for seg in segments {
            let chunks = split_count(seg.len, limit);
            let mut addr = seg.addr.0;
            for c in 0..chunks {
                let len = split_len(seg.len, limit, c);
                written += 1;
                let mut flags = u32::from(opts.flags) & !flag::END;
                if written == need {
                    flags |= flag::END;
                }
                let bd = TxBd {
                    addr,
                    len: len as u16,
                    flags: flags as u16,
                    mss: opts.mss,
                    vlan: opts.vlan,
                };
                // Free slots were counted above; `claim` cannot fail here.
                let slot = self.ring.claim().unwrap_or(first);
                self.ring.write(slot, &bd.encode());
                addr = addr.wrapping_add(u64::from(len));
            }
        }
        Ok(TxHandle { first, count: need })
    }

    /// Use `mbox` for the producer mailbox (the 5906's sits behind
    /// `GRCMBOX_BASE`), and write it twice when `twice` (5700 BX:
    /// `TG3_FLAG_TXD_MBOX_HWBUG`, `tg3_write32_tx_mbox()`).
    #[must_use]
    pub const fn with_mailbox(mut self, mbox: Reg<u32>, twice: bool) -> Self {
        self.mbox = mbox;
        self.mbox_twice = twice;
        self
    }

    /// The send producer mailbox (`tw32_tx_mbox(tnapi->prodmbox, entry)`):
    /// [`Fence::DmaWrite`](hw::Fence), then one store (two on a 5700 BX:
    /// "5700 BX chips need to have their TX producer index mailboxes
    /// written twice to workaround a bug").
    #[inline]
    pub fn ring_doorbell<B: Barrier + ?Sized>(&mut self, hal: &B) {
        let tail = self.ring.ring_doorbell(hal, &self.regs, self.mbox);
        if self.mbox_twice {
            self.regs.write(self.mbox, tail);
        }
    }

    /// [`enqueue`](Self::enqueue) then [`ring_doorbell`](Self::ring_doorbell).
    #[inline]
    pub fn transmit<B: Barrier + ?Sized, I>(
        &mut self,
        hal: &B,
        segments: I,
        opts: TxOpts,
    ) -> Result<TxHandle, TxError>
    where
        I: Iterator<Item = Segment> + Clone,
    {
        let h = self.enqueue(segments, opts)?;
        self.ring_doorbell(hal);
        Ok(h)
    }

    /// `tg3_tx()`: the chip has sent everything before `consumer` (the
    /// status block's `tx_consumer`). Returns the BDs released, or `None`
    /// (queue unchanged) for an index outside the BDs in flight, which
    /// Linux treats as a reordering fault (`tg3_tx_recover()`): reset.
    #[inline]
    pub fn complete(&mut self, consumer: u16) -> Option<u32> {
        let r = self.ring.ring();
        let (head, tail) = (r.head().0, r.tail().0);
        let released = ring::advance(TX_RING_SIZE, head, tail, u32::from(consumer))?;
        let _ = self.ring.set_head(u32::from(consumer));
        Some(released)
    }

    /// Has the chip sent all of `handle`? Valid for the handles of BDs not
    /// yet observed done, checked oldest first after each
    /// [`complete`](Self::complete) (the order Linux walks `tx_buffers`).
    #[inline]
    #[must_use]
    pub const fn done(&self, handle: &TxHandle) -> bool {
        let r = self.ring.ring();
        ring::handle_done(
            TX_RING_SIZE,
            r.head().0,
            r.tail().0,
            handle.first.0,
            handle.count,
        )
    }

    /// Back to empty with zeroed BDs (`tg3_init_rings()`), for a reset.
    /// Every outstanding handle is abandoned (Linux `tg3_free_rings()`).
    pub fn reset(&mut self) {
        self.ring.reset();
        self.ring.zero();
    }

    /// The indices, so the queue can move between contexts:
    /// `(consumer, rung producer, producer)`.
    #[must_use]
    pub const fn state(&self) -> (u32, u32, u32) {
        (
            self.ring.head().0,
            self.ring.rung_tail().0,
            self.ring.tail().0,
        )
    }

    /// Rebuild a queue from its buffer and [`state`](Self::state).
    pub fn from_parts(
        buf: D,
        regs: M,
        caps: TxCaps,
        pending: u32,
        state: (u32, u32, u32),
    ) -> Result<Self, Error> {
        let mut q = Self {
            ring: DescRing::new(buf, TX_RING_SIZE, ConstShift::<TXD_SHIFT>, RING_ALIGN)
                .map_err(Invalid::from)?,
            regs,
            mbox: MAILBOX_SNDHOST_PROD_IDX_0,
            mbox_twice: false,
            caps,
            pending,
        };
        if !q.ring.restore(state.0, state.1, state.2) {
            return Err(Invalid::Pending(state.2).into());
        }
        Ok(q)
    }

    /// Give the ring memory back.
    pub fn into_buffer(self) -> D {
        self.ring.into_buffer()
    }
}
