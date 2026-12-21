//! The split virtqueue (VIRTIO 1.2 §2.6; Linux `virtio_ring.c`
//! `*_split()`): a descriptor table the driver fills, an available ring
//! of head indices the driver produces, a used ring of `(id, len)` the
//! device produces. Free descriptors are a singly linked list through the
//! `next` field, kept in the queue value rather than read back from device
//! memory (`vring_desc_extra`), so a device cannot steer the driver.
//!
//! Indirect descriptors (`VIRTIO_RING_F_INDIRECT_DESC`): a chain of more
//! than one segment becomes one descriptor pointing at a table of
//! descriptors. Linux `kmalloc`s a table per request; here the caller hands
//! in one [`DmaBuffer`] holding a table per head index
//! ([`SplitQueue::set_indirect`]), so the table a chain uses is the one at
//! its head's index and needs no allocation or bookkeeping.

use hw::{Barrier, DmaBuffer, Fence, Segment};

use crate::error::{Error, Invalid, Unsupported};
use crate::ring::layout::{SplitLayout, valid_queue_size};
use crate::ring::wire::{
    AVAIL_F_NO_INTERRUPT, DESC_F_INDIRECT, DESC_F_NEXT, DESC_F_WRITE, DESC_SIZE, Desc,
    USED_F_NO_NOTIFY, UsedElem,
};
use crate::ring::{
    AddError, BadRing, NotifyReg, NotifyTarget, QueueAddrs, QueueOptions, Slot, Used, Virtqueue,
    fence, need_event, notification_data,
};

/// A pool of indirect descriptor tables: table `h` (for the chain whose
/// head descriptor is `h`) is `max_sg * 16` bytes at `h * max_sg * 16`.
#[derive(Debug)]
pub struct IndirectPool<D> {
    buf: D,
    max_sg: u16,
}

impl<D: DmaBuffer> IndirectPool<D> {
    /// Bytes a pool for `num` heads of `max_sg` descriptors each needs.
    #[must_use]
    pub const fn size(num: u16, max_sg: u16) -> usize {
        num as usize * max_sg as usize * DESC_SIZE
    }
    #[inline(always)]
    const fn table(&self, head: u16) -> usize {
        head as usize * self.max_sg as usize * DESC_SIZE
    }
}

/// A split virtqueue over one caller buffer, with room for `N` descriptors
/// of state (`N >= size`). `T` is the caller's token.
pub struct SplitQueue<D, M, T, const N: usize> {
    buf: D,
    notify: NotifyReg<M>,
    indirect: Option<IndirectPool<D>>,
    st: SplitState<T, N>,
}

/// Everything a [`SplitQueue`] knows besides its memory and its notify
/// register: the ring indices, the free list and the token table, as
/// plain `Copy` data ([`SplitQueue::state`]). A queue can move between
/// contexts (or address spaces) as its buffers plus this value and be
/// rebuilt with [`SplitQueue::from_parts`].
#[derive(Debug, Clone, Copy)]
pub struct SplitState<T, const N: usize> {
    lay: SplitLayout,
    num: u16,
    opts: QueueOptions,
    free_head: u16,
    num_free: u16,
    num_added: u16,
    avail_idx_shadow: u16,
    avail_flags_shadow: u16,
    last_used_idx: u16,
    event_triggered: bool,
    broken: Option<BadRing>,
    tokens: [Option<T>; N],
    next: [u16; N],
    count: [u16; N],
}

impl<D: DmaBuffer, M: NotifyTarget, T: Copy, const N: usize> SplitQueue<D, M, T, N> {
    /// A queue of `num` descriptors (a power of two, at most `N`) over
    /// `buf`, whose bus address must be `align`-byte aligned and which
    /// must hold [`SplitLayout::size`]`(num, align)` bytes. Zeroes the ring
    /// (`vring_alloc_queue()` uses `__GFP_ZERO`) and, for a polled queue,
    /// sets `VRING_AVAIL_F_NO_INTERRUPT` (`virtqueue_vring_init_split()`).
    pub fn new(
        num: u16,
        buf: D,
        align: usize,
        notify: NotifyReg<M>,
        opts: QueueOptions,
    ) -> Result<Self, Error> {
        if opts.packed {
            return Err(Unsupported::RingType.into());
        }
        if !valid_queue_size(num) || num as usize > N {
            return Err(Invalid::QueueSize(num).into());
        }
        let lay = SplitLayout::new(num, align);
        if buf.len() < lay.total {
            return Err(Invalid::BufferTooSmall {
                need: lay.total,
                have: buf.len(),
            }
            .into());
        }
        if !buf.bus_addr().is_aligned(align as u64) {
            return Err(Invalid::BufferMisaligned {
                align: align as u64,
            }
            .into());
        }
        let mut q = Self {
            buf,
            notify,
            indirect: None,
            st: SplitState {
                lay,
                num,
                opts,
                free_head: 0,
                num_free: 0,
                num_added: 0,
                avail_idx_shadow: 0,
                avail_flags_shadow: 0,
                last_used_idx: 0,
                event_triggered: false,
                broken: None,
                tokens: [None; N],
                next: [0; N],
                count: [0; N],
            },
        };
        q.init();
        Ok(q)
    }

    /// Give the queue a pool of indirect tables of `max_sg` descriptors
    /// each (one per head: [`IndirectPool::size`]`(size, max_sg)` bytes,
    /// 16-byte aligned). Only honoured when `VIRTIO_RING_F_INDIRECT_DESC`
    /// was negotiated ([`QueueOptions::indirect`]).
    pub fn set_indirect(&mut self, pool: D, max_sg: u16) -> Result<(), Invalid> {
        if max_sg < 2 {
            return Err(Invalid::ChainTooLong {
                need: 2,
                max: max_sg,
            });
        }
        let need = IndirectPool::<D>::size(self.st.num, max_sg);
        if pool.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: pool.len(),
            });
        }
        if !pool.bus_addr().is_aligned(16) {
            return Err(Invalid::BufferMisaligned { align: 16 });
        }
        self.indirect = Some(IndirectPool { buf: pool, max_sg });
        Ok(())
    }

    /// `virtqueue_reset_split()` + `virtqueue_init()` +
    /// `virtqueue_vring_init_split()`.
    fn init(&mut self) {
        self.buf.zero(0, self.st.lay.total);
        let num = self.st.num;
        for i in 0..num as usize {
            self.st.tokens[i] = None;
            self.st.next[i] = (i as u16).wrapping_add(1);
            self.st.count[i] = 0;
        }
        self.st.free_head = 0;
        self.st.num_free = num;
        self.st.num_added = 0;
        self.st.avail_idx_shadow = 0;
        self.st.avail_flags_shadow = 0;
        self.st.last_used_idx = 0;
        self.st.event_triggered = false;
        self.st.broken = None;
        if !self.st.opts.interrupts {
            self.st.avail_flags_shadow |= AVAIL_F_NO_INTERRUPT;
            if !self.st.opts.event_idx {
                self.buf
                    .write_u16_le(self.st.lay.avail_flags(), self.st.avail_flags_shadow);
            }
        }
        self.buf.sync_for_device(0, self.st.lay.total);
    }

    /// The layout in use.
    #[inline(always)]
    #[must_use]
    pub const fn layout(&self) -> &SplitLayout {
        &self.st.lay
    }
    /// The options in use.
    #[inline(always)]
    #[must_use]
    pub const fn options(&self) -> QueueOptions {
        self.st.opts
    }
    /// Next available index the driver will publish (`avail_idx_shadow`).
    #[inline(always)]
    #[must_use]
    pub const fn avail_idx(&self) -> u16 {
        self.st.avail_idx_shadow
    }
    /// Next used index the driver expects (`last_used_idx`).
    #[inline(always)]
    #[must_use]
    pub const fn last_used_idx(&self) -> u16 {
        self.st.last_used_idx
    }
    /// Chains added since the last kick (`num_added`).
    #[inline(always)]
    #[must_use]
    pub const fn num_added(&self) -> u16 {
        self.st.num_added
    }
    /// Is the queue using an indirect pool?
    #[inline(always)]
    #[must_use]
    pub fn has_indirect(&self) -> bool {
        self.indirect.is_some()
    }
    /// The ring memory (tests, models).
    pub fn buffer(&self) -> &D {
        &self.buf
    }
    /// The ring memory, mutably (a test device writes used entries).
    pub fn buffer_mut(&mut self) -> &mut D {
        &mut self.buf
    }
    /// Descriptor head the next single-buffer submission will use.
    /// A transport with one pre-shared buffer per slot can fill the
    /// corresponding page before publishing it to the device.
    #[inline]
    #[must_use]
    pub fn next_slot(&self) -> Option<Slot> {
        (self.st.num_free != 0 && self.st.broken.is_none()).then_some(Slot(self.st.free_head))
    }
    /// The notify register.
    pub fn notifier(&self) -> &NotifyReg<M> {
        &self.notify
    }

    /// Give back the ring memory and the indirect pool, if any (after a
    /// device or queue reset, or to tear the queue down).
    pub fn into_buffers(self) -> (D, Option<D>) {
        (self.buf, self.indirect.map(|p| p.buf))
    }
    /// The queue's indices, free list and tokens: with the buffers, all a
    /// [`from_parts`](Self::from_parts) needs.
    #[inline]
    #[must_use]
    pub const fn state(&self) -> SplitState<T, N> {
        self.st
    }
    /// Rebuild a queue from [`into_buffers`](Self::into_buffers)' ring
    /// memory, a notify register and a [`state`](Self::state) snapshot,
    /// touching neither the memory nor the device. An indirect pool is
    /// handed back with [`set_indirect`](Self::set_indirect).
    pub fn from_parts(buf: D, notify: NotifyReg<M>, st: SplitState<T, N>) -> Result<Self, Error> {
        if buf.len() < st.lay.total {
            return Err(Invalid::BufferTooSmall {
                need: st.lay.total,
                have: buf.len(),
            }
            .into());
        }
        Ok(Self {
            buf,
            notify,
            indirect: None,
            st,
        })
    }

    #[inline(always)]
    fn write_desc(&mut self, i: u16, d: &Desc) {
        let off = self.st.lay.desc(i);
        self.buf.write_bytes(off, &d.encode());
        self.buf.sync_for_device(off, DESC_SIZE);
    }

    /// `more_used_split()`.
    #[inline(always)]
    fn more_used(&self) -> bool {
        let off = self.st.lay.used_idx();
        self.buf.sync_for_cpu(off, 2);
        self.buf.read_u16_le(off) != self.st.last_used_idx
    }

    /// `detach_buf_split()`: return the chain at `head` to the free list.
    #[inline]
    fn detach(&mut self, head: u16) -> u16 {
        let n = self.st.count[head as usize];
        let mut last = head;
        let mut i = 1;
        while i < n {
            last = self.st.next[last as usize];
            i += 1;
        }
        self.st.next[last as usize] = self.st.free_head;
        self.st.free_head = head;
        self.st.num_free = self.st.num_free.wrapping_add(n);
        self.st.tokens[head as usize] = None;
        n
    }

    fn fail(&mut self, f: BadRing) {
        self.st.broken = Some(f);
    }
}

impl<D: DmaBuffer, M: NotifyTarget, T: Copy, const N: usize> Virtqueue<T>
    for SplitQueue<D, M, T, N>
{
    #[inline(always)]
    fn index(&self) -> u16 {
        self.notify.index()
    }
    #[inline(always)]
    fn size(&self) -> u16 {
        self.st.num
    }
    #[inline(always)]
    fn free(&self) -> u16 {
        self.st.num_free
    }
    fn addrs(&self) -> QueueAddrs {
        QueueAddrs {
            desc: self.buf.bus_addr_at(self.st.lay.desc),
            driver: self.buf.bus_addr_at(self.st.lay.avail),
            device: self.buf.bus_addr_at(self.st.lay.used),
        }
    }
    #[inline(always)]
    fn fault(&self) -> Option<BadRing> {
        self.st.broken
    }

    /// `virtqueue_add_split()`.
    #[inline]
    fn add<B: Barrier + ?Sized>(
        &mut self,
        hal: &B,
        out: &[Segment],
        inp: &[Segment],
        token: T,
    ) -> Result<Slot, AddError> {
        if let Some(f) = self.st.broken {
            return Err(AddError::Broken(f));
        }
        let total = out.len() + inp.len();
        if total == 0 {
            return Err(Invalid::EmptyChain.into());
        }
        let Ok(total) = u16::try_from(total) else {
            return Err(Invalid::ChainTooLong {
                need: u16::MAX,
                max: self.st.num,
            }
            .into());
        };
        let head = self.st.free_head;
        // virtqueue_use_indirect(): vq->indirect && total_sg > 1 && num_free
        let indirect = self.st.opts.indirect && total > 1 && self.indirect.is_some();
        let descs_used = if indirect {
            let max = self.indirect.as_ref().map_or(0, |p| p.max_sg);
            if total > max {
                return Err(Invalid::ChainTooLong { need: total, max }.into());
            }
            1
        } else {
            if total > self.st.num {
                return Err(Invalid::ChainTooLong {
                    need: total,
                    max: self.st.num,
                }
                .into());
            }
            total
        };
        if self.st.num_free < descs_used {
            return Err(AddError::Full {
                need: descs_used,
                free: self.st.num_free,
            });
        }
        let weak = !self.st.opts.order_platform;
        if indirect {
            let Some(pool) = self.indirect.as_mut() else {
                unreachable!()
            };
            let table = pool.table(head);
            for (k, seg) in out.iter().chain(inp.iter()).enumerate() {
                let i = k as u16;
                let write = k >= out.len();
                let last = i + 1 == total;
                let d = Desc {
                    addr: seg.addr.0,
                    len: seg.len,
                    flags: (if write { DESC_F_WRITE } else { 0 })
                        | (if last { 0 } else { DESC_F_NEXT }),
                    next: if last { 0 } else { i + 1 },
                };
                pool.buf.write_bytes(table + k * DESC_SIZE, &d.encode());
            }
            pool.buf.sync_for_device(table, total as usize * DESC_SIZE);
            let addr = pool.buf.bus_addr_at(table).0;
            let next = self.st.next[head as usize];
            self.write_desc(
                head,
                &Desc {
                    addr,
                    len: u32::from(total) * DESC_SIZE as u32,
                    flags: DESC_F_INDIRECT,
                    next,
                },
            );
            self.st.free_head = next;
        } else {
            let mut i = head;
            for (k, seg) in out.iter().chain(inp.iter()).enumerate() {
                let write = k >= out.len();
                let last = k + 1 == total as usize;
                let next = self.st.next[i as usize];
                let d = Desc {
                    addr: seg.addr.0,
                    len: seg.len,
                    flags: (if write { DESC_F_WRITE } else { 0 })
                        | (if last { 0 } else { DESC_F_NEXT }),
                    next,
                };
                self.write_desc(i, &d);
                i = next;
            }
            self.st.free_head = i;
        }
        self.st.num_free -= descs_used;
        self.st.count[head as usize] = descs_used;
        self.st.tokens[head as usize] = Some(token);

        // Put entry in available array (but don't update avail->idx until
        // they do sync).
        let avail = self.st.avail_idx_shadow & (self.st.num - 1);
        let off = self.st.lay.avail_ring(avail);
        self.buf.write_u16_le(off, head);
        self.buf.sync_for_device(off, 2);
        // Descriptors and available array need to be set before we expose
        // the new available array entries.
        fence(hal, weak, Fence::DmaWrite);
        self.st.avail_idx_shadow = self.st.avail_idx_shadow.wrapping_add(1);
        let off = self.st.lay.avail_idx();
        self.buf.write_u16_le(off, self.st.avail_idx_shadow);
        self.buf.sync_for_device(off, 2);
        self.st.num_added = self.st.num_added.wrapping_add(1);
        // This is very unlikely, but theoretically possible. Kick just in case.
        if self.st.num_added == u16::MAX {
            self.kick(hal);
        }
        Ok(Slot(head))
    }

    /// `virtqueue_kick_prepare_split()`.
    #[inline]
    fn kick_prepare<B: Barrier + ?Sized>(&mut self, hal: &B) -> bool {
        // We need to expose available array entries before checking avail event.
        hal.fence(Fence::Full);
        let new = self.st.avail_idx_shadow;
        let old = new.wrapping_sub(self.st.num_added);
        self.st.num_added = 0;
        if self.st.opts.event_idx {
            let off = self.st.lay.avail_event(self.st.num);
            self.buf.sync_for_cpu(off, 2);
            need_event(self.buf.read_u16_le(off), new, old)
        } else {
            let off = self.st.lay.used_flags();
            self.buf.sync_for_cpu(off, 2);
            self.buf.read_u16_le(off) & USED_F_NO_NOTIFY == 0
        }
    }

    #[inline(always)]
    fn notify(&self) {
        self.notify.notify(notification_data(
            self.st.avail_idx_shadow,
            self.notify.index(),
        ));
    }

    #[inline(always)]
    fn has_used(&self) -> bool {
        self.more_used()
    }

    /// `virtqueue_get_buf_ctx_split()`.
    #[inline]
    fn poll_used<B: Barrier + ?Sized>(&mut self, hal: &B) -> Option<Used<T>> {
        if self.st.broken.is_some() || !self.more_used() {
            return None;
        }
        let weak = !self.st.opts.order_platform;
        // Only get used array entries after they have been exposed by host.
        fence(hal, weak, Fence::DmaRead);
        let last_used = self.st.last_used_idx & (self.st.num - 1);
        let off = self.st.lay.used_ring(last_used);
        self.buf.sync_for_cpu(off, 8);
        let e = UsedElem {
            id: self.buf.read_u32_le(off),
            len: self.buf.read_u32_le(off + 4),
        };
        if e.id >= u32::from(self.st.num) {
            self.fail(BadRing::IdOutOfRange(e.id as u16));
            return None;
        }
        let id = e.id as u16;
        let Some(token) = self.st.tokens[id as usize] else {
            self.fail(BadRing::NotAHead(id));
            return None;
        };
        self.detach(id);
        self.st.last_used_idx = self.st.last_used_idx.wrapping_add(1);
        // If we expect an interrupt for the next entry, tell host by writing
        // event index and flush out the write before the read in the next
        // get_buf call.
        if self.st.avail_flags_shadow & AVAIL_F_NO_INTERRUPT == 0 {
            let off = self.st.lay.used_event(self.st.num);
            self.buf.write_u16_le(off, self.st.last_used_idx);
            self.buf.sync_for_device(off, 2);
            hal.fence(Fence::Full);
        }
        Some(Used {
            token,
            len: e.len,
            slot: Slot(id),
        })
    }

    /// `virtqueue_disable_cb_split()`.
    #[inline]
    fn disable_callbacks(&mut self) {
        if self.st.avail_flags_shadow & AVAIL_F_NO_INTERRUPT == 0 {
            self.st.avail_flags_shadow |= AVAIL_F_NO_INTERRUPT;
            // If device triggered an event already it won't trigger one
            // again: no need to disable.
            if self.st.event_triggered {
                return;
            }
            if self.st.opts.event_idx {
                // "TODO: this is a hack. Figure out a cleaner value to write."
                let off = self.st.lay.used_event(self.st.num);
                self.buf.write_u16_le(off, 0);
                self.buf.sync_for_device(off, 2);
            } else {
                let off = self.st.lay.avail_flags();
                self.buf.write_u16_le(off, self.st.avail_flags_shadow);
                self.buf.sync_for_device(off, 2);
            }
        }
    }

    /// `virtqueue_enable_cb_prepare_split()`.
    #[inline]
    fn enable_callbacks_prepare(&mut self) -> u16 {
        self.st.event_triggered = false;
        if self.st.avail_flags_shadow & AVAIL_F_NO_INTERRUPT != 0 {
            self.st.avail_flags_shadow &= !AVAIL_F_NO_INTERRUPT;
            if !self.st.opts.event_idx {
                let off = self.st.lay.avail_flags();
                self.buf.write_u16_le(off, self.st.avail_flags_shadow);
                self.buf.sync_for_device(off, 2);
            }
        }
        // Always update the event index to keep code simple.
        let off = self.st.lay.used_event(self.st.num);
        self.buf.write_u16_le(off, self.st.last_used_idx);
        self.buf.sync_for_device(off, 2);
        self.st.last_used_idx
    }

    /// `virtqueue_poll_split()` after `virtio_mb()`.
    #[inline]
    fn poll<B: Barrier + ?Sized>(&self, hal: &B, opaque: u16) -> bool {
        hal.fence(Fence::Full);
        let off = self.st.lay.used_idx();
        self.buf.sync_for_cpu(off, 2);
        self.buf.read_u16_le(off) != opaque
    }

    /// `virtqueue_enable_cb_delayed_split()`.
    #[inline]
    fn enable_callbacks_delayed<B: Barrier + ?Sized>(&mut self, hal: &B) -> bool {
        self.st.event_triggered = false;
        if self.st.avail_flags_shadow & AVAIL_F_NO_INTERRUPT != 0 {
            self.st.avail_flags_shadow &= !AVAIL_F_NO_INTERRUPT;
            if !self.st.opts.event_idx {
                let off = self.st.lay.avail_flags();
                self.buf.write_u16_le(off, self.st.avail_flags_shadow);
                self.buf.sync_for_device(off, 2);
            }
        }
        // TODO: tune this threshold
        let bufs = self
            .st
            .avail_idx_shadow
            .wrapping_sub(self.st.last_used_idx)
            .wrapping_mul(3)
            / 4;
        let off = self.st.lay.used_event(self.st.num);
        self.buf
            .write_u16_le(off, self.st.last_used_idx.wrapping_add(bufs));
        self.buf.sync_for_device(off, 2);
        hal.fence(Fence::Full);
        let used = self.st.lay.used_idx();
        self.buf.sync_for_cpu(used, 2);
        self.buf
            .read_u16_le(used)
            .wrapping_sub(self.st.last_used_idx)
            <= bufs
    }

    /// `vring_interrupt()`.
    #[inline]
    fn on_interrupt(&mut self) -> bool {
        if !self.more_used() {
            return false;
        }
        if self.st.opts.event_idx {
            self.st.event_triggered = true;
        }
        true
    }

    fn reset(&mut self) {
        self.init();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ring::layout::MODERN_ALIGN;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use std::vec;
    use std::vec::Vec;

    type Q = SplitQueue<HostDma<Vec<u8>>, ArrayMmio<4>, u32, 16>;
    type H = NopHal;

    fn queue(num: u16, opts: QueueOptions) -> Q {
        let buf = HostDma::new(
            vec![0xaa; SplitLayout::size(num, MODERN_ALIGN)],
            BusAddr(0x10_0000),
        );
        SplitQueue::new(
            num,
            buf,
            MODERN_ALIGN,
            NotifyReg::new(ArrayMmio::new(), 8, 3, false),
            opts,
        )
        .unwrap()
    }

    fn opts() -> QueueOptions {
        QueueOptions {
            event_idx: false,
            indirect: false,
            order_platform: false,
            notification_data: false,
            packed: false,
            interrupts: true,
        }
    }

    /// The device side: consume the next avail entry and write a used one.
    fn device_use(q: &mut Q, len: u32) -> u16 {
        let lay = *q.layout();
        let num = q.size();
        let b = q.buffer_mut();
        let used_idx = b.read_u16_le(lay.used_idx());
        let head = b.read_u16_le(lay.avail_ring(used_idx & (num - 1)));
        b.write_bytes(
            lay.used_ring(used_idx & (num - 1)),
            &UsedElem {
                id: u32::from(head),
                len,
            }
            .encode(),
        );
        b.write_u16_le(lay.used_idx(), used_idx.wrapping_add(1));
        head
    }

    #[test]
    fn state_and_buffers_move_the_queue() {
        let hal = H::new();
        let mut q = queue(8, opts());
        let s = Segment::new(BusAddr(0x9000), 64);
        q.add(&hal, &[s], &[], 7).unwrap();
        q.add(&hal, &[], &[s], 8).unwrap();
        q.kick(&hal);
        let st = q.state();
        let notify = || NotifyReg::new(ArrayMmio::new(), 8, 3, false);
        let (buf, pool) = q.into_buffers();
        assert!(pool.is_none());
        // Somewhere else: the same memory and indices make the same queue.
        let mut q = Q::from_parts(buf, notify(), st).unwrap();
        assert_eq!((q.free(), q.avail_idx()), (6, 2));
        device_use(&mut q, 0);
        assert_eq!(q.poll_used(&hal).map(|u| u.token), Some(7));
        let short = HostDma::new(vec![0u8; 16], BusAddr(0x10_0000));
        assert!(matches!(
            Q::from_parts(short, notify(), q.state()),
            Err(Error::Invalid(Invalid::BufferTooSmall { .. }))
        ));
    }

    #[test]
    fn rejects_bad_geometry() {
        let mk = |num, len, addr| {
            SplitQueue::<_, ArrayMmio<4>, u32, 16>::new(
                num,
                HostDma::new(vec![0u8; len], BusAddr(addr)),
                MODERN_ALIGN,
                NotifyReg::new(ArrayMmio::new(), 0, 0, false),
                opts(),
            )
            .err()
            .unwrap()
        };
        assert_eq!(mk(3, 4096, 0x1000), Error::Invalid(Invalid::QueueSize(3)));
        assert_eq!(mk(32, 4096, 0x1000), Error::Invalid(Invalid::QueueSize(32)));
        assert_eq!(
            mk(8, 100, 0x1000),
            Error::Invalid(Invalid::BufferTooSmall {
                need: SplitLayout::size(8, 64),
                have: 100
            })
        );
        assert_eq!(
            mk(8, 4096, 0x1010),
            Error::Invalid(Invalid::BufferMisaligned { align: 64 })
        );
        let packed = QueueOptions {
            packed: true,
            ..opts()
        };
        assert_eq!(
            SplitQueue::<_, ArrayMmio<4>, u32, 16>::new(
                8,
                HostDma::new(vec![0u8; 4096], BusAddr(0x1000)),
                MODERN_ALIGN,
                NotifyReg::new(ArrayMmio::new(), 0, 0, false),
                packed
            )
            .err(),
            Some(Error::Unsupported(Unsupported::RingType))
        );
    }

    #[test]
    fn add_kick_use_poll_like_virtio_ring() {
        let hal = H::new();
        let mut q = queue(8, opts());
        // new() zeroed the 0xaa fill.
        assert_eq!(
            q.buffer().bytes()[..q.layout().total]
                .iter()
                .filter(|b| **b != 0)
                .count(),
            0
        );
        assert_eq!(q.free(), 8);
        let out = [
            Segment::new(BusAddr(0x2000), 100),
            Segment::new(BusAddr(0x3000), 200),
        ];
        let inp = [Segment::new(BusAddr(0x4000), 300)];
        let s = q.add(&hal, &out, &inp, 7).unwrap();
        assert_eq!(s, Slot(0));
        assert_eq!(q.free(), 5);
        let lay = *q.layout();
        let d0 = Desc::decode(&q.buffer().bytes()[lay.desc(0)..lay.desc(1)]);
        assert_eq!(
            d0,
            Desc {
                addr: 0x2000,
                len: 100,
                flags: DESC_F_NEXT,
                next: 1
            }
        );
        let d2 = Desc::decode(&q.buffer().bytes()[lay.desc(2)..lay.desc(3)]);
        assert_eq!(
            d2,
            Desc {
                addr: 0x4000,
                len: 300,
                flags: DESC_F_WRITE,
                next: 3
            }
        );
        assert_eq!(q.buffer().read_u16_le(lay.avail_ring(0)), 0);
        assert_eq!(q.buffer().read_u16_le(lay.avail_idx()), 1);
        assert_eq!(q.num_added(), 1);
        // The device has not asked for silence: kick writes the index.
        assert!(q.kick(&hal));
        assert_eq!(q.notifier().mmio().word(8) & 0xffff, 3);
        assert_eq!(q.num_added(), 0);
        assert!(!q.has_used());
        assert!(q.poll_used(&hal).is_none());
        let head = device_use(&mut q, 300);
        assert_eq!(head, 0);
        assert!(q.has_used());
        let u = q.poll_used(&hal).unwrap();
        assert_eq!(
            u,
            Used {
                token: 7,
                len: 300,
                slot: Slot(0)
            }
        );
        assert_eq!(q.free(), 8);
        // used_event was published (interrupts on, event idx off still writes it).
        assert_eq!(q.buffer().read_u16_le(lay.used_event(8)), 1);
        assert!(q.poll_used(&hal).is_none());
        // Free list reuses the descriptors in LIFO order of chains.
        let s = q.add(&hal, &out[..1], &[], 8).unwrap();
        assert_eq!(s, Slot(0));
        assert_eq!(q.add(&hal, &out[..1], &[], 9).unwrap(), Slot(1));
    }

    #[test]
    fn full_and_no_notify_and_bad_ids() {
        let hal = H::new();
        let mut q = queue(4, opts());
        let seg = [Segment::new(BusAddr(0x2000), 1)];
        for t in 0..4 {
            q.add(&hal, &seg, &[], t).unwrap();
        }
        assert_eq!(
            q.add(&hal, &seg, &[], 9),
            Err(AddError::Full { need: 1, free: 0 })
        );
        assert_eq!(
            q.add(&hal, &[], &[], 9),
            Err(AddError::Invalid(Invalid::EmptyChain))
        );
        let big: Vec<Segment> = (0..5).map(|i| Segment::new(BusAddr(i), 1)).collect();
        assert_eq!(
            q.add(&hal, &big, &[], 9),
            Err(AddError::Invalid(Invalid::ChainTooLong { need: 5, max: 4 }))
        );
        // Device sets NO_NOTIFY: kick is suppressed.
        let lay = *q.layout();
        q.buffer_mut()
            .write_u16_le(lay.used_flags(), USED_F_NO_NOTIFY);
        assert!(!q.kick(&hal));
        // A used entry with an id out of range breaks the queue.
        q.buffer_mut()
            .write_bytes(lay.used_ring(0), &UsedElem { id: 4, len: 0 }.encode());
        q.buffer_mut().write_u16_le(lay.used_idx(), 1);
        assert!(q.poll_used(&hal).is_none());
        assert_eq!(q.fault(), Some(BadRing::IdOutOfRange(4)));
        assert_eq!(
            q.add(&hal, &seg, &[], 1),
            Err(AddError::Broken(BadRing::IdOutOfRange(4)))
        );
        q.reset();
        assert_eq!(q.fault(), None);
        assert_eq!(q.free(), 4);
        // Not a head: id 1 was never made available after the reset.
        q.add(&hal, &seg, &[], 1).unwrap();
        q.buffer_mut()
            .write_bytes(lay.used_ring(0), &UsedElem { id: 1, len: 0 }.encode());
        q.buffer_mut().write_u16_le(lay.used_idx(), 1);
        assert!(q.poll_used(&hal).is_none());
        assert_eq!(q.fault(), Some(BadRing::NotAHead(1)));
    }

    #[test]
    fn event_idx_suppression() {
        let hal = H::new();
        let mut q = queue(
            8,
            QueueOptions {
                event_idx: true,
                ..opts()
            },
        );
        let lay = *q.layout();
        let seg = [Segment::new(BusAddr(0x2000), 1)];
        // Device wants a kick at avail idx 2 (it set avail_event = 2).
        q.buffer_mut().write_u16_le(lay.avail_event(8), 2);
        q.add(&hal, &seg, &[], 1).unwrap();
        assert!(!q.kick(&hal), "idx moved 0->1, event at 2: no kick");
        q.add(&hal, &seg, &[], 2).unwrap();
        q.add(&hal, &seg, &[], 3).unwrap();
        assert!(q.kick(&hal), "idx moved 1->3 past event 2: kick");
        // disable_callbacks with event idx writes used_event = 0 (the hack).
        q.buffer_mut().write_u16_le(lay.used_event(8), 0x55);
        q.disable_callbacks();
        assert_eq!(q.buffer().read_u16_le(lay.used_event(8)), 0);
        // enable_callbacks points used_event at last_used_idx and reports idle.
        assert!(q.enable_callbacks(&hal));
        assert_eq!(q.buffer().read_u16_le(lay.used_event(8)), 0);
        device_use(&mut q, 0);
        assert!(
            !q.enable_callbacks(&hal),
            "a used entry appeared: more to do"
        );
        assert!(q.on_interrupt());
        // An interrupt already fired: disabling does not write.
        q.buffer_mut().write_u16_le(lay.used_event(8), 0x77);
        q.disable_callbacks();
        assert_eq!(q.buffer().read_u16_le(lay.used_event(8)), 0x77);
        let _ = q.poll_used(&hal).unwrap();
        // Delayed: 2 in flight, bufs = 2*3/4 = 1 -> used_event = last_used + 1.
        assert!(q.enable_callbacks_delayed(&hal));
        assert_eq!(q.buffer().read_u16_le(lay.used_event(8)), 2);
    }

    #[test]
    fn polled_queue_starts_with_no_interrupt_flag() {
        let q = queue(
            8,
            QueueOptions {
                interrupts: false,
                ..opts()
            },
        );
        assert_eq!(
            q.buffer().read_u16_le(q.layout().avail_flags()),
            AVAIL_F_NO_INTERRUPT
        );
        let q = queue(
            8,
            QueueOptions {
                interrupts: false,
                event_idx: true,
                ..opts()
            },
        );
        assert_eq!(
            q.buffer().read_u16_le(q.layout().avail_flags()),
            0,
            "with event idx the flag is not written"
        );
    }

    #[test]
    fn indirect_tables() {
        let hal = H::new();
        let mut q = queue(
            4,
            QueueOptions {
                indirect: true,
                ..opts()
            },
        );
        let pool = HostDma::new(
            vec![0u8; IndirectPool::<HostDma<Vec<u8>>>::size(4, 8)],
            BusAddr(0x50_0000),
        );
        assert_eq!(
            q.set_indirect(HostDma::new(vec![0u8; 16], BusAddr(0x50_0000)), 8),
            Err(Invalid::BufferTooSmall {
                need: 512,
                have: 16
            })
        );
        q.set_indirect(pool, 8).unwrap();
        let segs: Vec<Segment> = (0..6)
            .map(|i| Segment::new(BusAddr(0x1000 * (i + 1)), 10 * (i + 1) as u32))
            .collect();
        // Six segments, one descriptor.
        let s = q.add(&hal, &segs[..4], &segs[4..], 42).unwrap();
        assert_eq!(s, Slot(0));
        assert_eq!(q.free(), 3);
        let lay = *q.layout();
        let d = Desc::decode(&q.buffer().bytes()[lay.desc(0)..lay.desc(1)]);
        assert_eq!(
            d,
            Desc {
                addr: 0x50_0000,
                len: 96,
                flags: DESC_F_INDIRECT,
                next: 1
            }
        );
        let table = q.indirect.as_ref().unwrap().buf.bytes();
        let t5 = Desc::decode(&table[80..96]);
        assert_eq!(
            t5,
            Desc {
                addr: 0x6000,
                len: 60,
                flags: DESC_F_WRITE,
                next: 0
            }
        );
        let t3 = Desc::decode(&table[48..64]);
        assert_eq!(
            t3,
            Desc {
                addr: 0x4000,
                len: 40,
                flags: DESC_F_NEXT,
                next: 4
            }
        );
        // A single segment is direct even with a pool.
        assert_eq!(q.add(&hal, &segs[..1], &[], 1).unwrap(), Slot(1));
        assert!(!Desc::decode(&q.buffer().bytes()[lay.desc(1)..lay.desc(2)]).is_indirect());
        // Too many for the table.
        let many: Vec<Segment> = (0..9).map(|i| Segment::new(BusAddr(i), 1)).collect();
        assert_eq!(
            q.add(&hal, &many, &[], 1),
            Err(AddError::Invalid(Invalid::ChainTooLong { need: 9, max: 8 }))
        );
        // Used returns one descriptor.
        device_use(&mut q, 110);
        let u = q.poll_used(&hal).unwrap();
        assert_eq!((u.token, u.len, u.slot), (42, 110, Slot(0)));
        assert_eq!(q.free(), 3);
    }

    #[test]
    fn notification_data_and_strong_barriers() {
        let hal = H::new();
        let mut q = queue(
            8,
            QueueOptions {
                notification_data: true,
                order_platform: true,
                ..opts()
            },
        );
        let seg = [Segment::new(BusAddr(0x2000), 1)];
        q.add(&hal, &seg, &[], 1).unwrap();
        q.notify = NotifyReg::new(ArrayMmio::new(), 8, 3, true);
        assert!(q.kick(&hal));
        assert_eq!(q.notifier().mmio().word(8), (1 << 16) | 3);
    }
}
