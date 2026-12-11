//! The packed virtqueue (VIRTIO 1.2 §2.7; Linux `virtio_ring.c`
//! `*_packed()`): one ring of descriptors both sides write, with ownership
//! carried by the `AVAIL`/`USED` flag bits relative to a wrap counter that
//! flips every time a side's index wraps. Buffer ids are the driver's: it
//! hands out free ids from a list (`free_head`/`desc_extra[].next`) and the
//! device echoes the id of a chain's last descriptor in the one used
//! descriptor it writes for the chain.
//!
//! Indirect descriptors (`VIRTIO_RING_F_INDIRECT_DESC`): as for the split
//! ring, a caller-provided pool holds one table per buffer id
//! ([`PackedQueue::set_indirect`]).

use hw::{Barrier, DmaBuffer, Fence, Mmio, Segment};

use crate::error::{Error, Invalid, Unsupported};
use crate::ring::layout::{PackedLayout, valid_queue_size};
use crate::ring::wire::{
    DESC_F_INDIRECT, DESC_F_NEXT, DESC_F_WRITE, DESC_FLAGS_OFFSET, DESC_LEN_OFFSET, DESC_SIZE,
    PACKED_DESC_F_AVAIL, PACKED_DESC_F_USED, PACKED_DESC_ID_OFFSET, PACKED_EVENT_FLAG_DESC,
    PACKED_EVENT_FLAG_DISABLE, PACKED_EVENT_FLAG_ENABLE, PackedDesc, off_wrap_counter,
    off_wrap_idx, pack_off_wrap, packed_avail_flags, packed_is_used,
};
use crate::ring::{
    AddError, BadRing, NotifyReg, QueueAddrs, QueueOptions, Slot, Used, Virtqueue, fence,
    need_event, notification_data,
};

/// A pool of indirect tables for a packed queue: table `id` is at
/// `id * max_sg * 16`.
#[derive(Debug)]
pub struct IndirectPool<D> {
    buf: D,
    max_sg: u16,
}

impl<D: DmaBuffer> IndirectPool<D> {
    /// Bytes a pool for `num` ids of `max_sg` descriptors each needs.
    #[must_use]
    pub const fn size(num: u16, max_sg: u16) -> usize {
        num as usize * max_sg as usize * DESC_SIZE
    }
    #[inline(always)]
    const fn table(&self, id: u16) -> usize {
        id as usize * self.max_sg as usize * DESC_SIZE
    }
}

/// A packed virtqueue over one caller buffer with state for `N >= size`
/// buffer ids. `T` is the caller's token.
pub struct PackedQueue<D, M, T, const N: usize> {
    buf: D,
    notify: NotifyReg<M>,
    indirect: Option<IndirectPool<D>>,
    st: PackedState<T, N>,
}

/// Everything a [`PackedQueue`] knows besides its memory and its notify
/// register: the ring indices and wrap counters, the free list and the
/// token table, as plain `Copy` data ([`PackedQueue::state`]).
#[derive(Debug, Clone, Copy)]
pub struct PackedState<T, const N: usize> {
    lay: PackedLayout,
    num: u16,
    opts: QueueOptions,
    // struct vring_virtqueue_packed
    next_avail_idx: u16,
    avail_wrap_counter: bool,
    avail_used_flags: u16,
    event_flags_shadow: u16,
    // struct vring_virtqueue
    last_used_idx: u16,
    free_head: u16,
    num_free: u16,
    num_added: u16,
    event_triggered: bool,
    broken: Option<BadRing>,
    tokens: [Option<T>; N],
    state_num: [u16; N],
    state_last: [u16; N],
    next: [u16; N],
}

impl<D: DmaBuffer, M: Mmio, T: Copy, const N: usize> PackedQueue<D, M, T, N> {
    /// A queue of `num` descriptors (a power of two, at most `N`) over
    /// `buf` (at least [`PackedLayout::size`]`(num)` bytes, 16-byte
    /// aligned). Zeroes the ring and the event structures
    /// (`virtqueue_reset_packed()`).
    pub fn new(num: u16, buf: D, notify: NotifyReg<M>, opts: QueueOptions) -> Result<Self, Error> {
        if !opts.packed {
            return Err(Unsupported::RingType.into());
        }
        if !valid_queue_size(num) || num as usize > N {
            return Err(Invalid::QueueSize(num).into());
        }
        let lay = PackedLayout::new(num);
        if buf.len() < lay.total {
            return Err(Invalid::BufferTooSmall {
                need: lay.total,
                have: buf.len(),
            }
            .into());
        }
        if !buf.bus_addr().is_aligned(DESC_SIZE as u64) {
            return Err(Invalid::BufferMisaligned {
                align: DESC_SIZE as u64,
            }
            .into());
        }
        let mut q = Self {
            buf,
            notify,
            indirect: None,
            st: PackedState {
                lay,
                num,
                opts,
                next_avail_idx: 0,
                avail_wrap_counter: true,
                avail_used_flags: 0,
                event_flags_shadow: 0,
                last_used_idx: 0,
                free_head: 0,
                num_free: 0,
                num_added: 0,
                event_triggered: false,
                broken: None,
                tokens: [None; N],
                state_num: [0; N],
                state_last: [0; N],
                next: [0; N],
            },
        };
        q.init();
        Ok(q)
    }

    /// Give the queue a pool of indirect tables (one per buffer id,
    /// [`IndirectPool::size`]`(size, max_sg)` bytes, 16-byte aligned).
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

    /// `virtqueue_reset_packed()`: zero everything, `virtqueue_init()`,
    /// `virtqueue_vring_init_packed()`.
    fn init(&mut self) {
        self.buf.zero(0, self.st.lay.total);
        let num = self.st.num;
        for i in 0..num as usize {
            self.st.tokens[i] = None;
            self.st.next[i] = (i as u16).wrapping_add(1);
            self.st.state_num[i] = 0;
            self.st.state_last[i] = 0;
        }
        self.st.free_head = 0;
        self.st.num_free = num;
        self.st.num_added = 0;
        self.st.last_used_idx = pack_off_wrap(0, true);
        self.st.event_triggered = false;
        self.st.broken = None;
        self.st.next_avail_idx = 0;
        self.st.avail_wrap_counter = true;
        self.st.event_flags_shadow = PACKED_EVENT_FLAG_ENABLE;
        self.st.avail_used_flags = packed_avail_flags(true);
        if !self.st.opts.interrupts {
            self.st.event_flags_shadow = PACKED_EVENT_FLAG_DISABLE;
            self.buf
                .write_u16_le(self.st.lay.driver_flags(), self.st.event_flags_shadow);
        }
        self.buf.sync_for_device(0, self.st.lay.total);
    }

    /// The layout in use.
    #[inline(always)]
    #[must_use]
    pub const fn layout(&self) -> &PackedLayout {
        &self.st.lay
    }
    /// The options in use.
    #[inline(always)]
    #[must_use]
    pub const fn options(&self) -> QueueOptions {
        self.st.opts
    }
    /// Next ring position the driver will fill (`next_avail_idx`).
    #[inline(always)]
    #[must_use]
    pub const fn next_avail_idx(&self) -> u16 {
        self.st.next_avail_idx
    }
    /// The driver's available wrap counter.
    #[inline(always)]
    #[must_use]
    pub const fn avail_wrap_counter(&self) -> bool {
        self.st.avail_wrap_counter
    }
    /// Next used position with the used wrap counter in bit 15
    /// (`last_used_idx`).
    #[inline(always)]
    #[must_use]
    pub const fn last_used_idx(&self) -> u16 {
        self.st.last_used_idx
    }
    /// Descriptors added since the last kick (`num_added`).
    #[inline(always)]
    #[must_use]
    pub const fn num_added(&self) -> u16 {
        self.st.num_added
    }
    /// The ring memory (tests, models).
    pub fn buffer(&self) -> &D {
        &self.buf
    }
    /// The ring memory, mutably.
    pub fn buffer_mut(&mut self) -> &mut D {
        &mut self.buf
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
    /// The queue's indices, wrap counters, free list and tokens: with the
    /// buffers, all a [`from_parts`](Self::from_parts) needs.
    #[inline]
    #[must_use]
    pub const fn state(&self) -> PackedState<T, N> {
        self.st
    }
    /// Rebuild a queue from [`into_buffers`](Self::into_buffers)' ring
    /// memory, a notify register and a [`state`](Self::state) snapshot,
    /// touching neither the memory nor the device. An indirect pool is
    /// handed back with [`set_indirect`](Self::set_indirect).
    pub fn from_parts(buf: D, notify: NotifyReg<M>, st: PackedState<T, N>) -> Result<Self, Error> {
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
    fn toggle_wrap_flags(&mut self) {
        self.st.avail_used_flags ^= (1 << PACKED_DESC_F_AVAIL) | (1 << PACKED_DESC_F_USED);
    }

    /// `is_used_desc_packed(last_used, used_wrap_counter)`.
    #[inline(always)]
    fn is_used(&self, idx: u16, wrap: bool) -> bool {
        let off = self.st.lay.desc(idx) + DESC_FLAGS_OFFSET;
        self.buf.sync_for_cpu(off, 2);
        packed_is_used(self.buf.read_u16_le(off), wrap)
    }

    /// `more_used_packed()`.
    #[inline(always)]
    fn more_used(&self) -> bool {
        self.is_used(
            off_wrap_idx(self.st.last_used_idx),
            off_wrap_counter(self.st.last_used_idx),
        )
    }

    fn fail(&mut self, f: BadRing) {
        self.st.broken = Some(f);
    }

    /// `virtqueue_add_indirect_packed()`.
    fn add_indirect<B: Barrier + ?Sized>(
        &mut self,
        hal: &B,
        out: &[Segment],
        inp: &[Segment],
        total: u16,
        id: u16,
        token: T,
    ) -> Result<Slot, AddError> {
        let weak = !self.st.opts.order_platform;
        let Some(pool) = self.indirect.as_mut() else {
            unreachable!()
        };
        if total > pool.max_sg {
            return Err(Invalid::ChainTooLong {
                need: total,
                max: pool.max_sg,
            }
            .into());
        }
        if self.st.num_free < 1 {
            return Err(AddError::Full {
                need: 1,
                free: self.st.num_free,
            });
        }
        let head = self.st.next_avail_idx;
        let table = pool.table(id);
        for (k, seg) in out.iter().chain(inp.iter()).enumerate() {
            let d = PackedDesc {
                addr: seg.addr.0,
                len: seg.len,
                // The id field is unused in indirect descriptors but must be
                // initialized.
                id: 0,
                flags: if k >= out.len() { DESC_F_WRITE } else { 0 },
            };
            pool.buf.write_bytes(table + k * DESC_SIZE, &d.encode());
        }
        pool.buf.sync_for_device(table, total as usize * DESC_SIZE);
        let addr = pool.buf.bus_addr_at(table).0;
        let off = self.st.lay.desc(head);
        let d = PackedDesc {
            addr,
            len: u32::from(total) * DESC_SIZE as u32,
            id,
            flags: 0,
        };
        // Everything but the flags first.
        self.buf.write_bytes(off, &d.encode()[..DESC_FLAGS_OFFSET]);
        self.buf.sync_for_device(off, DESC_FLAGS_OFFSET);
        // A driver MUST NOT make the first descriptor in the list available
        // before all subsequent descriptors comprising the list are made
        // available.
        fence(hal, weak, Fence::DmaWrite);
        self.buf.write_u16_le(
            off + DESC_FLAGS_OFFSET,
            DESC_F_INDIRECT | self.st.avail_used_flags,
        );
        self.buf.sync_for_device(off + DESC_FLAGS_OFFSET, 2);
        self.st.num_free -= 1;
        let mut n = head + 1;
        if n >= self.st.num {
            n = 0;
            self.st.avail_wrap_counter = !self.st.avail_wrap_counter;
            self.toggle_wrap_flags();
        }
        self.st.next_avail_idx = n;
        self.st.free_head = self.st.next[id as usize];
        self.st.state_num[id as usize] = 1;
        self.st.state_last[id as usize] = id;
        self.st.tokens[id as usize] = Some(token);
        self.st.num_added = self.st.num_added.wrapping_add(1);
        Ok(Slot(id))
    }

    /// `detach_buf_packed()`.
    #[inline]
    fn detach(&mut self, id: u16) -> u16 {
        let last = self.st.state_last[id as usize];
        self.st.next[last as usize] = self.st.free_head;
        self.st.free_head = id;
        let n = self.st.state_num[id as usize];
        self.st.num_free = self.st.num_free.wrapping_add(n);
        self.st.tokens[id as usize] = None;
        n
    }
}

impl<D: DmaBuffer, M: Mmio, T: Copy, const N: usize> Virtqueue<T> for PackedQueue<D, M, T, N> {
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
            driver: self.buf.bus_addr_at(self.st.lay.driver),
            device: self.buf.bus_addr_at(self.st.lay.device),
        }
    }
    #[inline(always)]
    fn fault(&self) -> Option<BadRing> {
        self.st.broken
    }

    /// `virtqueue_add_packed()`.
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
        let id = self.st.free_head;
        if self.st.opts.indirect && total > 1 && self.indirect.is_some() {
            return self.add_indirect(hal, out, inp, total, id, token);
        }
        if total > self.st.num {
            return Err(Invalid::ChainTooLong {
                need: total,
                max: self.st.num,
            }
            .into());
        }
        if self.st.num_free < total {
            return Err(AddError::Full {
                need: total,
                free: self.st.num_free,
            });
        }
        let weak = !self.st.opts.order_platform;
        let head = self.st.next_avail_idx;
        let mut i = head;
        let mut curr = id;
        let mut prev = id;
        let mut head_flags = 0u16;
        for (k, seg) in out.iter().chain(inp.iter()).enumerate() {
            let last = k + 1 == total as usize;
            let flags = self.st.avail_used_flags
                | (if last { 0 } else { DESC_F_NEXT })
                | (if k >= out.len() { DESC_F_WRITE } else { 0 });
            let d = PackedDesc {
                addr: seg.addr.0,
                len: seg.len,
                id,
                flags,
            };
            let off = self.st.lay.desc(i);
            if i == head {
                head_flags = flags;
                self.buf.write_bytes(off, &d.encode()[..DESC_FLAGS_OFFSET]);
                self.buf.sync_for_device(off, DESC_FLAGS_OFFSET);
            } else {
                self.buf.write_bytes(off, &d.encode());
                self.buf.sync_for_device(off, DESC_SIZE);
            }
            prev = curr;
            curr = self.st.next[curr as usize];
            i += 1;
            if i >= self.st.num {
                i = 0;
                self.toggle_wrap_flags();
            }
        }
        if i <= head {
            self.st.avail_wrap_counter = !self.st.avail_wrap_counter;
        }
        self.st.num_free -= total;
        self.st.next_avail_idx = i;
        self.st.free_head = curr;
        self.st.state_num[id as usize] = total;
        self.st.state_last[id as usize] = prev;
        self.st.tokens[id as usize] = Some(token);
        // A driver MUST NOT make the first descriptor in the list available
        // before all subsequent descriptors comprising the list are made
        // available.
        fence(hal, weak, Fence::DmaWrite);
        let off = self.st.lay.desc(head) + DESC_FLAGS_OFFSET;
        self.buf.write_u16_le(off, head_flags);
        self.buf.sync_for_device(off, 2);
        self.st.num_added = self.st.num_added.wrapping_add(total);
        Ok(Slot(id))
    }

    /// `virtqueue_kick_prepare_packed()`.
    #[inline]
    fn kick_prepare<B: Barrier + ?Sized>(&mut self, hal: &B) -> bool {
        // We need to expose the new flags value before checking notification
        // suppressions.
        hal.fence(Fence::Full);
        let new = self.st.next_avail_idx;
        let old = new.wrapping_sub(self.st.num_added);
        self.st.num_added = 0;
        let off = self.st.lay.device_off_wrap();
        self.buf.sync_for_cpu(off, 4);
        let snapshot = self.buf.read_u32_le(off);
        let off_wrap = snapshot as u16;
        let flags = (snapshot >> 16) as u16;
        if flags != PACKED_EVENT_FLAG_DESC {
            return flags != PACKED_EVENT_FLAG_DISABLE;
        }
        let wrap_counter = off_wrap_counter(off_wrap);
        let mut event_idx = off_wrap_idx(off_wrap);
        if wrap_counter != self.st.avail_wrap_counter {
            event_idx = event_idx.wrapping_sub(self.st.num);
        }
        need_event(event_idx, new, old)
    }

    #[inline(always)]
    fn notify(&self) {
        self.notify.notify(notification_data(
            pack_off_wrap(self.st.next_avail_idx, self.st.avail_wrap_counter),
            self.notify.index(),
        ));
    }

    #[inline(always)]
    fn has_used(&self) -> bool {
        self.more_used()
    }

    /// `virtqueue_get_buf_ctx_packed()` + `update_last_used_idx_packed()`.
    #[inline]
    fn poll_used<B: Barrier + ?Sized>(&mut self, hal: &B) -> Option<Used<T>> {
        if self.st.broken.is_some() || !self.more_used() {
            return None;
        }
        let weak = !self.st.opts.order_platform;
        // Only get used elements after they have been exposed by host.
        fence(hal, weak, Fence::DmaRead);
        let mut used_wrap = off_wrap_counter(self.st.last_used_idx);
        let mut last_used = off_wrap_idx(self.st.last_used_idx);
        let off = self.st.lay.desc(last_used);
        self.buf.sync_for_cpu(off + DESC_LEN_OFFSET, 6);
        let id = self.buf.read_u16_le(off + PACKED_DESC_ID_OFFSET);
        let len = self.buf.read_u32_le(off + DESC_LEN_OFFSET);
        if id >= self.st.num {
            self.fail(BadRing::IdOutOfRange(id));
            return None;
        }
        let Some(token) = self.st.tokens[id as usize] else {
            self.fail(BadRing::NotAHead(id));
            return None;
        };
        let n = self.detach(id);
        last_used = last_used.wrapping_add(n);
        if last_used >= self.st.num {
            last_used -= self.st.num;
            used_wrap = !used_wrap;
        }
        self.st.last_used_idx = pack_off_wrap(last_used, used_wrap);
        // If we expect an interrupt for the next entry, tell host by writing
        // event index and flush out the write before the read in the next
        // get_buf call.
        if self.st.event_flags_shadow == PACKED_EVENT_FLAG_DESC {
            let off = self.st.lay.driver_off_wrap();
            self.buf.write_u16_le(off, self.st.last_used_idx);
            self.buf.sync_for_device(off, 2);
            hal.fence(Fence::Full);
        }
        Some(Used {
            token,
            len,
            slot: Slot(id),
        })
    }

    /// `virtqueue_disable_cb_packed()`.
    #[inline]
    fn disable_callbacks(&mut self) {
        if self.st.event_flags_shadow != PACKED_EVENT_FLAG_DISABLE {
            self.st.event_flags_shadow = PACKED_EVENT_FLAG_DISABLE;
            if self.st.event_triggered {
                return;
            }
            let off = self.st.lay.driver_flags();
            self.buf.write_u16_le(off, self.st.event_flags_shadow);
            self.buf.sync_for_device(off, 2);
        }
    }

    /// `virtqueue_enable_cb_prepare_packed()`.
    #[inline]
    fn enable_callbacks_prepare(&mut self) -> u16 {
        self.st.event_triggered = false;
        if self.st.opts.event_idx {
            let off = self.st.lay.driver_off_wrap();
            self.buf.write_u16_le(off, self.st.last_used_idx);
            self.buf.sync_for_device(off, 2);
            // We need to update event offset and event wrap counter first
            // before updating event flags. (The DmaBuffer sync orders the
            // two stores for the device; the caller's fence policy is
            // applied by `poll`, which follows.)
        }
        if self.st.event_flags_shadow == PACKED_EVENT_FLAG_DISABLE {
            self.st.event_flags_shadow = if self.st.opts.event_idx {
                PACKED_EVENT_FLAG_DESC
            } else {
                PACKED_EVENT_FLAG_ENABLE
            };
            let off = self.st.lay.driver_flags();
            self.buf.write_u16_le(off, self.st.event_flags_shadow);
            self.buf.sync_for_device(off, 2);
        }
        self.st.last_used_idx
    }

    /// `virtqueue_poll_packed()` after `virtio_mb()`.
    #[inline]
    fn poll<B: Barrier + ?Sized>(&self, hal: &B, opaque: u16) -> bool {
        hal.fence(Fence::Full);
        self.is_used(off_wrap_idx(opaque), off_wrap_counter(opaque))
    }

    /// `virtqueue_enable_cb_delayed_packed()`.
    #[inline]
    fn enable_callbacks_delayed<B: Barrier + ?Sized>(&mut self, hal: &B) -> bool {
        self.st.event_triggered = false;
        if self.st.opts.event_idx {
            // TODO: tune this threshold
            let bufs = (self.st.num - self.st.num_free).wrapping_mul(3) / 4;
            let mut wrap_counter = off_wrap_counter(self.st.last_used_idx);
            let mut used_idx = off_wrap_idx(self.st.last_used_idx).wrapping_add(bufs);
            if used_idx >= self.st.num {
                used_idx -= self.st.num;
                wrap_counter = !wrap_counter;
            }
            let off = self.st.lay.driver_off_wrap();
            self.buf
                .write_u16_le(off, pack_off_wrap(used_idx, wrap_counter));
            self.buf.sync_for_device(off, 2);
            fence(hal, !self.st.opts.order_platform, Fence::DmaWrite);
        }
        if self.st.event_flags_shadow == PACKED_EVENT_FLAG_DISABLE {
            self.st.event_flags_shadow = if self.st.opts.event_idx {
                PACKED_EVENT_FLAG_DESC
            } else {
                PACKED_EVENT_FLAG_ENABLE
            };
            let off = self.st.lay.driver_flags();
            self.buf.write_u16_le(off, self.st.event_flags_shadow);
            self.buf.sync_for_device(off, 2);
        }
        // We need to update event suppression structure first before
        // re-checking for more used buffers.
        hal.fence(Fence::Full);
        !self.more_used()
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
    use crate::ring::wire::packed_used_flags;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use std::vec;
    use std::vec::Vec;

    type Q = PackedQueue<HostDma<Vec<u8>>, ArrayMmio<4>, u32, 16>;
    type H = NopHal<ArrayMmio<4>, HostDma<Vec<u8>>>;

    fn opts() -> QueueOptions {
        QueueOptions {
            event_idx: false,
            indirect: false,
            order_platform: false,
            notification_data: false,
            packed: true,
            interrupts: true,
        }
    }

    fn queue(num: u16, opts: QueueOptions) -> Q {
        let buf = HostDma::new(vec![0xaa; PackedLayout::size(num)], BusAddr(0x10_0000));
        PackedQueue::new(
            num,
            buf,
            NotifyReg::new(ArrayMmio::new(), 8, 5, false),
            opts,
        )
        .unwrap()
    }

    fn desc(q: &Q, i: u16) -> PackedDesc {
        let off = q.layout().desc(i);
        PackedDesc::decode(&q.buffer().bytes()[off..off + 16])
    }

    /// A device consuming chains in order: its own avail index and wrap.
    struct Dev {
        idx: u16,
        wrap: bool,
        used_idx: u16,
        used_wrap: bool,
    }

    impl Dev {
        fn new() -> Self {
            Self {
                idx: 0,
                wrap: true,
                used_idx: 0,
                used_wrap: true,
            }
        }
        /// Consume the next available chain and write one used descriptor
        /// for it at the device's used position (= the chain's head).
        fn use_next(&mut self, q: &mut Q, len: u32) -> Option<u16> {
            let num = q.size();
            let d = desc(q, self.idx);
            if !crate::ring::wire::packed_is_avail(d.flags, self.wrap) {
                return None;
            }
            let mut n = 1u16;
            let mut i = self.idx;
            let mut cur = d;
            while cur.flags & DESC_F_NEXT != 0 {
                i = (i + 1) % num;
                cur = desc(q, i);
                n += 1;
            }
            let last_id = cur.id;
            // Used descriptor at the device's used position.
            let used = PackedDesc {
                addr: 0,
                len,
                id: last_id,
                flags: packed_used_flags(d.flags & !DESC_F_NEXT, self.used_wrap),
            };
            let off = q.layout().desc(self.used_idx);
            q.buffer_mut().write_bytes(off, &used.encode());
            for _ in 0..n {
                self.idx += 1;
                if self.idx == num {
                    self.idx = 0;
                    self.wrap = !self.wrap;
                }
                self.used_idx += 1;
                if self.used_idx == num {
                    self.used_idx = 0;
                    self.used_wrap = !self.used_wrap;
                }
            }
            Some(last_id)
        }
    }

    #[test]
    fn state_and_buffers_move_the_queue() {
        let hal = H::new();
        let mut q = queue(4, opts());
        let mut dev = Dev::new();
        let s = Segment::new(BusAddr(0x9000), 64);
        for t in 0..3 {
            q.add(&hal, &[s], &[], t).unwrap();
        }
        q.kick(&hal);
        let notify = NotifyReg::new(ArrayMmio::new(), 8, 5, false);
        let st = q.state();
        let (buf, pool) = q.into_buffers();
        assert!(pool.is_none());
        let mut q = Q::from_parts(buf, notify, st).unwrap();
        assert_eq!((q.free(), q.next_avail_idx()), (1, 3));
        dev.use_next(&mut q, 0).unwrap();
        assert_eq!(q.poll_used(&hal).map(|u| u.token), Some(0));
        q.add(&hal, &[s], &[], 9).unwrap();
        assert_eq!((q.next_avail_idx(), q.avail_wrap_counter()), (0, false));
    }

    #[test]
    fn add_sets_flags_like_virtqueue_add_packed() {
        let hal = H::new();
        let mut q = queue(4, opts());
        assert_eq!(q.free(), 4);
        assert!(q.avail_wrap_counter());
        let out = [
            Segment::new(BusAddr(0x2000), 10),
            Segment::new(BusAddr(0x3000), 20),
        ];
        let inp = [Segment::new(BusAddr(0x4000), 30)];
        let s = q.add(&hal, &out, &inp, 7).unwrap();
        assert_eq!(s, Slot(0));
        assert_eq!(q.free(), 1);
        assert_eq!(q.next_avail_idx(), 3);
        let d0 = desc(&q, 0);
        assert_eq!(
            d0,
            PackedDesc {
                addr: 0x2000,
                len: 10,
                id: 0,
                flags: 0x80 | DESC_F_NEXT
            }
        );
        let d2 = desc(&q, 2);
        assert_eq!(
            d2,
            PackedDesc {
                addr: 0x4000,
                len: 30,
                id: 0,
                flags: 0x80 | DESC_F_WRITE
            }
        );
        assert_eq!(q.num_added(), 3);
        // Fresh device event structure: flags ENABLE -> kick.
        assert!(q.kick(&hal));
        assert_eq!(q.notifier().mmio().word(8) & 0xffff, 5);
        // Second chain wraps: position 3 then 0, wrap counter flips.
        let s = q.add(&hal, &out[..1], &[], 8).unwrap();
        assert_eq!(s, Slot(3), "ids come from the free list: 0,1,2 taken");
        assert_eq!(q.next_avail_idx(), 0);
        assert!(!q.avail_wrap_counter());
        assert_eq!(q.free(), 0);
        assert_eq!(
            q.add(&hal, &out[..1], &[], 9),
            Err(AddError::Full { need: 1, free: 0 })
        );
        // Device uses both.
        let mut dev = Dev::new();
        assert!(!q.has_used());
        assert_eq!(
            dev.use_next(&mut q, 30),
            Some(0),
            "every descriptor of a chain carries the buffer id"
        );
        assert!(q.has_used());
        let u = q.poll_used(&hal).unwrap();
        assert_eq!(
            u,
            Used {
                token: 7,
                len: 30,
                slot: Slot(0)
            }
        );
        assert_eq!(q.free(), 3);
        assert_eq!(q.last_used_idx(), pack_off_wrap(3, true));
        assert!(!q.has_used());
        assert_eq!(dev.use_next(&mut q, 0), Some(3));
        let u = q.poll_used(&hal).unwrap();
        assert_eq!(u.token, 8);
        assert_eq!(
            q.last_used_idx(),
            pack_off_wrap(0, false),
            "used index wrapped, wrap flipped"
        );
        assert_eq!(q.free(), 4);
        // Next chain starts at position 0 with the flipped avail flags.
        let s = q.add(&hal, &out[..1], &[], 10).unwrap();
        assert_eq!(
            s,
            Slot(3),
            "LIFO free list: 3 was freed last... no, 0 was: order is 0 then 3"
        );
        let d = desc(&q, 0);
        assert_eq!(
            d.flags,
            1 << PACKED_DESC_F_USED,
            "AVAIL=0 USED=1 for wrap 0"
        );
    }

    #[test]
    fn event_suppression_packed() {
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
        // Device: DESC mode, event at position 2 of the current wrap.
        q.buffer_mut()
            .write_u16_le(lay.device_flags(), PACKED_EVENT_FLAG_DESC);
        q.buffer_mut()
            .write_u16_le(lay.device_off_wrap(), pack_off_wrap(2, true));
        q.add(&hal, &seg, &[], 1).unwrap();
        assert!(!q.kick(&hal));
        q.add(&hal, &seg, &[], 2).unwrap();
        q.add(&hal, &seg, &[], 3).unwrap();
        assert!(q.kick(&hal));
        // Device: DISABLE -> never kick; ENABLE -> always.
        q.buffer_mut()
            .write_u16_le(lay.device_flags(), PACKED_EVENT_FLAG_DISABLE);
        q.add(&hal, &seg, &[], 4).unwrap();
        assert!(!q.kick(&hal));
        q.buffer_mut()
            .write_u16_le(lay.device_flags(), PACKED_EVENT_FLAG_ENABLE);
        assert!(
            q.kick(&hal),
            "nothing added, but ENABLE means kick regardless"
        );
        // Driver side: disable writes DISABLE; enable writes DESC + off_wrap.
        q.disable_callbacks();
        assert_eq!(
            q.buffer().read_u16_le(lay.driver_flags()),
            PACKED_EVENT_FLAG_DISABLE
        );
        assert!(q.enable_callbacks(&hal));
        assert_eq!(
            q.buffer().read_u16_le(lay.driver_flags()),
            PACKED_EVENT_FLAG_DESC
        );
        assert_eq!(
            q.buffer().read_u16_le(lay.driver_off_wrap()),
            pack_off_wrap(0, true)
        );
        let mut dev = Dev::new();
        dev.use_next(&mut q, 0);
        assert!(!q.enable_callbacks(&hal));
        assert!(q.on_interrupt());
        q.disable_callbacks();
        assert_eq!(
            q.buffer().read_u16_le(lay.driver_flags()),
            PACKED_EVENT_FLAG_DESC,
            "event already fired: no write"
        );
        let _ = q.poll_used(&hal).unwrap();
        // Callbacks are disabled, so poll_used does not publish; enabling does.
        assert_eq!(
            q.buffer().read_u16_le(lay.driver_off_wrap()),
            pack_off_wrap(0, true)
        );
        assert!(q.enable_callbacks(&hal));
        assert_eq!(
            q.buffer().read_u16_le(lay.driver_off_wrap()),
            pack_off_wrap(1, true)
        );
        // In DESC mode poll_used publishes the next expected position.
        dev.use_next(&mut q, 0);
        let _ = q.poll_used(&hal).unwrap();
        assert_eq!(
            q.buffer().read_u16_le(lay.driver_off_wrap()),
            pack_off_wrap(2, true)
        );
        // Delayed: 2 in flight -> bufs = 1 -> off_wrap = 2 + 1.
        q.disable_callbacks();
        assert!(q.enable_callbacks_delayed(&hal));
        assert_eq!(
            q.buffer().read_u16_le(lay.driver_off_wrap()),
            pack_off_wrap(3, true)
        );
    }

    #[test]
    fn wrap_adjust_in_kick_prepare() {
        let hal = H::new();
        let mut q = queue(
            4,
            QueueOptions {
                event_idx: true,
                ..opts()
            },
        );
        let lay = *q.layout();
        let seg = [Segment::new(BusAddr(0x2000), 1)];
        // Fill to 3, device uses all, driver frees -> next_avail 3, wrap 1.
        for t in 0..3 {
            q.add(&hal, &seg, &[], t).unwrap();
        }
        let mut dev = Dev::new();
        for _ in 0..3 {
            dev.use_next(&mut q, 0);
            q.poll_used(&hal).unwrap();
        }
        // Device asks for an event at position 1 of the *next* wrap (wrap 0):
        // from the driver's view (wrap 1) that is 1 - 4 = 0xfffd.
        q.buffer_mut()
            .write_u16_le(lay.device_flags(), PACKED_EVENT_FLAG_DESC);
        q.buffer_mut()
            .write_u16_le(lay.device_off_wrap(), pack_off_wrap(1, false));
        q.add(&hal, &seg, &[], 10).unwrap(); // position 3, next -> 0, wrap flips
        assert!(!q.kick(&hal), "idx 3->4(0): event at 5 not reached");
        q.add(&hal, &seg, &[], 11).unwrap(); // position 0
        q.add(&hal, &seg, &[], 12).unwrap(); // position 1
        assert!(q.kick(&hal), "crossed the event position in the new wrap");
    }

    #[test]
    fn indirect_and_faults() {
        let hal = H::new();
        let mut q = queue(
            4,
            QueueOptions {
                indirect: true,
                ..opts()
            },
        );
        q.set_indirect(
            HostDma::new(
                vec![0u8; IndirectPool::<HostDma<Vec<u8>>>::size(4, 4)],
                BusAddr(0x50_0000),
            ),
            4,
        )
        .unwrap();
        let segs: Vec<Segment> = (0..3)
            .map(|i| Segment::new(BusAddr(0x1000 * (i + 1)), 10))
            .collect();
        let s = q.add(&hal, &segs[..2], &segs[2..], 42).unwrap();
        assert_eq!(s, Slot(0));
        assert_eq!(q.free(), 3);
        assert_eq!(q.next_avail_idx(), 1);
        let d = desc(&q, 0);
        assert_eq!(
            d,
            PackedDesc {
                addr: 0x50_0000,
                len: 48,
                id: 0,
                flags: 0x80 | DESC_F_INDIRECT
            }
        );
        let table = q.indirect.as_ref().unwrap().buf.bytes();
        assert_eq!(
            PackedDesc::decode(&table[32..48]),
            PackedDesc {
                addr: 0x3000,
                len: 10,
                id: 0,
                flags: DESC_F_WRITE
            }
        );
        let too_many: Vec<Segment> = (0..5).map(|i| Segment::new(BusAddr(i), 1)).collect();
        assert_eq!(
            q.add(&hal, &too_many, &[], 1),
            Err(AddError::Invalid(Invalid::ChainTooLong { need: 5, max: 4 }))
        );
        // Device writes a used descriptor with a bogus id.
        let off = q.layout().desc(0);
        q.buffer_mut().write_bytes(
            off,
            &PackedDesc {
                addr: 0,
                len: 0,
                id: 9,
                flags: packed_used_flags(0, true),
            }
            .encode(),
        );
        assert!(q.poll_used(&hal).is_none());
        assert_eq!(q.fault(), Some(BadRing::IdOutOfRange(9)));
        q.reset();
        assert_eq!(q.fault(), None);
        assert_eq!(q.free(), 4);
        assert!(q.avail_wrap_counter());
        // Not a head.
        q.add(&hal, &segs[..1], &[], 1).unwrap();
        q.buffer_mut().write_bytes(
            off,
            &PackedDesc {
                addr: 0,
                len: 0,
                id: 2,
                flags: packed_used_flags(0, true),
            }
            .encode(),
        );
        assert!(q.poll_used(&hal).is_none());
        assert_eq!(q.fault(), Some(BadRing::NotAHead(2)));
    }

    #[test]
    fn polled_queue_and_notification_data() {
        let hal = H::new();
        let q = queue(
            8,
            QueueOptions {
                interrupts: false,
                ..opts()
            },
        );
        assert_eq!(
            q.buffer().read_u16_le(q.layout().driver_flags()),
            PACKED_EVENT_FLAG_DISABLE
        );
        let mut q = queue(
            8,
            QueueOptions {
                notification_data: true,
                ..opts()
            },
        );
        q.notify = NotifyReg::new(ArrayMmio::new(), 8, 5, true);
        q.add(&hal, &[Segment::new(BusAddr(1), 1)], &[], 1).unwrap();
        assert!(q.kick(&hal));
        assert_eq!(q.notifier().mmio().word(8), (0x8001 << 16) | 5);
    }
}
