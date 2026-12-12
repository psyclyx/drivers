//! The queue machinery every PQI queue shares: an inbound queue's
//! producer side (elements the host fills, a consumer index the firmware
//! writes to host memory, a producer index register) and an outbound
//! queue's consumer side (elements and a producer index the firmware
//! writes, a consumer index register), plus where each queue lives in its
//! owner's memory.
//!
//! Index arithmetic is [`hw::Ring`]'s and the pure functions here
//! (`wire::elements_free`, [`advance`]); both are Kani-proved. The types
//! hold indices and offsets only: the memory is their owner's
//! ([`crate::ctrl::Controller`]'s or an [`crate::io::IoQueue`]'s), passed
//! in per call, so one buffer can hold several queues.
//!
//! ## Memory ordering
//!
//! [`Inbound::post`] writes the IU's elements and `sync_for_device`s
//! them; [`Inbound::ring`] issues [`Fence::DmaWrite`] then the one
//! producer index store (Linux: `writel()`'s barrier). [`Outbound::producer`]
//! `sync_for_cpu`s the firmware's producer index, checks it, and issues
//! [`Fence::DmaRead`] (`rmb()` ordering) before any element is read; each
//! element is `sync_for_cpu`ed before it is read.

use hw::{Barrier, DmaBuffer, Fence, Mmio, Reg};

use crate::wire::iu::Iu;
use crate::wire::{
    ADMIN_IQ_ELEMENT_BYTES, ADMIN_IQ_ELEMENTS, ADMIN_OQ_ELEMENT_BYTES, ADMIN_OQ_ELEMENTS,
    ELEMENT_ARRAY_ALIGN, EVENT_ELEMENT_BYTES, EVENT_QUEUE_ELEMENTS, INDEX_ALIGN, IQ_ELEMENT_BYTES,
    OQ_ELEMENT_BYTES, elements_free,
};

/// `(pi + n) % elements`: the producer index after `n` elements.
#[inline]
#[must_use]
pub const fn advance(pi: u32, n: u32, elements: u32) -> u32 {
    let s = pi as u64 + n as u64;
    (s % elements as u64) as u32
}

/// Round `x` up to a multiple of `a` (a power of two).
#[inline]
#[must_use]
pub const fn align_up(x: usize, a: usize) -> usize {
    (x + a - 1) & !(a - 1)
}

/// Why an IU could not be posted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PostError {
    /// Not enough free elements (Linux leaves the request on its list).
    Full,
    /// The firmware's consumer index is outside the queue.
    BadConsumer(u32),
}

/// The producer side of an inbound queue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Inbound {
    elements: u32,
    element_bytes: usize,
    base: usize,
    ci_at: usize,
    pi_reg: Option<Reg<u32>>,
    pi: u32,
}

impl Inbound {
    /// A queue of `elements` elements of `element_bytes` at `base` in its
    /// owner's memory, its consumer index at `ci_at`. Not created yet.
    #[must_use]
    pub const fn new(elements: u32, element_bytes: usize, base: usize, ci_at: usize) -> Self {
        Self {
            elements,
            element_bytes,
            base,
            ci_at,
            pi_reg: None,
            pi: 0,
        }
    }
    /// Elements.
    #[must_use]
    pub const fn elements(&self) -> u32 {
        self.elements
    }
    /// The host's producer index (`iq_pi_copy`).
    #[must_use]
    pub const fn pi(&self) -> u32 {
        self.pi
    }
    /// Where the element array is.
    #[must_use]
    pub const fn base(&self) -> usize {
        self.base
    }
    /// Where the consumer index is.
    #[must_use]
    pub const fn ci_at(&self) -> usize {
        self.ci_at
    }
    /// The producer index register, once created.
    #[must_use]
    pub const fn pi_reg(&self) -> Option<Reg<u32>> {
        self.pi_reg
    }
    /// Created: the firmware told us where the producer index register is.
    pub fn created(&mut self, pi_reg: Reg<u32>) {
        self.pi_reg = Some(pi_reg);
        self.pi = 0;
    }
    /// Deleted (or the controller was reset): no register any more.
    pub fn deleted(&mut self) {
        self.pi_reg = None;
        self.pi = 0;
    }
    /// Restore the producer index (moving the queue between contexts).
    pub fn set_pi(&mut self, pi: u32) -> bool {
        if pi >= self.elements {
            return false;
        }
        self.pi = pi;
        true
    }

    /// The firmware's consumer index, as it last wrote it.
    #[inline]
    pub fn consumer<D: DmaBuffer>(&self, mem: &D) -> u32 {
        mem.sync_for_cpu(self.ci_at, 4);
        mem.read_u32_le(self.ci_at)
    }

    /// Has the firmware consumed everything posted?
    #[inline]
    pub fn drained<D: DmaBuffer>(&self, mem: &D) -> bool {
        self.consumer(mem) == self.pi
    }

    /// `pqi_start_io()`'s copy: write `iu` into the elements after the
    /// producer index (wrapping, spanning as many as it needs) and
    /// advance it. The doorbell is not rung ([`ring`](Self::ring)).
    #[inline]
    pub fn post<D: DmaBuffer, I: Iu + ?Sized>(
        &mut self,
        mem: &mut D,
        iu: &I,
    ) -> Result<u32, PostError> {
        let ci = self.consumer(mem);
        if ci >= self.elements {
            return Err(PostError::BadConsumer(ci));
        }
        let need = iu.len().div_ceil(self.element_bytes) as u32;
        if need > elements_free(self.pi, ci, self.elements) {
            return Err(PostError::Full);
        }
        let mut buf = [0u8; IQ_ELEMENT_BYTES];
        let e = self.element_bytes;
        for k in 0..need {
            let slot = advance(self.pi, k, self.elements) as usize;
            iu.chunk(k as usize * e, &mut buf[..e]);
            let at = self.base + slot * e;
            mem.write_bytes(at, &buf[..e]);
            mem.sync_for_device(at, e);
        }
        self.pi = advance(self.pi, need, self.elements);
        Ok(self.pi)
    }

    /// Publish the producer index: [`Fence::DmaWrite`], then one store.
    /// Nothing happens for a queue that was not created.
    #[inline]
    pub fn ring<B: Barrier + ?Sized, M: Mmio>(&self, b: &B, regs: &M) {
        if let Some(r) = self.pi_reg {
            b.fence(Fence::DmaWrite);
            regs.write(r, self.pi);
        }
    }

    /// Back to empty (Linux zeroes the copies and the firmware's index,
    /// `pqi_reinit_queues()`): the consumer index is zeroed and synced.
    pub fn reset<D: DmaBuffer>(&mut self, mem: &mut D) {
        self.pi = 0;
        mem.write_u32_le(self.ci_at, 0);
        mem.sync_for_device(self.ci_at, 4);
    }
}

/// The consumer side of an outbound queue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Outbound {
    elements: u32,
    element_bytes: usize,
    base: usize,
    pi_at: usize,
    ci_reg: Option<Reg<u32>>,
    ci: u32,
}

impl Outbound {
    /// A queue of `elements` elements of `element_bytes` at `base`, its
    /// producer index at `pi_at`. Not created yet.
    #[must_use]
    pub const fn new(elements: u32, element_bytes: usize, base: usize, pi_at: usize) -> Self {
        Self {
            elements,
            element_bytes,
            base,
            pi_at,
            ci_reg: None,
            ci: 0,
        }
    }
    /// Elements.
    #[must_use]
    pub const fn elements(&self) -> u32 {
        self.elements
    }
    /// The host's consumer index (`oq_ci_copy`).
    #[must_use]
    pub const fn ci(&self) -> u32 {
        self.ci
    }
    /// Where the element array is.
    #[must_use]
    pub const fn base(&self) -> usize {
        self.base
    }
    /// Where the producer index is.
    #[must_use]
    pub const fn pi_at(&self) -> usize {
        self.pi_at
    }
    /// The consumer index register, once created.
    #[must_use]
    pub const fn ci_reg(&self) -> Option<Reg<u32>> {
        self.ci_reg
    }
    /// Created.
    pub fn created(&mut self, ci_reg: Reg<u32>) {
        self.ci_reg = Some(ci_reg);
        self.ci = 0;
    }
    /// Deleted.
    pub fn deleted(&mut self) {
        self.ci_reg = None;
        self.ci = 0;
    }
    /// Restore the consumer index.
    pub fn set_ci(&mut self, ci: u32) -> bool {
        if ci >= self.elements {
            return false;
        }
        self.ci = ci;
        true
    }

    /// The firmware's producer index: `Err(pi)` if it is outside the
    /// queue (`PQI_IO_PI_OUT_OF_RANGE`). On `Ok`, [`Fence::DmaRead`] has
    /// been issued, so the elements before it may be read.
    #[inline]
    pub fn producer<B: Barrier + ?Sized, D: DmaBuffer>(&self, b: &B, mem: &D) -> Result<u32, u32> {
        mem.sync_for_cpu(self.pi_at, 4);
        let pi = mem.read_u32_le(self.pi_at);
        if pi >= self.elements {
            return Err(pi);
        }
        b.fence(Fence::DmaRead);
        Ok(pi)
    }

    /// The next unconsumed element before `pi`: its offset in the
    /// owner's memory (already `sync_for_cpu`ed), and the consumer index
    /// advanced past it. `None` when caught up.
    #[inline]
    pub fn next<D: DmaBuffer>(&mut self, mem: &D, pi: u32) -> Option<usize> {
        if self.ci == pi {
            return None;
        }
        let at = self.base + self.ci as usize * self.element_bytes;
        mem.sync_for_cpu(at, self.element_bytes);
        self.ci = advance(self.ci, 1, self.elements);
        Some(at)
    }

    /// Tell the firmware how far the host has consumed: one store.
    #[inline]
    pub fn release<M: Mmio>(&self, regs: &M) {
        if let Some(r) = self.ci_reg {
            regs.write(r, self.ci);
        }
    }

    /// Back to empty: the producer index is zeroed and synced.
    pub fn reset<D: DmaBuffer>(&mut self, mem: &mut D) {
        self.ci = 0;
        mem.write_u32_le(self.pi_at, 0);
        mem.sync_for_device(self.pi_at, 4);
    }
}

/// Where the controller's own queues are in its memory
/// ([`crate::ctrl::Controller::new`]'s buffer): the admin queue pair
/// (`struct pqi_admin_queues_aligned`), the SIS base struct, the control
/// queue group and the event queue, each array and index on its own
/// 64-byte boundary.
pub mod control {
    use super::align_up;
    use crate::wire::{
        ADMIN_IQ_ELEMENT_BYTES, ADMIN_IQ_ELEMENTS, ADMIN_OQ_ELEMENT_BYTES, ADMIN_OQ_ELEMENTS,
        EVENT_ELEMENT_BYTES, EVENT_QUEUE_ELEMENTS, INDEX_ALIGN, IQ_ELEMENT_BYTES, OQ_ELEMENT_BYTES,
        sis::BASE_STRUCT_BYTES,
    };

    /// Elements of the control group's inbound queue: every control IU
    /// fits one element, so this bounds only how many may be queued.
    pub const CONTROL_IQ_ELEMENTS: u32 = 8;
    /// Elements of the control group's outbound queue.
    pub const CONTROL_OQ_ELEMENTS: u32 = 8;

    /// The admin inbound element array.
    pub const ADMIN_IQ: usize = 0;
    /// The admin outbound element array.
    pub const ADMIN_OQ: usize = ADMIN_IQ + ADMIN_IQ_ELEMENTS as usize * ADMIN_IQ_ELEMENT_BYTES;
    /// The admin IQ's consumer index.
    pub const ADMIN_IQ_CI: usize = align_up(
        ADMIN_OQ + ADMIN_OQ_ELEMENTS as usize * ADMIN_OQ_ELEMENT_BYTES,
        INDEX_ALIGN,
    );
    /// The admin OQ's producer index.
    pub const ADMIN_OQ_PI: usize = ADMIN_IQ_CI + INDEX_ALIGN;
    /// The SIS base struct (16-byte aligned).
    pub const BASE_STRUCT: usize = ADMIN_OQ_PI + INDEX_ALIGN;
    /// The control inbound element array.
    pub const CONTROL_IQ: usize = align_up(BASE_STRUCT + BASE_STRUCT_BYTES, 64);
    /// The control outbound element array.
    pub const CONTROL_OQ: usize = CONTROL_IQ + CONTROL_IQ_ELEMENTS as usize * IQ_ELEMENT_BYTES;
    /// The event element array.
    pub const EVENT_OQ: usize = align_up(
        CONTROL_OQ + CONTROL_OQ_ELEMENTS as usize * OQ_ELEMENT_BYTES,
        64,
    );
    /// The control IQ's consumer index.
    pub const CONTROL_IQ_CI: usize = align_up(
        EVENT_OQ + EVENT_QUEUE_ELEMENTS as usize * EVENT_ELEMENT_BYTES,
        INDEX_ALIGN,
    );
    /// The control OQ's producer index.
    pub const CONTROL_OQ_PI: usize = CONTROL_IQ_CI + INDEX_ALIGN;
    /// The event OQ's producer index.
    pub const EVENT_OQ_PI: usize = CONTROL_OQ_PI + INDEX_ALIGN;
    /// Bytes of controller memory.
    pub const CONTROLLER_MEMORY: usize = EVENT_OQ_PI + INDEX_ALIGN;
}

/// The admin inbound queue over controller memory.
#[must_use]
pub const fn admin_iq() -> Inbound {
    Inbound::new(
        ADMIN_IQ_ELEMENTS,
        ADMIN_IQ_ELEMENT_BYTES,
        control::ADMIN_IQ,
        control::ADMIN_IQ_CI,
    )
}
/// The admin outbound queue over controller memory.
#[must_use]
pub const fn admin_oq() -> Outbound {
    Outbound::new(
        ADMIN_OQ_ELEMENTS,
        ADMIN_OQ_ELEMENT_BYTES,
        control::ADMIN_OQ,
        control::ADMIN_OQ_PI,
    )
}
/// The control group's inbound queue.
#[must_use]
pub const fn control_iq() -> Inbound {
    Inbound::new(
        control::CONTROL_IQ_ELEMENTS,
        IQ_ELEMENT_BYTES,
        control::CONTROL_IQ,
        control::CONTROL_IQ_CI,
    )
}
/// The control group's outbound queue.
#[must_use]
pub const fn control_oq() -> Outbound {
    Outbound::new(
        control::CONTROL_OQ_ELEMENTS,
        OQ_ELEMENT_BYTES,
        control::CONTROL_OQ,
        control::CONTROL_OQ_PI,
    )
}
/// The event queue.
#[must_use]
pub const fn event_oq() -> Outbound {
    Outbound::new(
        EVENT_QUEUE_ELEMENTS,
        EVENT_ELEMENT_BYTES,
        control::EVENT_OQ,
        control::EVENT_OQ_PI,
    )
}

/// Bytes of the per-request record an I/O queue keeps in its own memory
/// (host-private: the CISS address, LUN, path and length of an
/// outstanding command, so the queue's state stays indices only).
pub const TAG_RECORD_BYTES: usize = 16;

/// Where one queue group (`struct pqi_queue_group`: a RAID IQ, an AIO
/// IQ, one OQ) lives in its [`crate::io::IoQueue`]'s memory, with the
/// per-request chain buffers and records.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GroupLayout {
    /// Elements per inbound queue (`num_elements_per_iq`).
    pub iq_elements: u32,
    /// Elements of the outbound queue (`num_elements_per_oq`).
    pub oq_elements: u32,
    /// Request slots.
    pub slots: u32,
    /// Chain buffer descriptors per slot (0: no chaining).
    pub chain_sgs: u32,
}

impl GroupLayout {
    /// The RAID path IQ's elements.
    #[must_use]
    pub const fn raid_iq(&self) -> usize {
        0
    }
    /// The AIO path IQ's elements.
    #[must_use]
    pub const fn aio_iq(&self) -> usize {
        align_up(
            self.iq_elements as usize * IQ_ELEMENT_BYTES,
            ELEMENT_ARRAY_ALIGN,
        )
    }
    /// The OQ's elements.
    #[must_use]
    pub const fn oq(&self) -> usize {
        align_up(
            self.aio_iq() + self.iq_elements as usize * IQ_ELEMENT_BYTES,
            ELEMENT_ARRAY_ALIGN,
        )
    }
    /// The RAID IQ's consumer index.
    #[must_use]
    pub const fn raid_ci(&self) -> usize {
        align_up(
            self.oq() + self.oq_elements as usize * OQ_ELEMENT_BYTES,
            INDEX_ALIGN,
        )
    }
    /// The AIO IQ's consumer index.
    #[must_use]
    pub const fn aio_ci(&self) -> usize {
        self.raid_ci() + INDEX_ALIGN
    }
    /// The OQ's producer index.
    #[must_use]
    pub const fn oq_pi(&self) -> usize {
        self.aio_ci() + INDEX_ALIGN
    }
    /// Bytes of one slot's chain buffer.
    #[must_use]
    pub const fn chain_bytes(&self) -> usize {
        self.chain_sgs as usize * crate::wire::iu::SG_BYTES
    }
    /// Slot `tag`'s chain buffer.
    #[must_use]
    pub const fn chain(&self, tag: u32) -> usize {
        self.oq_pi() + INDEX_ALIGN + tag as usize * self.chain_bytes()
    }
    /// Slot `tag`'s record.
    #[must_use]
    pub const fn record(&self, tag: u32) -> usize {
        self.chain(self.slots) + tag as usize * TAG_RECORD_BYTES
    }
    /// Bytes of queue memory.
    #[must_use]
    pub const fn bytes(&self) -> usize {
        self.record(self.slots)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::iu::FixedIu;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use proptest::prelude::*;
    use std::vec;

    #[test]
    fn control_layout_is_disjoint_and_aligned() {
        use control::*;
        let regions = [
            (ADMIN_IQ, ADMIN_IQ_ELEMENTS as usize * 64),
            (ADMIN_OQ, ADMIN_OQ_ELEMENTS as usize * 64),
            (ADMIN_IQ_CI, 4),
            (ADMIN_OQ_PI, 4),
            (BASE_STRUCT, 24),
            (CONTROL_IQ, CONTROL_IQ_ELEMENTS as usize * 128),
            (CONTROL_OQ, CONTROL_OQ_ELEMENTS as usize * 16),
            (EVENT_OQ, 32 * 32),
            (CONTROL_IQ_CI, 4),
            (CONTROL_OQ_PI, 4),
            (EVENT_OQ_PI, 4),
        ];
        for (i, a) in regions.iter().enumerate() {
            assert_eq!(a.0 % 16, 0);
            assert!(a.0 + a.1 <= CONTROLLER_MEMORY);
            for b in &regions[i + 1..] {
                assert!(a.0 + a.1 <= b.0 || b.0 + b.1 <= a.0, "{a:?} {b:?}");
            }
        }
        assert_eq!(
            ADMIN_IQ % 64 + ADMIN_OQ % 64 + CONTROL_IQ % 64 + EVENT_OQ % 64,
            0
        );
    }

    #[test]
    fn post_spans_and_wraps() {
        let regs = ArrayMmio::<0x100>::new();
        let hal = NopHal::new();
        let mut mem = HostDma::new(vec![0u8; 4 * 128 + 64], BusAddr(0x1000));
        let mut q = Inbound::new(4, 128, 0, 4 * 128);
        q.created(Reg::new(0x10));
        let mut iu = FixedIu {
            bytes: [7u8; 64],
            len: 64,
        };
        // Three one-element IUs fill the queue.
        for i in 1..=3 {
            assert_eq!(q.post(&mut mem, &iu), Ok(i));
        }
        assert_eq!(q.post(&mut mem, &iu), Err(PostError::Full));
        q.ring(&hal, &regs);
        assert_eq!(regs.read32(0x10), 3);
        // The firmware consumes two; a two-element IU wraps.
        mem.write_u32_le(4 * 128, 2);
        let big = crate::wire::iu::PathIu {
            head: [9u8; 64],
            segs: &[hw::Segment::new(BusAddr(0), 1); 8],
            list: crate::wire::iu::SgList::new(8, 16),
            chain: 0,
        };
        assert_eq!(q.post(&mut mem, &big), Ok(1));
        assert_eq!(mem.bytes()[3 * 128], 9);
        assert_eq!(mem.bytes()[0], 0); // the second element: descriptor 4
        iu.len = 1;
        mem.write_u32_le(4 * 128, 9);
        assert_eq!(q.post(&mut mem, &iu), Err(PostError::BadConsumer(9)));
    }

    #[test]
    fn outbound_consumes_to_the_producer() {
        let regs = ArrayMmio::<0x100>::new();
        let hal = NopHal::new();
        let mut mem = HostDma::new(vec![0u8; 4 * 16 + 64], BusAddr(0x1000));
        let mut q = Outbound::new(4, 16, 0, 64);
        q.created(Reg::new(0x20));
        mem.write_u32_le(64, 3);
        let pi = q.producer(&hal, &mem).unwrap();
        let mut n = 0;
        while q.next(&mem, pi).is_some() {
            n += 1;
        }
        assert_eq!(n, 3);
        q.release(&regs);
        assert_eq!(regs.read32(0x20), 3);
        mem.write_u32_le(64, 4);
        assert_eq!(q.producer(&hal, &mem), Err(4));
    }

    proptest! {
        /// Group regions are disjoint, aligned and inside the memory.
        #[test]
        fn group_layout_is_disjoint(iq in 2u32..300, oq in 2u32..600, slots in 1u32..65, chain in 0u32..300) {
            let l = GroupLayout { iq_elements: iq, oq_elements: oq, slots, chain_sgs: chain };
            let r = [
                (l.raid_iq(), iq as usize * 128),
                (l.aio_iq(), iq as usize * 128),
                (l.oq(), oq as usize * 16),
                (l.raid_ci(), 4), (l.aio_ci(), 4), (l.oq_pi(), 4),
                (l.chain(0), l.chain_bytes() * slots as usize),
                (l.record(0), TAG_RECORD_BYTES * slots as usize),
            ];
            for (i, a) in r.iter().enumerate() {
                prop_assert!(a.0 + a.1 <= l.bytes());
                for b in &r[i + 1..] {
                    prop_assert!(a.1 == 0 || b.1 == 0 || a.0 + a.1 <= b.0 || b.0 + b.1 <= a.0);
                }
            }
            prop_assert_eq!(l.aio_iq() % 64 + l.oq() % 64 + l.raid_ci() % 64, 0);
        }
    }
}
