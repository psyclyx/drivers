//! Event queues (Linux `eq.c`: `create_map_eq()`, `init_eq_buf()`,
//! `mlx5_eq_async_int()`, `mlx5_eq_comp_int()`; `lib/eq.h`:
//! `next_eqe_sw()`, `eq_update_ci()`).
//!
//! An [`Eq`](struct@Eq) is the host side of one EQ: its entries in a caller buffer,
//! the consumer index, and a register handle for the EQ doorbell of its
//! UAR page. It is created on the device by the controller
//! ([`Controller::create_eq`](crate::ctrl::Controller::create_eq)) and
//! then lives wherever its interrupt is handled: [`next`](Eq::next)
//! never waits and never logs.

use hw::{Barrier, DmaBuffer, Fence, Mmio};

use crate::error::Invalid;
use crate::regs::{ADAPTER_PAGE_SIZE, Be, EQ_DOORBELL, EQ_DOORBELL_ARM, UAR_PAGES};
use crate::wire::commands::Pas;
use crate::wire::eqe::{EQE_SHIFT, EQE_SIZE, Event, OWNER, OWNER_INIT, eqe_is_sw};
use crate::wq::eq_doorbell_word;

/// Entries an EQ handles between consumer-index updates
/// (`MLX5_EQ_POLLING_BUDGET`).
pub const POLLING_BUDGET: u32 = 128;
/// Entries an EQ is given beyond what it is sized for, so the device
/// never overruns an index the host has not yet written back
/// (`MLX5_NUM_SPARE_EQE`).
pub const SPARE_EQE: u32 = 0x80;

/// `log2` of the EQ size Linux picks for `nent` events:
/// `order_base_2(nent + MLX5_NUM_SPARE_EQE)` (`create_map_eq()`).
#[must_use]
pub const fn log_size_for(nent: u32) -> u8 {
    let n = nent + SPARE_EQE;
    (32 - (n - 1).leading_zeros()) as u8
}

/// One event queue.
#[derive(Debug)]
pub struct Eq<M, D> {
    regs: M,
    buf: D,
    log_size: u8,
    ci: u32,
    eqn: Option<u8>,
    uar: u32,
}

impl<M: Mmio, D: DmaBuffer> Eq<M, D> {
    /// Bytes an EQ of `1 << log_size` entries needs.
    #[must_use]
    pub const fn bytes(log_size: u8) -> usize {
        EQE_SIZE << log_size
    }

    /// An EQ of `1 << log_size` entries over `buf` (4 KiB aligned), every
    /// entry's `owner` set to [`OWNER_INIT`] (`init_eq_buf()`). Touches no
    /// register.
    pub fn new(mut buf: D, regs: M, log_size: u8) -> Result<Self, Invalid> {
        if log_size > 24 {
            return Err(Invalid::QueueSize {
                log: log_size,
                max: 24,
            });
        }
        let len = Self::bytes(log_size);
        if buf.len() < len {
            return Err(Invalid::BufferTooSmall {
                need: len,
                have: buf.len(),
            });
        }
        if !buf.bus_addr().is_aligned(ADAPTER_PAGE_SIZE as u64) {
            return Err(Invalid::BufferMisaligned {
                align: ADAPTER_PAGE_SIZE as u64,
            });
        }
        buf.zero(0, len);
        for i in 0..1usize << log_size {
            buf.write_u8((i << EQE_SHIFT) + OWNER, OWNER_INIT);
        }
        buf.sync_for_device(0, len);
        Ok(Self {
            regs,
            buf,
            log_size,
            ci: 0,
            eqn: None,
            uar: 0,
        })
    }

    /// `log2` of the number of entries.
    #[must_use]
    pub const fn log_size(&self) -> u8 {
        self.log_size
    }

    /// The pages CREATE_EQ lists.
    #[must_use]
    pub fn pas(&self) -> Pas {
        Pas::covering(self.buf.bus_addr(), Self::bytes(self.log_size))
    }

    /// The EQ number, once created.
    #[must_use]
    pub const fn eqn(&self) -> Option<u8> {
        self.eqn
    }

    /// The consumer index.
    #[must_use]
    pub const fn consumer_index(&self) -> u32 {
        self.ci
    }

    /// Record that the device created this EQ as `eqn` with doorbells
    /// on UAR page `uar`.
    pub(crate) fn activate(&mut self, eqn: u8, uar: u32) {
        self.eqn = Some(eqn);
        self.uar = uar;
    }

    /// Forget the device's EQ (after DESTROY_EQ, or a reset) and make
    /// every entry the device's again.
    pub fn reset(&mut self) {
        self.eqn = None;
        self.ci = 0;
        let n = 1usize << self.log_size;
        for i in 0..n {
            self.buf.write_u8((i << EQE_SHIFT) + OWNER, OWNER_INIT);
        }
        self.buf.sync_for_device(0, Self::bytes(self.log_size));
    }

    /// The next event, if the device has written one (`next_eqe_sw()`),
    /// read after the [`Fence::DmaRead`] that orders it after the
    /// ownership byte (`dma_rmb()` "Make sure we read EQ entry contents
    /// after we've checked the ownership bit"). Advances the consumer
    /// index; the device learns it at [`update_ci`](Self::update_ci).
    #[inline]
    pub fn next<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<Event> {
        let off = ((self.ci & ((1 << self.log_size) - 1)) as usize) << EQE_SHIFT;
        self.buf.sync_for_cpu(off + OWNER, 1);
        let owner = self.buf.read_u8(off + OWNER);
        if !eqe_is_sw(owner, self.ci, u32::from(self.log_size)) {
            return None;
        }
        b.fence(Fence::DmaRead);
        self.buf.sync_for_cpu(off, EQE_SIZE);
        let mut e = [0u8; EQE_SIZE];
        self.buf.read_bytes(off, &mut e);
        self.ci = self.ci.wrapping_add(1);
        Some(Event::decode(&e))
    }

    /// Tell the device the consumer index, re-arming the EQ's interrupt
    /// when `arm` (`eq_update_ci()`). Publishes no memory, so no fence.
    #[inline]
    pub fn update_ci(&self, arm: bool) {
        let Some(eqn) = self.eqn else { return };
        let v = Be(eq_doorbell_word(eqn, self.ci));
        let page = self.uar as usize;
        if page >= UAR_PAGES {
            return;
        }
        if arm {
            self.regs
                .write(EQ_DOORBELL_ARM.at(page, ADAPTER_PAGE_SIZE), v);
        } else {
            self.regs.write(EQ_DOORBELL.at(page, ADAPTER_PAGE_SIZE), v);
        }
    }

    /// Hand up to [`POLLING_BUDGET`] events to `f`, then update the
    /// consumer index and re-arm (the loop of `mlx5_eq_async_int()` and
    /// `mlx5_eq_comp_int()`). Returns how many were handled.
    pub fn drain<B: Barrier + ?Sized>(&mut self, b: &B, mut f: impl FnMut(Event)) -> u32 {
        let mut n = 0;
        while n < POLLING_BUDGET {
            let Some(e) = self.next(b) else { break };
            f(e);
            n += 1;
        }
        self.update_ci(true);
        n
    }

    /// Give back the entry memory.
    pub fn into_buffer(self) -> D {
        self.buf
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::eqe::eqe_owner_for;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use std::vec;

    #[test]
    fn sizes_follow_create_map_eq() {
        assert_eq!(log_size_for(1), 8); // 1 + 0x80 -> 256
        assert_eq!(log_size_for(32), 8);
        assert_eq!(log_size_for(0x1000), 13);
        assert_eq!(log_size_for(0x80), 8);
    }

    #[test]
    fn events_come_in_order_and_the_doorbell_carries_eqn_and_ci() {
        let buf = HostDma::new(vec![0u8; 4096], BusAddr(0x4000));
        let regs = ArrayMmio::<0x1000>::new();
        let mut eq = Eq::new(buf, &regs, 2).unwrap();
        let hal = NopHal::new();
        assert!(eq.next(&hal).is_none());
        eq.activate(3, 1);
        for i in 0..5u32 {
            let off = ((i & 3) as usize) * 64;
            let e = Event::Completion { cqn: i }.encode(eqe_owner_for(i, 2));
            eq.buf.write_bytes(off, &e);
            assert_eq!(eq.next(&hal), Some(Event::Completion { cqn: i }));
            assert!(eq.next(&hal).is_none());
        }
        eq.update_ci(true);
        assert_eq!(regs.read32(0x1040).swap_bytes(), (3 << 24) | 5);
        eq.update_ci(false);
        assert_eq!(regs.read32(0x1048).swap_bytes(), (3 << 24) | 5);
    }
}
