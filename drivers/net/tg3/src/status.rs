//! The host status block as a value the poll owner keeps
//! (`tnapi->hw_status`): its memory, and the snapshot it gives the queues.
//!
//! [`StatusBlock::read`] reads `status_tag` first, issues
//! [`Fence::DmaRead`] (Linux `tg3_poll()`: "tp->last_tag is used in
//! tg3_int_reenable() below to tell the hw how much work has been
//! processed, so we must read it before checking for more work"; `rmb()`),
//! then the rest, so every index in the [`Status`] is at least as new as
//! its tag. The owner hands `tx_consumer` to the [`TxQueue`](crate::TxQueue),
//! `rx_producer` to the [`RxQueue`](crate::RxQueue), the error and link
//! bits to the control context, and the tag back to the
//! [`IrqHandle`](crate::IrqHandle) when it is done.

use hw::{Barrier, BusAddr, DmaBuffer, Fence};

use crate::error::{Error, Invalid};
use crate::wire::stats::{self, HW_STATS_SIZE, Stats};
use crate::wire::status::{self, HW_STATUS_SIZE, SD_STATUS_LINK_CHG, SD_STATUS_UPDATED, Status};

/// Alignment the block asks of its memory.
pub const ALIGN: u64 = 64;

/// The status block's memory.
#[derive(Debug)]
pub struct StatusBlock<D> {
    buf: D,
    stats: Option<D>,
}

impl<D: DmaBuffer> StatusBlock<D> {
    /// A status block over `buf` (at least [`HW_STATUS_SIZE`] bytes,
    /// 64-byte aligned), zeroed.
    pub fn new(buf: D) -> Result<Self, Error> {
        if buf.len() < HW_STATUS_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: HW_STATUS_SIZE,
                have: buf.len(),
            }
            .into());
        }
        if !buf.bus_addr().is_aligned(ALIGN) {
            return Err(Invalid::BufferMisaligned { align: ALIGN }.into());
        }
        let mut s = Self { buf, stats: None };
        s.zero();
        Ok(s)
    }

    /// Bus address (`HOSTCC_STATUS_BLK_HOST_ADDR`).
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }

    /// "Clear status block in ram" (`tg3_rings_reset()`, `tg3_abort_hw()`).
    pub fn zero(&mut self) {
        self.buf.zero(0, HW_STATUS_SIZE);
        self.buf.sync_for_device(0, HW_STATUS_SIZE);
    }

    /// The snapshot: tag first, [`Fence::DmaRead`], then the rest.
    #[inline]
    pub fn read<B: Barrier + ?Sized>(&self, hal: &B) -> Status {
        self.buf.sync_for_cpu(0, HW_STATUS_SIZE);
        let tag = self.buf.read_u32_le(status::off::STATUS_TAG) as u8;
        hal.fence(Fence::DmaRead);
        Status {
            status: self.buf.read_u32_le(status::off::STATUS),
            tag,
            rx_std_consumer: self.buf.read_u16_le(status::off::RX_CONSUMER),
            rx_producer: self.buf.read_u16_le(status::off::RX_PRODUCER),
            tx_consumer: self.buf.read_u16_le(status::off::TX_CONSUMER),
        }
    }

    /// `tg3_poll_link()`: "sblk->status = SD_STATUS_UPDATED | (sblk->status
    /// & ~SD_STATUS_LINK_CHG)" once the control context has taken the
    /// link change.
    #[inline]
    pub fn ack_link_change<B: Barrier + ?Sized>(&mut self, hal: &B) {
        self.buf.sync_for_cpu(status::off::STATUS, 4);
        let s = self.buf.read_u32_le(status::off::STATUS);
        self.buf.write_u32_le(
            status::off::STATUS,
            SD_STATUS_UPDATED | (s & !SD_STATUS_LINK_CHG),
        );
        self.buf.sync_for_device(status::off::STATUS, 4);
        hal.fence(Fence::DmaWrite);
    }

    /// Non-tagged mode (`tg3_poll()` on a 5788): clear `SD_STATUS_UPDATED`
    /// before looking for more work.
    #[inline]
    pub fn clear_updated<B: Barrier + ?Sized>(&mut self, hal: &B) {
        self.buf.sync_for_cpu(status::off::STATUS, 4);
        let s = self.buf.read_u32_le(status::off::STATUS);
        self.buf
            .write_u32_le(status::off::STATUS, s & !SD_STATUS_UPDATED);
        self.buf.sync_for_device(status::off::STATUS, 4);
        hal.fence(Fence::DmaWrite);
    }

    /// Give the memory back (the statistics block's with
    /// [`into_buffers`](Self::into_buffers)).
    pub fn into_buffer(self) -> D {
        self.buf
    }

    /// Add the statistics block parts before the 5705 DMA to the host
    /// (`tp->hw_stats`, [`HW_STATS_SIZE`] bytes, 64-byte aligned), zeroed.
    /// `up` points `HOSTCC_STATS_BLK_HOST_ADDR` at it.
    pub fn with_stats(mut self, mut buf: D) -> Result<Self, Error> {
        if buf.len() < HW_STATS_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: HW_STATS_SIZE,
                have: buf.len(),
            }
            .into());
        }
        if !buf.bus_addr().is_aligned(ALIGN) {
            return Err(Invalid::BufferMisaligned { align: ALIGN }.into());
        }
        buf.zero(0, HW_STATS_SIZE);
        buf.sync_for_device(0, HW_STATS_SIZE);
        self.stats = Some(buf);
        Ok(self)
    }

    /// Bus address of the statistics block, when there is one.
    #[must_use]
    pub fn stats_bus_addr(&self) -> Option<BusAddr> {
        self.stats.as_ref().map(DmaBuffer::bus_addr)
    }

    /// The totals the chip last DMAed (`tg3_get_stats64()` over
    /// `tp->hw_stats` on the parts before the 5705); `None` without a
    /// statistics block.
    #[must_use]
    pub fn read_stats(&self) -> Option<Stats> {
        let b = self.stats.as_ref()?;
        b.sync_for_cpu(0, HW_STATS_SIZE);
        let mut s = Stats::default();
        for (off, field) in stats::BLOCK {
            let v = stats::stat64(b.read_u32_le(*off), b.read_u32_le(off + 4));
            *field(&mut s) = v;
        }
        Some(s)
    }

    /// Give both buffers back: `(status block, statistics block)`.
    pub fn into_buffers(self) -> (D, Option<D>) {
        (self.buf, self.stats)
    }
}

/// `tg3_has_work()`: is there anything for the queues (or the link) in a
/// snapshot, given the indices the queues last accepted?
#[inline]
#[must_use]
pub const fn has_work(
    s: &Status,
    tx_consumer: u32,
    rx_consumer: u32,
    link_by_status: bool,
) -> bool {
    (link_by_status && s.link_changed())
        || s.tx_consumer as u32 != tx_consumer
        || s.rx_producer as u32 != rx_consumer
}
