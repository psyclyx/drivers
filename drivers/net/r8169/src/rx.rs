//! The receive data path: a fixed ring of descriptors the device owns
//! until it has filled one, polled by `DescOwn` and returned to the device
//! by re-marking (Linux `rtl8169_rx_fill()`, `rtl8169_alloc_rx_data()`,
//! `rtl8169_mark_to_asic()`, `rtl8169_mark_as_last_descriptor()`,
//! `rtl_rx()`, `rtl8169_rx_desc_reset()`, `rtl8169_init_ring_indexes()`).
//!
//! The r8169 Rx ring has no tail register and no size register: the
//! device walks descriptors from the base address, wraps at the one with
//! `RingEnd`, and stops at the first it does not own (`RxDescUnavail`).
//! Software posts every slot once at start, reads `cur_rx`'s `DescOwn`,
//! consumes the frame and re-posts the same slot. So this is not a
//! [`hw::DescRing`] (there is nothing to publish a tail to); it keeps
//! Linux's one index, `cur_rx`, and the ring's size.
//!
//! The caller owns the buffers: it [`post`](RxQueue::post)s their bus
//! addresses and [`receive`](RxQueue::receive) tells it which slot a frame
//! landed in. The driver never touches payload. With RSS (RTL8127A) there
//! is one `RxQueue` per Rx ring, each its own value; they share nothing.
//!
//! ## The address shadow
//!
//! The ring keeps the bus address posted at each slot (Linux
//! `ring->rx_buf_dma_addr[]`) in the caller's ring memory, after the
//! descriptors ([`RxQueue::bytes`] per ring). The device never reads or
//! writes it. [`addr_at`](RxQueue::addr_at) and
//! [`reset_descriptors`](RxQueue::reset_descriptors) read it, because the
//! `RX_DESC_TYPE_RSS` write-back overwrites the descriptor's address with
//! `rss_info`/`rss_result` (which is why `rtl8169_rx_desc_reset()` and
//! `rtl_rx()`'s `release_descriptor` re-write `rss_addr` from the shadow).
//!
//! ## Memory ordering
//!
//! [`post`](RxQueue::post) writes `addr` and `opts2 = 0`, issues
//! [`Fence::DmaWrite`] (`dma_wmb()` in `rtl8169_mark_to_asic()`), then
//! writes `opts1` with `DescOwn`. [`receive`](RxQueue::receive) issues
//! [`Fence::DmaRead`] after seeing `DescOwn` clear and before reading the
//! rest ("This barrier is needed to keep us from reading any other fields
//! out of the Rx descriptor until we know the status of DescOwn").

use hw::{Barrier, BusAddr, DmaBuffer, Fence, Slot};

use crate::error::{Error, Invalid};
use crate::rss::{self, RxHash};
use crate::tx::check_ring_buffer;
use crate::wire::rx::{
    RSS_INFO_OFFSET, RSS_OPTS1_OFFSET, RSS_OPTS2_OFFSET, RSS_RESULT_OFFSET, RxVerdict, rss as bits,
    rx_checksum_rss, rx_read_desc, rx_read_desc_rss, rx_to_asic_opts1, rx_verdict, rx_vlan,
};
use crate::wire::{DESC_SIZE, OPTS1_OFFSET, OPTS2_OFFSET, desc, le32};

/// Bytes of address shadow per slot.
const SHADOW_SIZE: usize = 8;

/// Which descriptor layout the ring uses (`enum rx_desc_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RxLayout {
    /// `RX_DESC_TYPE_DEFAULT`: `opts1, opts2, addr`.
    #[default]
    Default,
    /// `RX_DESC_TYPE_RSS` (RTL8127A with two or more Rx rings): `rss_addr /
    /// (rss_info, rss_result), rss_opts2, rss_opts1`.
    Rss,
}

/// What the ring must know about how frames are delivered.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxOptions {
    /// Descriptor layout.
    pub layout: RxLayout,
    /// Deliver frames with errors (`NETIF_F_RXALL`).
    pub rx_all: bool,
    /// Keep the FCS in the delivered length (`NETIF_F_RXFCS`).
    pub rx_fcs: bool,
    /// Report the RSS hash (`NETIF_F_RXHASH`; only the RSS layout carries
    /// one).
    pub rx_hash: bool,
}

/// One consumed descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rx {
    /// The descriptor (and so the buffer the caller posted there). Re-post
    /// it with [`RxQueue::post`].
    pub slot: Slot,
    /// `rtl_rx()`'s decision.
    pub verdict: RxVerdict,
    /// The raw status dword (`opts1`, or `rss_opts1` in the RSS layout).
    pub status: u32,
    /// 802.1Q tag if `RxVlanTag`.
    pub vlan: Option<u16>,
    /// `rtl8169_rx_hash()`: the RSS hash when the layout is RSS,
    /// [`RxOptions::rx_hash`] is on and the device hashed the frame
    /// (`RXS_RSS_L3_TYPE_MASK`); `None` otherwise.
    pub rss_hash: Option<RxHash>,
}

/// A receive descriptor ring: `cur_rx`, the size, the memory (descriptors,
/// then the address shadow).
pub struct RxQueue<D: DmaBuffer> {
    buf: D,
    size: u32,
    cur: u32,
    opts: RxOptions,
}

impl<D: DmaBuffer> RxQueue<D> {
    /// A ring of `count` descriptors (at least 2) over `buf` (256-byte
    /// aligned, at least [`bytes`](Self::bytes)`(count)` long). Zeroes the
    /// descriptors and the address shadow and marks the last descriptor
    /// `RingEnd` (`rtl8169_rx_desc_init()` +
    /// `rtl8169_mark_as_last_descriptor()`); nothing is posted until
    /// [`post`](Self::post)/[`fill`](Self::fill).
    pub fn new(buf: D, count: u32, opts: RxOptions) -> Result<Self, Error> {
        let need = (count as usize).saturating_mul(DESC_SIZE + SHADOW_SIZE);
        if buf.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: buf.len(),
            }
            .into());
        }
        check_ring_buffer(&buf, count)?;
        let mut q = Self {
            buf,
            size: count,
            cur: 0,
            opts,
        };
        q.buf.zero(0, need);
        let last = q.offset(Slot(count - 1)) + q.opts1_offset();
        q.buf.write_u32_le(last, desc::EOR);
        q.buf.sync_for_device(0, need);
        Ok(q)
    }

    /// Bytes of ring memory `count` descriptors need: the descriptors, then
    /// the address shadow (8 bytes a slot).
    #[inline(always)]
    #[must_use]
    pub const fn bytes(count: u32) -> usize {
        count as usize * (DESC_SIZE + SHADOW_SIZE)
    }

    /// Descriptors in the ring.
    #[inline(always)]
    #[must_use]
    pub const fn count(&self) -> u32 {
        self.size
    }
    /// Bus address of descriptor 0 (`RxDescAddrLow/High`, or the ring's
    /// `RDSAR` pair).
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// `cur_rx`: the descriptor the device will complete next.
    #[inline(always)]
    #[must_use]
    pub const fn cur(&self) -> Slot {
        Slot(self.cur)
    }
    /// Options in effect.
    #[inline(always)]
    #[must_use]
    pub const fn options(&self) -> RxOptions {
        self.opts
    }
    /// Change the options (the controller does this when features change).
    pub fn set_options(&mut self, opts: RxOptions) {
        self.opts = opts;
    }
    /// Byte offset of `slot`.
    #[inline(always)]
    #[must_use]
    pub const fn offset(&self, slot: Slot) -> usize {
        slot.0 as usize * DESC_SIZE
    }
    /// Byte offset of `slot`'s address shadow.
    #[inline(always)]
    const fn shadow_offset(&self, slot: Slot) -> usize {
        shadow_offset(self.size, slot.0)
    }
    #[inline(always)]
    const fn opts1_offset(&self) -> usize {
        match self.opts.layout {
            RxLayout::Default => OPTS1_OFFSET,
            RxLayout::Rss => RSS_OPTS1_OFFSET,
        }
    }

    /// `rtl8169_alloc_rx_data()` + `rtl8169_mark_to_asic()`: keep `addr` in
    /// the shadow (`rx_buf_dma_addr[index] = mapping`), write it and
    /// `opts2 = 0` to the descriptor, fence, then hand `slot` to the device
    /// with `DescOwn | RingEnd? | R8169_RX_BUF_SIZE`.
    #[inline]
    pub fn post<B: Barrier + ?Sized>(&mut self, hal: &B, slot: Slot, addr: BusAddr) {
        let base = self.offset(slot);
        let ring_end = slot.0 == self.size - 1;
        let shadow = self.shadow_offset(slot);
        self.buf.write_u64_le(shadow, addr.0);
        // The device never reads the shadow, but it is in memory the
        // caller mapped for it: keep the CPU and device views one (a no-op
        // on coherent memory).
        self.buf.sync_for_device(shadow, SHADOW_SIZE);
        match self.opts.layout {
            RxLayout::Default => {
                // Everything but opts1 first (the read form has OWN in it;
                // write it in two steps so the fence sits between).
                let d = rx_read_desc(addr.0, ring_end);
                self.buf
                    .write_bytes(base + OPTS2_OFFSET, &d[OPTS2_OFFSET..]);
                self.buf
                    .sync_for_device(base + OPTS2_OFFSET, DESC_SIZE - OPTS2_OFFSET);
                hal.fence(Fence::DmaWrite);
                self.buf
                    .write_u32_le(base + OPTS1_OFFSET, rx_to_asic_opts1(ring_end));
                self.buf.sync_for_device(base + OPTS1_OFFSET, 4);
            }
            RxLayout::Rss => {
                let d = rx_read_desc_rss(addr.0, ring_end);
                self.buf.write_bytes(base, &d[..RSS_OPTS1_OFFSET]);
                self.buf.sync_for_device(base, RSS_OPTS1_OFFSET);
                hal.fence(Fence::DmaWrite);
                self.buf
                    .write_u32_le(base + RSS_OPTS1_OFFSET, rx_to_asic_opts1(ring_end));
                self.buf.sync_for_device(base + RSS_OPTS1_OFFSET, 4);
            }
        }
    }

    /// `rtl8169_rx_fill()`: post `addrs` to slots 0, 1, 2, ... Returns how
    /// many were posted (stops at the ring size).
    #[inline]
    pub fn fill<B: Barrier + ?Sized>(
        &mut self,
        hal: &B,
        addrs: impl Iterator<Item = BusAddr>,
    ) -> u32 {
        let mut n = 0;
        for (i, addr) in addrs.enumerate() {
            if i as u32 >= self.size {
                break;
            }
            self.post(hal, Slot(i as u32), addr);
            n += 1;
        }
        // The last `DescOwn` store must be visible before whatever register
        // write follows (in Linux the `writel()`s of `rtl_hw_start()` order
        // it; a pure driver issues the barrier itself).
        hal.fence(Fence::DmaWrite);
        n
    }

    /// The buffer address last posted at `slot`, from the shadow
    /// (`ring->rx_buf_dma_addr[entry]`): right in both layouts, also after
    /// the RSS write-back overwrote the descriptor's copy.
    #[inline]
    #[must_use]
    pub fn addr_at(&self, slot: Slot) -> BusAddr {
        let at = self.shadow_offset(slot);
        // The device never writes the shadow, but it lives in memory mapped
        // for the device: read it through the CPU's view (a no-op on
        // coherent memory).
        self.buf.sync_for_cpu(at, SHADOW_SIZE);
        BusAddr(self.buf.read_u64_le(at))
    }

    /// Is the descriptor at `cur_rx` released by the device (`DescOwn`
    /// clear)? One 32-bit load and a compare.
    #[inline(always)]
    #[must_use]
    pub fn has_pending(&self) -> bool {
        let off = self.offset(Slot(self.cur)) + self.opts1_offset();
        self.buf.sync_for_cpu(off, 4);
        self.buf.read_u32_le(off) & desc::OWN == 0
    }

    /// `rtl_rx()`'s loop body for one descriptor: if the device released
    /// `cur_rx`, decode it, advance `cur_rx` and return it. The caller
    /// re-posts the slot's buffer (or another) with [`post`](Self::post);
    /// until then the device stalls when it reaches the slot.
    #[inline]
    pub fn receive<B: Barrier + ?Sized>(&mut self, hal: &B) -> Option<Rx> {
        if !self.has_pending() {
            return None;
        }
        hal.fence(Fence::DmaRead);
        let slot = Slot(self.cur);
        let base = self.offset(slot);
        self.buf.sync_for_cpu(base, DESC_SIZE);
        let mut d = [0u8; DESC_SIZE];
        self.buf.read_bytes(base, &mut d);
        self.cur = if self.cur + 1 == self.size {
            0
        } else {
            self.cur + 1
        };
        let o = self.opts;
        let (verdict, status, opts2, rss_hash) = match o.layout {
            RxLayout::Default => {
                let status = le32(&d, OPTS1_OFFSET);
                (
                    rx_verdict(status, o.rx_all, o.rx_fcs),
                    status,
                    le32(&d, OPTS2_OFFSET),
                    None,
                )
            }
            RxLayout::Rss => {
                let status = le32(&d, RSS_OPTS1_OFFSET);
                let hash = if o.rx_hash {
                    rss::rx_hash(le32(&d, RSS_INFO_OFFSET), le32(&d, RSS_RESULT_OFFSET))
                } else {
                    None
                };
                (
                    rx_verdict_rss(status, o.rx_all, o.rx_fcs),
                    status,
                    le32(&d, RSS_OPTS2_OFFSET),
                    hash,
                )
            }
        };
        Some(Rx {
            slot,
            verdict,
            status,
            vlan: rx_vlan(opts2),
            rss_hash,
        })
    }

    /// `rtl8169_rx_desc_reset()` + `rtl8169_init_ring_indexes()`: after a
    /// chip reset the device starts at descriptor 0 again, so re-mark every
    /// slot to the device with the address in the shadow (the RSS
    /// write-back overwrote the descriptor's) and set `cur_rx = 0`.
    pub fn reset_descriptors<B: Barrier + ?Sized>(&mut self, hal: &B) {
        for i in 0..self.size {
            let slot = Slot(i);
            let addr = self.addr_at(slot);
            self.post(hal, slot, addr);
        }
        // As in `fill`: order the last `DescOwn` store before the
        // `rtl_hw_start()` register writes that restart the receiver.
        hal.fence(Fence::DmaWrite);
        self.cur = 0;
    }

    /// The descriptor memory (tests, models).
    pub fn buffer(&self) -> &D {
        &self.buf
    }
    /// Mutable descriptor memory (a test device writes completions through it).
    pub fn buffer_mut(&mut self) -> &mut D {
        &mut self.buf
    }
    /// Give the descriptor memory back (the caller's teardown).
    pub fn into_buffer(self) -> D {
        self.buf
    }
}

/// Where slot `slot`'s address shadow sits in a ring of `count`: after the
/// `count` descriptors, 8 bytes a slot.
#[inline(always)]
#[must_use]
pub(crate) const fn shadow_offset(count: u32, slot: u32) -> usize {
    count as usize * DESC_SIZE + slot as usize * SHADOW_SIZE
}

/// `rtl_rx()`'s decision for the RSS layout (`rtl8169_check_rx_desc_error()`'s
/// RSS branch, `rtl8169_rx_csum()`'s RSS branch; "The RTL8127 RSS descriptor
/// layout does not have an RxRWT bit").
#[must_use]
pub const fn rx_verdict_rss(status: u32, rx_all: bool, rx_fcs: bool) -> RxVerdict {
    if status & bits::RES != 0 {
        let length_error = status & bits::RUNT != 0;
        let crc_error = status & bits::CRC != 0;
        if !rx_all || !(length_error || crc_error) {
            return RxVerdict::Error {
                length_error,
                crc_error,
            };
        }
    }
    let mut pkt_size = status & 0x3fff;
    if pkt_size < crate::wire::rx::MIN_PKT_SIZE {
        return RxVerdict::TooShort;
    }
    if !rx_fcs {
        pkt_size -= 4;
    }
    if status & (desc::FS | desc::LS) != desc::FS | desc::LS {
        return RxVerdict::Fragmented;
    }
    RxVerdict::Deliver {
        len: pkt_size as u16,
        checksum: rx_checksum_rss(status),
    }
}

#[cfg(test)]
#[allow(clippy::decimal_bitwise_operands, clippy::needless_range_loop)]
mod tests {
    use super::*;
    use crate::rss::HashType;
    use crate::wire::rx::{RxChecksum, RxDesc, RxStatus};
    use hw::NopHal;
    use hw::dma::HostDma;
    use std::vec;
    use std::vec::Vec;

    type TestHal = NopHal;

    fn queue(count: u32, opts: RxOptions) -> RxQueue<HostDma<Vec<u8>>> {
        RxQueue::new(
            HostDma::new(
                vec![0xffu8; RxQueue::<HostDma<Vec<u8>>>::bytes(count)],
                BusAddr(0x10_0000),
            ),
            count,
            opts,
        )
        .unwrap()
    }

    fn complete(q: &mut RxQueue<HostDma<Vec<u8>>>, slot: u32, opts1: u32, opts2: u32) {
        let base = slot as usize * 16;
        let b = q.buffer_mut().bytes_mut();
        b[base..base + 4].copy_from_slice(&opts1.to_le_bytes());
        b[base + 4..base + 8].copy_from_slice(&opts2.to_le_bytes());
    }

    #[test]
    fn fill_receive_repost_cycle() {
        let hal = TestHal::new();
        let mut q = queue(4, RxOptions::default());
        // new(): zeroed, last slot EOR without OWN.
        assert_eq!(
            RxDesc::decode(&q.buffer().bytes()[48..64].try_into().unwrap()).opts1,
            desc::EOR
        );
        assert!(q.has_pending(), "an unposted slot reads as released");
        let bufs: Vec<BusAddr> = (0..4).map(|i| BusAddr(0x20_0000 + i * 0x4000)).collect();
        assert_eq!(q.fill(&hal, bufs.iter().copied()), 4);
        assert!(!q.has_pending());
        for i in 0..4 {
            let d = RxDesc::decode(&q.buffer().bytes()[i * 16..i * 16 + 16].try_into().unwrap());
            assert_eq!(d.opts1, rx_to_asic_opts1(i == 3));
            assert_eq!(d.addr, bufs[i].0);
            assert_eq!(d.opts2, 0);
        }
        assert_eq!(q.receive(&hal), None);
        // The device completes slot 0: a 64-byte TCP frame with a VLAN tag.
        complete(
            &mut q,
            0,
            desc::FS | desc::LS | RxStatus::PROTO_TCP | 64,
            0x1_2301,
        );
        let r = q.receive(&hal).unwrap();
        assert_eq!(r.slot, Slot(0));
        assert_eq!(
            r.verdict,
            RxVerdict::Deliver {
                len: 60,
                checksum: RxChecksum::Good
            }
        );
        assert_eq!(r.vlan, Some(0x0123));
        assert_eq!(q.cur(), Slot(1));
        assert_eq!(q.addr_at(Slot(0)), bufs[0]);
        q.post(&hal, Slot(0), bufs[0]);
        assert_eq!(
            RxDesc::decode(&q.buffer().bytes()[..16].try_into().unwrap()).opts1,
            rx_to_asic_opts1(false)
        );
        assert_eq!(q.receive(&hal), None);
        // Wrap: complete 1, 2, 3 then 0 again.
        for i in 1..4 {
            complete(&mut q, i, desc::FS | desc::LS | 100, 0);
            assert_eq!(q.receive(&hal).unwrap().slot, Slot(i));
            q.post(&hal, Slot(i), bufs[i as usize]);
        }
        assert_eq!(q.cur(), Slot(0));
        // A fragment and an error.
        complete(&mut q, 0, desc::FS | 100, 0);
        assert_eq!(q.receive(&hal).unwrap().verdict, RxVerdict::Fragmented);
        complete(
            &mut q,
            1,
            desc::FS | desc::LS | (1 << 21) | (1 << 19) | 100,
            0,
        );
        assert!(matches!(
            q.receive(&hal).unwrap().verdict,
            RxVerdict::Error {
                crc_error: true,
                ..
            }
        ));
        // reset_descriptors: every slot back to the device, cur back to 0.
        q.reset_descriptors(&hal);
        assert_eq!(q.cur(), Slot(0));
        assert!(!q.has_pending());
        for i in 0..4 {
            let d = RxDesc::decode(&q.buffer().bytes()[i * 16..i * 16 + 16].try_into().unwrap());
            assert_eq!(d.opts1, rx_to_asic_opts1(i == 3));
            assert_eq!(d.addr, bufs[i].0);
        }
    }

    #[test]
    fn rss_layout() {
        let hal = TestHal::new();
        let mut q = queue(
            2,
            RxOptions {
                layout: RxLayout::Rss,
                rx_hash: true,
                ..RxOptions::default()
            },
        );
        q.fill(&hal, [BusAddr(0x1000), BusAddr(0x2000)].into_iter());
        let b = q.buffer().bytes();
        assert_eq!(
            u32::from_le_bytes(b[12..16].try_into().unwrap()),
            rx_to_asic_opts1(false)
        );
        assert_eq!(
            u32::from_le_bytes(b[28..32].try_into().unwrap()),
            rx_to_asic_opts1(true)
        );
        assert_eq!(q.addr_at(Slot(1)), BusAddr(0x2000));
        // Device writes rss_info/rss_result over the address, opts1 at 12.
        let bm = q.buffer_mut().bytes_mut();
        bm[0..4].copy_from_slice(&(bits::INFO_IPV4 | bits::INFO_TCP).to_le_bytes());
        bm[4..8].copy_from_slice(&0xdead_beefu32.to_le_bytes());
        bm[8..12].copy_from_slice(&0u32.to_le_bytes());
        bm[12..16].copy_from_slice(&(desc::FS | desc::LS | bits::TCPT | 80).to_le_bytes());
        let r = q.receive(&hal).unwrap();
        assert_eq!(
            r.rss_hash,
            Some(RxHash {
                value: 0xdead_beef,
                kind: HashType::L4
            })
        );
        // The write-back overwrote slot 0's address; the shadow still has
        // it, and a reset re-posts it (Linux `rx_buf_dma_addr[]`,
        // `rtl8169_rx_desc_reset()`). Regression: `reset_descriptors` used
        // to re-post the descriptor's own (overwritten) address.
        assert_eq!(q.addr_at(Slot(0)), BusAddr(0x1000));
        q.reset_descriptors(&hal);
        let b = q.buffer().bytes();
        assert_eq!(u64::from_le_bytes(b[0..8].try_into().unwrap()), 0x1000);
        assert_eq!(u64::from_le_bytes(b[16..24].try_into().unwrap()), 0x2000);
        assert_eq!(
            u32::from_le_bytes(b[12..16].try_into().unwrap()),
            rx_to_asic_opts1(false)
        );
        // Without NETIF_F_RXHASH there is no hash.
        q.set_options(RxOptions {
            rx_hash: false,
            ..q.options()
        });
        let bm = q.buffer_mut().bytes_mut();
        bm[0..4].copy_from_slice(&bits::INFO_IPV4.to_le_bytes());
        bm[12..16].copy_from_slice(&(desc::FS | desc::LS | 80).to_le_bytes());
        assert_eq!(q.receive(&hal).unwrap().rss_hash, None);
        assert_eq!(
            r.verdict,
            RxVerdict::Deliver {
                len: 76,
                checksum: RxChecksum::Good
            }
        );
        assert_eq!(
            rx_verdict_rss(
                desc::FS | desc::LS | bits::RES | bits::CRC | 80,
                true,
                false
            ),
            RxVerdict::Deliver {
                len: 76,
                checksum: RxChecksum::None
            }
        );
        assert!(matches!(
            rx_verdict_rss(desc::FS | desc::LS | bits::RES | 80, true, false),
            RxVerdict::Error { .. }
        ));
        assert_eq!(
            rx_verdict_rss(desc::FS | 80, false, false),
            RxVerdict::Fragmented
        );
        assert_eq!(
            rx_verdict_rss(desc::FS | desc::LS | 10, false, false),
            RxVerdict::TooShort
        );
    }

    #[test]
    fn rejects_bad_rings() {
        let r = RxQueue::new(
            HostDma::new(vec![0u8; 32], BusAddr(0x1000)),
            2,
            RxOptions::default(),
        );
        assert!(matches!(
            r.err(),
            Some(Error::Invalid(Invalid::BufferTooSmall {
                need: 48,
                have: 32
            }))
        ));
        let r = RxQueue::new(
            HostDma::new(vec![0u8; 64], BusAddr(0x1010)),
            2,
            RxOptions::default(),
        );
        assert!(matches!(
            r.err(),
            Some(Error::Invalid(Invalid::BufferMisaligned { align: 256 }))
        ));
        let r = RxQueue::new(
            HostDma::new(vec![0u8; 64], BusAddr(0x1000)),
            1,
            RxOptions::default(),
        );
        assert!(matches!(
            r.err(),
            Some(Error::Invalid(Invalid::RingSize(1)))
        ));
    }
}
