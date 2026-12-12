//! The RX ring (`rx.c`: `iwl_pcie_rxmq_restock()`, `iwl_pcie_rxsq_restock()`,
//! `iwl_pcie_rxq_inc_wr_ptr()`, `iwl_pcie_rx_handle()`,
//! `iwl_pcie_get_rxb()`, `iwl_pcie_rx_handle_rb()`).
//!
//! Two buffers, both the caller's:
//!
//! * `rings`: the free ring (`size` free descriptors), the used ring
//!   (`size` completion descriptors, 4 KiB aligned within the buffer; none
//!   on the single-queue RX of 7000/8000) and the status word, laid out by
//!   [`RxQueue::rings_bytes`];
//! * `pool`: `rbs` receive buffers of the configured [`RbSize`]; RB *v*
//!   (1-based, the "vid" the device echoes) is at `(v − 1) × rb_size`.
//!
//! Linux's page allocator and its `rx_free`/`rx_used` lists are replaced by
//! a fixed pool: an RB the driver has handed back to its owner is re-posted
//! at once, in the order it was consumed, which is the order Linux's
//! restock writes when no page is stolen. The packets in an RB are lent to
//! a closure for the duration of the poll; the caller copies what it keeps.
//!
//! The single-queue RX has no used ring: the RB at a closed slot is the
//! one the host posted there (Linux keeps `rxq->queue[i]`). The free
//! descriptor the host wrote at that slot is that record: it is read back
//! and must name an RB of the pool the device holds.
//!
//! ## Memory ordering
//!
//! [`RxQueue::poll`] reads the status word, issues [`Fence::DmaRead`]
//! (`dma_rmb()`: "Order the read of the write pointer before any read of
//! the completion descriptors and of the RB contents"), and syncs each
//! descriptor and RB for the CPU before reading it. Re-posting writes the
//! free descriptors, syncs them, and issues [`Fence::DmaWrite`] before the
//! write-index register.

use hw::{Barrier, ByteSource, DmaBuffer, Fence, Mmio};

use crate::error::{Error, Fault, Invalid};
use crate::family::RxFormat;
use crate::regs::{
    FH_RSCSR_CHNL0_WPTR, HBUS_TARG_WRPTR, RFH_Q0_FRBDCB_WIDX_TRG, RX_QUEUE_SIZE,
    hbus_targ_wrptr_rx_q,
};
use crate::wire::cmd::{
    FH_RSCSR_FRAME_INVALID, PacketHeader, RX_PACKET_HEADER_LEN, next_packet_offset,
};
use crate::wire::rx::{RbSize, closed_count, legacy_desc_vid, write_actual};

/// The most RBs a queue tracks (the 12-bit vid space).
pub const MAX_RBS: usize = 4095;
const OWNED_WORDS: usize = 128;

/// How the free-ring write index reaches the device
/// (`iwl_pcie_rxq_inc_wr_ptr()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxDoorbell {
    /// `RFH_Q_FRBDCB_WIDX_TRG(q)` (9000, 22000, AX210).
    Rfh,
    /// `HBUS_TARG_WRPTR` with `HBUS_TARG_WRPTR_RX_Q(q)` (Bz and later).
    Hbus,
    /// `FH_RSCSR_CHNL0_WPTR` (the single queue of 7000/8000).
    Fh,
}

/// One packet of a filled RB, lent to the poll closure.
#[derive(Debug, Clone, Copy)]
pub struct Packet<'a, D> {
    /// The packet's header.
    pub hdr: PacketHeader,
    /// The RX queue it arrived on.
    pub rxq: u8,
    buf: &'a D,
    offset: usize,
    len: usize,
}

impl<D: DmaBuffer> Packet<'_, D> {
    /// The payload length (after the 4-byte `struct iwl_cmd_header`).
    #[must_use]
    pub const fn payload_len(&self) -> usize {
        self.len
    }
    /// Copy the payload (up to `out.len()` bytes) into `out`; returns how
    /// many bytes were copied.
    pub fn copy_payload(&self, out: &mut [u8]) -> usize {
        let n = self.len.min(out.len());
        self.buf.read_bytes(self.offset, &mut out[..n]);
        n
    }
}

impl<D: DmaBuffer> ByteSource for Packet<'_, D> {
    fn len(&self) -> usize {
        self.len
    }
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        self.buf.read_bytes(self.offset + offset, dst);
    }
}

/// What one [`RxQueue::poll`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Polled {
    /// RBs consumed (and re-posted).
    pub rbs: u32,
    /// Packets lent to the closure.
    pub packets: u32,
    /// RBs dropped because they were fragments of a multi-RB packet
    /// (Linux discards those too).
    pub fragments: u32,
}

/// A multi-queue RX ring and its RB pool.
#[derive(Debug)]
pub struct RxQueue<D> {
    rings: D,
    pool: D,
    format: RxFormat,
    id: u8,
    size: u32,
    rbs: u16,
    rb_size: RbSize,
    read: u32,
    write: u32,
    write_actual: u32,
    next_is_fragment: bool,
    unfenced: bool,
    owned: [u32; OWNED_WORDS],
}

impl<D: DmaBuffer> RxQueue<D> {
    /// Offset of the used ring in the `rings` buffer.
    #[must_use]
    pub const fn used_offset(format: RxFormat, size: u32) -> usize {
        (size as usize * format.free_desc_size()).next_multiple_of(4096)
    }
    /// Offset of the status word in the `rings` buffer.
    #[must_use]
    pub const fn status_offset(format: RxFormat, size: u32) -> usize {
        let used = if format.has_used_ring() {
            size as usize * format.used_desc_size()
        } else {
            0
        };
        (Self::used_offset(format, size) + used).next_multiple_of(64)
    }
    /// Bytes of `rings` buffer a queue of `size` entries needs.
    #[must_use]
    pub const fn rings_bytes(format: RxFormat, size: u32) -> usize {
        Self::status_offset(format, size) + format.status_size()
    }
    /// Bytes of pool `rbs` buffers of `rb_size` need.
    #[must_use]
    pub const fn pool_bytes(rbs: u16, rb_size: RbSize) -> usize {
        rbs as usize * rb_size.bytes()
    }

    /// An RX queue `id` of `size` entries (a power of two, 8..=4096;
    /// `RX_QUEUE_SIZE`, 256, for the single queue of 7000/8000, which also
    /// cannot take 2K RBs) in `format`, with `rbs` receive buffers
    /// (8..`size`) of `rb_size` in `pool`. Touches no memory:
    /// [`reset`](Self::reset) prepares it.
    pub fn new(
        rings: D,
        pool: D,
        format: RxFormat,
        id: u8,
        size: u32,
        rbs: u16,
        rb_size: RbSize,
    ) -> Result<Self, Error> {
        if matches!(format, RxFormat::Legacy) {
            if size != RX_QUEUE_SIZE {
                return Err(Invalid::QueueSize {
                    size,
                    min: RX_QUEUE_SIZE,
                    max: RX_QUEUE_SIZE,
                }
                .into());
            }
            if rb_size == RbSize::K2 {
                return Err(Invalid::State.into());
            }
        }
        if !size.is_power_of_two() || !(8..=4096).contains(&size) {
            return Err(Invalid::QueueSize {
                size,
                min: 8,
                max: 4096,
            }
            .into());
        }
        if !(8..size).contains(&u32::from(rbs)) || usize::from(rbs) > MAX_RBS {
            return Err(Invalid::QueueSize {
                size: u32::from(rbs),
                min: 8,
                max: size - 1,
            }
            .into());
        }
        let need = Self::rings_bytes(format, size);
        if rings.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: rings.len(),
            }
            .into());
        }
        if !rings.bus_addr().is_aligned(4096) {
            return Err(Invalid::BufferMisaligned { align: 4096 }.into());
        }
        let need = Self::pool_bytes(rbs, rb_size);
        if pool.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: pool.len(),
            }
            .into());
        }
        let align = format.rb_align().max(rb_size.bytes() as u64).min(4096);
        if !pool.bus_addr().is_aligned(align) {
            return Err(Invalid::BufferMisaligned { align }.into());
        }
        Ok(Self {
            rings,
            pool,
            format,
            id,
            size,
            rbs,
            rb_size,
            read: 0,
            write: 0,
            write_actual: 0,
            next_is_fragment: false,
            unfenced: false,
            owned: [0; OWNED_WORDS],
        })
    }

    /// The queue id.
    #[must_use]
    pub const fn id(&self) -> u8 {
        self.id
    }
    /// Entries.
    #[must_use]
    pub const fn size(&self) -> u32 {
        self.size
    }
    /// RBs in the pool.
    #[must_use]
    pub const fn rbs(&self) -> u16 {
        self.rbs
    }
    /// The RB size.
    #[must_use]
    pub const fn rb_size(&self) -> RbSize {
        self.rb_size
    }
    /// The descriptor format.
    #[must_use]
    pub const fn format(&self) -> RxFormat {
        self.format
    }
    /// The RB pool's bus address.
    #[must_use]
    pub fn pool_addr(&self) -> u64 {
        self.pool.bus_addr().0
    }
    /// `bd_dma`: the free ring.
    #[must_use]
    pub fn free_addr(&self) -> u64 {
        self.rings.bus_addr().0
    }
    /// `used_bd_dma`: the used ring.
    #[must_use]
    pub fn used_addr(&self) -> u64 {
        self.rings.bus_addr().0 + Self::used_offset(self.format, self.size) as u64
    }
    /// `rb_stts_dma`: the status word.
    #[must_use]
    pub fn status_addr(&self) -> u64 {
        self.rings.bus_addr().0 + Self::status_offset(self.format, self.size) as u64
    }
    /// `(read, write, write_actual)`.
    #[must_use]
    pub const fn indices(&self) -> (u32, u32, u32) {
        (self.read, self.write, self.write_actual)
    }
    /// RBs the device holds.
    #[must_use]
    pub fn posted(&self) -> u32 {
        self.owned.iter().map(|w| w.count_ones()).sum()
    }

    /// `_iwl_pcie_rx_init()` for this queue: indices to 0, the rings and
    /// status zeroed (and published), every RB back with the driver. The
    /// device is not told anything: on gen2 the firmware configures the
    /// RFH from the context info, and [`restock`](Self::restock) runs at
    /// the ALIVE interrupt.
    pub fn reset(&mut self) {
        self.read = 0;
        self.write = 0;
        self.write_actual = 0;
        self.next_is_fragment = false;
        self.owned = [0; OWNED_WORDS];
        let len = Self::rings_bytes(self.format, self.size);
        self.rings.zero(0, len);
        self.rings.sync_for_device(0, len);
    }

    fn is_owned(&self, vid: u16) -> bool {
        let v = usize::from(vid);
        self.owned[v / 32] & (1 << (v % 32)) != 0
    }
    fn set_owned(&mut self, vid: u16, on: bool) {
        let v = usize::from(vid);
        if on {
            self.owned[v / 32] |= 1 << (v % 32);
        } else {
            self.owned[v / 32] &= !(1 << (v % 32));
        }
    }

    fn rb_offset(&self, vid: u16) -> usize {
        (usize::from(vid) - 1) * self.rb_size.bytes()
    }

    /// `iwl_pcie_restock_bd()` at the write index, then advance it.
    fn post(&mut self, vid: u16) {
        let addr = self.pool.bus_addr().0 + self.rb_offset(vid) as u64;
        let (d, n) = self.format.free_desc(addr, vid);
        let off = self.write as usize * self.format.free_desc_size();
        self.rings.write_bytes(off, &d[..n]);
        self.rings.sync_for_device(off, n);
        self.unfenced = true;
        self.set_owned(vid, true);
        self.write = (self.write + 1) & (self.size - 1);
    }

    /// `iwl_pcie_rxq_inc_wr_ptr()`, if the rounded write index moved: fence,
    /// then the queue's write-index register.
    ///
    /// Descriptors written but not yet covered by the rounded index are
    /// fenced too, so no later register write (an ordered one such as
    /// `CSR_GP_CNTRL`) can overtake them.
    fn publish<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, regs: &M, door: RxDoorbell) {
        let actual = write_actual(self.write);
        if actual == self.write_actual {
            if core::mem::take(&mut self.unfenced) {
                b.fence(Fence::DmaWrite);
            }
            return;
        }
        self.write_actual = actual;
        self.unfenced = false;
        b.fence(Fence::DmaWrite);
        match door {
            RxDoorbell::Rfh => {
                regs.write(RFH_Q0_FRBDCB_WIDX_TRG.at(usize::from(self.id), 4), actual);
            }
            RxDoorbell::Hbus => regs.write(
                HBUS_TARG_WRPTR,
                actual | hbus_targ_wrptr_rx_q(u32::from(self.id)),
            ),
            RxDoorbell::Fh => regs.write(FH_RSCSR_CHNL0_WPTR, actual),
        }
    }

    /// `iwl_pcie_rxmq_restock()` / `iwl_pcie_rxsq_restock()`: post every RB
    /// the driver holds, then tell the device (Linux does this at the ALIVE
    /// interrupt on gen2, "since firmware configured the RFH", and right
    /// after configuring the RX DMA before).
    pub fn restock<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, regs: &M, door: RxDoorbell) {
        for vid in 1..=self.rbs {
            if !self.is_owned(vid) {
                self.post(vid);
            }
        }
        self.publish(b, regs, door);
    }

    /// Does the status word say there is something to take? One status
    /// read, no side effect.
    #[must_use]
    pub fn has_pending(&self) -> bool {
        let off = Self::status_offset(self.format, self.size);
        self.rings.sync_for_cpu(off, 2);
        let mut s = [0u8; 2];
        self.rings.read_bytes(off, &mut s);
        closed_count(self.read, u32::from(self.format.closed_rb(&s)), self.size) != 0
    }

    /// `iwl_pcie_rx_handle()`: take every RB the device has closed, lend
    /// each packet in it to `f`, re-post the RB, then publish the free
    /// ring. Never waits.
    ///
    /// An RB id the device does not hold ends the poll with
    /// [`Fault::BadRb`] (Linux: "Invalid rxb from HW" and a forced NMI).
    #[allow(clippy::many_single_char_names)]
    pub fn poll<B, M, F>(
        &mut self,
        b: &B,
        regs: &M,
        door: RxDoorbell,
        mut f: F,
    ) -> Result<Polled, Error>
    where
        B: Barrier + ?Sized,
        M: Mmio,
        F: FnMut(Packet<'_, D>),
    {
        let st = Self::status_offset(self.format, self.size);
        let ss = self.format.status_size();
        self.rings.sync_for_cpu(st, ss);
        let mut s = [0u8; 2];
        self.rings.read_bytes(st, &mut s);
        if s == [0xff, 0xff] {
            // An all-ones status (a vanished device behind an IOMMU that
            // returns ones) is not a ring index.
            return Err(Error::Gone);
        }
        let closed = u32::from(self.format.closed_rb(&s)) & (self.size - 1);
        let mut polled = Polled::default();
        if closed == self.read {
            return Ok(polled);
        }
        b.fence(Fence::DmaRead);
        let used = Self::used_offset(self.format, self.size);
        let usz = self.format.used_desc_size();
        let mut r = Ok(());
        while self.read != closed {
            let (vid, join) = if self.format.has_used_ring() {
                let off = used + self.read as usize * usz;
                self.rings.sync_for_cpu(off, usz);
                let mut d = [0u8; 32];
                self.rings.read_bytes(off, &mut d[..usz]);
                self.format.used_desc(&d[..usz])
            } else {
                // The single queue: the RB the host posted at this slot.
                let off = self.read as usize * self.format.free_desc_size();
                self.rings.sync_for_cpu(off, 4);
                let desc = self.rings.read_u32_le(off);
                let pool = self.pool.bus_addr().0;
                (
                    legacy_desc_vid(desc, pool, self.rb_size.bytes(), self.rbs).unwrap_or(0),
                    false,
                )
            };
            if vid == 0 || vid > self.rbs || !self.is_owned(vid) {
                r = Err(Fault::BadRb(vid).into());
                break;
            }
            self.set_owned(vid, false);
            if join || self.next_is_fragment {
                self.next_is_fragment = join;
                polled.fragments += 1;
            } else {
                polled.packets += self.lend(vid, &mut f);
            }
            polled.rbs += 1;
            self.read = (self.read + 1) & (self.size - 1);
            self.post(vid);
        }
        self.publish(b, regs, door);
        r.map(|()| polled)
    }

    /// `iwl_pcie_rx_handle_rb()`: walk the packets of RB `vid`.
    fn lend<F: FnMut(Packet<'_, D>)>(&self, vid: u16, f: &mut F) -> u32 {
        let base = self.rb_offset(vid);
        let max = self.rb_size.bytes();
        self.pool.sync_for_cpu(base, max);
        let mut offset = 0usize;
        let mut n = 0;
        // linux: while (offset + sizeof(u32) + sizeof(struct iwl_cmd_header) < max_len)
        while offset + RX_PACKET_HEADER_LEN < max {
            let mut h = [0u8; RX_PACKET_HEADER_LEN];
            self.pool.read_bytes(base + offset, &mut h);
            let hdr = PacketHeader::decode(h);
            if hdr.len_n_flags == FH_RSCSR_FRAME_INVALID {
                break;
            }
            let len = hdr.len() as usize + 4;
            let next = next_packet_offset(offset, hdr.len());
            // linux: "check that what the device tells us made sense"
            if len < RX_PACKET_HEADER_LEN || offset + len > max {
                break;
            }
            f(Packet {
                hdr,
                rxq: self.id,
                buf: &self.pool,
                offset: base + offset + RX_PACKET_HEADER_LEN,
                len: len - RX_PACKET_HEADER_LEN,
            });
            n += 1;
            if self.format.one_packet_per_rb() {
                break;
            }
            offset = next;
        }
        n
    }

    /// Give the rings and pool buffers back.
    pub fn into_buffers(self) -> (D, D) {
        (self.rings, self.pool)
    }
    /// The rings buffer (a model in a test writes completions through it).
    pub fn rings_mut(&mut self) -> &mut D {
        &mut self.rings
    }
    /// The pool buffer.
    pub fn pool_mut(&mut self) -> &mut D {
        &mut self.pool
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::cmd::Seq;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use std::vec;
    use std::vec::Vec;

    type Q = RxQueue<HostDma<Vec<u8>>>;

    fn q(format: RxFormat) -> Q {
        let size = 16;
        let rbs = 15;
        let mut q = RxQueue::new(
            HostDma::new(vec![0; Q::rings_bytes(format, size)], BusAddr(0x10_0000)),
            HostDma::new(vec![0; Q::pool_bytes(rbs, RbSize::K4)], BusAddr(0x80_0000)),
            format,
            0,
            size,
            rbs,
            RbSize::K4,
        )
        .unwrap();
        q.reset();
        q
    }

    /// The device side: fill the RB at free slot `slot` with packets and
    /// close it.
    fn device_fill(q: &mut Q, slot: u32, closed: u32, packets: &[(u8, &[u8])]) {
        let f = q.format();
        let fd = f.free_desc_size();
        let mut d = [0u8; 16];
        q.rings_mut().read_bytes(slot as usize * fd, &mut d[..fd]);
        let (vid, addr) = match f {
            RxFormat::Mq => {
                let w = u64::from_le_bytes(d[..8].try_into().unwrap());
                ((w & 0xfff) as u16, w & !0xfff)
            }
            _ => (
                u16::from_le_bytes([d[0], d[1]]),
                u64::from_le_bytes(d[8..16].try_into().unwrap()),
            ),
        };
        let base = (addr - 0x80_0000) as usize;
        let mut off = 0;
        for (op, body) in packets {
            let h = PacketHeader {
                len_n_flags: body.len() as u32 + 4,
                opcode: *op,
                group: 0,
                seq: Seq(0x8000),
            };
            q.pool_mut().write_bytes(base + off, &h.encode());
            q.pool_mut().write_bytes(base + off + 8, body);
            off = next_packet_offset(off, body.len() as u32 + 4);
        }
        if off + 4 <= 4096 {
            q.pool_mut()
                .write_bytes(base + off, &FH_RSCSR_FRAME_INVALID.to_le_bytes());
        }
        let uo = Q::used_offset(f, 16) + slot as usize * f.used_desc_size();
        let e = f.encode_used(vid, false);
        q.rings_mut().write_bytes(uo, &e[..f.used_desc_size()]);
        let so = Q::status_offset(f, 16);
        q.rings_mut()
            .write_bytes(so, &(closed as u16).to_le_bytes());
    }

    #[test]
    fn restock_then_receive() {
        for f in [RxFormat::Mq, RxFormat::Td, RxFormat::TdBz] {
            let hal = NopHal::new();
            let mmio = ArrayMmio::<0x800>::new();
            let mut q = q(f);
            q.restock(&hal, &mmio, RxDoorbell::Rfh);
            assert_eq!(q.posted(), 15);
            assert_eq!(q.indices(), (0, 15, 8));
            assert_eq!(mmio.word(0x1c80), 8);
            assert!(!q.has_pending());
            device_fill(&mut q, 0, 1, &[(0x10, &[1, 2, 3]), (0x11, &[4; 70])]);
            assert!(q.has_pending());
            let mut got = Vec::new();
            let p = q
                .poll(&hal, &mmio, RxDoorbell::Rfh, |pk| {
                    let mut b = vec![0u8; pk.payload_len()];
                    pk.copy_payload(&mut b);
                    got.push((pk.hdr.opcode, b));
                })
                .unwrap();
            let want_packets = if f.one_packet_per_rb() { 1 } else { 2 };
            assert_eq!(p.packets, want_packets);
            assert_eq!(got[0], (0x10, vec![1, 2, 3]));
            assert_eq!(q.indices(), (1, 0, 0));
            assert_eq!(q.posted(), 15);
            // A vid the device does not hold.
            let uo = Q::used_offset(f, 16) + f.used_desc_size();
            let e = f.encode_used(15, false);
            q.rings_mut().write_bytes(uo, &e[..f.used_desc_size()]);
            q.rings_mut()
                .write_bytes(Q::status_offset(f, 16), &2u16.to_le_bytes());
            // vid 15 is posted (owned by the device): it is accepted once.
            assert!(q.poll(&hal, &mmio, RxDoorbell::Rfh, |_| {}).is_ok());
            q.rings_mut().write_bytes(
                uo + f.used_desc_size(),
                &f.encode_used(0, false)[..f.used_desc_size()],
            );
            q.rings_mut()
                .write_bytes(Q::status_offset(f, 16), &3u16.to_le_bytes());
            assert_eq!(
                q.poll(&hal, &mmio, RxDoorbell::Rfh, |_| {}),
                Err(Error::Device(Fault::BadRb(0)))
            );
        }
    }

    /// The single queue: 256 entries, `addr >> 8` descriptors, no used
    /// ring; the RB at a closed slot is the one posted there.
    #[test]
    fn single_queue_receive() {
        let hal = NopHal::new();
        let mmio = ArrayMmio::<0x2000>::new();
        let f = RxFormat::Legacy;
        let mut q = RxQueue::new(
            HostDma::new(vec![0; Q::rings_bytes(f, 256)], BusAddr(0x10_0000)),
            HostDma::new(vec![0; Q::pool_bytes(15, RbSize::K4)], BusAddr(0x80_0000)),
            f,
            0,
            256,
            15,
            RbSize::K4,
        )
        .unwrap();
        q.reset();
        // Status right after the 1 KiB free ring's 4 KiB page.
        assert_eq!(Q::status_offset(f, 256), 4096);
        q.restock(&hal, &mmio, RxDoorbell::Fh);
        assert_eq!(mmio.word(0x1bc8), 8);
        assert_eq!(q.rings_mut().read_u32_le(4), (0x80_0000 + 4096) >> 8);
        // The device fills slots 0 and 1 and closes them.
        for slot in 0..2u32 {
            let desc = q.rings_mut().read_u32_le(slot as usize * 4);
            let base = ((u64::from(desc) << 8) - 0x80_0000) as usize;
            let h = PacketHeader {
                len_n_flags: 8,
                opcode: 0x40 + slot as u8,
                group: 0,
                seq: Seq(0x8000),
            };
            q.pool_mut().write_bytes(base, &h.encode());
            q.pool_mut().write_bytes(base + 8, &[slot as u8; 4]);
            q.pool_mut()
                .write_bytes(base + 64, &FH_RSCSR_FRAME_INVALID.to_le_bytes());
        }
        q.rings_mut().write_bytes(4096, &2u16.to_le_bytes());
        let mut got = Vec::new();
        let p = q
            .poll(&hal, &mmio, RxDoorbell::Fh, |pk| got.push(pk.hdr.opcode))
            .unwrap();
        assert_eq!((p.rbs, p.packets), (2, 2));
        assert_eq!(got, [0x40, 0x41]);
        // Re-posted at slots 15 and 16: the index reaches 16.
        assert_eq!(q.indices(), (2, 17, 16));
        assert_eq!(mmio.word(0x1bc8), 16);
        assert_eq!(q.rings_mut().read_u32_le(15 * 4), 0x8000);
        // A slot whose descriptor names no pool RB.
        q.rings_mut().write_u32_le(2 * 4, 0x1234);
        q.rings_mut().write_bytes(4096, &3u16.to_le_bytes());
        assert_eq!(
            q.poll(&hal, &mmio, RxDoorbell::Fh, |_| {}),
            Err(Error::Device(Fault::BadRb(0)))
        );
        let mk = |size, rb| {
            Q::new(
                HostDma::new(vec![0; Q::rings_bytes(f, 256)], BusAddr(0x10_0000)),
                HostDma::new(vec![0; 16 * 4096], BusAddr(0x80_0000)),
                f,
                0,
                size,
                15,
                rb,
            )
        };
        assert!(mk(64, RbSize::K4).is_err());
        assert!(mk(256, RbSize::K2).is_err());
        assert!(mk(256, RbSize::K4).is_ok());
    }

    #[test]
    fn geometry_checks() {
        let mk = |size, rbs, pool_addr| {
            Q::new(
                HostDma::new(
                    vec![0; Q::rings_bytes(RxFormat::Mq, 64)],
                    BusAddr(0x10_0000),
                ),
                HostDma::new(vec![0; 64 * 4096], BusAddr(pool_addr)),
                RxFormat::Mq,
                0,
                size,
                rbs,
                RbSize::K4,
            )
        };
        assert!(mk(64, 63, 0x80_0000).is_ok());
        assert!(mk(48, 8, 0x80_0000).is_err());
        assert!(mk(64, 64, 0x80_0000).is_err());
        assert!(mk(64, 8, 0x80_0100).is_err());
    }
}
