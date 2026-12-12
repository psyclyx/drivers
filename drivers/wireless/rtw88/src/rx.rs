//! The RX ring (Linux `pci.c`: `rtw_pci_init_rx_ring()`,
//! `rtw_pci_reset_rx_desc()`, `rtw_pci_get_hw_rx_ring_nr()`,
//! `rtw_pci_rx_napi()`, `rtw_pci_dma_check()`,
//! `rtw_pci_sync_rx_desc_device()`).
//!
//! The ring's buffers are the transport's own memory (Linux maps one skb
//! per descriptor and copies each packet out into a fresh skb), so the ring
//! owns one buffer per descriptor and hands out [`RxBuf`]s that say where
//! a packet's bytes are; the caller copies them out ([`RxRing::read`]) and
//! [`release`](RxRing::release)s the buffer. A buffer starts with the RX
//! descriptor; frames and C2H events share the ring.

use hw::{Barrier, ByteSource, DmaBuffer, Fence, Mmio};
use realtek::ring::{BdIndex, hw_idx};

use crate::error::{Error, Fault, Invalid};
use crate::regs;
use crate::tx::{BD_ALIGN, RingId, RingPlan, check};
use crate::wire::bd::{RX_BD_SIZE, RxBd, next_rx_tag};
use crate::wire::h2c::C2h;
use crate::wire::rxdesc::{RX_DESC_SIZE, RxDesc, RxDrop, RxPacket};

/// `RTK_PCI_RX_BUF_SIZE`.
pub const RX_BUF_SIZE: u16 = crate::wire::rxdesc::RX_BUF_SIZE;
/// `RTK_MAX_RX_DESC_NUM`: Linux's ring.
pub const RX_LINUX_LEN: u16 = 512;
/// The smallest buffer this ring takes: a descriptor, PHY status and a little payload.
pub const RX_BUF_MIN: u16 = 128;
/// rtw89's `rx_ring_eq_is_full` convention: no rtw88 chip has it (the next
/// buffer is the host index itself).
const EQ_IS_FULL: bool = false;

/// One RX buffer the device filled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxBuf {
    /// The descriptor (and buffer) index.
    pub slot: u16,
    /// The RX descriptor.
    pub desc: RxDesc,
    /// Where the packet is, or why Linux drops it (the buffer is still
    /// released and recycled either way).
    pub packet: Result<RxPacket, RxDrop>,
    /// The tag the device wrote matched `rx_tag` (`rtw_pci_dma_check()`;
    /// Linux warns "pci bus timeout, check dma status" and carries on).
    pub tag_ok: bool,
}

/// What [`RxRing::next_buf`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxNext {
    /// A filled buffer: read it, then [`RxRing::release`] it.
    Buf(RxBuf),
    /// Nothing more filled since the last [`RxRing::poll`].
    Empty,
}

/// The ring's index state, for moving it between contexts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxState {
    /// Descriptors.
    pub len: u16,
    /// Host index (`wp` = `rp` between passes).
    pub wp: u16,
    /// The next expected tag (`rtwpci->rx_tag`).
    pub tag: u16,
}

/// The RX MPDU ring: descriptors, one buffer per descriptor, the index register.
pub struct RxRing<D, M> {
    regs: M,
    bd: D,
    bufs: D,
    buf_size: u16,
    idx: BdIndex,
    pending: u16,
    taken: u16,
    released: u16,
    tag: u16,
}

/// A packet's bytes as a [`ByteSource`] (for decoding in place).
pub struct BufView<'a, D> {
    buf: &'a D,
    base: usize,
    len: usize,
}

impl<D: DmaBuffer> ByteSource for BufView<'_, D> {
    #[inline]
    fn len(&self) -> usize {
        self.len
    }
    #[inline]
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        self.buf.read_bytes(self.base + offset, dst);
    }
}

impl<D: DmaBuffer, M: Mmio> RxRing<D, M> {
    /// A ring of `len` descriptors over `bd`, with `bufs` split into `len`
    /// buffers of `buf_size` bytes. Writes the descriptors
    /// (`rtw_pci_reset_rx_desc()`) and nothing to the device.
    pub fn new(regs: M, mut bd: D, bufs: D, len: u16, buf_size: u16) -> Result<Self, Error> {
        let idx = BdIndex::new(len).ok_or(Invalid::RingSize(u32::from(len)))?;
        if buf_size < RX_BUF_MIN {
            return Err(Invalid::BufferTooSmall {
                need: usize::from(RX_BUF_MIN),
                have: usize::from(buf_size),
            }
            .into());
        }
        check(&bd, usize::from(len) * RX_BD_SIZE, BD_ALIGN)?;
        check(&bufs, usize::from(len) * usize::from(buf_size), BD_ALIGN)?;
        for i in 0..len {
            let d = Self::fresh(&bufs, buf_size, i);
            bd.write_bytes(usize::from(i) * RX_BD_SIZE, &d.encode());
        }
        bd.sync_for_device(0, usize::from(len) * RX_BD_SIZE);
        for i in 0..usize::from(len) {
            bufs.sync_for_device(i * usize::from(buf_size), usize::from(buf_size));
        }
        Ok(Self {
            regs,
            bd,
            bufs,
            buf_size,
            idx,
            pending: 0,
            taken: 0,
            released: 0,
            tag: 0,
        })
    }

    fn fresh(bufs: &D, buf_size: u16, slot: u16) -> RxBd {
        RxBd {
            buf_size,
            total_pkt_size: 0,
            addr: bufs
                .bus_addr_at(usize::from(slot) * usize::from(buf_size))
                .0 as u32,
        }
    }

    /// The ring indexes.
    #[inline]
    #[must_use]
    pub const fn index(&self) -> &BdIndex {
        &self.idx
    }
    /// Filled buffers known and not yet taken.
    #[inline]
    #[must_use]
    pub const fn pending(&self) -> u16 {
        self.pending - self.taken
    }

    /// The ring for [`Controller::setup`](crate::ctrl::Controller::setup).
    #[must_use]
    pub fn plan(&self) -> RingPlan {
        RingPlan {
            ring: RingId::Rx,
            len: self.idx.len(),
            addr: self.bd.bus_addr(),
        }
    }

    /// `rtw_pci_get_hw_rx_ring_nr()`: read the device's index and learn
    /// how many buffers it filled (at most `limit`, NAPI's budget). Issues
    /// [`Fence::DmaRead`] when there are any, so the reads that follow see
    /// the device's writes.
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B, limit: u16) -> Result<u16, Error> {
        let reg = self.regs.read(regs::RXBD_IDX_MPDUQ);
        if reg == u32::MAX {
            return Err(Error::Gone);
        }
        let cnt = self.idx.rx_recalc(reg, EQ_IS_FULL).ok_or(Fault::BadIndex {
            ring: 8,
            idx: hw_idx(reg),
        })?;
        self.pending = cnt.min(limit);
        self.taken = 0;
        self.released = 0;
        if self.pending > 0 {
            b.fence(Fence::DmaRead);
        }
        Ok(self.pending)
    }

    /// The next filled buffer (`rtw_pci_rx_napi()`'s loop body up to the
    /// copy): check its tag, sync it for the CPU, decode its descriptor.
    pub fn next_buf(&mut self) -> RxNext {
        if self.taken >= self.pending {
            return RxNext::Empty;
        }
        let slot = self.idx.rx_slot(self.taken, EQ_IS_FULL);
        self.taken += 1;
        // linux: rtw_pci_dma_check()
        let at = usize::from(slot) * RX_BD_SIZE;
        self.bd.sync_for_cpu(at, RX_BD_SIZE);
        let tag_ok = self.bd.read_u16_le(at + 2) == self.tag;
        self.tag = next_rx_tag(self.tag);
        let base = usize::from(slot) * usize::from(self.buf_size);
        self.bufs.sync_for_cpu(base, usize::from(self.buf_size));
        let mut d = [0u8; RX_DESC_SIZE];
        self.bufs.read_bytes(base, &mut d);
        let desc = RxDesc::decode(&d).unwrap_or_default();
        RxNext::Buf(RxBuf {
            slot,
            desc,
            packet: desc.check(self.buf_size),
            tag_ok,
        })
    }

    /// Copy `dst.len()` bytes of `buf`'s packet from `at` (bounded by the
    /// packet; nothing for a dropped one). Returns the bytes copied.
    pub fn read(&self, buf: &RxBuf, at: usize, dst: &mut [u8]) -> usize {
        let Ok(p) = buf.packet else {
            return 0;
        };
        let avail = usize::from(p.len).saturating_sub(at);
        let n = dst.len().min(avail);
        let base = usize::from(buf.slot) * usize::from(self.buf_size) + usize::from(p.offset) + at;
        self.bufs.read_bytes(base, &mut dst[..n]);
        n
    }

    /// `buf`'s packet as a [`ByteSource`] (empty for a dropped one).
    #[must_use]
    pub fn view(&self, buf: &RxBuf) -> BufView<'_, D> {
        let (off, len) = buf.packet.map_or((0, 0), |p| (p.offset, p.len));
        BufView {
            buf: &self.bufs,
            base: usize::from(buf.slot) * usize::from(self.buf_size) + usize::from(off),
            len: usize::from(len),
        }
    }

    /// The C2H event in `buf`, if it carries one (`rtw_fw_c2h_cmd_rx_irqsafe()`).
    #[must_use]
    pub fn c2h(&self, buf: &RxBuf) -> Option<C2h> {
        let p = buf.packet.ok()?;
        if !p.c2h {
            return None;
        }
        let mut h = [0u8; 2];
        if self.read(buf, 0, &mut h) < 2 {
            return None;
        }
        C2h::decode(h, p.len)
    }

    /// Done with the buffer [`next_buf`](Self::next_buf) returned:
    /// `rtw_pci_sync_rx_desc_device()` gives it back to the device's view
    /// and rewrites its descriptor (the device wrote the tag into it). The
    /// device learns of it at [`publish`](Self::publish).
    pub fn release(&mut self, buf: &RxBuf) {
        let base = usize::from(buf.slot) * usize::from(self.buf_size);
        self.bufs.sync_for_device(base, usize::from(self.buf_size));
        let d = Self::fresh(&self.bufs, self.buf_size, buf.slot);
        let at = usize::from(buf.slot) * RX_BD_SIZE;
        self.bd.write_bytes(at, &d.encode());
        self.bd.sync_for_device(at, RX_BD_SIZE);
        self.released += 1;
    }

    /// The end of `rtw_pci_rx_napi()`: the host index (`wp = cur_rp`) past
    /// the buffers released (`rp` keeps the device index last read), then
    /// [`Fence::DmaWrite`] and the host index into `RXBD_IDX_MPDUQ`.
    /// Returns how many buffers went back.
    pub fn publish<B: Barrier + ?Sized>(&mut self, b: &B) -> u16 {
        let n = self.released;
        self.idx.rx_advance(n);
        self.pending -= n.min(self.pending);
        self.taken = 0;
        self.released = 0;
        b.fence(Fence::DmaWrite);
        self.regs
            .write16(regs::RXBD_IDX_MPDUQ.offset, self.idx.wp());
        n
    }

    /// `rtw_pci_reset_buf_desc()` for the RX ring and `rtw_pci_dma_reset()`'s
    /// `rx_tag = 0`. The device must be stopped.
    pub fn reset(&mut self) {
        self.idx.reset_rx(EQ_IS_FULL);
        self.pending = 0;
        self.taken = 0;
        self.released = 0;
        self.tag = 0;
    }

    /// The index state.
    #[must_use]
    pub const fn state(&self) -> RxState {
        RxState {
            len: self.idx.len(),
            wp: self.idx.wp(),
            tag: self.tag,
        }
    }

    /// Rebuild a ring from its buffers (descriptors already written) and a
    /// reported state; `None` if the state does not fit. Writes nothing.
    pub fn from_parts(regs: M, bd: D, bufs: D, buf_size: u16, s: RxState) -> Option<Self> {
        let idx = BdIndex::restore(s.len, s.wp, s.wp)?;
        if s.tag >= crate::wire::bd::RX_TAG_MAX
            || buf_size < RX_BUF_MIN
            || bd.len() < usize::from(s.len) * RX_BD_SIZE
            || bufs.len() < usize::from(s.len) * usize::from(buf_size)
        {
            return None;
        }
        Some(Self {
            regs,
            bd,
            bufs,
            buf_size,
            idx,
            pending: 0,
            taken: 0,
            released: 0,
            tag: s.tag,
        })
    }

    /// Give the buffers back: `(descriptors, packet buffers)`.
    pub fn into_buffers(self) -> (D, D) {
        (self.bd, self.bufs)
    }
}
