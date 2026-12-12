//! An RX channel, RXQ or RPQ (Linux `pci.c`: `rtw89_pci_init_rx_bd()`,
//! `rtw89_pci_rxbd_recalc()`, `rtw89_pci_rxbd_deliver_skbs()`,
//! `rtw89_pci_sync_skb_for_device_and_validate_rx_info()`,
//! `rtw89_pci_release_tx_skbs()`, `rtw89_pci_rxbd_deliver()`).
//!
//! The ring's buffers are the transport's own memory (Linux maps one skb
//! per descriptor and copies each packet out of it into a fresh skb), so
//! the ring owns one buffer per descriptor and hands out [`RxBuf`]s that
//! say where a packet's bytes are; the caller copies them out
//! ([`RxRing::read`]) and [`release`](RxRing::release)s the buffer, as
//! Linux does. Each buffer starts with the device's [`RxBdInfo`] dword;
//! the first segment of a packet then carries an RX descriptor.
//!
//! RXQ carries frames and C2H events; RPQ carries release reports
//! ([`RxRing::release_reports`]).

use hw::mmio::Reg;
use hw::{Barrier, ByteSource, DmaBuffer, Fence, Mmio};
use realtek::ring::{BdIndex, hw_idx};

use crate::chip::{ChAddr, RingRules, RxCh};
use crate::error::{Error, Fault, Invalid};
use crate::tx::{BD_ALIGN, Channel, RingPlan, check};
use crate::wire::bd::{RX_BD_SIZE, RXBD_INFO_SIZE, Rpp, RxBd, RxBdInfo, next_rx_tag};
use crate::wire::rxdesc::{RxDesc, RxdFormat};

/// `RTW89_PCI_RX_BUF_SIZE`: Linux's buffer (11454 + 40 + 4 bytes).
pub const RX_BUF_SIZE: u16 = 11454 + 40 + 4;
/// The smallest buffer this ring takes: an info dword, a long BE
/// descriptor and a little payload.
pub const RX_BUF_MIN: u16 = 128;

/// One RX buffer the device filled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxBuf {
    /// The descriptor (and buffer) index.
    pub slot: u16,
    /// The info dword.
    pub info: RxBdInfo,
    /// First segment of a packet (from `FS`, or on `no_rxbd_fs` chips from
    /// no packet being in progress).
    pub fs: bool,
    /// The RX descriptor, on a first segment.
    pub desc: Option<RxDesc>,
    /// Where the payload starts in the buffer.
    pub offset: u16,
    /// Payload bytes in this buffer.
    pub len: u16,
}

/// What [`RxRing::next_buf`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxNext {
    /// A filled buffer: read it, then [`RxRing::release`] it.
    Buf(RxBuf),
    /// Nothing filled since the last [`RxRing::poll`].
    Empty,
    /// The next buffer's tag does not match yet (`check_rx_tag` chips):
    /// the device has not finished writing it. Look again later.
    NotYet,
}

/// The ring's index state, for moving it between contexts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxState {
    /// Descriptors.
    pub len: u16,
    /// Host index.
    pub wp: u16,
    /// Device index last seen.
    pub rp: u16,
    /// The next expected tag (`target_rx_tag`).
    pub tag: u16,
    /// A multi-buffer packet is in progress.
    pub in_packet: bool,
}

/// One RX channel: descriptors, one buffer per descriptor, the index register.
pub struct RxRing<D, M> {
    regs: M,
    idx_reg: Reg<u32>,
    ch: RxCh,
    bd: D,
    bufs: D,
    buf_size: u16,
    idx: BdIndex,
    rules: RingRules,
    rxd: RxdFormat,
    narrow_bw: bool,
    pending: u16,
    tag: u16,
    in_packet: bool,
    tag_misses: u16,
    tag_retries: u16,
}

/// A buffer's bytes as a [`ByteSource`] (for decoding in place).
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
    /// (`rtw89_pci_init_rx_bd()`) and nothing to the device;
    /// `tag_retries` bounds how many looks a tag mismatch gets before it is
    /// a fault (Linux re-reads 1000 times).
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        regs: M,
        ch: RxCh,
        addr: &ChAddr,
        rules: &RingRules,
        rxd: RxdFormat,
        narrow_bw: bool,
        mut bd: D,
        bufs: D,
        len: u16,
        buf_size: u16,
        tag_retries: u16,
    ) -> Result<Self, Error> {
        let idx = BdIndex::new(len).ok_or(Invalid::RingSize(u32::from(len)))?;
        if buf_size < RX_BUF_MIN {
            return Err(Invalid::BufferTooSmall {
                need: usize::from(RX_BUF_MIN),
                have: usize::from(buf_size),
            }
            .into());
        }
        check(&bd, usize::from(len) * RX_BD_SIZE, BD_ALIGN)?;
        check(&bufs, usize::from(len) * usize::from(buf_size), 8)?;
        for i in 0..usize::from(len) {
            let d = RxBd {
                buf_size,
                addr: bufs.bus_addr_at(i * usize::from(buf_size)).0,
            };
            bd.write_bytes(i * RX_BD_SIZE, &d.encode());
        }
        bd.sync_for_device(0, usize::from(len) * RX_BD_SIZE);
        let mut r = Self {
            regs,
            idx_reg: Reg::new(addr.idx as usize),
            ch,
            bd,
            bufs,
            buf_size,
            idx,
            rules: *rules,
            rxd,
            narrow_bw,
            pending: 0,
            tag: 0,
            in_packet: false,
            tag_misses: 0,
            tag_retries,
        };
        r.reset_indexes();
        Ok(r)
    }

    fn reset_indexes(&mut self) {
        self.idx.reset_rx(self.rules.rx_ring_eq_is_full);
        self.pending = 0;
        self.tag = 0;
        self.in_packet = false;
        self.tag_misses = 0;
    }

    /// The channel.
    #[inline]
    #[must_use]
    pub const fn channel(&self) -> RxCh {
        self.ch
    }
    /// The ring indexes.
    #[inline]
    #[must_use]
    pub const fn index(&self) -> &BdIndex {
        &self.idx
    }
    /// Filled buffers known and not yet released.
    #[inline]
    #[must_use]
    pub const fn pending(&self) -> u16 {
        self.pending
    }

    /// The ring for [`Controller::program_rings`](crate::ctrl::Controller::program_rings).
    #[must_use]
    pub fn plan(&self) -> RingPlan {
        RingPlan {
            ch: Channel::Rx(self.ch),
            len: self.idx.len(),
            addr: self.bd.bus_addr(),
            wp: self.idx.wp(),
        }
    }

    /// `rtw89_pci_rxbd_recalc()`: read the device's index and learn how
    /// many buffers it filled. Issues [`Fence::DmaRead`] when there are any,
    /// so the buffer reads that follow see the device's writes.
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<u16, Error> {
        let reg = self.regs.read(self.idx_reg);
        if reg == u32::MAX {
            return Err(Error::Gone);
        }
        let cnt = self
            .idx
            .rx_recalc(reg, self.rules.rx_ring_eq_is_full)
            .ok_or(Fault::BadIndex {
                ring: 13 + self.ch as u8,
                idx: hw_idx(reg),
            })?;
        self.pending = cnt;
        if cnt > 0 {
            b.fence(Fence::DmaRead);
        }
        Ok(cnt)
    }

    /// The next filled buffer (`rtw89_pci_rxbd_deliver_skbs()` up to the
    /// copy): sync it for the CPU, read and check its info dword (and tag),
    /// decode the RX descriptor of a first segment.
    pub fn next_buf(&mut self) -> Result<RxNext, Error> {
        if self.pending == 0 {
            return Ok(RxNext::Empty);
        }
        let eq = self.rules.rx_ring_eq_is_full;
        let slot = self.idx.rx_next(eq);
        let base = usize::from(slot) * usize::from(self.buf_size);
        self.bufs.sync_for_cpu(base, usize::from(self.buf_size));
        let info = RxBdInfo::decode(self.bufs.read_u32_le(base));
        if self.rules.check_rx_tag {
            // linux: rtw89_pci_validate_rx_tag(): "valid range is 1 ~ 0x1FFF"
            let want = if self.tag == 0 { 1 } else { self.tag };
            if info.tag != want {
                self.tag_misses += 1;
                if self.tag_misses > self.tag_retries {
                    self.tag_misses = 0;
                    self.tag = next_rx_tag(info.tag);
                    return Err(Fault::RxTag {
                        want,
                        got: info.tag,
                    }
                    .into());
                }
                return Ok(RxNext::NotYet);
            }
            self.tag_misses = 0;
            self.tag = next_rx_tag(info.tag);
        }
        let fs = if self.rules.no_rxbd_fs {
            !self.in_packet
        } else {
            info.fs
        };
        let written = usize::from(info.len).min(usize::from(self.buf_size));
        let (desc, offset) = if fs {
            let view = BufView {
                buf: &self.bufs,
                base,
                len: written,
            };
            let d = RxDesc::decode(self.rxd, &view, RXBD_INFO_SIZE, self.narrow_bw)
                .ok_or(Fault::RxFrame)?;
            (Some(d), RXBD_INFO_SIZE + usize::from(d.payload_offset))
        } else {
            (None, RXBD_INFO_SIZE)
        };
        if offset > written {
            return Err(Fault::RxFrame.into());
        }
        let mut len = written - offset;
        if let (Some(d), true) = (desc, fs && info.ls) {
            // linux: rtw89_skb_put_rx_data(): one-segment packets are pkt_size long.
            len = len.min(usize::from(d.pkt_size));
        }
        Ok(RxNext::Buf(RxBuf {
            slot,
            info,
            fs,
            desc,
            offset: offset as u16,
            len: len as u16,
        }))
    }

    /// Copy `dst.len()` bytes of `buf`'s payload from `at` (bounded by the
    /// payload). Returns the bytes copied.
    pub fn read(&self, buf: &RxBuf, at: usize, dst: &mut [u8]) -> usize {
        let avail = usize::from(buf.len).saturating_sub(at);
        let n = dst.len().min(avail);
        let base =
            usize::from(buf.slot) * usize::from(self.buf_size) + usize::from(buf.offset) + at;
        self.bufs.read_bytes(base, &mut dst[..n]);
        n
    }

    /// `buf`'s payload as a [`ByteSource`].
    #[must_use]
    pub fn view(&self, buf: &RxBuf) -> BufView<'_, D> {
        BufView {
            buf: &self.bufs,
            base: usize::from(buf.slot) * usize::from(self.buf_size) + usize::from(buf.offset),
            len: usize::from(buf.len),
        }
    }

    /// Done with the buffer [`next_buf`](Self::next_buf) returned: give it back to
    /// the device's view (`rtw89_pci_sync_skb_for_device()`) and move the
    /// host index (`rtw89_pci_rxbd_increase(rx_ring, 1)`). The device
    /// learns of it at [`publish`](Self::publish).
    pub fn release(&mut self, buf: &RxBuf) {
        let base = usize::from(buf.slot) * usize::from(self.buf_size);
        self.bufs.sync_for_device(base, usize::from(self.buf_size));
        self.in_packet = !buf.info.ls;
        self.idx.rx_advance(1);
        self.pending = self.pending.saturating_sub(1);
    }

    /// Write the host index (`rtw89_write16(rtwdev, bd_ring->addr.idx,
    /// bd_ring->wp)`), after [`Fence::DmaWrite`].
    #[inline]
    pub fn publish<B: Barrier + ?Sized>(&mut self, b: &B) {
        b.fence(Fence::DmaWrite);
        self.regs.write16(self.idx_reg.offset, self.idx.wp());
    }

    /// `rtw89_pci_poll_rpq_dma()` / `rtw89_pci_release_tx()`: every filled
    /// RPQ buffer's release reports to `f`, the buffers released and the
    /// index published. A buffer without `FS` and `LS` ends the pass as in
    /// Linux ("cannot process RP frame not set FS/LS").
    pub fn release_reports<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        mut f: impl FnMut(Rpp),
    ) -> Result<u16, Error> {
        let n = self.poll(b)?;
        let size = self.rules.rpp.size();
        let mut done = 0;
        while self.pending > 0 {
            let buf = match self.next_buf()? {
                RxNext::Buf(buf) => buf,
                RxNext::Empty | RxNext::NotYet => break,
            };
            if !buf.fs || !buf.info.ls {
                self.release(&buf);
                break;
            }
            let end = usize::from(buf.info.len).min(usize::from(self.buf_size));
            let base = usize::from(buf.slot) * usize::from(self.buf_size);
            let mut at = usize::from(buf.offset);
            let mut b8 = [0u8; 8];
            while at + size <= end {
                self.bufs.read_bytes(base + at, &mut b8[..size]);
                f(Rpp::decode(self.rules.rpp, &b8));
                at += size;
            }
            self.release(&buf);
            done += 1;
        }
        if n > 0 {
            self.publish(b);
        }
        Ok(done)
    }

    /// The ring half of `rtw89_pci_reset_trx_rings()`: indexes back to the
    /// start (`len - 1` on `rx_ring_eq_is_full` chips), no packet in
    /// progress, tag 0. The device must be stopped.
    pub fn reset(&mut self) {
        self.reset_indexes();
    }

    /// The index state.
    #[must_use]
    pub const fn state(&self) -> RxState {
        RxState {
            len: self.idx.len(),
            wp: self.idx.wp(),
            rp: self.idx.rp(),
            tag: self.tag,
            in_packet: self.in_packet,
        }
    }

    /// Rebuild a ring from its buffers (descriptors already written) and a
    /// reported state; `None` if the state does not fit the buffers. Writes
    /// nothing.
    #[allow(clippy::too_many_arguments)]
    pub fn from_parts(
        regs: M,
        ch: RxCh,
        addr: &ChAddr,
        rules: &RingRules,
        rxd: RxdFormat,
        narrow_bw: bool,
        bd: D,
        bufs: D,
        buf_size: u16,
        tag_retries: u16,
        s: RxState,
    ) -> Option<Self> {
        let idx = BdIndex::restore(s.len, s.wp, s.rp)?;
        if s.tag > crate::wire::bd::RX_TAG_MAX
            || buf_size < RX_BUF_MIN
            || bd.len() < usize::from(s.len) * RX_BD_SIZE
            || bufs.len() < usize::from(s.len) * usize::from(buf_size)
        {
            return None;
        }
        Some(Self {
            regs,
            idx_reg: Reg::new(addr.idx as usize),
            ch,
            bd,
            bufs,
            buf_size,
            idx,
            rules: *rules,
            rxd,
            narrow_bw,
            pending: 0,
            tag: s.tag,
            in_packet: s.in_packet,
            tag_misses: 0,
            tag_retries,
        })
    }

    /// Give the buffers back: `(descriptors, packet buffers)`.
    pub fn into_buffers(self) -> (D, D) {
        (self.bd, self.bufs)
    }
}
