//! A TX data channel (Linux `pci.c`: `rtw89_pci_tx_write()`,
//! `rtw89_pci_txwd_submit()`, `rtw89_pci_txbd_submit()`,
//! `__rtw89_pci_tx_kick_off()`, `rtw89_pci_reclaim_txbd()`,
//! `rtw89_pci_release_rpp()`, `rtw89_pci_release_tx_ring()`).
//!
//! Each frame takes one TX buffer descriptor and one WD page. The page
//! (driver memory, [`WD_PAGE_SIZE`] bytes) holds the caller's WD body, the
//! WP info naming the page's sequence number, and the address info that
//! points at the caller's frame [`Segment`]. The descriptor points at the
//! page. A page comes back when both halves are done: the device consumed
//! its descriptor (the ring's hardware index moved past it, [`reclaim`])
//! *and* the firmware reported the frame on RPQ ([`on_release`], with the
//! TX status). The frame's bytes are never touched.
//!
//! [`reclaim`]: TxRing::reclaim
//! [`on_release`]: TxRing::on_release

use hw::dma::Segment;
use hw::mmio::Reg;
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio};

use crate::chip::{ChAddr, RingRules, TxCh};
use crate::error::{Error, Fault, Invalid};
use crate::ring::BdIndex;
use crate::wire::bd::{
    ADDR_INFO_SIZE, ADDR_INFO_V1_MAX, ADDR_INFO_V1_SIZE, Rpp, TX_BD_SIZE, TxBd, TxStatus,
    WP_INFO_SIZE, addr_info, addr_info_v1, addr_info_v1_count, wp_info,
};

/// `RTW89_PCI_TXWD_PAGE_SIZE`.
pub const WD_PAGE_SIZE: usize = 128;
/// `RTW89_PCI_TXWD_NUM_MAX`: pages per channel at most (the RPP sequence
/// field is 15 bits; Linux allocates 512).
pub const WD_PAGES_MAX: usize = 512;
/// The alignment of a BD ring (each descriptor is 8 bytes).
pub const BD_ALIGN: u64 = 8;

/// What a transmit returns: the WD page carrying the frame. Keep it with
/// the frame until [`TxRing::on_release`] or [`TxRing::reset`] reports it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TxHandle {
    /// The channel.
    pub ch: TxCh,
    /// The WD page (also its RPP sequence number).
    pub page: u16,
}

/// A frame the firmware is done with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxDone {
    /// The handle [`TxRing::transmit`] returned.
    pub handle: TxHandle,
    /// The TX status (`MacIdDrop` for frames dropped by a reset).
    pub status: TxStatus,
}

/// What a channel's rings look like to the registers (for
/// [`Controller::program_rings`](crate::ctrl::Controller::program_rings)).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingPlan {
    /// Which channel.
    pub ch: Channel,
    /// Descriptors.
    pub len: u16,
    /// Bus address of descriptor 0.
    pub addr: BusAddr,
    /// The host index to publish (RX rings on `rx_ring_eq_is_full` chips).
    pub wp: u16,
}

/// A TX or RX channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Channel {
    /// A TX channel.
    Tx(TxCh),
    /// An RX channel.
    Rx(crate::chip::RxCh),
}

const PAGE_BD: u8 = 1;
const PAGE_RPP: u8 = 2;

/// One TX data channel: its descriptor ring, its WD page pool of `P`
/// pages, and a register handle for the doorbell.
pub struct TxRing<D, M, const P: usize> {
    regs: M,
    idx_reg: Reg<u32>,
    ch: TxCh,
    bd: D,
    wd: D,
    idx: BdIndex,
    rung: u16,
    addr_info_v1: bool,
    /// Free pages, FIFO (`wd_ring->free_pages`).
    free: [u16; P],
    free_head: u16,
    free_len: u16,
    /// Pages whose descriptor is in flight, in ring order (`busy_pages`).
    busy: [u16; P],
    busy_head: u16,
    busy_len: u16,
    /// Per page: `PAGE_BD` (descriptor not yet consumed) | `PAGE_RPP`
    /// (release report not yet received).
    state: [u8; P],
}

impl<D: DmaBuffer, M: Mmio, const P: usize> TxRing<D, M, P> {
    /// A channel over `bd` (`len` descriptors) and `wd` (`P` pages of
    /// [`WD_PAGE_SIZE`] bytes), with the chip's register set `addr` and
    /// rules. Writes nothing to the device; the descriptors are zeroed.
    pub fn new(
        regs: M,
        ch: TxCh,
        addr: &ChAddr,
        rules: &RingRules,
        mut bd: D,
        mut wd: D,
        len: u16,
    ) -> Result<Self, Error> {
        if ch == TxCh::Ch12 || rules.tx_dma_ch_mask & (1 << ch.index()) != 0 {
            return Err(Invalid::Channel(ch as u8).into());
        }
        let idx = BdIndex::new(len).ok_or(Invalid::RingSize(u32::from(len)))?;
        if P == 0 || P > WD_PAGES_MAX {
            return Err(Invalid::RingSize(P as u32).into());
        }
        check(&bd, usize::from(len) * TX_BD_SIZE, BD_ALIGN)?;
        check(&wd, P * WD_PAGE_SIZE, WD_PAGE_SIZE as u64)?;
        bd.zero(0, usize::from(len) * TX_BD_SIZE);
        bd.sync_for_device(0, usize::from(len) * TX_BD_SIZE);
        wd.zero(0, P * WD_PAGE_SIZE);
        wd.sync_for_device(0, P * WD_PAGE_SIZE);
        let mut free = [0u16; P];
        for (i, f) in free.iter_mut().enumerate() {
            *f = i as u16;
        }
        Ok(Self {
            regs,
            idx_reg: Reg::new(addr.idx as usize),
            ch,
            bd,
            wd,
            idx,
            rung: 0,
            addr_info_v1: rules.addr_info_v1,
            free,
            free_head: 0,
            free_len: P as u16,
            busy: [0; P],
            busy_head: 0,
            busy_len: 0,
            state: [0; P],
        })
    }

    /// The channel.
    #[inline]
    #[must_use]
    pub const fn channel(&self) -> TxCh {
        self.ch
    }
    /// The ring indexes.
    #[inline]
    #[must_use]
    pub const fn index(&self) -> &BdIndex {
        &self.idx
    }
    /// Frames that can be queued now: free descriptors and free pages
    /// (`__rtw89_pci_check_and_reclaim_tx_resource_noio()`).
    #[inline]
    #[must_use]
    pub fn avail(&self) -> u16 {
        self.idx.tx_avail().min(self.free_len)
    }
    /// Frames queued since the last doorbell.
    #[inline]
    #[must_use]
    pub const fn needs_kick(&self) -> bool {
        self.idx.wp() != self.rung
    }
    /// The ring for [`Controller::program_rings`](crate::ctrl::Controller::program_rings).
    #[must_use]
    pub fn plan(&self) -> RingPlan {
        RingPlan {
            ch: Channel::Tx(self.ch),
            len: self.idx.len(),
            addr: self.bd.bus_addr(),
            wp: self.idx.wp(),
        }
    }

    #[inline]
    fn fifo_pop(q: &[u16; P], head: &mut u16, len: &mut u16) -> Option<u16> {
        if *len == 0 {
            return None;
        }
        let v = q[usize::from(*head)];
        *head = if usize::from(*head) + 1 == P {
            0
        } else {
            *head + 1
        };
        *len -= 1;
        Some(v)
    }

    #[inline]
    fn fifo_push(q: &mut [u16; P], head: u16, len: &mut u16, v: u16) {
        let at = (usize::from(head) + usize::from(*len)) % P;
        q[at] = v;
        *len += 1;
    }

    /// Queue one frame (`rtw89_pci_tx_write()` without the kick): `body` is
    /// the WD body (and WD info, if its `WD_INFO_EN` is set) the caller
    /// encoded, `frame` the frame's bytes. Writes the page and the
    /// descriptor and publishes both to the device's view of memory; the
    /// device sees nothing until [`kick`](Self::kick).
    #[inline]
    pub fn transmit(&mut self, body: &[u8], frame: Segment) -> Result<TxHandle, Invalid> {
        let mut info = [0u8; ADDR_INFO_V1_MAX * ADDR_INFO_V1_SIZE];
        let info_len = if self.addr_info_v1 {
            let n = addr_info_v1_count(frame.len).ok_or(Invalid::FrameTooLong(frame.len))?;
            n * ADDR_INFO_V1_SIZE
        } else {
            if frame.len > u32::from(u16::MAX) {
                return Err(Invalid::FrameTooLong(frame.len));
            }
            ADDR_INFO_SIZE
        };
        let page_len = body.len() + WP_INFO_SIZE + info_len;
        if page_len > WD_PAGE_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: page_len,
                have: WD_PAGE_SIZE,
            });
        }
        if self.idx.tx_avail() == 0 || self.free_len == 0 {
            return Err(Invalid::RingFull);
        }
        let page = Self::fifo_pop(&self.free, &mut self.free_head, &mut self.free_len).unwrap_or(0);
        let off = usize::from(page) * WD_PAGE_SIZE;
        // linux: rtw89_pci_txwd_submit(): body, WP info (seq | VALID), address info.
        self.wd.write_bytes(off, body);
        self.wd.write_bytes(off + body.len(), &wp_info(page));
        let at = off + body.len() + WP_INFO_SIZE;
        if self.addr_info_v1 {
            let _ = addr_info_v1(frame.len, frame.addr, &mut info);
            self.wd.write_bytes(at, &info[..info_len]);
        } else {
            self.wd
                .write_bytes(at, &addr_info(frame.len as u16, frame.addr));
        }
        self.wd.sync_for_device(off, page_len);
        // linux: rtw89_pci_txbd_submit(): LS | DMA_HI, length, address of the page.
        let bd = TxBd {
            len: page_len as u16,
            ls: true,
            addr: self.wd.bus_addr_at(off).0,
        };
        let slot = usize::from(self.idx.wp()) * TX_BD_SIZE;
        self.bd.write_bytes(slot, &bd.encode());
        self.bd.sync_for_device(slot, TX_BD_SIZE);
        let _ = self.idx.tx_advance(1);
        Self::fifo_push(&mut self.busy, self.busy_head, &mut self.busy_len, page);
        self.state[usize::from(page)] = PAGE_BD | PAGE_RPP;
        Ok(TxHandle { ch: self.ch, page })
    }

    /// `__rtw89_pci_tx_kick_off()`: [`Fence::DmaWrite`], then the host
    /// index into the channel's index register (one 16-bit store).
    #[inline]
    pub fn kick<B: Barrier + ?Sized>(&mut self, b: &B) {
        b.fence(Fence::DmaWrite);
        self.regs.write16(self.idx_reg.offset, self.idx.wp());
        self.rung = self.idx.wp();
    }

    /// `rtw89_pci_reclaim_txbd()`: read the device's index; every consumed
    /// descriptor's page is free again if its release report already came.
    /// Returns how many descriptors were consumed.
    pub fn reclaim(&mut self) -> Result<u16, Error> {
        let reg = self.regs.read(self.idx_reg);
        if reg == u32::MAX {
            return Err(Error::Gone);
        }
        let cnt = self.idx.tx_recalc(reg).ok_or(Fault::BadIndex {
            ring: self.ch as u8,
            idx: crate::ring::hw_idx(reg),
        })?;
        for _ in 0..cnt {
            let Some(page) = Self::fifo_pop(&self.busy, &mut self.busy_head, &mut self.busy_len)
            else {
                break;
            };
            let s = &mut self.state[usize::from(page)];
            *s &= !PAGE_BD;
            if *s == 0 {
                Self::fifo_push(&mut self.free, self.free_head, &mut self.free_len, page);
            }
        }
        Ok(cnt)
    }

    /// `rtw89_pci_release_rpp()` for this channel: the firmware is done
    /// with page `rpp.seq`. If its descriptor is still in flight the index
    /// is re-read first (`rtw89_pci_release_txwd_skb()`); the page is free
    /// once both halves are done. A report for a page not in flight is
    /// [`Fault::Release`].
    pub fn on_release(&mut self, rpp: &Rpp) -> Result<TxDone, Error> {
        let page = rpp.seq;
        let bad = Fault::Release {
            ch: rpp.txch,
            seq: page,
        };
        if usize::from(page) >= P || self.state[usize::from(page)] & PAGE_RPP == 0 {
            return Err(bad.into());
        }
        if self.state[usize::from(page)] & PAGE_BD != 0 {
            self.reclaim()?;
        }
        let s = &mut self.state[usize::from(page)];
        *s &= !PAGE_RPP;
        if *s == 0 {
            Self::fifo_push(&mut self.free, self.free_head, &mut self.free_len, page);
        }
        Ok(TxDone {
            handle: TxHandle { ch: self.ch, page },
            status: rpp.status,
        })
    }

    /// `rtw89_pci_release_tx_ring()` + the ring half of
    /// `rtw89_pci_reset_trx_rings()`: every frame not yet reported is
    /// reported dropped (`RTW89_TX_MACID_DROP`) through `done`; the
    /// indexes go back to 0 and the descriptors are zeroed. The device
    /// must be stopped (SER level 1, or before bring-up).
    pub fn reset(&mut self, mut done: impl FnMut(TxDone)) {
        for page in 0..P {
            if self.state[page] & PAGE_RPP != 0 {
                done(TxDone {
                    handle: TxHandle {
                        ch: self.ch,
                        page: page as u16,
                    },
                    status: TxStatus::MacIdDrop,
                });
            }
            self.state[page] = 0;
            self.free[page] = page as u16;
        }
        self.free_head = 0;
        self.free_len = P as u16;
        self.busy_head = 0;
        self.busy_len = 0;
        self.idx.reset_tx();
        self.rung = 0;
        let n = usize::from(self.idx.len()) * TX_BD_SIZE;
        self.bd.zero(0, n);
        self.bd.sync_for_device(0, n);
    }

    /// Frames in flight (not yet both consumed and reported).
    #[must_use]
    pub fn in_flight(&self) -> u16 {
        P as u16 - self.free_len
    }

    /// Give the buffers back: `(descriptors, WD pages)`.
    pub fn into_buffers(self) -> (D, D) {
        (self.bd, self.wd)
    }
}

pub(crate) fn check<D: DmaBuffer>(buf: &D, need: usize, align: u64) -> Result<(), Invalid> {
    if buf.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: buf.len(),
        });
    }
    if !buf.bus_addr().is_aligned(align) {
        return Err(Invalid::BufferMisaligned { align });
    }
    Ok(())
}
