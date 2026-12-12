//! The firmware command channel's TX ring, `RTW89_TXCH_CH12` (Linux
//! `pci.c`: `rtw89_pci_fwcmd_submit()`, `rtw89_pci_reclaim_tx_fwcmd()`,
//! `rtw89_pci_release_fwcmd()`; `core.c`: `rtw89_h2c_tx()`).
//!
//! Every H2C (and every firmware download part) is one buffer: the
//! FWCMD descriptor ([`FwcmdFormat`]), then the 8-byte H2C header and the
//! payload, or the raw download bytes. Linux builds it in an skb; here
//! each descriptor slot has its own buffer slot in driver memory, so a
//! slot is reused only once the device has consumed its descriptor and
//! [`MULTITAG`](crate::ring::MULTITAG) later ones (Linux keeps that many
//! H2C skbs mapped after completion), which [`Holdback`] tracks.

use hw::mmio::Reg;
use hw::{Barrier, DmaBuffer, Fence, Mmio};
use realtek::ring::{BdIndex, hw_idx};

use crate::chip::ChAddr;
use crate::error::{Error, Fault, Invalid};
use crate::ring::Holdback;
use crate::tx::{BD_ALIGN, Channel, RingPlan, check};
use crate::wire::bd::{TX_BD_SIZE, TxBd};
use crate::wire::h2c::{H2C_HEADER_LEN, H2cHdr};
use crate::wire::txwd::FwcmdFormat;

/// The smallest slot: the AX download part (2020 bytes) behind a 24-byte
/// descriptor, rounded up.
pub const SLOT_MIN: usize = 2048;

/// The FWCMD ring's index state, for moving the ring between contexts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwCmdState {
    /// Descriptors.
    pub len: u16,
    /// Host index.
    pub wp: u16,
    /// Device index last seen.
    pub rp: u16,
    /// Oldest slot still held after completion.
    pub released: u16,
}

/// The FWCMD channel: descriptors, one buffer slot per descriptor, the
/// doorbell register.
pub struct FwCmdRing<D, M> {
    regs: M,
    idx_reg: Reg<u32>,
    bd: D,
    slots: D,
    slot_size: usize,
    idx: BdIndex,
    hold: Holdback,
    rung: u16,
    fmt: FwcmdFormat,
}

impl<D: DmaBuffer, M: Mmio> FwCmdRing<D, M> {
    /// A ring of `len` descriptors over `bd`, with `slots` split into
    /// `len` slots (each at least [`SLOT_MIN`] bytes). Writes nothing to
    /// the device.
    pub fn new(
        regs: M,
        addr: &ChAddr,
        fmt: FwcmdFormat,
        mut bd: D,
        slots: D,
        len: u16,
    ) -> Result<Self, Error> {
        let idx = BdIndex::new(len).ok_or(Invalid::RingSize(u32::from(len)))?;
        check(&bd, usize::from(len) * TX_BD_SIZE, BD_ALIGN)?;
        let slot_size = slots.len() / usize::from(len);
        if slot_size < SLOT_MIN {
            return Err(Invalid::BufferTooSmall {
                need: SLOT_MIN * usize::from(len),
                have: slots.len(),
            }
            .into());
        }
        check(&slots, 0, 8)?;
        bd.zero(0, usize::from(len) * TX_BD_SIZE);
        bd.sync_for_device(0, usize::from(len) * TX_BD_SIZE);
        Ok(Self {
            regs,
            idx_reg: Reg::new(addr.idx as usize),
            bd,
            slots,
            slot_size,
            idx,
            hold: Holdback::new(),
            rung: 0,
            fmt,
        })
    }

    /// Bytes of H2C payload one slot carries.
    #[inline]
    #[must_use]
    pub fn max_payload(&self) -> usize {
        self.slot_size - self.fmt.size() - H2C_HEADER_LEN
    }

    /// Packets that can be queued now.
    #[inline]
    #[must_use]
    pub fn avail(&self) -> u16 {
        self.hold.avail(&self.idx)
    }

    /// Descriptors not yet consumed by the device.
    #[inline]
    #[must_use]
    pub const fn in_flight(&self) -> u16 {
        self.idx.tx_in_flight()
    }

    /// The ring for [`Controller::program_rings`](crate::ctrl::Controller::program_rings).
    #[must_use]
    pub fn plan(&self) -> RingPlan {
        RingPlan {
            ch: Channel::Tx(crate::chip::TxCh::Ch12),
            len: self.idx.len(),
            addr: self.bd.bus_addr(),
            wp: self.idx.wp(),
        }
    }

    fn submit(&mut self, head: &[u8], body: &[u8], fwdl: bool) -> Result<u16, Invalid> {
        let pkt = head.len() + body.len();
        let total = self.fmt.size() + pkt;
        if total > self.slot_size || pkt > 0x3fff {
            return Err(Invalid::H2cTooLong(pkt));
        }
        if self.avail() == 0 {
            return Err(Invalid::RingFull);
        }
        let slot = self.idx.wp();
        let off = usize::from(slot) * self.slot_size;
        let desc = self.fmt.encode(pkt as u16, fwdl);
        self.slots.write_bytes(off, &desc[..self.fmt.size()]);
        self.slots.write_bytes(off + self.fmt.size(), head);
        self.slots
            .write_bytes(off + self.fmt.size() + head.len(), body);
        self.slots.sync_for_device(off, total);
        // linux: rtw89_pci_fwcmd_submit(): LS | DMA_HI, skb->len, dma.
        let bd = TxBd {
            len: total as u16,
            ls: true,
            addr: self.slots.bus_addr_at(off).0,
        };
        let at = usize::from(slot) * TX_BD_SIZE;
        self.bd.write_bytes(at, &bd.encode());
        self.bd.sync_for_device(at, TX_BD_SIZE);
        let _ = self.idx.tx_advance(1);
        Ok(slot)
    }

    /// Queue one H2C: `hdr` (its `total_len` is set here) and `payload`.
    /// Returns the slot. Nothing reaches the device until [`kick`](Self::kick).
    #[inline]
    pub fn submit_h2c(&mut self, mut hdr: H2cHdr, payload: &[u8]) -> Result<u16, Invalid> {
        hdr.total_len = (payload.len() + H2C_HEADER_LEN) as u16;
        let h = hdr.encode();
        self.submit(&h, payload, false)
    }

    /// Queue one firmware download part (`rtw89_h2c_tx(rtwdev, skb, true)`:
    /// the descriptor's `FW_DL`, no H2C header).
    #[inline]
    pub fn submit_fwdl(&mut self, part: &[u8]) -> Result<u16, Invalid> {
        self.submit(&[], part, true)
    }

    /// `rtw89_hci_tx_kick_off(RTW89_TXCH_CH12)`: [`Fence::DmaWrite`], then
    /// the host index.
    #[inline]
    pub fn kick<B: Barrier + ?Sized>(&mut self, b: &B) {
        b.fence(Fence::DmaWrite);
        self.regs.write16(self.idx_reg.offset, self.idx.wp());
        self.rung = self.idx.wp();
    }

    /// `rtw89_pci_reclaim_tx_fwcmd()`: read the device's index and release
    /// the slots behind the multi-tag window. Returns the descriptors
    /// consumed since the last look.
    pub fn reclaim(&mut self) -> Result<u16, Error> {
        let reg = self.regs.read(self.idx_reg);
        if reg == u32::MAX {
            return Err(Error::Gone);
        }
        let cnt = self.idx.tx_recalc(reg).ok_or(Fault::BadIndex {
            ring: 12,
            idx: hw_idx(reg),
        })?;
        self.hold.reclaim(&self.idx);
        Ok(cnt)
    }

    /// `rtw89_pci_release_fwcmd(.., release_all)` + the ring reset: every
    /// slot free, indexes 0, descriptors zeroed. The device must be stopped.
    pub fn reset(&mut self) {
        self.idx.reset();
        self.hold.reset();
        self.rung = 0;
        let n = usize::from(self.idx.len()) * TX_BD_SIZE;
        self.bd.zero(0, n);
        self.bd.sync_for_device(0, n);
    }

    /// The index state.
    #[must_use]
    pub const fn state(&self) -> FwCmdState {
        FwCmdState {
            len: self.idx.len(),
            wp: self.idx.wp(),
            rp: self.idx.rp(),
            released: self.hold.released(),
        }
    }

    /// Rebuild a ring from its buffers and a reported state; `None` if the
    /// state is inconsistent with the buffers.
    pub fn from_parts(
        regs: M,
        addr: &ChAddr,
        fmt: FwcmdFormat,
        bd: D,
        slots: D,
        s: FwCmdState,
    ) -> Option<Self> {
        let idx = BdIndex::restore(s.len, s.wp, s.rp)?;
        if s.released >= s.len || bd.len() < usize::from(s.len) * TX_BD_SIZE {
            return None;
        }
        let slot_size = slots.len() / usize::from(s.len);
        if slot_size < SLOT_MIN {
            return None;
        }
        let hold = Holdback::at(s.released);
        Some(Self {
            regs,
            idx_reg: Reg::new(addr.idx as usize),
            bd,
            slots,
            slot_size,
            idx,
            hold,
            rung: s.wp,
            fmt,
        })
    }

    /// Give the buffers back: `(descriptors, slots)`.
    pub fn into_buffers(self) -> (D, D) {
        (self.bd, self.slots)
    }
}
