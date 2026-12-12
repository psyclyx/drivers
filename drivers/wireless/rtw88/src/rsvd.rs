//! The beacon queue as the reserved-page writer (Linux `pci.c`
//! `rtw_pci_write_data_rsvd_page()`, `rtw_pci_release_rsvd_page()`,
//! `rtw_pci_tx_write_data(.., RTW_TX_QUEUE_BCN)`).
//!
//! The beacon queue has one descriptor and no index register: the host
//! writes the descriptor (with the own bit in `psb_len`), points
//! `TXBD_DESA_BCNQ` at it, and sets `PCI_BCNQ_FLAG` in `TXBD_BCN_WORK`; the
//! device copies the packet into the TX FIFO's reserved pages and sets
//! `BCN_VALID`. Linux uses it for beacons, the driver's reserved pages
//! (null frames, PS-Poll, ..) and, on 3081 parts, every 4 KiB part of the
//! firmware download. This value owns the descriptor and one packet
//! buffer; [`Controller::write_rsvd_page`](crate::ctrl::Controller::write_rsvd_page)
//! does the register half.

use hw::{BusAddr, DmaBuffer};

use crate::error::{Error, Invalid};
use crate::tx::{BD_ALIGN, check};
use crate::wire::bd::{TX_BD_SIZE, TXBD_OWN, TxBd, psb_len};
use crate::wire::fw::DLFW_PART_SIZE;
use crate::wire::txdesc::TxDesc;

/// The payload a [`RsvdPage`] must hold for a firmware download part.
pub const RSVD_PAYLOAD_MIN: usize = DLFW_PART_SIZE as usize;

/// The beacon queue's descriptor and packet buffer.
pub struct RsvdPage<D> {
    bd: D,
    buf: D,
    desc_sz: u8,
}

impl<D: DmaBuffer> RsvdPage<D> {
    /// The beacon queue over `bd` (one 16-byte descriptor) and `buf` (a
    /// `desc_sz`-byte packet descriptor and at least [`RSVD_PAYLOAD_MIN`]
    /// bytes of payload). Zeroes the descriptor; writes nothing to the device.
    pub fn new(mut bd: D, buf: D, desc_sz: u8) -> Result<Self, Error> {
        check(&bd, TX_BD_SIZE, BD_ALIGN)?;
        check(&buf, usize::from(desc_sz) + RSVD_PAYLOAD_MIN, BD_ALIGN)?;
        bd.zero(0, TX_BD_SIZE);
        bd.sync_for_device(0, TX_BD_SIZE);
        Ok(Self { bd, buf, desc_sz })
    }

    /// The descriptor's bus address (`TXBD_DESA_BCNQ`).
    #[must_use]
    pub fn addr(&self) -> BusAddr {
        self.bd.bus_addr()
    }

    /// The beacon queue for [`Controller::setup`](crate::ctrl::Controller::setup).
    #[must_use]
    pub fn plan(&self) -> crate::tx::RingPlan {
        crate::tx::RingPlan {
            ring: crate::tx::RingId::Tx(crate::queue::TxQueue::Bcn),
            len: 1,
            addr: self.bd.bus_addr(),
        }
    }

    /// The largest payload.
    #[must_use]
    pub fn capacity(&self) -> usize {
        self.buf.len() - usize::from(self.desc_sz)
    }

    /// `rtw_pci_tx_write_data(.., RTW_TX_QUEUE_BCN)`: the packet descriptor
    /// and `payload` into the buffer, the descriptor (own bit set) pointing
    /// at them, both published to the device's view. The device reads them
    /// at the `BCN_WORK` doorbell.
    pub fn load(&mut self, desc: &TxDesc, payload: &[u8]) -> Result<(), Invalid> {
        if payload.len() > self.capacity() || payload.len() > usize::from(u16::MAX) {
            return Err(Invalid::BufferTooSmall {
                need: payload.len(),
                have: self.capacity(),
            });
        }
        let n = usize::from(self.desc_sz);
        let mut d = [0u8; 48];
        desc.encode_into(&mut d[..n.min(48)]);
        self.buf.write_bytes(0, &d[..n.min(48)]);
        self.buf.write_bytes(n, payload);
        self.buf.sync_for_device(0, n + payload.len());
        let bd = TxBd {
            desc_len: u16::from(self.desc_sz),
            psb_len: psb_len((n + payload.len()) as u32) | TXBD_OWN,
            desc_addr: self.buf.bus_addr().0 as u32,
            frame_len: payload.len() as u16,
            frame_addr: self.buf.bus_addr_at(n).0 as u32,
        };
        self.bd.write_bytes(0, &bd.encode());
        self.bd.sync_for_device(0, TX_BD_SIZE);
        Ok(())
    }

    /// Give the buffers back: `(descriptor, packet buffer)`.
    pub fn into_buffers(self) -> (D, D) {
        (self.bd, self.buf)
    }
}
