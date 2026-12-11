//! The receive data path: a descriptor ring over `DmaBuffer`, refilled
//! with caller-provided buffer addresses and drained on `DD` (Linux
//! `netdev.c`: `e1000_alloc_rx_buffers()`, `e1000_clean_rx_irq()`,
//! `e1000e_update_rdt_wa()`, `e1000_rx_checksum()`; 82574L datasheet §7.1).
//!
//! The caller owns the frame buffers: it posts their bus addresses with
//! [`RxQueue::refill`], and [`RxQueue::receive`] tells it which slot a
//! frame landed in and how long it is. The driver never touches payload.
//!
//! ## Memory ordering
//!
//! [`RxQueue::ring_doorbell`] issues [`Fence::DmaWrite`](hw::Fence)
//! before the `RDT` store (Linux `wmb()` in `e1000_alloc_rx_buffers()`);
//! [`RxQueue::receive`] issues [`Fence::DmaRead`](hw::Fence) after
//! seeing `DD` and before reading the rest of the descriptor (`dma_rmb()`
//! in `e1000_clean_rx_irq()`).

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Reg, Slot};

use crate::error::{Error, Fault, Invalid};
use crate::regs::{RCTL, Rctl, rdt};
use crate::tx::{RING_ALIGN, check_geometry};
use crate::wire::rx::{
    EXT_STATUS_OFFSET, LEGACY_STATUS_OFFSET, RxChecksum, RxErrors, RxExtStatus, RxExtWriteback,
    RxLegacyWriteback, RxStatus, rx_checksum_verdict, rx_read_desc,
};
use crate::wire::{DESC_SHIFT, DESC_SIZE};

/// Which 16-byte receive descriptor layout the ring uses. Linux always
/// sets `RFCTL.EXTEN` and uses [`Extended`](RxFormat::Extended); legacy is
/// here for completeness and for the model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RxFormat {
    /// `RFCTL.EXTEN` = 0.
    Legacy,
    /// `RFCTL.EXTEN` = 1, `RCTL.DTYP` = 0.
    #[default]
    Extended,
}

/// Receive buffer sizes `RCTL.BSIZE/BSEX` can express
/// (`e1000_setup_rctl()`); Linux uses 2048 unless jumbo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxBufferSize {
    /// 256 bytes.
    B256,
    /// 512 bytes.
    B512,
    /// 1024 bytes.
    B1024,
    /// 2048 bytes (Linux default).
    B2048,
    /// 4096 bytes.
    B4096,
    /// 8192 bytes.
    B8192,
    /// 16384 bytes.
    B16384,
}

impl RxBufferSize {
    /// From a byte count (`adapter->rx_buffer_len`), `None` if not encodable.
    #[must_use]
    pub const fn from_bytes(bytes: u32) -> Option<Self> {
        Some(match bytes {
            256 => Self::B256,
            512 => Self::B512,
            1024 => Self::B1024,
            2048 => Self::B2048,
            4096 => Self::B4096,
            8192 => Self::B8192,
            16384 => Self::B16384,
            _ => return None,
        })
    }
    /// Bytes.
    #[must_use]
    pub const fn bytes(self) -> u32 {
        match self {
            Self::B256 => 256,
            Self::B512 => 512,
            Self::B1024 => 1024,
            Self::B2048 => 2048,
            Self::B4096 => 4096,
            Self::B8192 => 8192,
            Self::B16384 => 16384,
        }
    }
    /// `(BSIZE, BSEX)` for `RCTL`.
    #[must_use]
    pub const fn rctl_encoding(self) -> (u32, u32) {
        use crate::regs::bsize::{SZ_256, SZ_512, SZ_1024, SZ_2048, SZ_4096, SZ_8192, SZ_16384};
        match self {
            Self::B2048 => SZ_2048,
            Self::B1024 => SZ_1024,
            Self::B512 => SZ_512,
            Self::B256 => SZ_256,
            Self::B16384 => SZ_16384,
            Self::B8192 => SZ_8192,
            Self::B4096 => SZ_4096,
        }
    }
    /// Decode `RCTL` (for the model). `BSIZE` 0 is 2048 regardless of `BSEX`.
    #[must_use]
    pub fn from_rctl(rctl: Rctl) -> Self {
        match (rctl.get(Rctl::BSIZE), rctl.get(Rctl::BSEX)) {
            (1, 0) => Self::B1024,
            (2, 0) => Self::B512,
            (3, 0) => Self::B256,
            (1, _) => Self::B16384,
            (2, _) => Self::B8192,
            (3, _) => Self::B4096,
            _ => Self::B2048,
        }
    }
}

/// What the ring must know about how frames are delivered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxOptions {
    /// Descriptor layout.
    pub format: RxFormat,
    /// The MAC strips the FCS (`RCTL.SECRC`, `FLAG2_CRC_STRIPPING`); when
    /// false the reported length is reduced by 4 as `e1000_clean_rx_irq()`
    /// does ("adjust length to remove Ethernet CRC").
    pub crc_stripped: bool,
    /// Deliver frames with frame errors instead of dropping them
    /// (`NETIF_F_RXALL`).
    pub accept_errors: bool,
    /// Read `RDT` back after writing it (`FLAG2_PCIM2PCI_ARBITER_WA`).
    pub verify_tail: bool,
}

impl Default for RxOptions {
    fn default() -> Self {
        Self {
            format: RxFormat::Extended,
            crc_stripped: true,
            accept_errors: false,
            verify_tail: false,
        }
    }
}

/// A received frame, in the caller's buffer at `slot`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxFrame {
    /// The descriptor (and so the buffer the caller posted there).
    pub slot: Slot,
    /// Bytes of frame in the buffer, FCS excluded when known to be present
    /// (`crc_stripped == false`).
    pub len: u16,
    /// Status bits.
    pub status: RxStatus,
    /// Error bits.
    pub errors: RxErrors,
    /// 802.1Q tag if `VP`.
    pub vlan: Option<u16>,
    /// Hardware checksum verdict (`e1000_rx_checksum()`).
    pub checksum: RxChecksum,
    /// RSS hash (extended only; 0 otherwise).
    pub rss: u32,
    /// A timestamp was taken for this frame (`TST`, extended only).
    pub timestamped: bool,
}

/// Why a descriptor was consumed without delivering a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxDrop {
    /// Part of a frame that spanned several buffers ("All receives must
    /// fit into a single buffer"); every piece up to and including the
    /// `EOP` one is dropped (`FLAG2_IS_DISCARDING`).
    Fragment,
    /// A frame error (`E1000_RXDEXT_ERR_FRAME_ERR_MASK`).
    FrameError(RxErrors),
}

/// One consumed descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rx {
    /// A good frame.
    Frame(RxFrame),
    /// The buffer at `slot` is free again but carried nothing usable.
    Dropped {
        /// The descriptor.
        slot: Slot,
        /// Why.
        reason: RxDrop,
    },
}

impl Rx {
    /// The slot either way (the caller re-posts its buffer).
    #[inline(always)]
    #[must_use]
    pub const fn slot(&self) -> Slot {
        match self {
            Rx::Frame(f) => f.slot,
            Rx::Dropped { slot, .. } => *slot,
        }
    }
}

/// A receive descriptor ring and its tail register: a [`DescRing`] of
/// 16-byte descriptors whose doorbell is `RDT`. The driver is the producer
/// of empty buffers; the hardware consumes them and writes frames back.
pub struct RxQueue<M, D> {
    ring: DescRing<D, ConstShift<DESC_SHIFT>>,
    regs: M,
    rdt: Reg<u32>,
    index: u8,
    opts: RxOptions,
    discarding: bool,
}

impl<M: Mmio, D: DmaBuffer> RxQueue<M, D> {
    /// A ring of `count` descriptors (64..=4096, multiple of 8) over `buf`
    /// for hardware queue `index`. Zeroes the descriptors so no stale `DD`
    /// is seen. The ring starts empty: post buffers with
    /// [`refill`](Self::refill).
    pub fn new(buf: D, regs: M, index: u8, count: u32, opts: RxOptions) -> Result<Self, Error> {
        check_geometry(index, count)?;
        let mut ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        ring.zero();
        Ok(Self {
            ring,
            regs,
            rdt: rdt(usize::from(index)),
            index,
            opts,
            discarding: false,
        })
    }

    /// Hardware queue index.
    #[inline(always)]
    #[must_use]
    pub const fn index(&self) -> u8 {
        self.index
    }
    /// Descriptors in the ring.
    #[inline(always)]
    #[must_use]
    pub const fn count(&self) -> u32 {
        self.ring.size()
    }
    /// Bytes of descriptor memory (`RDLEN`).
    #[inline(always)]
    #[must_use]
    pub fn len_bytes(&self) -> u32 {
        self.ring.len_bytes() as u32
    }
    /// Bus address of descriptor 0 (`RDBAL/RDBAH`).
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.ring.bus_addr()
    }
    /// Next descriptor the caller fills (`next_to_use`).
    #[inline(always)]
    #[must_use]
    pub const fn tail(&self) -> Slot {
        self.ring.tail()
    }
    /// Next descriptor hardware will complete (`next_to_clean`).
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> Slot {
        self.ring.head()
    }
    /// Buffers posted to hardware and not yet consumed.
    #[inline(always)]
    #[must_use]
    pub const fn posted(&self) -> u32 {
        self.ring.len()
    }
    /// Descriptors the caller can still post (`e1000_desc_unused()`).
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.ring.free()
    }
    /// Options in effect.
    #[inline(always)]
    #[must_use]
    pub const fn options(&self) -> RxOptions {
        self.opts
    }
    /// Change the options (the controller does this in `configure_rx`).
    pub fn set_options(&mut self, opts: RxOptions) {
        self.opts = opts;
    }
    /// Is a multi-buffer frame being discarded (`FLAG2_IS_DISCARDING`)?
    #[inline(always)]
    #[must_use]
    pub const fn is_discarding(&self) -> bool {
        self.discarding
    }
    /// Has the tail moved since the last `RDT` write?
    #[inline(always)]
    #[must_use]
    pub const fn needs_doorbell(&self) -> bool {
        self.ring.needs_doorbell()
    }

    /// Post buffers (`e1000_alloc_rx_buffers()` without the allocation):
    /// writes the read-format descriptor for each address at the tail
    /// until the ring is full or `addrs` runs out. Returns how many were
    /// posted. Does not ring `RDT`; follow with
    /// [`ring_doorbell`](Self::ring_doorbell) (Linux writes the tail every
    /// `E1000_RX_BUFFER_WRITE` buffers and at the end).
    #[inline]
    pub fn refill(&mut self, addrs: impl Iterator<Item = BusAddr>) -> u32 {
        let mut n = 0;
        for addr in addrs {
            if self.ring.push(&rx_read_desc(addr.0)).is_none() {
                break;
            }
            n += 1;
        }
        n
    }

    /// Post one buffer. `false` if the ring is full.
    #[inline]
    pub fn post(&mut self, addr: BusAddr) -> bool {
        self.refill(core::iter::once(addr)) == 1
    }

    /// Publish the tail: fence, one 32-bit store to `RDT`. With
    /// `verify_tail`, read it back (`e1000e_update_rdt_wa()`): a mismatch
    /// disables the receiver and returns `Fault::DoorbellRejected`.
    #[inline]
    pub fn ring_doorbell<B: Barrier + ?Sized>(&mut self, hal: &B) -> Result<(), Error> {
        let tail = self.ring.ring_doorbell(hal, &self.regs, self.rdt);
        if self.opts.verify_tail && self.regs.read(self.rdt) != tail {
            self.regs.modify(RCTL, |r| r.without(Rctl::EN));
            return Err(Fault::DoorbellRejected.into());
        }
        Ok(())
    }

    /// Is a completed descriptor waiting at the head? One load and a
    /// compare (`staterr & E1000_RXD_STAT_DD`).
    #[inline(always)]
    #[must_use]
    pub fn has_pending(&self) -> bool {
        if self.ring.is_empty() {
            return false;
        }
        let base = self.ring.offset(self.ring.head());
        let buf = self.ring.buffer();
        match self.opts.format {
            RxFormat::Extended => {
                buf.sync_for_cpu(base + EXT_STATUS_OFFSET, 4);
                RxExtStatus(buf.read_u32_le(base + EXT_STATUS_OFFSET)).is_set(RxExtStatus::DD)
            }
            RxFormat::Legacy => {
                buf.sync_for_cpu(base + LEGACY_STATUS_OFFSET, 1);
                RxStatus(buf.read_u8(base + LEGACY_STATUS_OFFSET)).is_set(RxStatus::DD)
            }
        }
    }

    /// Consume the descriptor at the head if the hardware has completed it
    /// (`e1000_clean_rx_irq()` loop body). The caller re-posts the slot's
    /// buffer (or a new one) with [`post`](Self::post)/[`refill`](Self::refill).
    #[inline]
    pub fn receive<B: Barrier + ?Sized>(&mut self, hal: &B) -> Option<Rx> {
        if !self.has_pending() {
            return None;
        }
        // read descriptor and rx_buffer_info after status DD
        hal.fence(Fence::DmaRead);
        let slot = self.ring.head();
        let base = self.ring.offset(slot);
        self.ring.buffer().sync_for_cpu(base, DESC_SIZE);
        let mut d = [0u8; DESC_SIZE];
        self.ring.buffer().read_bytes(base, &mut d);
        let (status, errors, mut length, vlan, rss, timestamped) = match self.opts.format {
            RxFormat::Extended => {
                let wb = RxExtWriteback::decode(&d);
                let se = wb.status_error;
                (
                    se.status(),
                    se.errors(),
                    wb.length,
                    wb.vlan,
                    wb.rss,
                    se.is_set(RxExtStatus::TST),
                )
            }
            RxFormat::Legacy => {
                let wb = RxLegacyWriteback::decode(&d);
                (wb.status, wb.errors, wb.length, wb.vlan, 0, false)
            }
        };
        let _ = self.ring.pop();
        let eop = status.is_set(RxStatus::EOP);
        // !EOP means multiple descriptors were used to store a single
        // packet; toss it and every fragment up to the one with EOP.
        if !eop {
            self.discarding = true;
        }
        if self.discarding {
            if eop {
                self.discarding = false;
            }
            return Some(Rx::Dropped {
                slot,
                reason: RxDrop::Fragment,
            });
        }
        if errors.is_frame_error() && !self.opts.accept_errors {
            return Some(Rx::Dropped {
                slot,
                reason: RxDrop::FrameError(errors),
            });
        }
        if !self.opts.crc_stripped {
            length = length.saturating_sub(4);
        }
        Some(Rx::Frame(RxFrame {
            slot,
            len: length,
            status,
            errors,
            vlan: status.is_set(RxStatus::VP).then_some(vlan),
            checksum: rx_checksum_verdict(status, errors),
            rss,
            timestamped,
        }))
    }

    /// Back to empty after a reset (`e1000_clean_rx_ring()`). The caller
    /// re-posts its buffers.
    pub fn reset(&mut self) {
        self.ring.reset();
        self.discarding = false;
        self.ring.zero();
    }

    /// The descriptor memory (tests, models).
    pub fn buffer(&self) -> &D {
        self.ring.buffer()
    }
    /// Mutable descriptor memory (a test device writes completions through it).
    pub fn buffer_mut(&mut self) -> &mut D {
        self.ring.buffer_mut()
    }
    /// The register handle.
    pub fn mmio(&self) -> &M {
        &self.regs
    }
    /// Give back the descriptor memory and the register handle (teardown).
    pub fn into_buffers(self) -> (D, M) {
        (self.ring.into_buffer(), self.regs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use std::vec;
    use std::vec::Vec;

    type TestHal = NopHal<ArrayMmio<0x1000>, HostDma<Vec<u8>>>;
    type Q = RxQueue<ArrayMmio<0x1000>, HostDma<Vec<u8>>>;

    fn queue(count: u32, opts: RxOptions) -> Q {
        RxQueue::new(
            HostDma::new(vec![0xffu8; count as usize * 16], BusAddr(0x10_0000)),
            ArrayMmio::new(),
            0,
            count,
            opts,
        )
        .unwrap()
    }

    fn complete(q: &mut Q, slot: u32, status: u8, errors: u8, len: u16, vlan: u16) {
        let wb = RxExtWriteback {
            mrq: 0,
            rss: 0xABCD,
            status_error: RxExtStatus::from_parts(RxStatus(status), RxErrors(errors)),
            length: len,
            vlan,
        };
        q.buffer_mut().write_bytes(slot as usize * 16, &wb.encode());
    }

    #[test]
    fn refill_receive_cycle() {
        let hal = TestHal::new();
        let mut q = queue(64, RxOptions::default());
        // new() zeroed the 0xff fill: nothing pending.
        assert!(!q.has_pending());
        let bufs: Vec<BusAddr> = (0..70).map(|i| BusAddr(0x20_0000 + i * 2048)).collect();
        assert_eq!(q.refill(bufs.iter().copied()), 63);
        assert_eq!(q.free(), 0);
        assert!(q.needs_doorbell());
        q.ring_doorbell(&hal).unwrap();
        assert_eq!(q.mmio().word(rdt(0).offset), 63);
        // Descriptor 5 holds buffer 5's address in read format.
        assert_eq!(q.buffer().read_u64_le(5 * 16), 0x20_0000 + 5 * 2048);
        assert_eq!(q.buffer().read_u64_le(5 * 16 + 8), 0);
        assert!(q.receive(&hal).is_none());
        complete(&mut q, 0, 0x03 | 0x20 | 0x08, 0, 64, 0x0123);
        let r = q.receive(&hal).unwrap();
        match r {
            Rx::Frame(f) => {
                assert_eq!(
                    (f.slot, f.len, f.vlan, f.checksum, f.rss),
                    (Slot(0), 64, Some(0x123), RxChecksum::Good, 0xABCD)
                );
            }
            Rx::Dropped { .. } => panic!(),
        }
        assert_eq!(q.head(), Slot(1));
        assert!(q.post(bufs[0]));
        assert_eq!(q.tail(), Slot(0));
        q.ring_doorbell(&hal).unwrap();
        assert_eq!(q.mmio().word(rdt(0).offset), 0);
    }

    #[test]
    fn discarding_and_errors_follow_clean_rx_irq() {
        let hal = TestHal::new();
        let mut q = queue(
            64,
            RxOptions {
                crc_stripped: false,
                ..Default::default()
            },
        );
        q.refill((0..8).map(|i| BusAddr(0x1000 * (i + 1))));
        // A frame spanning slots 0 (no EOP) and 1 (EOP): both dropped.
        complete(&mut q, 0, 0x01, 0, 2048, 0);
        complete(&mut q, 1, 0x03, 0, 100, 0);
        assert_eq!(
            q.receive(&hal),
            Some(Rx::Dropped {
                slot: Slot(0),
                reason: RxDrop::Fragment
            })
        );
        assert!(q.is_discarding());
        assert_eq!(
            q.receive(&hal),
            Some(Rx::Dropped {
                slot: Slot(1),
                reason: RxDrop::Fragment
            })
        );
        assert!(!q.is_discarding());
        // CRC error: dropped.
        complete(&mut q, 2, 0x03, 0x01, 64, 0);
        assert_eq!(
            q.receive(&hal),
            Some(Rx::Dropped {
                slot: Slot(2),
                reason: RxDrop::FrameError(RxErrors(1))
            })
        );
        // Good frame with the FCS in the buffer: length minus 4; TCP checksum error reported, not dropped.
        complete(&mut q, 3, 0x03 | 0x20, 0x20, 68, 0);
        match q.receive(&hal).unwrap() {
            Rx::Frame(f) => {
                assert_eq!((f.len, f.checksum, f.vlan), (64, RxChecksum::Bad, None));
            }
            Rx::Dropped { .. } => panic!(),
        }
        // accept_errors delivers bad frames.
        q.set_options(RxOptions {
            accept_errors: true,
            ..q.options()
        });
        complete(&mut q, 4, 0x03, 0x01, 64, 0);
        assert!(matches!(q.receive(&hal), Some(Rx::Frame(_))));
        assert_eq!(q.receive(&hal), None);
        assert_eq!(q.posted(), 3);
    }

    #[test]
    fn legacy_format() {
        let hal = TestHal::new();
        let mut q = queue(
            64,
            RxOptions {
                format: RxFormat::Legacy,
                ..Default::default()
            },
        );
        q.post(BusAddr(0x5000));
        let wb = RxLegacyWriteback {
            addr: 0x5000,
            length: 60,
            csum: 0,
            status: RxStatus(0x03),
            errors: RxErrors(0),
            vlan: 0,
        };
        q.buffer_mut().write_bytes(0, &wb.encode());
        assert!(q.has_pending());
        match q.receive(&hal).unwrap() {
            Rx::Frame(f) => assert_eq!((f.slot, f.len, f.rss), (Slot(0), 60, 0)),
            Rx::Dropped { .. } => panic!(),
        }
        assert_eq!(RxBufferSize::from_bytes(2048), Some(RxBufferSize::B2048));
        assert_eq!(RxBufferSize::from_bytes(3000), None);
        assert_eq!(RxBufferSize::B4096.rctl_encoding(), (3, 1));
        assert_eq!(
            RxBufferSize::from_rctl(Rctl(0x0203_0000)),
            RxBufferSize::B4096
        );
        assert_eq!(RxBufferSize::from_rctl(Rctl(0)), RxBufferSize::B2048);
    }
}
