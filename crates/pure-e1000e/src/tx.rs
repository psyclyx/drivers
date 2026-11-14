//! The transmit data path: a descriptor ring over `DmaBuffer`, filled from
//! caller-provided `(BusAddr, len)` segments and reclaimed on `DD`
//! (Linux `netdev.c`: `e1000_xmit_frame()`, `e1000_tx_map()`,
//! `e1000_tx_queue()`, `e1000_maybe_stop_tx()`, `e1000_clean_tx_irq()`,
//! `e1000e_update_tdt_wa()`; 82574L datasheet §7.2).
//!
//! Everything here is synchronous, `#[inline]`, never waits, never
//! formats. The caller owns the frame buffers: it maps them, hands in bus
//! addresses, and keeps the [`TxHandle`] each transmit returns until
//! [`TxQueue::reclaim`] says the hardware is done with those descriptors.
//! The driver never touches payload.
//!
//! ## Memory ordering
//!
//! [`TxQueue::kick`] issues [`Fence::DmaWrite`] before the `TDT` store
//! (Linux `wmb()` in `e1000_tx_queue()` before `writel(tail)`), and
//! [`TxQueue::reclaim`] issues [`Fence::DmaRead`] after seeing `DD` and
//! before trusting anything else (Linux `dma_rmb()` in
//! `e1000_clean_tx_irq()`).

use pure_hw::{BusAddr, DmaBuffer, Fence, Hal, Mmio, Reg, Ring, Slot};

use crate::error::{Error, Invalid};
use crate::regs::{TCTL, Tctl, tdt};
use crate::wire::tx::{
    ContextDesc, DTYP_D, EXTCMD_TSTAMP, POPTS_IXSM, POPTS_TXSM, STATUS_OFFSET, TxCmd, TxStatus,
};
use crate::wire::{DESC_SIZE, put32, put64};

/// `E1000_MIN_TXD`.
pub const MIN_RING: u32 = 64;
/// `E1000_MAX_TXD`.
pub const MAX_RING: u32 = 4096;
/// `E1000_DEFAULT_TXD`.
pub const DEFAULT_RING: u32 = 256;
/// `REQ_TX_DESCRIPTOR_MULTIPLE`.
pub const RING_MULTIPLE: u32 = 8;
/// Descriptor rings must be 16-byte aligned (the base registers ignore the
/// low 4 bits; Linux's `dma_alloc_coherent` gives pages).
pub const RING_ALIGN: u64 = 16;
/// `TX_WAKE_THRESHOLD`: Linux restarts the queue once this many
/// descriptors are free.
pub const WAKE_THRESHOLD: u32 = 32;
/// The smallest frame the MAC pads with `TCTL.PSP` ("The minimum packet
/// size with TCTL.PSP set is 17 bytes").
pub const MIN_FRAME: u32 = 17;

/// A contiguous piece of a frame in bus memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Segment {
    /// Bus address of the first byte.
    pub addr: BusAddr,
    /// Length in bytes.
    pub len: u32,
}

impl Segment {
    /// A segment.
    #[inline(always)]
    #[must_use]
    pub const fn new(addr: BusAddr, len: u32) -> Self {
        Self { addr, len }
    }
}

/// Hardware offload for one frame (Linux `E1000_TX_FLAGS_CSUM` / `_TSO`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Offload {
    /// None: legacy descriptors.
    #[default]
    None,
    /// Insert one L4 checksum (`e1000_tx_csum()`): the checksum is computed
    /// from byte `start` to the end and stored at `start + offset`.
    Checksum {
        /// `skb_checksum_start_offset`.
        start: u8,
        /// `skb->csum_offset`.
        offset: u8,
        /// The transport protocol is TCP (`E1000_TXD_CMD_TCP`).
        tcp: bool,
    },
    /// TCP segmentation (`e1000_tso()`).
    Tso(Tso),
}

/// TSO parameters, as `e1000_tso()` derives them from the headers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tso {
    /// IPv4 (insert the IP checksum too) or IPv6.
    pub ipv4: bool,
    /// Network header offset (`ipcss`).
    pub ip_start: u8,
    /// Offset of the IPv4 checksum field (`ipcso`).
    pub ip_csum_offset: u8,
    /// Transport header offset (`tucss`).
    pub tcp_start: u8,
    /// Offset of the TCP checksum field (`tucso`).
    pub tcp_csum_offset: u8,
    /// Total header length (`hdr_len`).
    pub hdr_len: u8,
    /// Segment size (`mss`).
    pub mss: u16,
}

/// Per-frame options (Linux `tx_flags`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxFlags {
    /// Insert this 802.1Q tag (`E1000_TX_FLAGS_VLAN`).
    pub vlan: Option<u16>,
    /// Do not append the FCS (`E1000_TX_FLAGS_NO_FCS`).
    pub no_fcs: bool,
    /// Request a hardware timestamp (`E1000_TX_FLAGS_HWTSTAMP`).
    pub timestamp: bool,
    /// Offload.
    pub offload: Offload,
}

/// Limits the controller derives after reset (`adapter->tx_fifo_limit`,
/// `adapter->txd_cmd`) and the arbiter quirk.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxLimits {
    /// Largest data chunk per descriptor ([`crate::mac::tx_fifo_limit`]).
    pub max_per_txd: u32,
    /// Set `IDE` on the last descriptor (`tx_int_delay != 0`).
    pub interrupt_delay: bool,
    /// Read `TDT` back after writing it (`FLAG2_PCIM2PCI_ARBITER_WA`).
    pub verify_tail: bool,
}

impl Default for TxLimits {
    /// The 82574L with Linux's defaults: 8 KiB Tx FIFO minus 96, `IDE`
    /// on (`TxIntDelay` default 8), no arbiter workaround.
    fn default() -> Self {
        Self {
            max_per_txd: (8 << 10) - 96,
            interrupt_delay: true,
            verify_tail: false,
        }
    }
}

/// What a transmit used, kept by the caller until reclaimed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxHandle {
    /// First descriptor (a context descriptor if offloading).
    pub first: Slot,
    /// Last descriptor: the one with `EOP` and `RS`, whose `DD` means the
    /// whole frame is done (`buffer_info[first].next_to_watch`).
    pub last: Slot,
    /// Descriptors used.
    pub count: u32,
}

/// Why a transmit was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxError {
    /// Not enough free descriptors (`e1000_maybe_stop_tx()`): the caller
    /// should reclaim and retry (Linux stops the queue until
    /// `TX_WAKE_THRESHOLD` are free).
    RingFull {
        /// Descriptors the frame needs plus the two-slot gap.
        need: u32,
        /// Descriptors free.
        free: u32,
    },
    /// The frame or its parameters are invalid.
    Invalid(Invalid),
}

impl From<Invalid> for TxError {
    fn from(i: Invalid) -> Self {
        TxError::Invalid(i)
    }
}

impl From<TxError> for Error {
    fn from(e: TxError) -> Self {
        match e {
            TxError::RingFull { .. } => Error::Config("tx ring full"),
            TxError::Invalid(i) => Error::Invalid(i),
        }
    }
}

/// A transmit descriptor ring and its tail register.
pub struct TxQueue<H: Hal> {
    buf: H::Dma,
    regs: H::Mmio,
    ring: Ring,
    tdt: Reg<u32>,
    index: u8,
    rung_tail: u32,
    limits: TxLimits,
}

impl<H: Hal> TxQueue<H> {
    /// A ring of `count` descriptors (64..=4096, multiple of 8) over `buf`
    /// for hardware queue `index` (0 or 1). `regs` is a handle to BAR0; the
    /// queue only touches `TDT(index)` and `TCTL`. Zeroes the descriptors.
    pub fn new(mut buf: H::Dma, regs: H::Mmio, index: u8, count: u32) -> Result<Self, Error> {
        check_ring(&buf, index, count)?;
        buf.zero(0, count as usize * DESC_SIZE);
        buf.sync_for_device(0, count as usize * DESC_SIZE);
        Ok(Self {
            buf,
            regs,
            ring: Ring::new(count),
            tdt: tdt(usize::from(index)),
            index,
            rung_tail: 0,
            limits: TxLimits::default(),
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
    /// Bytes of descriptor memory (`TDLEN`).
    #[inline(always)]
    #[must_use]
    pub const fn len_bytes(&self) -> u32 {
        self.ring.size() * DESC_SIZE as u32
    }
    /// Bus address of descriptor 0 (`TDBAL/TDBAH`).
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// Next descriptor to fill (`next_to_use`).
    #[inline(always)]
    #[must_use]
    pub const fn tail(&self) -> Slot {
        self.ring.tail()
    }
    /// Oldest descriptor not reclaimed (`next_to_clean`).
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> Slot {
        self.ring.head()
    }
    /// `e1000_desc_unused()`.
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.ring.free()
    }
    /// Descriptors handed to hardware and not reclaimed.
    #[inline(always)]
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.ring.len()
    }
    /// Current limits.
    #[inline(always)]
    #[must_use]
    pub const fn limits(&self) -> TxLimits {
        self.limits
    }
    /// Set the limits (the controller does this in `configure_tx`).
    pub fn set_limits(&mut self, limits: TxLimits) {
        self.limits = limits;
    }
    /// Has the tail moved since the last `TDT` write?
    #[inline(always)]
    #[must_use]
    pub const fn needs_kick(&self) -> bool {
        self.ring.tail().0 != self.rung_tail
    }

    /// Descriptors a frame needs: the context descriptor if offloading,
    /// Linux's unconditional `count++`, and one per `max_per_txd` chunk of
    /// every segment (`e1000_xmit_frame()`).
    #[inline]
    #[must_use]
    pub fn descriptors_needed(
        &self,
        segments: impl Iterator<Item = Segment>,
        offload: Offload,
    ) -> u32 {
        descriptors_needed(segments, offload, self.limits.max_per_txd)
    }

    /// Write the descriptors for one frame without ringing the doorbell
    /// (Linux `e1000_xmit_frame()` with `xmit_more`). Follow with
    /// [`kick`](Self::kick), or use [`transmit`](Self::transmit).
    ///
    /// `segments` is walked twice (once to count), hence `Clone`. Fails
    /// with [`TxError::RingFull`] if fewer than `needed + 2` descriptors are
    /// free ("need: count + 2 desc gap to keep tail from touching head").
    #[inline]
    pub fn enqueue<I>(&mut self, segments: I, flags: TxFlags) -> Result<TxHandle, TxError>
    where
        I: Iterator<Item = Segment> + Clone,
    {
        let needed = self.descriptors_needed(segments.clone(), flags.offload);
        let free = self.ring.free();
        if free < needed + 2 {
            return Err(TxError::RingFull {
                need: needed + 2,
                free,
            });
        }
        let first = self.ring.tail();
        // Context descriptor (e1000_tso / e1000_tx_csum).
        let (lower_flags, popts) = match flags.offload {
            Offload::None => (0u32, 0u8),
            Offload::Checksum { start, offset, tcp } => {
                let ctx = ContextDesc::checksum(start, offset, tcp);
                let slot = self.ring.push().unwrap_or(first);
                self.write_desc(slot, &ctx.encode());
                (
                    (u32::from(TxCmd(0).with(TxCmd::DEXT, 1).0) << 24) | DTYP_D,
                    POPTS_TXSM,
                )
            }
            Offload::Tso(t) => {
                let total: u64 = segments.clone().map(|s| u64::from(s.len)).sum();
                let paylen = total.saturating_sub(u64::from(t.hdr_len));
                let ctx = ContextDesc::tso(
                    t.ipv4,
                    t.ip_start,
                    t.ip_csum_offset,
                    t.tcp_start.wrapping_sub(1) as u16,
                    t.tcp_start,
                    t.tcp_csum_offset,
                    t.hdr_len,
                    t.mss,
                    u32::try_from(paylen).unwrap_or(u32::MAX),
                )
                .ok_or(Invalid::TsoPayload(
                    u32::try_from(paylen).unwrap_or(u32::MAX),
                ))?;
                let slot = self.ring.push().unwrap_or(first);
                self.write_desc(slot, &ctx.encode());
                let cmd = TxCmd(0).with(TxCmd::DEXT, 1).with(TxCmd::TSE, 1).0;
                let popts = POPTS_TXSM | if t.ipv4 { POPTS_IXSM } else { 0 };
                ((u32::from(cmd) << 24) | DTYP_D, popts)
            }
        };
        // e1000_tx_queue(): txd_lower / txd_upper common to every data descriptor.
        let mut lower = lower_flags | (u32::from(TxCmd(0).with(TxCmd::IFCS, 1).0) << 24);
        let mut upper = u32::from(popts) << 8;
        if let Some(tag) = flags.vlan {
            lower |= u32::from(TxCmd(0).with(TxCmd::VLE, 1).0) << 24;
            upper |= u32::from(tag) << 16;
        }
        if flags.no_fcs {
            lower &= !(u32::from(TxCmd(0).with(TxCmd::IFCS, 1).0) << 24);
        }
        if flags.timestamp {
            lower |= (u32::from(TxCmd(0).with(TxCmd::DEXT, 1).0) << 24) | DTYP_D;
            upper |= EXTCMD_TSTAMP;
        }
        // e1000_tx_map(): one descriptor per chunk of each segment.
        let max = self.limits.max_per_txd.max(1);
        let mut last = first;
        let mut any = false;
        for seg in segments {
            if seg.len == 0 {
                return Err(Invalid::EmptyFrame.into());
            }
            let mut off = 0u32;
            while off < seg.len {
                let size = (seg.len - off).min(max);
                let slot = self.ring.push().unwrap_or(first);
                let mut d = [0u8; DESC_SIZE];
                put64(&mut d, 0, seg.addr.offset(u64::from(off)).0);
                put32(&mut d, 8, lower | size);
                put32(&mut d, 12, upper);
                self.write_desc(slot, &d);
                last = slot;
                any = true;
                off += size;
            }
        }
        if !any {
            return Err(Invalid::EmptyFrame.into());
        }
        // The last descriptor gets txd_cmd: EOP | IFCS | RS [| IDE]; and
        // "txd_cmd re-enables FCS, so we'll re-disable it here as desired."
        let mut cmd = TxCmd(0)
            .with(TxCmd::EOP, 1)
            .with(TxCmd::IFCS, 1)
            .with(TxCmd::RS, 1);
        if self.limits.interrupt_delay {
            cmd = cmd.with(TxCmd::IDE, 1);
        }
        if flags.no_fcs {
            cmd = cmd.without(TxCmd::IFCS);
        }
        let off = last.offset(DESC_SIZE) + 11;
        let byte = self.buf.read_bytes_u8(off) | cmd.0;
        self.buf.write_bytes(off, &[byte]);
        self.buf.sync_for_device(last.offset(DESC_SIZE), DESC_SIZE);
        let count = self
            .ring
            .tail()
            .0
            .wrapping_sub(first.0)
            .wrapping_add(self.ring.size())
            % self.ring.size();
        Ok(TxHandle { first, last, count })
    }

    #[inline(always)]
    fn write_desc(&mut self, slot: Slot, d: &[u8; DESC_SIZE]) {
        let off = slot.offset(DESC_SIZE);
        self.buf.write_bytes(off, d);
        self.buf.sync_for_device(off, DESC_SIZE);
    }

    /// Publish the tail: fence, one 32-bit store to `TDT`
    /// (`writel(tx_ring->next_to_use, tx_ring->tail)`). With
    /// `verify_tail`, read it back (`e1000e_update_tdt_wa()`): a mismatch
    /// disables the transmitter and returns [`Error::DoorbellRejected`];
    /// the caller must reset.
    #[inline]
    pub fn kick(&mut self, hal: &H) -> Result<(), Error> {
        let tail = self.ring.tail().0;
        hal.fence(Fence::DmaWrite);
        self.regs.write(self.tdt, tail);
        self.rung_tail = tail;
        if self.limits.verify_tail && self.regs.read(self.tdt) != tail {
            self.regs.modify(TCTL, |t| t.without(Tctl::EN));
            return Err(Error::DoorbellRejected);
        }
        Ok(())
    }

    /// [`enqueue`](Self::enqueue) then [`kick`](Self::kick).
    #[inline]
    pub fn transmit<I>(&mut self, hal: &H, segments: I, flags: TxFlags) -> Result<TxHandle, TxError>
    where
        I: Iterator<Item = Segment> + Clone,
    {
        let h = self.enqueue(segments, flags)?;
        // DoorbellRejected is a device fault, not a ring condition; the
        // caller sees it on the next kick or through the controller.
        let _ = self.kick(hal);
        Ok(h)
    }

    /// Has the hardware finished `handle` (`DD` on its last descriptor)?
    /// One byte load and a compare, then a `DmaRead` fence if set.
    #[inline]
    #[must_use]
    pub fn is_done(&self, hal: &H, handle: &TxHandle) -> bool {
        let off = handle.last.offset(DESC_SIZE) + STATUS_OFFSET;
        self.buf.sync_for_cpu(off, 1);
        let done = TxStatus(self.buf.read_bytes_u8(off)).is_set(TxStatus::DD);
        if done {
            hal.fence(Fence::DmaRead);
        }
        done
    }

    /// Reclaim `handle` if it is done: advances the head past its
    /// descriptors and returns the status byte of its last descriptor
    /// (`DD`, and `EC`/`LC`/`TU` errors). Handles must be reclaimed in
    /// transmit order; `handle.first` must be the current head.
    #[inline]
    pub fn reclaim(&mut self, hal: &H, handle: &TxHandle) -> Option<TxStatus> {
        if handle.first != self.ring.head() || !self.is_done(hal, handle) {
            return None;
        }
        let off = handle.last.offset(DESC_SIZE) + STATUS_OFFSET;
        let status = TxStatus(self.buf.read_bytes_u8(off));
        for _ in 0..handle.count {
            let _ = self.ring.pop();
        }
        Some(status)
    }

    /// Linux `e1000_clean_tx_irq()`'s wake condition: enough room to
    /// restart a stopped queue.
    #[inline(always)]
    #[must_use]
    pub const fn should_wake(&self) -> bool {
        self.ring.free() >= WAKE_THRESHOLD
    }

    /// Back to empty after a reset (`e1000_clean_tx_ring()`).
    pub fn reset(&mut self) {
        self.ring.reset();
        self.rung_tail = 0;
        self.buf.zero(0, self.ring.size() as usize * DESC_SIZE);
        self.buf
            .sync_for_device(0, self.ring.size() as usize * DESC_SIZE);
    }

    /// The descriptor memory (tests, models).
    pub fn buffer(&self) -> &H::Dma {
        &self.buf
    }
    /// Mutable descriptor memory (a test device writes `DD` through it).
    pub fn buffer_mut(&mut self) -> &mut H::Dma {
        &mut self.buf
    }
    /// The register handle.
    pub fn mmio(&self) -> &H::Mmio {
        &self.regs
    }
}

/// `e1000_xmit_frame()`'s descriptor count: `ctx + 1 + Σ ceil(len / limit)`.
#[inline]
#[must_use]
pub fn descriptors_needed(
    segments: impl Iterator<Item = Segment>,
    offload: Offload,
    max_per_txd: u32,
) -> u32 {
    let max = max_per_txd.max(1);
    let mut n = u32::from(!matches!(offload, Offload::None)) + 1;
    for s in segments {
        n += s.len.div_ceil(max);
    }
    n
}

fn check_ring<D: DmaBuffer>(buf: &D, index: u8, count: u32) -> Result<(), Invalid> {
    if index > 1 {
        return Err(Invalid::QueueIndex(index));
    }
    if !(MIN_RING..=MAX_RING).contains(&count) || !count.is_multiple_of(RING_MULTIPLE) {
        return Err(Invalid::RingSize(count));
    }
    let need = count as usize * DESC_SIZE;
    if buf.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: buf.len(),
        });
    }
    if !buf.bus_addr().is_aligned(RING_ALIGN) {
        return Err(Invalid::BufferMisaligned { align: RING_ALIGN });
    }
    Ok(())
}

/// Shared with `rx.rs`.
pub(crate) fn check_rx_ring<D: DmaBuffer>(
    buf: &D,
    index: u8,
    count: u32,
    desc_size: usize,
) -> Result<(), Invalid> {
    if index > 1 {
        return Err(Invalid::QueueIndex(index));
    }
    if !(MIN_RING..=MAX_RING).contains(&count) || !count.is_multiple_of(RING_MULTIPLE) {
        return Err(Invalid::RingSize(count));
    }
    let need = count as usize * desc_size;
    if buf.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: buf.len(),
        });
    }
    if !buf.bus_addr().is_aligned(RING_ALIGN) {
        return Err(Invalid::BufferMisaligned { align: RING_ALIGN });
    }
    Ok(())
}

/// One-byte read helper on `DmaBuffer`.
pub(crate) trait ReadU8: DmaBuffer {
    #[inline(always)]
    fn read_bytes_u8(&self, off: usize) -> u8 {
        let mut b = [0u8; 1];
        self.read_bytes(off, &mut b);
        b[0]
    }
}
impl<D: DmaBuffer> ReadU8 for D {}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::tx::{LegacyTxDesc, TxDescKind, tx_desc_kind};
    use pure_hw::dma::HostDma;
    use pure_hw::{ArrayMmio, NopHal};
    use std::vec;
    use std::vec::Vec;

    type TestHal = NopHal<ArrayMmio<0x1000>, HostDma<Vec<u8>>>;

    fn queue(count: u32) -> TxQueue<TestHal> {
        TxQueue::new(
            HostDma::new(vec![0u8; count as usize * 16], BusAddr(0x10_0000)),
            ArrayMmio::new(),
            0,
            count,
        )
        .unwrap()
    }

    fn desc(q: &TxQueue<TestHal>, i: u32) -> [u8; 16] {
        let mut d = [0u8; 16];
        q.buffer().read_bytes(i as usize * 16, &mut d);
        d
    }

    #[test]
    fn rejects_bad_rings() {
        let bad = |count, len, addr| {
            TxQueue::<TestHal>::new(
                HostDma::new(vec![0u8; len], BusAddr(addr)),
                ArrayMmio::new(),
                0,
                count,
            )
            .err()
            .unwrap()
        };
        assert!(matches!(
            bad(60, 4096, 0x1000),
            Error::Invalid(Invalid::RingSize(60))
        ));
        assert!(matches!(
            bad(8192, 65536 * 2, 0x1000),
            Error::Invalid(Invalid::RingSize(8192))
        ));
        assert!(matches!(
            bad(64, 512, 0x1000),
            Error::Invalid(Invalid::BufferTooSmall {
                need: 1024,
                have: 512
            })
        ));
        assert!(matches!(
            bad(64, 1024, 0x1008),
            Error::Invalid(Invalid::BufferMisaligned { align: 16 })
        ));
        assert!(matches!(
            TxQueue::<TestHal>::new(
                HostDma::new(vec![0u8; 1024], BusAddr(0x1000)),
                ArrayMmio::new(),
                2,
                64
            ),
            Err(Error::Invalid(Invalid::QueueIndex(2)))
        ));
    }

    #[test]
    fn legacy_frame_fills_descriptors_like_e1000_tx_queue() {
        let hal = TestHal::new();
        let mut q = queue(64);
        q.set_limits(TxLimits {
            max_per_txd: 100,
            interrupt_delay: true,
            verify_tail: false,
        });
        let segs = [
            Segment::new(BusAddr(0x2000), 150),
            Segment::new(BusAddr(0x3000), 60),
        ];
        assert_eq!(
            q.descriptors_needed(segs.iter().copied(), Offload::None),
            1 + 2 + 1
        );
        let h = q
            .transmit(&hal, segs.iter().copied(), TxFlags::default())
            .unwrap();
        assert_eq!((h.first, h.last, h.count), (Slot(0), Slot(2), 3));
        assert_eq!(q.tail(), Slot(3));
        assert_eq!(q.mmio().word(tdt(0).offset), 3);
        let d0 = LegacyTxDesc::decode(&desc(&q, 0));
        assert_eq!((d0.addr, d0.length), (0x2000, 100));
        assert_eq!(d0.cmd, TxCmd(0).with(TxCmd::IFCS, 1));
        let d1 = LegacyTxDesc::decode(&desc(&q, 1));
        assert_eq!((d1.addr, d1.length), (0x2064, 50));
        let d2 = LegacyTxDesc::decode(&desc(&q, 2));
        assert_eq!((d2.addr, d2.length), (0x3000, 60));
        assert_eq!(
            d2.cmd,
            TxCmd(0)
                .with(TxCmd::IFCS, 1)
                .with(TxCmd::EOP, 1)
                .with(TxCmd::RS, 1)
                .with(TxCmd::IDE, 1)
        );
        assert_eq!(tx_desc_kind(&desc(&q, 2)), TxDescKind::Legacy);
        // Not done yet; the device writes DD on the last descriptor.
        assert!(q.reclaim(&hal, &h).is_none());
        let off = 2 * 16 + 12;
        q.buffer_mut().write_bytes(off, &[0x01]);
        assert_eq!(q.reclaim(&hal, &h), Some(TxStatus(1)));
        assert_eq!(q.head(), Slot(3));
        assert_eq!(q.in_flight(), 0);
    }

    #[test]
    fn offload_writes_context_then_data_descriptors() {
        let hal = TestHal::new();
        let mut q = queue(64);
        let segs = [Segment::new(BusAddr(0x2000), 1000)];
        let flags = TxFlags {
            vlan: Some(0x123),
            offload: Offload::Checksum {
                start: 34,
                offset: 16,
                tcp: true,
            },
            ..Default::default()
        };
        let h = q.transmit(&hal, segs.iter().copied(), flags).unwrap();
        assert_eq!((h.first, h.last, h.count), (Slot(0), Slot(1), 2));
        let c = ContextDesc::decode(&desc(&q, 0));
        assert_eq!((c.tucss, c.tucso, c.cmd.is_set(TxCmd::TCP)), (34, 50, true));
        assert_eq!(tx_desc_kind(&desc(&q, 0)), TxDescKind::Context);
        let d = crate::wire::tx::DataDesc::decode(&desc(&q, 1));
        assert_eq!(tx_desc_kind(&desc(&q, 1)), TxDescKind::Data);
        assert_eq!((d.length, d.popts, d.special), (1000, POPTS_TXSM, 0x123));
        assert!(
            d.cmd.is_set(TxCmd::DEXT)
                && d.cmd.is_set(TxCmd::VLE)
                && d.cmd.is_set(TxCmd::EOP)
                && d.cmd.is_set(TxCmd::RS)
        );
        // TSO: paylen = total - hdr_len, IXSM for IPv4.
        let tso = TxFlags {
            offload: Offload::Tso(Tso {
                ipv4: true,
                ip_start: 14,
                ip_csum_offset: 24,
                tcp_start: 34,
                tcp_csum_offset: 50,
                hdr_len: 54,
                mss: 1448,
            }),
            ..Default::default()
        };
        let segs = [
            Segment::new(BusAddr(0x4000), 54),
            Segment::new(BusAddr(0x5000), 10000),
        ];
        let h = q.transmit(&hal, segs.iter().copied(), tso).unwrap();
        assert_eq!(h.count, 4); // ctx + 54 + 8096 + 1904
        let c = ContextDesc::decode(&desc(&q, h.first.0));
        assert_eq!((c.paylen, c.mss, c.hdr_len, c.ipcse), (10000, 1448, 54, 33));
        assert!(c.is_tso());
        let d = crate::wire::tx::DataDesc::decode(&desc(&q, h.first.0 + 1));
        assert_eq!(d.popts, POPTS_TXSM | POPTS_IXSM);
        assert!(d.cmd.is_set(TxCmd::TSE));
    }

    #[test]
    fn ring_full_and_gap() {
        let hal = TestHal::new();
        let mut q = queue(64);
        let seg = [Segment::new(BusAddr(0x2000), 60)];
        // Each frame needs 1 descriptor; Linux refuses when free < needed(2) + 2.
        let mut handles = Vec::new();
        loop {
            match q.transmit(&hal, seg.iter().copied(), TxFlags::default()) {
                Ok(h) => handles.push(h),
                Err(TxError::RingFull { need, free }) => {
                    assert_eq!(need, 4);
                    assert!(free < 4);
                    break;
                }
                Err(e) => panic!("{e:?}"),
            }
        }
        assert_eq!(handles.len(), 60);
        assert!(!q.should_wake());
        // Reclaim in order; out of order is refused.
        q.buffer_mut()
            .write_bytes(handles[1].last.offset(16) + 12, &[1]);
        assert!(q.reclaim(&hal, &handles[1]).is_none());
        q.buffer_mut()
            .write_bytes(handles[0].last.offset(16) + 12, &[1]);
        assert!(q.reclaim(&hal, &handles[0]).is_some());
        assert!(q.reclaim(&hal, &handles[1]).is_some());
        assert!(
            q.transmit(&hal, seg.iter().copied(), TxFlags::default())
                .is_ok()
        );
        assert!(matches!(
            q.transmit(
                &hal,
                [Segment::new(BusAddr(0), 0)].iter().copied(),
                TxFlags::default()
            ),
            Err(TxError::Invalid(Invalid::EmptyFrame))
        ));
        q.reset();
        assert_eq!((q.head(), q.tail(), q.free()), (Slot(0), Slot(0), 63));
    }

    #[test]
    fn verify_tail_reads_back_tdt() {
        // ArrayMmio always reads back what was written, so this covers the
        // happy path of the arbiter workaround; the mismatch path is a
        // model scenario test (the model drops a TDT write on request).
        let hal = TestHal::new();
        let mut q = queue(64);
        q.set_limits(TxLimits {
            verify_tail: true,
            ..TxLimits::default()
        });
        q.mmio().set_word(TCTL.offset, 2);
        q.enqueue(
            [Segment::new(BusAddr(0x2000), 60)].iter().copied(),
            TxFlags::default(),
        )
        .unwrap();
        assert!(q.needs_kick());
        assert!(q.kick(&hal).is_ok());
        assert!(!q.needs_kick());
        assert_eq!(q.mmio().word(tdt(0).offset), 1);
        assert_eq!(q.mmio().word(TCTL.offset) & 2, 2);
    }
}
