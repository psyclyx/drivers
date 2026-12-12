//! Copy Engine pipes: the data-path values over HAL SRNGs (`ce.c`).
//!
//! * [`TxPipe`]: one host → target pipe (a `HAL_CE_SRC` ring). Send a
//!   caller [`Segment`] ([`TxPipe::send`]) or bytes copied into the pipe's
//!   own staging slots ([`TxPipe::send_bytes`]); reap completions with
//!   [`TxPipe::complete`].
//! * [`RxPipe`]: one target → host pipe (a `HAL_CE_DST` ring of posted
//!   buffers and its `HAL_CE_DST_STATUS` ring). The pipe owns a pool of
//!   `entries` receive slots; [`RxPipe::recv`] copies one received message
//!   out and re-posts its slot (`ath11k_ce_recv_process_cb()` +
//!   `ath11k_ce_rx_post_pipe()`).
//!
//! Each ring's buffer holds the descriptors and, after them (8-byte
//! aligned), the word the device writes its pointer to. Linux keeps all
//! those words in one shared `hal->rdp` array; the hardware takes a
//! per-ring address (`RING_TP_ADDR`/`RING_HP_ADDR`), so here each ring
//! owns its own and no two pipes share memory.
//!
//! The doorbell is a BAR offset resolved at setup: a shadow register
//! (QCA6390 family) or the ring's pointer register through a static
//! window (QCN9074, QCN9274), so the data path never moves the window.
//!
//! Ordering: a send writes the descriptor, `sync_for_device`,
//! [`Fence::DmaWrite`], then the doorbell (Linux relies on `writel()`).
//! A receive reads the device's head pointer word (`sync_for_cpu`) and,
//! if it moved, [`Fence::DmaRead`] before any descriptor (Linux
//! `dma_rmb()` in `ath11k_hal_srng_access_begin()`); it issues
//! [`Fence::Full`] before moving the tail pointer (Linux `mb()` in
//! `ath11k_hal_srng_access_end()`).

use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio, Segment};

use crate::error::{Error, Fault, Invalid, Result};
use crate::hal::CeRing;
use crate::srng::{DstRing, Geometry, SrcRing};
use crate::wire::ce::{DstDesc, MAX_ADDR, SrcDesc, StatusDesc};

/// `CE_DESC_RING_ALIGN`.
pub const CE_DESC_RING_ALIGN: u64 = 8;

/// Bytes a ring of `entries` entries of `kind` needs: descriptors, then
/// the device's pointer word (8-byte aligned).
#[must_use]
pub const fn ring_bytes(kind: CeRing, entries: u32) -> usize {
    ptr_offset(kind, entries) + 8
}

const fn ptr_offset(kind: CeRing, entries: u32) -> usize {
    let d = (kind.entry_dwords() * entries) as usize * 4;
    (d + 7) & !7
}

fn check_ring<D: DmaBuffer>(buf: &D, kind: CeRing, entries: u32) -> Result<Geometry> {
    if !entries.is_power_of_two() || !(2..=0x4000).contains(&entries) {
        return Err(Invalid::Entries(entries).into());
    }
    let need = ring_bytes(kind, entries);
    if buf.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: buf.len(),
        }
        .into());
    }
    if !buf.bus_addr().is_aligned(CE_DESC_RING_ALIGN) {
        return Err(Invalid::BufferMisaligned {
            align: CE_DESC_RING_ALIGN,
        }
        .into());
    }
    Geometry::new(kind.entry_dwords(), entries).ok_or_else(|| Invalid::Entries(entries).into())
}

/// Read the device-written pointer word of a ring.
#[inline]
fn device_ptr<D: DmaBuffer>(buf: &D, at: usize) -> Result<u32> {
    buf.sync_for_cpu(at, 4);
    match buf.read_u32_le(at) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

/// Zero a ring's descriptors and pointer word and publish them
/// (`memset(srng->ring_base_vaddr, 0, ..)`, `*tp_addr = 0`).
fn zero_ring<D: DmaBuffer>(buf: &mut D, kind: CeRing, entries: u32) {
    let n = ring_bytes(kind, entries);
    buf.zero(0, n);
    buf.sync_for_device(0, n);
}

/// The index state of a [`TxPipe`], for moving it between contexts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxState {
    /// SRNG head pointer (dwords).
    pub hp: u32,
    /// Device tail pointer last read.
    pub tp: u32,
    /// Reap pointer.
    pub reap_hp: u32,
    /// `write_index`.
    pub write_index: u32,
    /// `sw_index`.
    pub sw_index: u32,
}

/// A host → target Copy Engine pipe.
#[derive(Debug)]
pub struct TxPipe<D> {
    ring_buf: D,
    staging: Option<(D, usize)>,
    ring: SrcRing,
    ce: u8,
    doorbell: usize,
    ptr_at: usize,
    write_index: u32,
    sw_index: u32,
    max_len: u32,
    byte_swap: bool,
}

impl<D: DmaBuffer> TxPipe<D> {
    /// A pipe over `ring_buf` (`entries` descriptors), doorbell at BAR
    /// offset `doorbell`, sends at most `max_len` bytes
    /// (`src_sz_max`). Touches nothing; [`crate::Controller::tx_pipe`]
    /// zeroes and programs it.
    pub fn new(ring_buf: D, ce: u8, entries: u32, doorbell: usize, max_len: u32) -> Result<Self> {
        let g = check_ring(&ring_buf, CeRing::Src, entries)?;
        Ok(Self {
            ring_buf,
            staging: None,
            ring: SrcRing::new(g),
            ce,
            doorbell,
            ptr_at: ptr_offset(CeRing::Src, entries),
            write_index: 0,
            sw_index: 0,
            max_len,
            byte_swap: false,
        })
    }

    /// Give the pipe `entries` staging slots of `slot` bytes for
    /// [`send_bytes`](Self::send_bytes) (control messages: HTC, WMI).
    pub fn with_staging(mut self, buf: D, slot: usize) -> Result<Self> {
        let need = slot * self.entries() as usize;
        if buf.len() < need || slot == 0 {
            return Err(Invalid::BufferTooSmall {
                need,
                have: buf.len(),
            }
            .into());
        }
        self.staging = Some((buf, slot));
        Ok(self)
    }

    /// `CE_ATTR_BYTE_SWAP_DATA` (big-endian hosts).
    pub const fn set_byte_swap(&mut self, on: bool) {
        self.byte_swap = on;
    }

    /// The pipe number.
    pub const fn ce(&self) -> u8 {
        self.ce
    }
    /// Entries in the ring.
    pub const fn entries(&self) -> u32 {
        self.ring.geometry().entries()
    }
    /// Bus address of the ring.
    pub fn ring_addr(&self) -> BusAddr {
        self.ring_buf.bus_addr()
    }
    /// Bus address of the device's pointer word.
    pub fn ptr_addr(&self) -> BusAddr {
        self.ring_buf.bus_addr_at(self.ptr_at)
    }
    /// The doorbell's BAR offset.
    pub const fn doorbell(&self) -> usize {
        self.doorbell
    }
    /// Sends in flight (`write_index - sw_index`).
    pub const fn in_flight(&self) -> u32 {
        (self.write_index.wrapping_sub(self.sw_index)) & (self.entries() - 1)
    }

    /// Back to empty with the memory zeroed (setup).
    pub(crate) fn reset(&mut self) {
        let n = self.entries();
        zero_ring(&mut self.ring_buf, CeRing::Src, n);
        self.ring = SrcRing::new(self.ring.geometry());
        self.write_index = 0;
        self.sw_index = 0;
    }

    #[inline]
    fn begin(&mut self) -> Result<()> {
        let tp = device_ptr(&self.ring_buf, self.ptr_at)?;
        if self.ring.set_tp(tp) {
            Ok(())
        } else {
            Err(Fault::RingPointer {
                ring: crate::hal::ring_id(CeRing::Src, self.ce),
                ptr: tp,
            }
            .into())
        }
    }

    /// `ath11k_ce_send()`: describe `seg` (`transfer_id` in the meta
    /// field: the HTC endpoint), publish, ring. Returns the ring index the
    /// send occupies ([`complete`](Self::complete) gives it back).
    #[inline]
    pub fn send<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        mmio: &M,
        seg: Segment,
        transfer_id: u16,
    ) -> Result<u32> {
        if seg.len > self.max_len || seg.len > 0xffff {
            return Err(Invalid::TooLong(seg.len as usize).into());
        }
        if seg.addr.0 > MAX_ADDR {
            return Err(Invalid::Address(seg.addr.0).into());
        }
        self.begin()?;
        if self.ring.num_free() < 1 {
            return Err(Invalid::RingFull.into());
        }
        let Some(at) = self.ring.next_reaped() else {
            return Err(Invalid::RingFull.into());
        };
        let d = SrcDesc {
            addr: seg.addr.0,
            len: seg.len as u16,
            meta: transfer_id,
            byte_swap: self.byte_swap,
            gather: false,
        };
        let off = at as usize * 4;
        self.ring_buf.write_bytes(off, &d.encode());
        self.ring_buf.sync_for_device(off, SrcDesc::SIZE);
        b.fence(Fence::DmaWrite);
        mmio.write32(self.doorbell, self.ring.hp());
        let index = self.write_index;
        self.write_index = (self.write_index + 1) & (self.entries() - 1);
        Ok(index)
    }

    /// Copy `bytes` into the staging slot of the next ring index and send
    /// it. Needs [`with_staging`](Self::with_staging).
    pub fn send_bytes<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        mmio: &M,
        bytes: &[u8],
        transfer_id: u16,
    ) -> Result<u32> {
        let index = self.write_index as usize;
        let seg = {
            let Some((buf, slot)) = self.staging.as_mut() else {
                return Err(Invalid::NoRoom {
                    need: bytes.len(),
                    have: 0,
                }
                .into());
            };
            if bytes.len() > *slot {
                return Err(Invalid::TooLong(bytes.len()).into());
            }
            let off = index * *slot;
            buf.write_bytes(off, bytes);
            buf.sync_for_device(off, bytes.len());
            Segment::new(buf.bus_addr_at(off), bytes.len() as u32)
        };
        self.send(b, mmio, seg, transfer_id)
    }

    /// `ath11k_ce_completed_send_next()`: the ring index of the oldest send
    /// the target has consumed, or `None`.
    #[inline]
    pub fn complete(&mut self) -> Result<Option<u32>> {
        self.begin()?;
        if self.ring.reap_next().is_none() {
            return Ok(None);
        }
        let index = self.sw_index;
        self.sw_index = (self.sw_index + 1) & (self.entries() - 1);
        Ok(Some(index))
    }

    /// The index state.
    pub const fn state(&self) -> TxState {
        TxState {
            hp: self.ring.hp(),
            tp: self.ring.cached_tp(),
            reap_hp: self.ring.reap_hp(),
            write_index: self.write_index,
            sw_index: self.sw_index,
        }
    }

    /// Put the index state back (a pipe moving between contexts). `false`
    /// (unchanged) unless every pointer is one of this ring's.
    pub fn restore(&mut self, s: TxState) -> bool {
        let mask = self.entries() - 1;
        match SrcRing::from_parts(self.ring.geometry(), s.hp, s.tp, s.reap_hp) {
            Some(r) if s.write_index <= mask && s.sw_index <= mask => {
                self.ring = r;
                self.write_index = s.write_index;
                self.sw_index = s.sw_index;
                true
            }
            _ => false,
        }
    }

    /// Give the buffers back: the ring and the staging buffer.
    pub fn into_buffers(self) -> (D, Option<D>) {
        (self.ring_buf, self.staging.map(|(b, _)| b))
    }
}

/// One message [`RxPipe::recv`] copied out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Received {
    /// Bytes copied.
    pub len: usize,
    /// The status descriptor's meta data (the transfer id).
    pub meta: u16,
}

/// A target → host Copy Engine pipe with its own pool of receive slots.
#[derive(Debug)]
pub struct RxPipe<D> {
    dst_buf: D,
    status_buf: D,
    pool: D,
    dst: SrcRing,
    status: DstRing,
    ce: u8,
    dst_doorbell: usize,
    status_doorbell: usize,
    dst_ptr_at: usize,
    status_ptr_at: usize,
    write_index: u32,
    sw_index: u32,
    slot: usize,
    /// `rx_buf_needed`.
    needed: u32,
}

impl<D: DmaBuffer> RxPipe<D> {
    /// A pipe over the destination ring buffer, the status ring buffer and
    /// a pool of `entries` slots of `slot` bytes (`src_sz_max`). The
    /// doorbells are BAR offsets. Touches nothing.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        dst_buf: D,
        status_buf: D,
        pool: D,
        ce: u8,
        entries: u32,
        slot: usize,
        dst_doorbell: usize,
        status_doorbell: usize,
    ) -> Result<Self> {
        let gd = check_ring(&dst_buf, CeRing::Dst, entries)?;
        let gs = check_ring(&status_buf, CeRing::Status, entries)?;
        let need = slot * entries as usize;
        if pool.len() < need || slot == 0 || slot > 0xffff {
            return Err(Invalid::BufferTooSmall {
                need,
                have: pool.len(),
            }
            .into());
        }
        Ok(Self {
            dst_buf,
            status_buf,
            pool,
            dst: SrcRing::new(gd),
            status: DstRing::new(gs),
            ce,
            dst_doorbell,
            status_doorbell,
            dst_ptr_at: ptr_offset(CeRing::Dst, entries),
            status_ptr_at: ptr_offset(CeRing::Status, entries),
            write_index: 0,
            sw_index: 0,
            slot,
            needed: entries - 2,
        })
    }

    /// The pipe number.
    pub const fn ce(&self) -> u8 {
        self.ce
    }
    /// Entries per ring.
    pub const fn entries(&self) -> u32 {
        self.dst.geometry().entries()
    }
    /// Receive slot size.
    pub const fn slot(&self) -> usize {
        self.slot
    }
    /// Bus addresses of the destination ring, its pointer word, the status
    /// ring and its pointer word.
    pub fn addrs(&self) -> [BusAddr; 4] {
        [
            self.dst_buf.bus_addr(),
            self.dst_buf.bus_addr_at(self.dst_ptr_at),
            self.status_buf.bus_addr(),
            self.status_buf.bus_addr_at(self.status_ptr_at),
        ]
    }
    /// Doorbells (BAR offsets): destination head, status tail.
    pub const fn doorbells(&self) -> (usize, usize) {
        (self.dst_doorbell, self.status_doorbell)
    }

    pub(crate) fn reset(&mut self) {
        let n = self.entries();
        zero_ring(&mut self.dst_buf, CeRing::Dst, n);
        zero_ring(&mut self.status_buf, CeRing::Status, n);
        self.dst = SrcRing::new(self.dst.geometry());
        self.status = DstRing::new(self.status.geometry());
        self.write_index = 0;
        self.sw_index = 0;
        // `rx_buf_needed = nentries - 2`.
        self.needed = n - 2;
    }

    /// `ath11k_ce_rx_post_pipe()`: post every slot the pipe still owes
    /// the target. Returns how many were posted.
    pub fn replenish<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, mmio: &M) -> Result<u32> {
        let tp = device_ptr(&self.dst_buf, self.dst_ptr_at)?;
        if !self.dst.set_tp(tp) {
            return Err(Fault::RingPointer {
                ring: crate::hal::ring_id(CeRing::Dst, self.ce),
                ptr: tp,
            }
            .into());
        }
        let mut posted = 0;
        while self.needed > 0 && self.dst.num_free() >= 1 {
            let Some(at) = self.dst.next_entry() else {
                break;
            };
            let slot = self.write_index as usize * self.slot;
            // The slot is the device's from here on: nothing the CPU
            // wrote earlier may land on top of what it writes.
            self.pool.sync_for_device(slot, self.slot);
            let d = DstDesc {
                addr: self.pool.bus_addr_at(slot).0,
            };
            let off = at as usize * 4;
            self.dst_buf.write_bytes(off, &d.encode());
            self.dst_buf.sync_for_device(off, DstDesc::SIZE);
            self.write_index = (self.write_index + 1) & (self.entries() - 1);
            self.needed -= 1;
            posted += 1;
        }
        if posted > 0 {
            b.fence(Fence::DmaWrite);
            mmio.write32(self.dst_doorbell, self.dst.hp());
        }
        Ok(posted)
    }

    /// `ath11k_ce_completed_recv_next()` + `ath11k_ce_recv_process_cb()`:
    /// copy the next received message into `out` and give its slot back to
    /// the target. `Ok(None)`: nothing received. A length of zero or
    /// beyond the slot is [`Fault::RxLength`] (the message is dropped and
    /// the slot re-posted, as Linux frees the skb).
    pub fn recv<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        mmio: &M,
        out: &mut [u8],
    ) -> Result<Option<Received>> {
        let hp = device_ptr(&self.status_buf, self.status_ptr_at)?;
        if !self.status.geometry().valid(hp) {
            return Err(Fault::RingPointer {
                ring: crate::hal::ring_id(CeRing::Status, self.ce),
                ptr: hp,
            }
            .into());
        }
        if self.status.set_hp(hp) {
            b.fence(Fence::DmaRead);
        }
        let Some(at) = self.status.next_entry() else {
            return Ok(None);
        };
        let off = at as usize * 4;
        self.status_buf.sync_for_cpu(off, StatusDesc::SIZE);
        let mut raw = [0u8; StatusDesc::SIZE];
        self.status_buf.read_bytes(off, &mut raw);
        let st = StatusDesc::decode(&raw);
        // Linux clears LEN so a stale length is never taken for a new one.
        let flags = u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]);
        self.status_buf
            .write_u32_le(off, StatusDesc::cleared_flags(flags));
        self.status_buf.sync_for_device(off, 4);
        let slot = self.sw_index as usize * self.slot;
        self.sw_index = (self.sw_index + 1) & (self.entries() - 1);
        self.needed += 1;
        b.fence(Fence::Full);
        mmio.write32(self.status_doorbell, self.status.tp());
        let len = st.len as usize;
        let r = if len == 0 || len > self.slot || len > out.len() {
            Err(Fault::RxLength {
                len,
                max: self.slot.min(out.len()),
            }
            .into())
        } else {
            self.pool.sync_for_cpu(slot, len);
            self.pool.read_bytes(slot, &mut out[..len]);
            Ok(Some(Received { len, meta: st.meta }))
        };
        self.replenish(b, mmio)?;
        r
    }

    /// Give the buffers back: destination ring, status ring, pool.
    pub fn into_buffers(self) -> (D, D, D) {
        (self.dst_buf, self.status_buf, self.pool)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ring_bytes_hold_the_pointer_word() {
        assert_eq!(ring_bytes(CeRing::Src, 16), 16 * 16 + 8);
        assert_eq!(ring_bytes(CeRing::Dst, 4), 4 * 8 + 8);
        assert_eq!(ptr_offset(CeRing::Dst, 2) % 8, 0);
    }
}
