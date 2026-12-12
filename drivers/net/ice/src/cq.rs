//! A control queue: the send queue (ATQ) the driver posts commands on and
//! the receive queue (ARQ) firmware posts events on (Linux `ice_controlq.c`:
//! `ice_init_sq()`, `ice_init_rq()`, `ice_alloc_rq_bufs()`,
//! `ice_cfg_cq_regs()`, `ice_cfg_rq_regs()`, `ice_shutdown_sq()`,
//! `ice_shutdown_rq()`, `ice_check_sq_alive()`, `ice_clean_sq()`,
//! `ice_sq_send_cmd()`, `ice_sq_done()`, `ice_clean_rq_elem()`;
//! `ice_main.c` `__ice_clean_ctrlq()`, `ice_ctrlq_pending()`).
//!
//! The admin queue (to firmware) and the PF mailbox (to VFs) are two
//! instances of [`ControlQueue`] over different [`CqRegs`]. The queue is a
//! value with the sync primitives only — [`submit`](ControlQueue::submit)
//! / [`poll`](ControlQueue::poll) and [`receive`](ControlQueue::receive)
//! — that never wait; the controller's `async fn command` is the thin
//! wrapper that waits under a bound.
//!
//! ## Memory
//!
//! Two caller buffers per queue:
//!
//! * `sq`: the send ring (`sq_len` × 32 bytes) followed by one command
//!   buffer of `sq_buf` bytes. Linux allocates a buffer per send slot but
//!   holds `sq_lock` across every command and waits for it, so only one
//!   is ever in use; here the queue takes one command at a time and says
//!   so ([`Invalid::CommandInFlight`]).
//! * `rq`: the receive ring (`rq_len` × 32 bytes) followed by `rq_len`
//!   event buffers of `rq_buf` bytes, posted at start and re-posted as
//!   each event is consumed.
//!
//! ## Ordering
//!
//! [`start`](ControlQueue::start) zeroes and posts the rings and issues
//! `Fence::DmaWrite` before the base and enable registers;
//! [`submit`](ControlQueue::submit) syncs the descriptor and buffer for
//! the device and fences before the `ATQT` store; [`poll`](ControlQueue::poll)
//! and [`receive`](ControlQueue::receive) fence `DmaRead` after the head
//! register says firmware is done, then sync for the CPU before reading.

use hw::{Barrier, ByteSource, ConstShift, DescRing, DmaBuffer, Fence, Mmio};

use crate::error::{Error, Fault, Invalid, Result};
use crate::regs::{CQ_HEAD_MASK, CqLen, CqRegs};
use crate::wire::aq::{AqFlags, DESC_SHIFT, DESC_SIZE, Desc, LG_BUF, MAX_BUF_LEN};

/// Ring lengths and buffer sizes of one control queue
/// (`num_sq_entries`, `num_rq_entries`, `sq_buf_size`, `rq_buf_size`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// Send ring length (2..=1023).
    pub sq_len: u16,
    /// Receive ring length (2..=1023).
    pub rq_len: u16,
    /// The command buffer (at most 4096).
    pub sq_buf: u16,
    /// Each event buffer (at most 4096).
    pub rq_buf: u16,
}

impl Geometry {
    /// `ice_set_ctrlq_len()` for the admin queue: `ICE_AQ_LEN` (192)
    /// descriptors each way, 4 KiB buffers.
    pub const ADMIN: Self = Self {
        sq_len: 192,
        rq_len: 192,
        sq_buf: 4096,
        rq_buf: 4096,
    };
    /// `ice_set_ctrlq_len()` for the mailbox: `ICE_MBXSQ_LEN` (64) send,
    /// `PF_MBX_ARQLEN_ARQLEN_M` (1023) receive, 4 KiB buffers.
    pub const MAILBOX: Self = Self {
        sq_len: 64,
        rq_len: 1023,
        sq_buf: 4096,
        rq_buf: 4096,
    };

    /// Bytes the `sq` buffer must hold.
    #[must_use]
    pub const fn sq_bytes(&self) -> usize {
        self.sq_len as usize * DESC_SIZE + self.sq_buf as usize
    }
    /// Bytes the `rq` buffer must hold.
    #[must_use]
    pub const fn rq_bytes(&self) -> usize {
        self.rq_len as usize * (DESC_SIZE + self.rq_buf as usize)
    }
    /// Can the length registers express it?
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        self.sq_len >= 2
            && self.sq_len as u32 <= CQ_HEAD_MASK
            && self.rq_len >= 2
            && self.rq_len as u32 <= CQ_HEAD_MASK
            && self.sq_buf as usize <= MAX_BUF_LEN
            && self.rq_buf as usize <= MAX_BUF_LEN
            && self.rq_buf > 0
    }
}

/// Ring base alignment the driver requires. Linux allocates the rings
/// with `dma_alloc_coherent()` (page aligned); descriptors need 32.
pub const RING_ALIGN: u64 = 64;

/// The indirect buffer of a command.
#[derive(Clone, Copy)]
pub enum Data<'a> {
    /// A direct command.
    None,
    /// Send these bytes (`RD` is the descriptor's to set).
    Write(&'a [u8]),
    /// A zeroed buffer of this many bytes for the response.
    Read(u16),
    /// Send this many bytes, byte `i` computed by the function: a large,
    /// regular buffer (a package section request, an RSS table) built
    /// straight into the command buffer instead of in a future.
    Gen(u16, &'a (dyn Fn(usize) -> u8 + Sync)),
}

impl core::fmt::Debug for Data<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::None => f.write_str("None"),
            Self::Write(b) => f.debug_tuple("Write").field(&b.len()).finish(),
            Self::Read(n) => f.debug_tuple("Read").field(n).finish(),
            Self::Gen(n, _) => f.debug_tuple("Gen").field(n).finish(),
        }
    }
}

impl Data<'_> {
    const fn len(&self) -> usize {
        match self {
            Self::None => 0,
            Self::Write(b) => <[u8]>::len(b),
            Self::Read(n) | Self::Gen(n, _) => *n as usize,
        }
    }
}

/// A command handed to firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ticket {
    /// Its opcode.
    pub opcode: u16,
    slot: u32,
}

/// A completed command: the descriptor firmware wrote back and how many
/// bytes of response its buffer holds ([`ControlQueue::response`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// The written-back descriptor.
    pub desc: Desc,
    /// Valid response bytes.
    pub len: u16,
}

/// An event from the receive queue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Event {
    /// The descriptor (opcode, `ERR`, return value, cookies).
    pub desc: Desc,
    /// Message bytes (`min(datalen, rq_buf)`, `e->msg_len`).
    pub len: u16,
}

impl Event {
    /// `ERR` set (`ice_clean_rq_elem()` returns `-EIO` but consumes it).
    #[must_use]
    pub const fn is_error(&self) -> bool {
        self.desc.flags.is_set(AqFlags::ERR)
    }
}

/// Error indications cleared from the length registers
/// (`__ice_clean_ctrlq()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct QueueErrors {
    /// Receive queue `VFE`/`OVFL`/`CRIT` seen.
    pub rq: CqLen,
    /// Send queue `VFE`/`OVFL`/`CRIT` seen.
    pub sq: CqLen,
}

impl QueueErrors {
    /// Anything at all?
    #[must_use]
    pub const fn any(&self) -> bool {
        self.rq.0 != 0 || self.sq.0 != 0
    }
    /// An event was dropped for lack of a posted buffer.
    #[must_use]
    pub const fn overflow(&self) -> bool {
        self.rq.is_set(CqLen::OVFL)
    }
}

#[derive(Debug, Clone, Copy)]
struct Pending {
    slot: u32,
    opcode: u16,
    len: u16,
}

/// One control queue pair over caller memory.
pub struct ControlQueue<D> {
    regs: CqRegs,
    geo: Geometry,
    sq: DescRing<D, ConstShift<DESC_SHIFT>>,
    rq: D,
    rq_ntc: u32,
    pending: Option<Pending>,
    response: u16,
    live: bool,
}

/// A window of a DMA buffer as a [`ByteSource`]: the response of the last
/// command, or an event's message. Reads past the window read zeros.
#[derive(Debug, Clone, Copy)]
pub struct Window<'a, D> {
    buf: &'a D,
    base: usize,
    len: usize,
}

impl<D: DmaBuffer> ByteSource for Window<'_, D> {
    fn len(&self) -> usize {
        self.len
    }
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        dst.fill(0);
        if offset >= self.len {
            return;
        }
        let n = dst.len().min(self.len - offset);
        self.buf.read_bytes(self.base + offset, &mut dst[..n]);
    }
}

impl<D: DmaBuffer> ControlQueue<D> {
    /// A queue over `sq` and `rq` for the registers `regs` (admin or
    /// mailbox). Validates sizes and alignment; touches nothing.
    pub fn new(regs: CqRegs, sq: D, rq: D, geo: Geometry) -> Result<Self> {
        if !geo.is_valid() {
            return Err(Invalid::QueueGeometry {
                len: geo.sq_len.max(geo.rq_len),
                buf: geo.sq_buf.max(geo.rq_buf),
            }
            .into());
        }
        if sq.len() < geo.sq_bytes() {
            return Err(Invalid::BufferTooSmall {
                need: geo.sq_bytes(),
                have: sq.len(),
            }
            .into());
        }
        if rq.len() < geo.rq_bytes() {
            return Err(Invalid::BufferTooSmall {
                need: geo.rq_bytes(),
                have: rq.len(),
            }
            .into());
        }
        if !rq.bus_addr().is_aligned(RING_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: RING_ALIGN }.into());
        }
        let sq = DescRing::new(
            sq,
            u32::from(geo.sq_len),
            ConstShift::<DESC_SHIFT>,
            RING_ALIGN,
        )
        .map_err(Invalid::from)?;
        Ok(Self {
            regs,
            geo,
            sq,
            rq,
            rq_ntc: 0,
            pending: None,
            response: 0,
            live: false,
        })
    }

    /// The geometry.
    #[must_use]
    pub const fn geometry(&self) -> Geometry {
        self.geo
    }
    /// The register block.
    #[must_use]
    pub const fn regs(&self) -> CqRegs {
        self.regs
    }
    /// Started and not stopped?
    #[must_use]
    pub const fn is_started(&self) -> bool {
        self.live
    }
    /// A command is in flight.
    #[must_use]
    pub const fn in_flight(&self) -> Option<u16> {
        match self.pending {
            Some(p) => Some(p.opcode),
            None => None,
        }
    }

    fn sq_buf_offset(&self) -> usize {
        usize::from(self.geo.sq_len) * DESC_SIZE
    }
    fn rq_buf_offset(&self, i: u32) -> usize {
        usize::from(self.geo.rq_len) * DESC_SIZE + i as usize * usize::from(self.geo.rq_buf)
    }

    /// The read-format receive descriptor of slot `i`
    /// (`ice_alloc_rq_bufs()`, and its re-post in `ice_clean_rq_elem()`).
    fn rq_post(&mut self, i: u32) {
        let addr = self.rq.bus_addr_at(self.rq_buf_offset(i)).0;
        let mut d = Desc::default().with_buffer(addr, self.geo.rq_buf);
        // linux: BUF, LB above 512, datalen = buffer size, no SI
        if usize::from(self.geo.rq_buf) <= LG_BUF {
            d.flags = d.flags.without(AqFlags::LB);
        }
        let off = i as usize * DESC_SIZE;
        self.rq.write_bytes(off, &d.encode());
        self.rq.sync_for_device(off, DESC_SIZE);
    }

    /// `ice_init_sq()` + `ice_init_rq()`: zero the send ring, post every
    /// receive buffer, then program head, tail, length/enable and base of
    /// each ring (`ice_cfg_cq_regs()`), checking the base reads back, and
    /// hand firmware every receive descriptor but one (`ARQT = len - 1`).
    pub fn start<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, regs: &M) -> Result<()> {
        self.sq.reset();
        self.sq.zero();
        self.pending = None;
        for i in 0..u32::from(self.geo.rq_len) {
            self.rq_post(i);
        }
        self.rq_ntc = 0;
        // linux: dma_alloc_coherent() memory, written before the enable
        b.fence(Fence::DmaWrite);
        let r = self.regs;
        let sq_base = self.sq.bus_addr().0;
        cfg_ring(
            regs,
            r.atqh,
            r.atqt,
            r.atqlen,
            r.atqbal,
            r.atqbah,
            self.geo.sq_len,
            sq_base,
        )?;
        let rq_base = self.rq.bus_addr().0;
        cfg_ring(
            regs,
            r.arqh,
            r.arqt,
            r.arqlen,
            r.arqbal,
            r.arqbah,
            self.geo.rq_len,
            rq_base,
        )?;
        regs.write(r.arqt, u32::from(self.geo.rq_len) - 1);
        self.live = true;
        Ok(())
    }

    /// `ice_shutdown_sq()` + `ice_shutdown_rq()`: zero head, tail, length
    /// and base of both rings. Any command in flight is abandoned.
    pub fn stop<M: Mmio>(&mut self, regs: &M) {
        let r = self.regs;
        for reg in [r.atqh, r.atqt] {
            regs.write(reg, 0);
        }
        regs.write(r.atqlen, CqLen(0));
        for reg in [r.atqbal, r.atqbah, r.arqh, r.arqt] {
            regs.write(reg, 0);
        }
        regs.write(r.arqlen, CqLen(0));
        regs.write(r.arqbal, 0);
        regs.write(r.arqbah, 0);
        self.pending = None;
        self.live = false;
    }

    /// `ice_check_sq_alive()`: length and enable read back as programmed.
    #[must_use]
    pub fn is_alive<M: Mmio>(&self, regs: &M) -> bool {
        let v = regs.read(self.regs.atqlen).0;
        v & (CqLen::LEN.mask() | CqLen::ENABLE.mask())
            == u32::from(self.geo.sq_len) | CqLen::ENABLE.mask()
    }

    /// Either ring flagged critical by firmware (`*_ATQCRIT` / `*_ARQCRIT`),
    /// as `ice_sq_send_cmd()` checks after a timeout. `None`: gone.
    #[must_use]
    pub fn critical<M: Mmio>(&self, regs: &M) -> Option<bool> {
        let rq = regs.read(self.regs.arqlen);
        let sq = regs.read(self.regs.atqlen);
        if rq.is_all_ones() || sq.is_all_ones() {
            return None;
        }
        Some(rq.is_set(CqLen::CRIT) || sq.is_set(CqLen::CRIT))
    }

    /// `__ice_clean_ctrlq()`'s first half: read both length registers and
    /// write back any `VFE`/`OVFL`/`CRIT` cleared.
    pub fn take_errors<M: Mmio>(&self, regs: &M) -> Result<QueueErrors> {
        let mask = CqLen::VFE.mask() | CqLen::OVFL.mask() | CqLen::CRIT.mask();
        let mut seen = QueueErrors::default();
        for (reg, out) in [
            (self.regs.arqlen, &mut seen.rq),
            (self.regs.atqlen, &mut seen.sq),
        ] {
            let v = regs.read(reg);
            if v.is_all_ones() {
                return Err(Error::Gone);
            }
            if v.0 & mask != 0 {
                *out = CqLen(v.0 & mask);
                regs.write(reg, CqLen(v.0 & !mask));
            }
        }
        Ok(seen)
    }

    /// Post one command (`ice_sq_send_cmd()` up to the doorbell): reclaim
    /// what firmware consumed (`ice_clean_sq()`), copy the descriptor and
    /// any buffer, fence and store the tail. Never waits; the completion
    /// comes back through [`poll`](Self::poll).
    pub fn submit<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        regs: &M,
        desc: Desc,
        data: Data<'_>,
    ) -> Result<Ticket> {
        if !self.live {
            return Err(Invalid::QueueDown.into());
        }
        if self.pending.is_some() {
            return Err(Invalid::CommandInFlight.into());
        }
        let len = data.len();
        if len > usize::from(self.geo.sq_buf) {
            return Err(Invalid::CommandBuffer {
                len,
                max: usize::from(self.geo.sq_buf),
            }
            .into());
        }
        let head = regs.read(self.regs.atqh);
        if head == u32::MAX {
            return Err(Error::Gone);
        }
        if head >= u32::from(self.geo.sq_len) {
            return Err(Fault::HeadOverrun { head }.into());
        }
        // ice_clean_sq(): everything before the head is consumed.
        let _ = self.sq.set_head(head);
        let Some(slot) = self.sq.claim() else {
            return Err(Fault::QueueFull.into());
        };
        let mut d = desc;
        let off = self.sq_buf_offset();
        match data {
            Data::None => {}
            Data::Write(bytes) => {
                self.sq.buffer_mut().write_bytes(off, bytes);
                self.sq.buffer().sync_for_device(off, len);
            }
            Data::Read(n) => {
                self.sq.buffer_mut().zero(off, usize::from(n));
                self.sq.buffer().sync_for_device(off, usize::from(n));
            }
            Data::Gen(n, byte) => {
                let mut chunk = [0u8; 64];
                let mut at = 0usize;
                while at < usize::from(n) {
                    let k = (usize::from(n) - at).min(chunk.len());
                    for (j, c) in chunk[..k].iter_mut().enumerate() {
                        *c = byte(at + j);
                    }
                    self.sq.buffer_mut().write_bytes(off + at, &chunk[..k]);
                    at += k;
                }
                self.sq.buffer().sync_for_device(off, usize::from(n));
            }
        }
        if !matches!(data, Data::None) {
            let addr = self.sq.buffer().bus_addr_at(off).0;
            d = d.with_buffer(addr, len as u16);
        }
        self.sq.write(slot, &d.encode());
        self.sq.ring_doorbell(b, regs, self.regs.atqt);
        self.pending = Some(Pending {
            slot: slot.0,
            opcode: desc.opcode,
            len: len as u16,
        });
        Ok(Ticket {
            opcode: desc.opcode,
            slot: slot.0,
        })
    }

    /// Has firmware finished the command in flight (`ice_sq_done()`: the
    /// head caught up with the tail)? One register read while it has not;
    /// on completion the written-back descriptor, its response length
    /// checked against the buffer sent (`"Return len > than buf len"`).
    pub fn poll<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        regs: &M,
    ) -> Result<Option<Completion>> {
        let Some(p) = self.pending else {
            return Ok(None);
        };
        let head = regs.read(self.regs.atqh);
        if head == u32::MAX {
            self.pending = None;
            return Err(Error::Gone);
        }
        if head & CQ_HEAD_MASK != self.sq.tail().0 {
            return Ok(None);
        }
        b.fence(Fence::DmaRead);
        let off = p.slot as usize * DESC_SIZE;
        self.sq.buffer().sync_for_cpu(off, DESC_SIZE);
        let mut raw = [0u8; DESC_SIZE];
        self.sq.buffer().read_bytes(off, &mut raw);
        let desc = Desc::decode(&raw);
        let _ = self.sq.set_head(head & CQ_HEAD_MASK);
        self.pending = None;
        let len = if p.len == 0 { 0 } else { desc.datalen };
        if len > p.len {
            self.response = 0;
            return Err(Fault::ResponseTooLong { len, max: p.len }.into());
        }
        self.sq
            .buffer()
            .sync_for_cpu(self.sq_buf_offset(), usize::from(len));
        self.response = len;
        Ok(Some(Completion { desc, len }))
    }

    /// Forget the command in flight after a timeout (Linux returns `-EIO`
    /// and leaves the descriptor on the ring; firmware may still complete
    /// it, which the next [`submit`](Self::submit) reclaims).
    pub fn abandon(&mut self) {
        self.pending = None;
        self.response = 0;
    }

    /// The last completion's response bytes.
    #[must_use]
    pub fn response(&self) -> Window<'_, D> {
        Window {
            buf: self.sq.buffer(),
            base: self.sq_buf_offset(),
            len: usize::from(self.response),
        }
    }

    /// Are events waiting (`ice_ctrlq_pending()`)? `None`: gone.
    #[must_use]
    pub fn has_event<M: Mmio>(&self, regs: &M) -> Option<bool> {
        let h = regs.read(self.regs.arqh);
        (h != u32::MAX).then_some(h & CQ_HEAD_MASK != self.rq_ntc)
    }

    /// Consume one event (`ice_clean_rq_elem()`): `f` sees the descriptor
    /// and the message, then the buffer is re-posted and `ARQT` moved to
    /// it. `Ok(None)` when firmware has written nothing new.
    pub fn receive<B: Barrier + ?Sized, M: Mmio, R>(
        &mut self,
        b: &B,
        regs: &M,
        f: impl FnOnce(&Event, &Window<'_, D>) -> R,
    ) -> Result<Option<R>> {
        if !self.live {
            return Err(Invalid::QueueDown.into());
        }
        let head = regs.read(self.regs.arqh);
        if head == u32::MAX {
            return Err(Error::Gone);
        }
        let ntu = head & CQ_HEAD_MASK;
        if ntu == self.rq_ntc {
            return Ok(None);
        }
        if ntu >= u32::from(self.geo.rq_len) {
            return Err(Fault::HeadOverrun { head }.into());
        }
        b.fence(Fence::DmaRead);
        let i = self.rq_ntc;
        let off = i as usize * DESC_SIZE;
        self.rq.sync_for_cpu(off, DESC_SIZE);
        let mut raw = [0u8; DESC_SIZE];
        self.rq.read_bytes(off, &mut raw);
        let desc = Desc::decode(&raw);
        let len = desc.datalen.min(self.geo.rq_buf);
        let base = self.rq_buf_offset(i);
        self.rq.sync_for_cpu(base, usize::from(len));
        let ev = Event { desc, len };
        let r = f(
            &ev,
            &Window {
                buf: &self.rq,
                base,
                len: usize::from(len),
            },
        );
        self.rq_post(i);
        b.fence(Fence::DmaWrite);
        regs.write(self.regs.arqt, i);
        self.rq_ntc = if i + 1 == u32::from(self.geo.rq_len) {
            0
        } else {
            i + 1
        };
        Ok(Some(r))
    }

    /// The next receive slot (`next_to_clean`), for moving the queue
    /// between contexts with its buffers.
    #[must_use]
    pub const fn rq_next(&self) -> u32 {
        self.rq_ntc
    }

    /// The send ring buffer (tests, models).
    #[must_use]
    pub fn sq_buffer(&self) -> &D {
        self.sq.buffer()
    }
    /// The receive ring buffer (tests, models).
    #[must_use]
    pub fn rq_buffer(&self) -> &D {
        &self.rq
    }

    /// Hand back both buffers (after [`stop`](Self::stop)).
    pub fn into_buffers(self) -> (D, D) {
        (self.sq.into_buffer(), self.rq)
    }
}

/// `ice_cfg_cq_regs()`.
#[allow(clippy::too_many_arguments)]
fn cfg_ring<M: Mmio>(
    regs: &M,
    head: hw::Reg<u32>,
    tail: hw::Reg<u32>,
    len: hw::Reg<CqLen>,
    bal: hw::Reg<u32>,
    bah: hw::Reg<u32>,
    count: u16,
    base: u64,
) -> Result<()> {
    regs.write(head, 0);
    regs.write(tail, 0);
    regs.write(
        len,
        CqLen(0)
            .with(CqLen::LEN, u32::from(count))
            .with(CqLen::ENABLE, 1),
    );
    regs.write(bal, base as u32);
    regs.write(bah, (base >> 32) as u32);
    let back = regs.read(bal);
    if back == base as u32 {
        Ok(())
    } else if back == u32::MAX {
        Err(Error::Gone)
    } else {
        Err(Fault::QueueConfig.into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regs::CqRegs;
    use hw::Reg;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use std::vec;
    use std::vec::Vec;

    type Q = ControlQueue<HostDma<Vec<u8>>>;
    type R = ArrayMmio<16>;
    /// The admin queue layout at small offsets, so an `ArrayMmio` holds it.
    const ADMINQ: CqRegs = CqRegs {
        atqbal: Reg::new(0x00),
        atqbah: Reg::new(0x04),
        atqlen: Reg::new(0x08),
        atqh: Reg::new(0x0c),
        atqt: Reg::new(0x10),
        arqbal: Reg::new(0x14),
        arqbah: Reg::new(0x18),
        arqlen: Reg::new(0x1c),
        arqh: Reg::new(0x20),
        arqt: Reg::new(0x24),
    };
    const GEO: Geometry = Geometry {
        sq_len: 4,
        rq_len: 4,
        sq_buf: 512,
        rq_buf: 256,
    };

    fn queue() -> Q {
        ControlQueue::new(
            ADMINQ,
            HostDma::new(vec![0; GEO.sq_bytes()], BusAddr(0x1_0000)),
            HostDma::new(vec![0; GEO.rq_bytes()], BusAddr(0x2_0000)),
            GEO,
        )
        .unwrap()
    }

    #[test]
    fn geometry_is_checked() {
        let bad = Geometry {
            sq_len: 1024,
            ..GEO
        };
        assert!(
            ControlQueue::new(
                ADMINQ,
                HostDma::new(vec![0; 1 << 16], BusAddr(0)),
                HostDma::new(vec![0; 1 << 16], BusAddr(0)),
                bad
            )
            .is_err()
        );
        assert!(
            ControlQueue::new(
                ADMINQ,
                HostDma::new(vec![0; 10], BusAddr(0)),
                HostDma::new(vec![0; GEO.rq_bytes()], BusAddr(0)),
                GEO
            )
            .is_err()
        );
        assert_eq!(Geometry::ADMIN.sq_bytes(), 192 * 32 + 4096);
    }

    #[test]
    fn start_programs_and_posts() {
        let hal = NopHal::new();
        let regs: R = ArrayMmio::new();
        let mut q = queue();
        // The base register must read back: ArrayMmio stores writes.
        q.start(&hal, &regs).unwrap();
        assert_eq!(regs.word(ADMINQ.atqbal.offset), 0x1_0000);
        assert_eq!(regs.word(ADMINQ.arqt.offset), 3);
        assert_eq!(regs.word(ADMINQ.atqlen.offset), 0x8000_0004);
        let mut d = [0u8; 32];
        q.rq_buffer().read_bytes(32, &mut d);
        let r = Desc::decode(&d);
        assert!(r.flags.is_set(AqFlags::BUF));
        assert_eq!((r.datalen, r.addr()), (256, 0x2_0000 + 4 * 32 + 256));
        assert!(q.is_alive(&regs));
    }

    #[test]
    fn one_command_at_a_time_and_completion_on_head() {
        let hal = NopHal::new();
        let regs: R = ArrayMmio::new();
        let mut q = queue();
        q.start(&hal, &regs).unwrap();
        let t = q
            .submit(&hal, &regs, Desc::direct(0x000A), Data::Read(64))
            .unwrap();
        assert_eq!(t.opcode, 0x000A);
        assert_eq!(regs.word(ADMINQ.atqt.offset), 1);
        assert!(matches!(
            q.submit(&hal, &regs, Desc::direct(1), Data::None),
            Err(Error::Invalid(Invalid::CommandInFlight))
        ));
        assert_eq!(q.poll(&hal, &regs).unwrap(), None);
        // Firmware: write back with 32 bytes of response, move the head.
        let mut d = [0u8; 32];
        q.sq_buffer().read_bytes(0, &mut d);
        let mut wb = Desc::decode(&d);
        wb.flags = wb.flags.with(AqFlags::DD, 1).with(AqFlags::CMP, 1);
        wb.datalen = 32;
        q.sq.buffer_mut().write_bytes(0, &wb.encode());
        q.sq.buffer_mut().write_bytes(4 * 32, &[7u8; 32]);
        regs.write(ADMINQ.atqh, 1);
        let c = q.poll(&hal, &regs).unwrap().unwrap();
        assert_eq!(c.len, 32);
        assert_eq!(q.response().u8_at(31), 7);
        assert_eq!(q.response().u8_at(32), 0);
        assert!(q.submit(&hal, &regs, Desc::direct(1), Data::None).is_ok());
    }

    #[test]
    fn events_are_consumed_and_reposted() {
        let hal = NopHal::new();
        let regs: R = ArrayMmio::new();
        let mut q = queue();
        q.start(&hal, &regs).unwrap();
        assert_eq!(q.receive(&hal, &regs, |_, _| ()).unwrap(), None);
        let ev = Desc {
            opcode: 0x0607,
            datalen: 4,
            ..Desc::default()
        };
        q.rq.write_bytes(0, &ev.encode());
        q.rq.write_bytes(4 * 32, &[1, 2, 3, 4]);
        regs.write(ADMINQ.arqh, 1);
        assert_eq!(q.has_event(&regs), Some(true));
        let got = q
            .receive(&hal, &regs, |e, w| (e.desc.opcode, w.u32_at(0)))
            .unwrap();
        assert_eq!(got, Some((0x0607, 0x0403_0201)));
        assert_eq!(regs.word(ADMINQ.arqt.offset), 0);
        assert_eq!(q.has_event(&regs), Some(false));
    }
}
