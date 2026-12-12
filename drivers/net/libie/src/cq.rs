//! A control queue: the send queue (ATQ) the driver posts commands on and
//! the receive queue (ARQ) firmware posts events on, over caller memory
//! and a register set given as a value (Linux i40e `i40e_adminq.c`:
//! `i40e_init_asq()`, `i40e_init_arq()`, `i40e_config_asq_regs()`,
//! `i40e_config_arq_regs()`, `i40e_alloc_arq_bufs()`,
//! `i40e_asq_send_command_atomic_exec()`, `i40e_clean_asq()`,
//! `i40e_asq_done()`, `i40e_clean_arq_element()`, `i40e_shutdown_asq()`,
//! `i40e_shutdown_arq()`; ice `ice_controlq.c`: `ice_init_sq()`,
//! `ice_init_rq()`, `ice_alloc_rq_bufs()`, `ice_cfg_cq_regs()`,
//! `ice_cfg_rq_regs()`, `ice_shutdown_sq()`, `ice_shutdown_rq()`,
//! `ice_check_sq_alive()`, `ice_clean_sq()`, `ice_sq_send_cmd()`,
//! `ice_sq_done()`, `ice_clean_rq_elem()`; `__ice_clean_ctrlq()`,
//! `ice_ctrlq_pending()`).
//!
//! i40e's admin queue, ice's admin queue and mailbox (and iavf's) are the
//! same protocol over ten registers at different offsets ([`CqRegs`]: the
//! `ICE_CQ_INIT_REGS` macro and `i40e_adminq_init_regs()` differ only in
//! names). [`ControlQueue`] is the sync half of the command channel, like
//! nvme's `submit_admin`/`poll_admin`: [`submit`](ControlQueue::submit)
//! writes a descriptor (and its indirect buffer) and rings `ATQT`;
//! [`poll`](ControlQueue::poll) is one look at `ATQH` ("AQ designers
//! suggest use of head for better timing reliability than DD bit");
//! [`receive`](ControlQueue::receive) takes one event and re-posts its
//! buffer; none waits. [`command`](ControlQueue::command) is the thin
//! `async` wrapper that waits under a bound and tells a critical queue
//! from a slow command.
//!
//! ## Memory
//!
//! Two caller buffers, aligned to [`Geometry::align`]:
//!
//! * `sq`: the send ring (`sq_len` × 32 bytes) followed by one command
//!   buffer of `sq_buf` bytes. Linux allocates a buffer per send slot but
//!   holds `asq_mutex`/`sq_lock` across every command and waits for it, so
//!   only one is ever in use; here the queue takes one command at a time
//!   and says so ([`Invalid::CommandInFlight`]).
//! * `rq`: the receive ring (`rq_len` × 32 bytes) followed by `rq_len`
//!   event buffers of `rq_buf` bytes, posted at start and re-posted as
//!   each event is consumed.
//!
//! ## Memory ordering
//!
//! [`start`](ControlQueue::start) zeroes and posts the rings and issues
//! `Fence::DmaWrite` before the base and enable registers;
//! [`submit`](ControlQueue::submit) syncs the descriptor and buffer for
//! the device and fences before the `ATQT` store; [`poll`](ControlQueue::poll)
//! and [`receive`](ControlQueue::receive) fence `DmaRead` after the head
//! register says firmware is done, then sync for the CPU before reading;
//! a re-posted receive descriptor is fenced before the `ARQT` store.

use core::marker::PhantomData;

use hw::wait::{self, Bound};
use hw::{Barrier, ByteSource, ConstShift, DescRing, DmaBuffer, Fence, Hal, Mmio, Reg};

use crate::desc::{AqFlags, AqRc, DESC_SHIFT, DESC_SIZE, Desc, MAX_BUF_LEN};
use crate::error::{Fault, Invalid, Vocab, Wait, fault, invalid, label};

hw::bitfield! {
    /// `*_ATQLEN`/`*_ARQLEN` (i40e `PF_ATQLEN`, ice `PF_FW_ATQLEN`,
    /// `PF_MBX_ATQLEN`): ring length, error latches and the enable bit.
    pub struct CqLen(u32) {
        /// Ring length in descriptors (`ATQLEN`/`ARQLEN`, 10 bits).
        LEN: [0..10],
        /// A VF error (`ATQVFE`), written 1 to clear.
        VFE: [28],
        /// Overflow (`ATQOVFL`): an event was dropped for lack of a buffer.
        OVFL: [29],
        /// Critical error (`ATQCRIT`): firmware gave up on the queue.
        CRIT: [30],
        /// Queue enable (`ATQENABLE`).
        ENABLE: [31],
    }
}

/// `*_ATQH_ATQH_M` (and the other heads and tails): 10 bits.
pub const HEAD_MASK: u32 = 0x3FF;

/// One control queue's ten registers (`ICE_CQ_INIT_REGS`,
/// `i40e_adminq_init_regs()`), from the driver's `regs!` map.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CqRegs {
    /// Send queue base, low.
    pub atqbal: Reg<u32>,
    /// Send queue base, high.
    pub atqbah: Reg<u32>,
    /// Send queue length and enable.
    pub atqlen: Reg<CqLen>,
    /// Send queue head.
    pub atqh: Reg<u32>,
    /// Send queue tail.
    pub atqt: Reg<u32>,
    /// Receive queue base, low.
    pub arqbal: Reg<u32>,
    /// Receive queue base, high.
    pub arqbah: Reg<u32>,
    /// Receive queue length and enable.
    pub arqlen: Reg<CqLen>,
    /// Receive queue head.
    pub arqh: Reg<u32>,
    /// Receive queue tail.
    pub arqt: Reg<u32>,
}

/// How many bytes of a command's buffer a completion hands back: the two
/// drivers differ, each after its Linux.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Response {
    /// The whole buffer sent (`i40e_asq_send_command()` copies
    /// `buff_size`, whatever `datalen` firmware wrote: an `ENOMEM` answer's
    /// `datalen` is the size it wants).
    Sent,
    /// `datalen` as firmware wrote it, which must not exceed the buffer
    /// sent (`ice_sq_send_cmd()`: "Return len > than buf len", `-EIO`).
    Written,
}

/// Ring lengths, buffer sizes and the driver's rules for one control
/// queue (`num_sq_entries`, `num_rq_entries`, `sq_buf_size`,
/// `rq_buf_size`, the DMA alignment, the response length).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// Send ring length (2..=1023).
    pub sq_len: u16,
    /// Receive ring length (2..=1023).
    pub rq_len: u16,
    /// The command buffer (at most 4096).
    pub sq_buf: u16,
    /// Each event buffer (1..=4096).
    pub rq_buf: u16,
    /// Alignment of both caller buffers (a power of two; at least 32).
    pub align: u64,
    /// What a completion's response covers.
    pub response: Response,
}

impl Geometry {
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
            && self.sq_len as u32 <= HEAD_MASK
            && self.rq_len >= 2
            && self.rq_len as u32 <= HEAD_MASK
            && self.sq_buf <= MAX_BUF_LEN
            && self.rq_buf <= MAX_BUF_LEN
            && self.rq_buf > 0
            && self.align.is_power_of_two()
            && self.align >= DESC_SIZE as u64
    }
}

/// The indirect buffer of a command.
#[derive(Clone, Copy)]
pub enum Data<'a> {
    /// A direct command.
    None,
    /// Send these bytes (`RD` is the descriptor's to set); firmware may
    /// write its response over them.
    Write(&'a [u8]),
    /// A zeroed buffer of this many bytes for the response.
    Read(u16),
    /// Send this many bytes, byte `i` computed by the function: a large,
    /// regular buffer (a package section request, an RSS table) built
    /// straight into the command buffer instead of in a future.
    Gen(u16, &'a (dyn Fn(usize) -> u8 + Sync)),
    /// The first this-many bytes of the command buffer, already written
    /// with [`ControlQueue::stage`] (a list built in place, element by
    /// element, as `i40e_sync_vsi_filters()` fills its `kzalloc`ed array).
    Staged(u16),
}

impl core::fmt::Debug for Data<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::None => f.write_str("None"),
            Self::Write(b) => f.debug_tuple("Write").field(&b.len()).finish(),
            Self::Read(n) => f.debug_tuple("Read").field(n).finish(),
            Self::Gen(n, _) => f.debug_tuple("Gen").field(n).finish(),
            Self::Staged(n) => f.debug_tuple("Staged").field(n).finish(),
        }
    }
}

impl Data<'_> {
    /// The buffer length.
    #[inline]
    #[must_use]
    pub const fn len(&self) -> usize {
        match self {
            Self::None => 0,
            Self::Write(b) => <[u8]>::len(b),
            Self::Read(n) | Self::Gen(n, _) | Self::Staged(n) => *n as usize,
        }
    }
    /// No buffer bytes?
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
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
    /// The written-back descriptor (`*desc = *desc_on_ring`).
    pub desc: Desc,
    /// Valid response bytes (see [`Response`]).
    pub len: u16,
}

impl Completion {
    /// The firmware return code.
    #[inline]
    #[must_use]
    pub const fn rc(&self) -> AqRc {
        self.desc.rc()
    }
    /// `Ok(self)` when firmware returned `OK`, else [`Fault::Command`] in
    /// the driver's vocabulary.
    #[inline]
    pub fn ok<V: Vocab>(self) -> Result<Self, hw::Error<V>> {
        match self.rc() {
            AqRc::Ok => Ok(self),
            rc => Err(fault(Fault::Command {
                opcode: self.desc.opcode,
                rc,
            })),
        }
    }
}

/// An event taken from the receive queue (`struct i40e_arq_event_info`,
/// `struct ice_rq_event_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Event {
    /// The descriptor firmware wrote (opcode, `ERR`, return value,
    /// cookies).
    pub desc: Desc,
    /// Message bytes: `min(datalen, rq_buf)` for
    /// [`receive`](ControlQueue::receive); those copied for
    /// [`next_event`](ControlQueue::next_event).
    pub len: u16,
    /// Events still waiting behind this one (`pending`).
    pub pending: u16,
}

impl Event {
    /// `ERR` set (the element is consumed all the same).
    #[inline]
    #[must_use]
    pub const fn is_error(&self) -> bool {
        self.desc.flags.is_set(AqFlags::ERR)
    }
    /// `Err` with [`Fault::Event`] when firmware set `ERR`
    /// (`i40e_clean_arq_element()`, `ice_clean_rq_elem()`: `-EIO`).
    #[inline]
    pub fn check<V: Vocab>(self) -> Result<Self, hw::Error<V>> {
        if self.is_error() {
            return Err(fault(Fault::Event {
                opcode: self.desc.opcode,
                rc: self.desc.rc(),
            }));
        }
        Ok(self)
    }
}

/// Error indications cleared from the length registers
/// (`i40e_clean_adminq_subtask()`, `__ice_clean_ctrlq()`).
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

/// The indices of a control queue, to move it between contexts as its
/// buffers plus this.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueState {
    /// Send queue `next_to_clean`.
    pub sq_head: u32,
    /// Send queue tail last rung.
    pub sq_rung: u32,
    /// Send queue `next_to_use`.
    pub sq_tail: u32,
    /// Receive queue `next_to_clean`.
    pub rq_ntc: u32,
}

#[derive(Debug, Clone, Copy)]
struct Pending {
    slot: u32,
    opcode: u16,
    len: u16,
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

/// One control queue pair over caller memory, reporting in the driver's
/// error vocabulary `V`.
pub struct ControlQueue<D, V> {
    regs: CqRegs,
    geo: Geometry,
    sq: DescRing<D, ConstShift<DESC_SHIFT>>,
    rq: D,
    rq_ntc: u32,
    pending: Option<Pending>,
    response: u16,
    live: bool,
    _vocab: PhantomData<fn() -> V>,
}

impl<D: DmaBuffer, V: Vocab> ControlQueue<D, V> {
    /// A queue over `sq` and `rq` for the registers `regs`. Validates
    /// sizes and alignment (`i40e_init_adminq()`'s and `ice_init_ctrlq()`'s
    /// checks); touches no register and no memory.
    pub fn new(regs: CqRegs, sq: D, rq: D, geo: Geometry) -> Result<Self, hw::Error<V>> {
        if !geo.is_valid() {
            return Err(invalid(Invalid::QueueGeometry {
                len: geo.sq_len.max(geo.rq_len),
                buf: geo.sq_buf.max(geo.rq_buf),
            }));
        }
        if sq.len() < geo.sq_bytes() {
            return Err(invalid(Invalid::BufferTooSmall {
                need: geo.sq_bytes(),
                have: sq.len(),
            }));
        }
        if rq.len() < geo.rq_bytes() {
            return Err(invalid(Invalid::BufferTooSmall {
                need: geo.rq_bytes(),
                have: rq.len(),
            }));
        }
        if !rq.bus_addr().is_aligned(geo.align) {
            return Err(invalid(Invalid::BufferMisaligned { align: geo.align }));
        }
        let sq = DescRing::new(
            sq,
            u32::from(geo.sq_len),
            ConstShift::<DESC_SHIFT>,
            geo.align,
        )
        .map_err(|e| invalid(Invalid::from(e)))?;
        Ok(Self {
            regs,
            geo,
            sq,
            rq,
            rq_ntc: 0,
            pending: None,
            response: 0,
            live: false,
            _vocab: PhantomData,
        })
    }

    /// The geometry.
    #[must_use]
    pub const fn geometry(&self) -> Geometry {
        self.geo
    }
    /// The register set.
    #[must_use]
    pub const fn regs(&self) -> CqRegs {
        self.regs
    }
    /// Started and not stopped?
    #[must_use]
    pub const fn is_started(&self) -> bool {
        self.live
    }
    /// The opcode of the command in flight.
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

    /// Post receive slot `i`: `BUF`, `LB` above 512 bytes, `datalen` the
    /// buffer size, no `SI` (`i40e_alloc_arq_bufs()`,
    /// `ice_alloc_rq_bufs()`, and the re-post in
    /// `i40e_clean_arq_element()`/`ice_clean_rq_elem()`).
    fn rq_post(&mut self, i: u32) {
        let addr = self.rq.bus_addr_at(self.rq_buf_offset(i)).0;
        let d = Desc::default().with_buffer(addr, self.geo.rq_buf);
        let off = i as usize * DESC_SIZE;
        self.rq.write_bytes(off, &d.encode());
        self.rq.sync_for_device(off, DESC_SIZE);
    }

    /// Zero the send ring, post every receive buffer, then program head,
    /// tail, length/enable and base of each ring, checking each base reads
    /// back, and hand firmware every receive descriptor but one
    /// (`ARQT = len - 1`). [`Fault::QueueConfig`] if a base does not read
    /// back, `Gone` if it reads all ones. Also what a reset needs to
    /// resume (`i40e_resume_aq()`).
    pub fn start<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        regs: &M,
    ) -> Result<(), hw::Error<V>> {
        self.sq.reset();
        self.sq.zero();
        self.pending = None;
        self.response = 0;
        for i in 0..u32::from(self.geo.rq_len) {
            self.rq_post(i);
        }
        self.rq_ntc = 0;
        // linux: dma_alloc_coherent() memory, written before the enable
        b.fence(Fence::DmaWrite);
        let r = self.regs;
        let sq_base = self.sq.bus_addr().0;
        cfg_ring::<M, V>(
            regs,
            [r.atqh, r.atqt, r.atqbal, r.atqbah],
            r.atqlen,
            self.geo.sq_len,
            sq_base,
        )?;
        let rq_base = self.rq.bus_addr().0;
        cfg_ring::<M, V>(
            regs,
            [r.arqh, r.arqt, r.arqbal, r.arqbah],
            r.arqlen,
            self.geo.rq_len,
            rq_base,
        )?;
        // "Update tail in the HW to post pre-allocated buffers"
        regs.write(r.arqt, u32::from(self.geo.rq_len) - 1);
        self.live = true;
        Ok(())
    }

    /// `i40e_shutdown_asq()`/`ice_shutdown_sq()` and the receive twins:
    /// zero head, tail, length and base of both rings. Any command in
    /// flight is abandoned.
    pub fn stop<M: Mmio>(&mut self, regs: &M) {
        let r = self.regs;
        for (h, t, l, bal, bah) in [
            (r.atqh, r.atqt, r.atqlen, r.atqbal, r.atqbah),
            (r.arqh, r.arqt, r.arqlen, r.arqbal, r.arqbah),
        ] {
            regs.write(h, 0);
            regs.write(t, 0);
            regs.write(l, CqLen(0));
            regs.write(bal, 0);
            regs.write(bah, 0);
        }
        self.pending = None;
        self.response = 0;
        self.live = false;
    }

    /// `i40e_check_asq_alive()`/`ice_check_sq_alive()`: started here, and
    /// the send queue's length and enable read back as programmed.
    #[must_use]
    pub fn is_alive<M: Mmio>(&self, regs: &M) -> bool {
        self.live && {
            let v = regs.read(self.regs.atqlen);
            !v.is_all_ones()
                && v.0 & (CqLen::LEN.mask() | CqLen::ENABLE.mask())
                    == u32::from(self.geo.sq_len) | CqLen::ENABLE.mask()
        }
    }

    /// Either ring flagged critical by firmware (`ARQCRIT`/`ATQCRIT`), as
    /// a timed-out command checks (`ice_sq_send_cmd()`,
    /// `i40e_asq_send_command()`). `None`: gone.
    #[must_use]
    pub fn critical<M: Mmio>(&self, regs: &M) -> Option<bool> {
        let rq = regs.read(self.regs.arqlen);
        let sq = regs.read(self.regs.atqlen);
        if rq.is_all_ones() || sq.is_all_ones() {
            return None;
        }
        Some(rq.is_set(CqLen::CRIT) || sq.is_set(CqLen::CRIT))
    }

    /// Read both length registers and write back any `VFE`/`OVFL`/`CRIT`
    /// cleared (`i40e_clean_adminq_subtask()`, `__ice_clean_ctrlq()`).
    pub fn take_errors<M: Mmio>(&self, regs: &M) -> Result<QueueErrors, hw::Error<V>> {
        let mask = CqLen::VFE.mask() | CqLen::OVFL.mask() | CqLen::CRIT.mask();
        let mut seen = QueueErrors::default();
        for (reg, out) in [
            (self.regs.arqlen, &mut seen.rq),
            (self.regs.atqlen, &mut seen.sq),
        ] {
            let v = regs.read(reg);
            if v.is_all_ones() {
                return Err(hw::Error::Gone);
            }
            if v.0 & mask != 0 {
                *out = CqLen(v.0 & mask);
                regs.write(reg, CqLen(v.0 & !mask));
            }
        }
        Ok(seen)
    }

    /// Post one command up to the doorbell
    /// (`i40e_asq_send_command_atomic_exec()`, `ice_sq_send_cmd()`):
    /// reclaim (and zero) what firmware consumed, copy any buffer, point
    /// the descriptor at it, fence and store the tail. Never waits; the
    /// completion comes back through [`poll`](Self::poll).
    pub fn submit<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        regs: &M,
        desc: Desc,
        data: Data<'_>,
    ) -> Result<Ticket, hw::Error<V>> {
        if !self.live {
            return Err(invalid(Invalid::QueueDown));
        }
        if self.pending.is_some() {
            return Err(invalid(Invalid::CommandInFlight));
        }
        let len = data.len();
        if len > usize::from(self.geo.sq_buf) {
            return Err(invalid(Invalid::CommandBuffer {
                len,
                max: usize::from(self.geo.sq_buf),
            }));
        }
        let head = regs.read(self.regs.atqh);
        if head == u32::MAX {
            return Err(hw::Error::Gone);
        }
        if head >= u32::from(self.geo.sq_len) {
            return Err(fault(Fault::HeadOverrun { head }));
        }
        self.clean(head);
        let Some(slot) = self.sq.claim() else {
            // "AQTX: Error queue is full."
            return Err(fault(Fault::QueueFull));
        };
        let off = self.sq_buf_offset();
        match data {
            // Nothing to copy: no buffer, or stage() wrote and synced it.
            Data::None | Data::Staged(_) => {}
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
        let mut d = desc;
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
        self.response = 0;
        Ok(Ticket {
            opcode: desc.opcode,
            slot: slot.0,
        })
    }

    /// `i40e_clean_asq()`/`ice_clean_sq()`: release (and zero) every
    /// descriptor firmware has moved past.
    fn clean(&mut self, head: u32) {
        while self.sq.head().0 != head && !self.sq.is_empty() {
            let Some(s) = self.sq.pop() else { break };
            let off = self.sq.offset(s);
            self.sq.buffer_mut().zero(off, DESC_SIZE);
            self.sq.buffer().sync_for_device(off, DESC_SIZE);
        }
    }

    /// One look at the command in flight (`i40e_asq_done()`,
    /// `ice_sq_done()`: the head caught up with the tail). `Ok(None)` while
    /// firmware has not; on completion the written-back descriptor, with
    /// the response synced for the CPU ([`response`](Self::response)).
    /// `Gone` if the head reads all ones (the command is over). Never waits.
    pub fn poll<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        regs: &M,
    ) -> Result<Option<Completion>, hw::Error<V>> {
        let Some(p) = self.pending else {
            return Ok(None);
        };
        let head = regs.read(self.regs.atqh);
        if head == u32::MAX {
            self.pending = None;
            return Err(hw::Error::Gone);
        }
        if head & HEAD_MASK != self.sq.tail().0 {
            return Ok(None);
        }
        b.fence(Fence::DmaRead);
        let off = p.slot as usize * DESC_SIZE;
        self.sq.buffer().sync_for_cpu(off, DESC_SIZE);
        let mut raw = [0u8; DESC_SIZE];
        self.sq.buffer().read_bytes(off, &mut raw);
        let desc = Desc::decode(&raw);
        self.pending = None;
        let len = match self.geo.response {
            Response::Sent => p.len,
            Response::Written if p.len == 0 => 0,
            Response::Written => desc.datalen,
        };
        if len > p.len {
            self.response = 0;
            return Err(fault(Fault::ResponseTooLong { len, max: p.len }));
        }
        if len != 0 {
            self.sq
                .buffer()
                .sync_for_cpu(self.sq_buf_offset(), usize::from(len));
        }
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

    /// Write `bytes` at `offset` of the command buffer and sync them for
    /// the device, for a following [`submit`](Self::submit) with
    /// [`Data::Staged`]. Refused while a command is in flight (its
    /// response lives there) or past the buffer.
    pub fn stage(&mut self, offset: usize, bytes: &[u8]) -> Result<(), hw::Error<V>> {
        if self.pending.is_some() {
            return Err(invalid(Invalid::CommandInFlight));
        }
        let end = offset.saturating_add(bytes.len());
        if end > usize::from(self.geo.sq_buf) {
            return Err(invalid(Invalid::CommandBuffer {
                len: end,
                max: usize::from(self.geo.sq_buf),
            }));
        }
        let at = self.sq_buf_offset() + offset;
        self.sq.buffer_mut().write_bytes(at, bytes);
        self.sq.buffer().sync_for_device(at, bytes.len());
        Ok(())
    }

    /// The last completion's response bytes (valid until the next
    /// [`submit`](Self::submit)).
    #[must_use]
    pub fn response(&self) -> Window<'_, D> {
        Window {
            buf: self.sq.buffer(),
            base: self.sq_buf_offset(),
            len: usize::from(self.response),
        }
    }

    /// Issue one command and wait for it under `bound`
    /// (`i40e_asq_send_command()`, `ice_sq_send_cmd()`): submit, poll, and
    /// on a timeout abandon it and tell a firmware critical error
    /// ([`Fault::Critical`]) from a slow command (a timeout labelled
    /// [`Wait::Command`]). Returns the completion whatever firmware's return
    /// code ([`Completion::ok`] checks it).
    pub async fn command<H: Hal + ?Sized, M: Mmio>(
        &mut self,
        hal: &H,
        regs: &M,
        desc: Desc,
        data: Data<'_>,
        bound: Bound,
    ) -> Result<Completion, hw::Error<V>> {
        let opcode = desc.opcode;
        self.submit(hal, regs, desc, data)?;
        let r = wait::until(hal, label::<V>(Wait::Command { opcode }), bound, || {
            self.poll(hal, regs).transpose()
        })
        .await;
        match r {
            Ok(Ok(c)) => Ok(c),
            Ok(Err(e)) => {
                // gone, or a response that overran its buffer: the command is over
                self.abandon();
                Err(e)
            }
            Err(w) => {
                self.abandon();
                // linux: "Critical FW error" vs "Writeback timeout", both -EIO
                Err(match self.critical(regs) {
                    None => hw::Error::Gone,
                    Some(true) => fault(Fault::Critical),
                    Some(false) => w.into(),
                })
            }
        }
    }

    /// Are events waiting (`ice_ctrlq_pending()`)? `None`: gone.
    #[must_use]
    pub fn has_event<M: Mmio>(&self, regs: &M) -> Option<bool> {
        let h = regs.read(self.regs.arqh);
        (h != u32::MAX).then_some(h & HEAD_MASK != self.rq_ntc)
    }

    /// Consume one event (`i40e_clean_arq_element()`,
    /// `ice_clean_rq_elem()`): `f` sees the event and its message, then the
    /// buffer is re-posted and `ARQT` moved to it. `Ok(None)` when firmware
    /// has written nothing new (`-EALREADY`).
    pub fn receive<B: Barrier + ?Sized, M: Mmio, R>(
        &mut self,
        b: &B,
        regs: &M,
        f: impl FnOnce(&Event, &Window<'_, D>) -> R,
    ) -> Result<Option<R>, hw::Error<V>> {
        if !self.live {
            return Err(invalid(Invalid::QueueDown));
        }
        let head = regs.read(self.regs.arqh);
        if head == u32::MAX {
            return Err(hw::Error::Gone);
        }
        let ntu = head & HEAD_MASK;
        if ntu == self.rq_ntc {
            return Ok(None);
        }
        let ring = u32::from(self.geo.rq_len);
        if ntu >= ring {
            return Err(fault(Fault::HeadOverrun { head }));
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
        if len != 0 {
            self.rq.sync_for_cpu(base, usize::from(len));
        }
        let next = if i + 1 == ring { 0 } else { i + 1 };
        let pending = (if next > ntu { ring } else { 0 } + ntu - next) as u16;
        let ev = Event { desc, len, pending };
        let r = f(
            &ev,
            &Window {
                buf: &self.rq,
                base,
                len: usize::from(len),
            },
        );
        // "Restore the original datalen and buffer address in the desc"
        self.rq_post(i);
        b.fence(Fence::DmaWrite);
        // "set tail = the last cleaned desc index"
        regs.write(self.regs.arqt, i);
        self.rq_ntc = next;
        Ok(Some(r))
    }

    /// [`receive`](Self::receive) copying up to `msg.len()` bytes of the
    /// message into `msg` (`struct i40e_arq_event_info`'s `msg_buf`); the
    /// event's `len` is the bytes copied.
    pub fn next_event<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        regs: &M,
        msg: &mut [u8],
    ) -> Result<Option<Event>, hw::Error<V>> {
        self.receive(b, regs, |ev, w| {
            let n = usize::from(ev.len).min(msg.len());
            w.read_into(0, &mut msg[..n]);
            Event {
                len: n as u16,
                ..*ev
            }
        })
    }

    /// The queue's indices.
    #[must_use]
    pub const fn state(&self) -> QueueState {
        QueueState {
            sq_head: self.sq.head().0,
            sq_rung: self.sq.rung_tail().0,
            sq_tail: self.sq.tail().0,
            rq_ntc: self.rq_ntc,
        }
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

/// `i40e_config_asq_regs()`/`ice_cfg_cq_regs()`: head, tail, length and
/// enable, base; the base must read back.
fn cfg_ring<M: Mmio, V: Vocab>(
    regs: &M,
    [head, tail, bal, bah]: [Reg<u32>; 4],
    len: Reg<CqLen>,
    count: u16,
    base: u64,
) -> Result<(), hw::Error<V>> {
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
        Err(hw::Error::Gone)
    } else {
        Err(fault(Fault::QueueConfig))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::Standalone;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use std::vec;
    use std::vec::Vec;

    type Q = ControlQueue<HostDma<Vec<u8>>, Standalone>;
    type R = ArrayMmio<16>;
    type E = hw::Error<Standalone>;
    /// The admin queue layout at small offsets, so an `ArrayMmio` holds it.
    const REGS: CqRegs = CqRegs {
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
        align: 64,
        response: Response::Written,
    };

    fn dma(len: usize, at: u64) -> HostDma<Vec<u8>> {
        HostDma::new(vec![0u8; len], BusAddr(at))
    }

    fn queue_with(geo: Geometry) -> Q {
        ControlQueue::new(
            REGS,
            dma(geo.sq_bytes(), 0x1_0000),
            dma(geo.rq_bytes(), 0x2_0000),
            geo,
        )
        .unwrap()
    }

    fn run<F: core::future::Future>(f: F) -> F::Output {
        match hw::exec::step(core::pin::pin!(f)) {
            core::task::Poll::Ready(r) => r,
            core::task::Poll::Pending => panic!("NopHal sleeps complete at once"),
        }
    }

    fn queue() -> Q {
        queue_with(GEO)
    }

    /// Firmware: write the descriptor at `slot` back with `datalen` and
    /// `retval`, and `resp` into the command buffer; move the head.
    fn complete(q: &mut Q, regs: &R, slot: usize, datalen: u16, retval: u16, resp: &[u8]) {
        let mut raw = [0u8; DESC_SIZE];
        q.sq.buffer().read_bytes(slot * DESC_SIZE, &mut raw);
        let mut wb = Desc::decode(&raw);
        wb.flags = wb.flags.with(AqFlags::DD, 1).with(AqFlags::CMP, 1);
        wb.datalen = datalen;
        wb.retval = retval;
        q.sq.buffer_mut()
            .write_bytes(slot * DESC_SIZE, &wb.encode());
        let off = q.sq_buf_offset();
        q.sq.buffer_mut().write_bytes(off, resp);
        regs.write(REGS.atqh, (slot as u32 + 1) % u32::from(q.geo.sq_len));
    }

    #[test]
    fn geometry_is_checked() {
        let bad = |geo: Geometry, sq: usize, rq: usize, at: u64| {
            ControlQueue::<_, Standalone>::new(REGS, dma(sq, at), dma(rq, at), geo)
                .err()
                .unwrap()
        };
        let big = 1 << 16;
        let e = bad(
            Geometry {
                sq_len: 1024,
                ..GEO
            },
            big,
            big,
            0,
        );
        assert!(matches!(
            e,
            E::Invalid(Invalid::QueueGeometry { len: 1024, .. })
        ));
        let e = bad(Geometry { sq_len: 1, ..GEO }, big, big, 0);
        assert!(matches!(
            e,
            E::Invalid(Invalid::QueueGeometry { len: 4, .. })
        ));
        let e = bad(Geometry { rq_buf: 0, ..GEO }, big, big, 0);
        assert!(matches!(e, E::Invalid(Invalid::QueueGeometry { .. })));
        let e = bad(
            Geometry {
                sq_buf: 4097,
                ..GEO
            },
            big,
            big,
            0,
        );
        assert!(matches!(
            e,
            E::Invalid(Invalid::QueueGeometry { buf: 4097, .. })
        ));
        let e = bad(GEO, 10, GEO.rq_bytes(), 0);
        assert!(matches!(e, E::Invalid(Invalid::BufferTooSmall { .. })));
        let e = bad(GEO, GEO.sq_bytes(), GEO.rq_bytes(), 0x1020);
        assert!(matches!(
            e,
            E::Invalid(Invalid::BufferMisaligned { align: 64 })
        ));
        let page = Geometry { align: 4096, ..GEO };
        let e = bad(page, big, big, 0x1040);
        assert!(matches!(
            e,
            E::Invalid(Invalid::BufferMisaligned { align: 4096 })
        ));
    }

    #[test]
    fn start_programs_both_queues_and_posts_buffers() {
        let hal = NopHal::new();
        let regs: R = ArrayMmio::new();
        let mut q = queue();
        // The base registers must read back: ArrayMmio stores writes.
        q.start(&hal, &regs).unwrap();
        assert_eq!(regs.word(REGS.atqbal.offset), 0x1_0000);
        assert_eq!(regs.word(REGS.arqbal.offset), 0x2_0000);
        assert_eq!(regs.word(REGS.arqt.offset), 3);
        assert_eq!(regs.word(REGS.atqlen.offset), 0x8000_0004);
        let mut d = [0u8; 32];
        q.rq_buffer().read_bytes(32, &mut d);
        let r = Desc::decode(&d);
        assert!(r.flags.is_set(AqFlags::BUF) && !r.flags.is_set(AqFlags::LB));
        assert!(!r.flags.is_set(AqFlags::SI));
        assert_eq!((r.datalen, r.addr()), (256, 0x2_0000 + 4 * 32 + 256));
        assert!(q.is_alive(&regs));
        q.stop(&regs);
        assert!(!q.is_alive(&regs));
        assert_eq!(regs.word(REGS.atqlen.offset), 0);
        // Large buffers are posted with LB.
        let mut q = queue_with(Geometry {
            rq_buf: 4096,
            ..GEO
        });
        q.start(&hal, &regs).unwrap();
        q.rq_buffer().read_bytes(3 * 32, &mut d);
        let r = Desc::decode(&d);
        assert!(r.flags.is_set(AqFlags::BUF) && r.flags.is_set(AqFlags::LB));
        assert_eq!((r.datalen, r.addr()), (4096, 0x2_0000 + 4 * 32 + 3 * 4096));
    }

    #[test]
    fn one_command_at_a_time_and_completion_on_head() {
        let hal = NopHal::new();
        let regs: R = ArrayMmio::new();
        let mut q = queue();
        assert!(matches!(
            q.submit(&hal, &regs, Desc::direct(1), Data::None),
            Err(E::Invalid(Invalid::QueueDown))
        ));
        q.start(&hal, &regs).unwrap();
        let t = q
            .submit(&hal, &regs, Desc::direct(0x000A), Data::Read(64))
            .unwrap();
        assert_eq!((t.opcode, q.in_flight()), (0x000A, Some(0x000A)));
        assert_eq!(regs.word(REGS.atqt.offset), 1);
        let mut raw = [0u8; DESC_SIZE];
        q.sq.buffer().read_bytes(0, &mut raw);
        let sent = Desc::decode(&raw);
        assert_eq!((sent.datalen, sent.addr()), (64, 0x1_0000 + 4 * 32));
        assert!(matches!(
            q.submit(&hal, &regs, Desc::direct(1), Data::None),
            Err(E::Invalid(Invalid::CommandInFlight))
        ));
        assert!(matches!(
            q.stage(0, &[1]),
            Err(E::Invalid(Invalid::CommandInFlight))
        ));
        assert_eq!(q.poll(&hal, &regs).unwrap(), None);
        complete(&mut q, &regs, 0, 32, 0, &[7u8; 32]);
        let c = q.poll(&hal, &regs).unwrap().unwrap();
        assert_eq!(c.len, 32);
        assert!(c.ok::<Standalone>().is_ok());
        assert_eq!(q.response().u8_at(31), 7);
        assert_eq!(q.response().u8_at(32), 0);
        // The next submit reclaims (and zeroes) slot 0.
        q.submit(&hal, &regs, Desc::direct(1), Data::None).unwrap();
        assert_eq!(q.state().sq_head, 1);
        q.sq.buffer().read_bytes(0, &mut raw);
        assert_eq!(raw, [0u8; DESC_SIZE]);
    }

    #[test]
    fn response_length_follows_the_drivers_rule() {
        let hal = NopHal::new();
        let regs: R = ArrayMmio::new();
        // ice: datalen, never past the buffer sent.
        let mut q = queue();
        q.start(&hal, &regs).unwrap();
        q.submit(&hal, &regs, Desc::direct(0x000A), Data::Read(64))
            .unwrap();
        complete(&mut q, &regs, 0, 128, 9, &[]);
        assert!(matches!(
            q.poll(&hal, &regs),
            Err(E::Device(Fault::ResponseTooLong { len: 128, max: 64 }))
        ));
        assert_eq!(q.in_flight(), None);
        // i40e: the whole buffer sent, an ENOMEM's datalen only a hint.
        let mut q = queue_with(Geometry {
            response: Response::Sent,
            ..GEO
        });
        q.start(&hal, &regs).unwrap();
        q.submit(&hal, &regs, Desc::direct(0x000A), Data::Read(64))
            .unwrap();
        complete(&mut q, &regs, 0, 128, 9, &[]);
        let c = q.poll(&hal, &regs).unwrap().unwrap();
        assert_eq!((c.len, c.rc(), c.desc.datalen), (64, AqRc::Enomem, 128));
        assert!(matches!(
            c.ok::<Standalone>(),
            Err(E::Device(Fault::Command {
                opcode: 0x000A,
                rc: AqRc::Enomem
            }))
        ));
        assert_eq!(q.response().len(), 64);
    }

    #[test]
    fn staged_and_generated_buffers() {
        let hal = NopHal::new();
        let regs: R = ArrayMmio::new();
        let mut q = queue();
        q.start(&hal, &regs).unwrap();
        assert!(matches!(
            q.stage(500, &[0; 16]),
            Err(E::Invalid(Invalid::CommandBuffer { len: 516, max: 512 }))
        ));
        q.stage(0, &[1, 2]).unwrap();
        q.stage(2, &[3, 4]).unwrap();
        q.submit(&hal, &regs, Desc::direct(0x0250), Data::Staged(4))
            .unwrap();
        complete(&mut q, &regs, 0, 4, 0, &[]);
        q.poll(&hal, &regs).unwrap().unwrap();
        let mut b = [0u8; 4];
        q.response().read_into(0, &mut b);
        assert_eq!(b, [1, 2, 3, 4]);
        let byte = |i: usize| (i * 3) as u8;
        q.submit(&hal, &regs, Desc::direct(0x0B03), Data::Gen(200, &byte))
            .unwrap();
        let off = q.sq_buf_offset();
        let mut g = [0u8; 200];
        q.sq.buffer().read_bytes(off, &mut g);
        assert!(g.iter().enumerate().all(|(i, v)| *v == (i * 3) as u8));
        assert!(matches!(
            q.submit(&hal, &regs, Desc::direct(1), Data::Read(513)),
            Err(E::Invalid(_))
        ));
    }

    #[test]
    fn a_gone_device_reads_as_gone() {
        let hal = NopHal::new();
        let regs: R = ArrayMmio::new();
        let mut q = queue();
        q.start(&hal, &regs).unwrap();
        q.submit(&hal, &regs, Desc::direct(1), Data::None).unwrap();
        regs.write(REGS.atqh, u32::MAX);
        assert!(matches!(q.poll(&hal, &regs), Err(E::Gone)));
        assert!(matches!(
            q.submit(&hal, &regs, Desc::direct(1), Data::None),
            Err(E::Gone)
        ));
        regs.write(REGS.arqh, u32::MAX);
        assert!(matches!(q.next_event(&hal, &regs, &mut []), Err(E::Gone)));
        assert_eq!(q.has_event(&regs), None);
        regs.write(REGS.atqlen, CqLen(u32::MAX));
        assert_eq!(q.critical(&regs), None);
        assert!(matches!(q.take_errors(&regs), Err(E::Gone)));
    }

    #[test]
    fn abandoned_commands_fill_the_queue() {
        let hal = NopHal::new();
        let regs: R = ArrayMmio::new();
        let mut q = queue();
        q.start(&hal, &regs).unwrap();
        for _ in 0..3 {
            q.submit(&hal, &regs, Desc::direct(1), Data::None).unwrap();
            q.abandon();
        }
        assert!(matches!(
            q.submit(&hal, &regs, Desc::direct(1), Data::None),
            Err(E::Device(Fault::QueueFull))
        ));
        // Firmware catches up: the slots come back.
        regs.write(REGS.atqh, 3);
        q.submit(&hal, &regs, Desc::direct(1), Data::None).unwrap();
        regs.write(REGS.atqh, 9);
        q.abandon();
        assert!(matches!(
            q.submit(&hal, &regs, Desc::direct(1), Data::None),
            Err(E::Device(Fault::HeadOverrun { head: 9 }))
        ));
    }

    #[test]
    fn events_are_consumed_and_reposted() {
        let hal = NopHal::new();
        let regs: R = ArrayMmio::new();
        let mut q = queue();
        q.start(&hal, &regs).unwrap();
        assert_eq!(q.receive(&hal, &regs, |_, _| ()).unwrap(), None);
        for (i, op) in [0x0607u16, 0x1001].into_iter().enumerate() {
            let ev = Desc {
                opcode: op,
                datalen: 4,
                ..Desc::default()
            };
            q.rq.write_bytes(i * 32, &ev.encode());
            q.rq.write_bytes(4 * 32 + i * 256, &[1, 2, 3, 4]);
        }
        regs.write(REGS.arqh, 2);
        assert_eq!(q.has_event(&regs), Some(true));
        let got = q
            .receive(&hal, &regs, |e, w| (e.desc.opcode, e.pending, w.u32_at(0)))
            .unwrap();
        assert_eq!(got, Some((0x0607, 1, 0x0403_0201)));
        assert_eq!(regs.word(REGS.arqt.offset), 0);
        let mut raw = [0u8; DESC_SIZE];
        q.rq.read_bytes(0, &mut raw);
        assert_eq!(Desc::decode(&raw).datalen, 256, "re-posted");
        let mut msg = [0u8; 3];
        let e = q.next_event(&hal, &regs, &mut msg).unwrap().unwrap();
        assert_eq!((e.desc.opcode, e.len, e.pending), (0x1001, 3, 0));
        assert_eq!(msg, [1, 2, 3]);
        assert_eq!(regs.word(REGS.arqt.offset), 1);
        assert_eq!(q.has_event(&regs), Some(false));
        assert_eq!(q.next_event(&hal, &regs, &mut msg).unwrap(), None);
        // An event with ERR is consumed and reported.
        let bad = Desc {
            opcode: 0x0607,
            retval: 5,
            flags: AqFlags(0).with(AqFlags::ERR, 1),
            ..Desc::default()
        };
        q.rq.write_bytes(2 * 32, &bad.encode());
        regs.write(REGS.arqh, 3);
        let e = q.next_event(&hal, &regs, &mut []).unwrap().unwrap();
        assert!(matches!(
            e.check::<Standalone>(),
            Err(E::Device(Fault::Event {
                opcode: 0x0607,
                rc: AqRc::Eio
            }))
        ));
        regs.write(REGS.arqh, 7);
        assert!(matches!(
            q.next_event(&hal, &regs, &mut []),
            Err(E::Device(Fault::HeadOverrun { head: 7 }))
        ));
    }

    #[test]
    fn error_latches_are_cleared() {
        let hal = NopHal::new();
        let regs: R = ArrayMmio::new();
        let mut q = queue();
        q.start(&hal, &regs).unwrap();
        assert_eq!(q.critical(&regs), Some(false));
        let len = regs.read(REGS.arqlen);
        regs.write(REGS.arqlen, len.with(CqLen::OVFL, 1).with(CqLen::CRIT, 1));
        assert_eq!(q.critical(&regs), Some(true));
        let e = q.take_errors(&regs).unwrap();
        assert!(e.any() && e.overflow() && e.sq.0 == 0);
        assert_eq!(regs.read(REGS.arqlen), len);
        assert!(!q.take_errors(&regs).unwrap().any());
    }

    #[test]
    fn commands_wait_and_tell_critical_from_slow() {
        let hal = NopHal::new();
        let regs: R = ArrayMmio::new();
        let mut q = queue();
        q.start(&hal, &regs).unwrap();
        let bound = Bound::new(core::time::Duration::ZERO, core::time::Duration::ZERO);
        let r = run(q.command(&hal, &regs, Desc::direct(1), Data::None, bound));
        assert!(
            matches!(
                r,
                Err(E::Timeout {
                    waiting_for: Wait::Command { opcode: 1 },
                    ..
                })
            ),
            "{r:?}"
        );
        assert_eq!(q.in_flight(), None);
        let len = regs.read(REGS.atqlen);
        regs.write(REGS.atqlen, len.with(CqLen::CRIT, 1));
        let r = run(q.command(&hal, &regs, Desc::direct(1), Data::None, bound));
        assert!(matches!(r, Err(E::Device(Fault::Critical))), "{r:?}");
    }
}
