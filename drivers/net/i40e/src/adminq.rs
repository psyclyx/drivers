//! The Admin Queue: the send queue (ATQ) the driver posts firmware
//! commands on and the receive queue (ARQ) firmware posts events on
//! (Linux `i40e_adminq.c`: `i40e_init_asq()`, `i40e_init_arq()`,
//! `i40e_config_asq_regs()`, `i40e_config_arq_regs()`,
//! `i40e_alloc_arq_bufs()`, `i40e_asq_send_command_atomic_exec()`,
//! `i40e_clean_asq()`, `i40e_asq_done()`, `i40e_clean_arq_element()`,
//! `i40e_shutdown_asq()`, `i40e_shutdown_arq()`).
//!
//! Both rings live in caller memory: the ATQ ring and one indirect
//! buffer (Linux keeps one per slot, but its `asq_mutex` lets only one
//! command be outstanding, so one is enough), the ARQ ring and its
//! posted buffers (one region carved into `len` slots of `buf_len`).
//!
//! This is the sync half of the command channel, like nvme's
//! `submit_admin`/`poll_admin`: [`AdminQueue::submit`] writes a
//! descriptor (and its indirect buffer) and rings `PF_ATQT`;
//! [`AdminQueue::poll`] is one look at `PF_ATQH` ("AQ designers suggest
//! use of head for better timing reliability than DD bit"); neither
//! waits. [`Controller::admin`](crate::ctrl::Controller::admin) is the
//! `async` wrapper. [`AdminQueue::next_event`] takes one ARQ element and
//! re-posts its buffer.
//!
//! ## Memory ordering
//!
//! Every tail store follows a `Fence::DmaWrite` (the descriptor and the
//! indirect buffer, or the re-posted ARQ descriptor, are published);
//! every write-back read follows the ownership check (`ATQH` moved past
//! the slot, `ARQH` moved past `ntc`) and a `Fence::DmaRead`, with
//! `sync_for_cpu` around the bytes read.

use hw::bytes::DmaBytes;
use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Slot};

use crate::error::{Error, Fault, Invalid, Result};
use crate::regs::{
    AqLen, PF_ARQBAH, PF_ARQBAL, PF_ARQH, PF_ARQLEN, PF_ARQT, PF_ATQBAH, PF_ATQBAL, PF_ATQH,
    PF_ATQLEN, PF_ATQT,
};
use crate::wire::aq::{AqRc, DESC_SHIFT, DESC_SIZE, Desc, Flags, LARGE_BUF, MAX_BUF_LEN};

/// `I40E_ADMINQ_DESC_ALIGNMENT`: rings and buffers are page aligned.
pub const ALIGN: u64 = 4096;
/// `I40E_AQ_LEN`: Linux's ring length.
pub const LINUX_LEN: u16 = 256;
/// `I40E_MAX_AQ_BUF_SIZE`: Linux's buffer size.
pub const LINUX_BUF_LEN: u16 = MAX_BUF_LEN;
/// `ATQLEN`/`ARQLEN` hold ten bits.
pub const MAX_LEN: u16 = 1023;

/// What goes in a command's indirect buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Indirect<'a> {
    /// A direct command: no buffer.
    None,
    /// Send these bytes (`datalen` is their length); firmware may write
    /// its response over them.
    Send(&'a [u8]),
    /// A zeroed buffer of this many bytes for firmware to fill.
    Recv(u16),
    /// The first this-many bytes of the send buffer, already written with
    /// [`AdminQueue::stage`] (a list built in place, element by element,
    /// as `i40e_sync_vsi_filters()` fills its `kzalloc`ed array).
    Staged(u16),
}

impl Indirect<'_> {
    /// The buffer length.
    #[inline]
    #[must_use]
    pub fn len(&self) -> usize {
        match self {
            Indirect::None => 0,
            Indirect::Send(b) => b.len(),
            Indirect::Recv(n) | Indirect::Staged(n) => usize::from(*n),
        }
    }
    /// No buffer?
    #[inline]
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// A command written back by firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// The written-back descriptor (`*desc = *desc_on_ring`).
    pub desc: Desc,
    /// Bytes of the indirect buffer that were synced for the CPU (the
    /// length the command was sent with).
    pub buf_len: u16,
}

impl Completion {
    /// The firmware return code.
    #[inline]
    #[must_use]
    pub const fn rc(&self) -> AqRc {
        self.desc.rc()
    }
    /// `Ok(self)` when firmware returned `OK`, else [`Fault::Admin`].
    #[inline]
    pub fn ok(self) -> Result<Self> {
        match self.rc() {
            AqRc::Ok => Ok(self),
            rc => Err(Fault::Admin {
                opcode: self.desc.opcode,
                rc,
            }
            .into()),
        }
    }
}

/// An event taken from the receive queue (`struct i40e_arq_event_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ArqEvent {
    /// The descriptor firmware wrote.
    pub desc: Desc,
    /// Message bytes copied into the caller's buffer (`msg_len`:
    /// `min(datalen, buf_len)`).
    pub msg_len: u16,
    /// Events still waiting (`pending`).
    pub pending: u16,
}

impl ArqEvent {
    /// `Err` with [`Fault::AdminEvent`] when firmware set `ERR`
    /// (`i40e_clean_arq_element()`: `-EIO`; the element is consumed).
    #[inline]
    pub fn check(self) -> Result<Self> {
        if self.desc.flags.is_set(Flags::ERR) {
            return Err(Fault::AdminEvent {
                opcode: self.desc.opcode,
                rc: self.desc.rc(),
            }
            .into());
        }
        Ok(self)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Outstanding {
    slot: Slot,
    buf_len: u16,
}

/// The indices of an Admin Queue, to move it between contexts as its
/// buffers plus this.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AqState {
    /// ATQ `next_to_clean`.
    pub asq_head: u32,
    /// ATQ tail last rung.
    pub asq_rung: u32,
    /// ATQ `next_to_use`.
    pub asq_tail: u32,
    /// ARQ `next_to_clean`.
    pub arq_ntc: u16,
}

/// The Admin Queue pair over caller memory.
pub struct AdminQueue<D> {
    asq: DescRing<D, ConstShift<DESC_SHIFT>>,
    asq_buf: D,
    arq: D,
    arq_bufs: D,
    len: u16,
    buf_len: u16,
    arq_ntc: u16,
    outstanding: Option<Outstanding>,
    live: bool,
}

impl<D: DmaBuffer> AdminQueue<D> {
    /// Bytes of ring memory a queue of `len` descriptors needs.
    #[inline]
    #[must_use]
    pub const fn ring_bytes(len: u16) -> usize {
        len as usize * DESC_SIZE
    }

    /// An Admin Queue of `len` descriptors per ring with `buf_len`-byte
    /// buffers: `asq` and `arq` hold the rings, `asq_buf` one indirect
    /// buffer of `buf_len`, `arq_bufs` `len` buffers of `buf_len` back to
    /// back. All page aligned (`I40E_ADMINQ_DESC_ALIGNMENT`). Touches no
    /// register and no memory (`i40e_init_adminq()`'s checks).
    pub fn new(asq: D, asq_buf: D, arq: D, arq_bufs: D, len: u16, buf_len: u16) -> Result<Self> {
        if !(2..=MAX_LEN).contains(&len) {
            return Err(Invalid::AqLength(u32::from(len)).into());
        }
        if buf_len == 0 || buf_len > MAX_BUF_LEN {
            return Err(Invalid::AqBufferSize(u32::from(buf_len)).into());
        }
        let asq = DescRing::new(asq, u32::from(len), ConstShift::<DESC_SHIFT>, ALIGN)
            .map_err(Invalid::from)?;
        check_buf(&asq_buf, usize::from(buf_len))?;
        check_buf(&arq, Self::ring_bytes(len))?;
        check_buf(&arq_bufs, usize::from(len) * usize::from(buf_len))?;
        Ok(Self {
            asq,
            asq_buf,
            arq,
            arq_bufs,
            len,
            buf_len,
            arq_ntc: 0,
            outstanding: None,
            live: false,
        })
    }

    /// Descriptors per ring.
    #[inline]
    #[must_use]
    pub const fn len(&self) -> u16 {
        self.len
    }
    /// Never empty: at least two descriptors.
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        false
    }
    /// Bytes per buffer.
    #[inline]
    #[must_use]
    pub const fn buf_len(&self) -> u16 {
        self.buf_len
    }
    /// Have the rings been programmed ([`configure`](Self::configure))
    /// and not shut down?
    #[inline]
    #[must_use]
    pub const fn is_live(&self) -> bool {
        self.live
    }
    /// Is a command outstanding?
    #[inline]
    #[must_use]
    pub const fn is_busy(&self) -> bool {
        self.outstanding.is_some()
    }

    fn arq_buf_addr(&self, i: u16) -> BusAddr {
        self.arq_bufs
            .bus_addr_at(usize::from(i) * usize::from(self.buf_len))
    }

    fn arq_post_desc(&self, i: u16) -> Desc {
        // i40e_alloc_arq_bufs() / the re-post in i40e_clean_arq_element()
        let mut d = Desc {
            datalen: self.buf_len,
            ..Desc::default()
        };
        d.flags = Flags(0).with(Flags::BUF, 1);
        if self.buf_len > LARGE_BUF {
            d.flags = d.flags.with(Flags::LB, 1);
        }
        d.with_addr(self.arq_buf_addr(i).0)
    }

    fn write_arq_desc(&mut self, i: u16, d: &Desc) {
        let off = usize::from(i) * DESC_SIZE;
        self.arq.write_bytes(off, &d.encode());
        self.arq.sync_for_device(off, DESC_SIZE);
    }

    /// `i40e_init_asq()` + `i40e_init_arq()` from the register writes on
    /// (and `i40e_resume_aq()` after a reset): zero the send ring, post
    /// every receive buffer, then program both queues. Fails with
    /// [`Fault::AdminConfig`] if a base address does not read back, or
    /// [`Error::Gone`] if it reads all ones.
    pub fn configure<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, regs: &M) -> Result<()> {
        self.asq.reset();
        self.asq.zero();
        self.outstanding = None;
        self.arq_ntc = 0;
        for i in 0..self.len {
            let d = self.arq_post_desc(i);
            self.write_arq_desc(i, &d);
        }
        // The rings are published by the base/length writes below.
        b.fence(Fence::DmaWrite);
        let asq = self.asq.bus_addr().0;
        // i40e_config_asq_regs()
        regs.write(PF_ATQH, 0);
        regs.write(PF_ATQT, 0);
        regs.write(
            PF_ATQLEN,
            AqLen(0)
                .with(AqLen::LEN, u32::from(self.len))
                .with(AqLen::ENABLE, 1),
        );
        regs.write(PF_ATQBAL, asq as u32);
        regs.write(PF_ATQBAH, (asq >> 32) as u32);
        readback(regs.read(PF_ATQBAL), asq as u32)?;
        // i40e_config_arq_regs()
        let arq = self.arq.bus_addr().0;
        regs.write(PF_ARQH, 0);
        regs.write(PF_ARQT, 0);
        regs.write(
            PF_ARQLEN,
            AqLen(0)
                .with(AqLen::LEN, u32::from(self.len))
                .with(AqLen::ENABLE, 1),
        );
        regs.write(PF_ARQBAL, arq as u32);
        regs.write(PF_ARQBAH, (arq >> 32) as u32);
        // "Update tail in the HW to post pre-allocated buffers"
        regs.write(PF_ARQT, u32::from(self.len - 1));
        readback(regs.read(PF_ARQBAL), arq as u32)?;
        self.live = true;
        Ok(())
    }

    /// `i40e_shutdown_asq()` + `i40e_shutdown_arq()`: stop firmware's
    /// processing of both queues (head, tail, length and base zeroed).
    pub fn shutdown<M: Mmio>(&mut self, regs: &M) {
        for (h, t, l, bal, bah) in [
            (PF_ATQH, PF_ATQT, PF_ATQLEN, PF_ATQBAL, PF_ATQBAH),
            (PF_ARQH, PF_ARQT, PF_ARQLEN, PF_ARQBAL, PF_ARQBAH),
        ] {
            regs.write(h, 0);
            regs.write(t, 0);
            regs.write(l, AqLen(0));
            regs.write(bal, 0);
            regs.write(bah, 0);
        }
        self.outstanding = None;
        self.live = false;
    }

    /// `i40e_check_asq_alive()`: initialised here and `ATQLEN.ATQENABLE`
    /// still set on the device.
    pub fn is_alive<M: Mmio>(&self, regs: &M) -> bool {
        self.live && {
            let l = regs.read(PF_ATQLEN);
            l.0 != u32::MAX && l.is_set(AqLen::ENABLE)
        }
    }

    /// Post `desc` (with its indirect buffer) on the send queue and ring
    /// `PF_ATQT` (`i40e_asq_send_command_atomic_exec()` up to the tail
    /// bump): reclaims what firmware finished, copies the buffer in and
    /// sets the descriptor's `datalen` and address. One command may be
    /// outstanding at a time.
    pub fn submit<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        regs: &M,
        desc: Desc,
        buf: Indirect<'_>,
    ) -> Result<()> {
        if !self.live {
            return Err(Invalid::NotReady(crate::error::Step::AdminQueue).into());
        }
        if self.outstanding.is_some() {
            return Err(Invalid::AdminBusy.into());
        }
        let blen = buf.len();
        if blen > usize::from(self.buf_len) {
            return Err(Invalid::AdminBufferTooLong {
                len: blen,
                max: self.buf_len,
            }
            .into());
        }
        let head = regs.read(PF_ATQH);
        if head == u32::MAX {
            return Err(Error::Gone);
        }
        if head >= u32::from(self.len) {
            return Err(Fault::AdminHeadOverrun { head }.into());
        }
        self.clean(head);
        let Some(slot) = self.asq.claim() else {
            // "AQTX: Error queue is full."
            return Err(Fault::AdminQueueFull.into());
        };
        let mut d = desc;
        match buf {
            // Nothing to copy: no buffer, or stage() wrote and synced it.
            Indirect::None | Indirect::Staged(_) => {}
            Indirect::Send(bytes) => {
                self.asq_buf.write_bytes(0, bytes);
                self.asq_buf.sync_for_device(0, bytes.len());
            }
            Indirect::Recv(n) => {
                self.asq_buf.zero(0, usize::from(n));
                self.asq_buf.sync_for_device(0, usize::from(n));
            }
        }
        if !buf.is_empty() {
            d.datalen = blen as u16;
            d = d.with_addr(self.asq_buf.bus_addr().0);
        }
        self.asq.write(slot, &d.encode());
        self.asq.ring_doorbell(b, regs, PF_ATQT);
        self.outstanding = Some(Outstanding {
            slot,
            buf_len: blen as u16,
        });
        Ok(())
    }

    /// `i40e_clean_asq()`: release (and zero) every descriptor firmware
    /// has moved past.
    fn clean(&mut self, head: u32) {
        while self.asq.head().0 != head && !self.asq.is_empty() {
            let Some(s) = self.asq.pop() else { break };
            let off = self.asq.offset(s);
            self.asq.buffer_mut().zero(off, DESC_SIZE);
            self.asq.buffer().sync_for_device(off, DESC_SIZE);
        }
    }

    /// One look at the outstanding command (`i40e_asq_done()`): `None`
    /// while firmware has not moved `PF_ATQH` to the tail, else the
    /// written-back descriptor, with the indirect buffer synced for the
    /// CPU ([`response`](Self::response)). `Some(Err(Gone))` if `PF_ATQH`
    /// reads all ones. Never waits.
    pub fn poll<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        regs: &M,
    ) -> Option<Result<Completion>> {
        let o = self.outstanding?;
        let head = regs.read(PF_ATQH);
        if head == u32::MAX {
            return Some(Err(Error::Gone));
        }
        if head != self.asq.tail().0 {
            return None;
        }
        let off = self.asq.offset(o.slot);
        self.asq.buffer().sync_for_cpu(off, DESC_SIZE);
        b.fence(Fence::DmaRead);
        let mut raw = [0u8; DESC_SIZE];
        self.asq.buffer().read_bytes(off, &mut raw);
        if o.buf_len != 0 {
            self.asq_buf.sync_for_cpu(0, usize::from(o.buf_len));
        }
        self.outstanding = None;
        Some(Ok(Completion {
            desc: Desc::decode(&raw),
            buf_len: o.buf_len,
        }))
    }

    /// Write `bytes` at `offset` of the send buffer and sync them for the
    /// device, for a following [`submit`](Self::submit) with
    /// [`Indirect::Staged`]. Refused while a command is outstanding (its
    /// response lives there) or past the buffer.
    pub fn stage(&mut self, offset: usize, bytes: &[u8]) -> Result<()> {
        if self.outstanding.is_some() {
            return Err(Invalid::AdminBusy.into());
        }
        let end = offset.saturating_add(bytes.len());
        if end > usize::from(self.buf_len) {
            return Err(Invalid::AdminBufferTooLong {
                len: end,
                max: self.buf_len,
            }
            .into());
        }
        self.asq_buf.write_bytes(offset, bytes);
        self.asq_buf.sync_for_device(offset, bytes.len());
        Ok(())
    }

    /// Give up on the outstanding command (its write-back timed out):
    /// the slot is reclaimed when firmware moves past it, and its result
    /// is never read (Linux returns `-EIO` and goes on).
    pub fn abandon(&mut self) {
        self.outstanding = None;
    }

    /// The indirect buffer of the last completion (valid until the next
    /// [`submit`](Self::submit)).
    #[inline]
    #[must_use]
    pub fn response(&self) -> DmaBytes<'_, D> {
        DmaBytes(&self.asq_buf)
    }

    /// `i40e_clean_arq_element()`: take the next receive-queue element,
    /// copy up to `msg.len()` bytes of its message into `msg`, re-post its
    /// buffer and move `PF_ARQT` to it. `Ok(None)` when firmware has
    /// posted nothing new (`-EALREADY`).
    pub fn next_event<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        regs: &M,
        msg: &mut [u8],
    ) -> Result<Option<ArqEvent>> {
        if !self.live {
            return Err(Invalid::NotReady(crate::error::Step::AdminQueue).into());
        }
        let raw_head = regs.read(PF_ARQH);
        if raw_head == u32::MAX {
            return Err(Error::Gone);
        }
        let ntu = (raw_head & 0x3FF) as u16;
        let ntc = self.arq_ntc;
        if ntu == ntc || ntu >= self.len {
            return Ok(None);
        }
        let off = usize::from(ntc) * DESC_SIZE;
        self.arq.sync_for_cpu(off, DESC_SIZE);
        b.fence(Fence::DmaRead);
        let mut raw = [0u8; DESC_SIZE];
        self.arq.read_bytes(off, &mut raw);
        let desc = Desc::decode(&raw);
        let msg_len = desc.datalen.min(self.buf_len).min(msg.len() as u16);
        if msg_len != 0 {
            let boff = usize::from(ntc) * usize::from(self.buf_len);
            self.arq_bufs.sync_for_cpu(boff, usize::from(msg_len));
            self.arq_bufs
                .read_bytes(boff, &mut msg[..usize::from(msg_len)]);
        }
        // "Restore the original datalen and buffer address in the desc"
        let d = self.arq_post_desc(ntc);
        self.write_arq_desc(ntc, &d);
        b.fence(Fence::DmaWrite);
        // "set tail = the last cleaned desc index"
        regs.write(PF_ARQT, u32::from(ntc));
        let ntc = if ntc + 1 == self.len { 0 } else { ntc + 1 };
        self.arq_ntc = ntc;
        let pending = if ntc > ntu { self.len } else { 0 } + ntu - ntc;
        Ok(Some(ArqEvent {
            desc,
            msg_len,
            pending,
        }))
    }

    /// The queue's indices.
    #[must_use]
    pub const fn state(&self) -> AqState {
        AqState {
            asq_head: self.asq.head().0,
            asq_rung: self.asq.rung_tail().0,
            asq_tail: self.asq.tail().0,
            arq_ntc: self.arq_ntc,
        }
    }

    /// The ATQ ring memory (tests, models).
    #[must_use]
    pub fn asq_ring(&self) -> &D {
        self.asq.buffer()
    }

    /// Hand back `(asq, asq_buf, arq, arq_bufs)` (after
    /// [`shutdown`](Self::shutdown)).
    pub fn into_buffers(self) -> (D, D, D, D) {
        (
            self.asq.into_buffer(),
            self.asq_buf,
            self.arq,
            self.arq_bufs,
        )
    }
}

fn check_buf<D: DmaBuffer>(d: &D, need: usize) -> Result<()> {
    if d.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: d.len(),
        }
        .into());
    }
    if !d.bus_addr().is_aligned(ALIGN) {
        return Err(Invalid::BufferMisaligned { align: ALIGN }.into());
    }
    Ok(())
}

fn readback(got: u32, want: u32) -> Result<()> {
    if got == want {
        Ok(())
    } else if got == u32::MAX {
        Err(Error::Gone)
    } else {
        Err(Fault::AdminConfig.into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::cmd;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use std::vec;
    use std::vec::Vec;

    type Q = AdminQueue<HostDma<Vec<u8>>>;
    type R = ArrayMmio<0x2_0200>;

    fn dma(len: usize, at: u64) -> HostDma<Vec<u8>> {
        HostDma::new(vec![0u8; len], BusAddr(at))
    }

    fn queue(len: u16) -> Q {
        AdminQueue::new(
            dma(Q::ring_bytes(len), 0x10_0000),
            dma(4096, 0x20_0000),
            dma(Q::ring_bytes(len), 0x30_0000),
            dma(usize::from(len) * 4096, 0x40_0000),
            len,
            4096,
        )
        .unwrap()
    }

    #[test]
    fn rejects_bad_geometry() {
        let e = AdminQueue::new(dma(64, 0), dma(64, 0), dma(64, 0), dma(64, 0), 1, 64)
            .err()
            .unwrap();
        assert!(matches!(e, Error::Invalid(Invalid::AqLength(1))));
        let e = AdminQueue::new(
            dma(64, 0x1000),
            dma(64, 0x1000),
            dma(64, 0x1000),
            dma(64, 0x1000),
            2,
            64,
        )
        .err()
        .unwrap();
        assert!(matches!(e, Error::Invalid(Invalid::BufferTooSmall { .. })));
        let e = AdminQueue::new(
            dma(64, 0x1040),
            dma(64, 0x1000),
            dma(64, 0x1000),
            dma(128, 0x1000),
            2,
            64,
        )
        .err()
        .unwrap();
        assert!(matches!(
            e,
            Error::Invalid(Invalid::BufferMisaligned { align: 4096 })
        ));
    }

    #[test]
    fn configure_programs_both_queues_and_posts_buffers() {
        let hal = NopHal::new();
        let regs = std::boxed::Box::new(R::new());
        let regs = &*regs;
        let mut q = queue(8);
        q.configure(&hal, regs).unwrap();
        assert_eq!(regs.word(PF_ATQLEN.offset), 0x8000_0008);
        assert_eq!(regs.word(PF_ARQT.offset), 7);
        assert_eq!(regs.word(PF_ARQBAL.offset), 0x30_0000);
        let mut raw = [0u8; DESC_SIZE];
        q.arq.read_bytes(3 * DESC_SIZE, &mut raw);
        let d = Desc::decode(&raw);
        assert!(d.flags.is_set(Flags::BUF) && d.flags.is_set(Flags::LB));
        assert_eq!((d.datalen, d.addr()), (4096, 0x40_0000 + 3 * 4096));
    }

    #[test]
    fn a_command_completes_when_head_reaches_the_tail() {
        let hal = NopHal::new();
        let regs = std::boxed::Box::new(R::new());
        let regs = &*regs;
        let mut q = queue(4);
        q.configure(&hal, regs).unwrap();
        q.submit(&hal, regs, cmd::mac_address_read(), Indirect::Recv(24))
            .unwrap();
        assert_eq!(regs.word(PF_ATQT.offset), 1);
        assert!(q.poll(&hal, regs).is_none());
        assert!(matches!(
            q.submit(&hal, regs, cmd::get_version(), Indirect::None),
            Err(Error::Invalid(Invalid::AdminBusy))
        ));
        // Firmware: write back with retval OK and move the head.
        let mut raw = [0u8; DESC_SIZE];
        q.asq.buffer().read_bytes(0, &mut raw);
        let mut d = Desc::decode(&raw);
        assert_eq!((d.datalen, d.addr()), (24, 0x20_0000));
        d.flags = d.flags.with(Flags::DD, 1).with(Flags::CMP, 1);
        d = d.with16(0, cmd::LAN_ADDR_VALID);
        q.asq.buffer_mut().write_bytes(0, &d.encode());
        q.asq_buf.write_bytes(0, &[2, 0, 0, 0, 0, 1]);
        regs.set_word(PF_ATQH.offset, 1);
        let c = q.poll(&hal, regs).unwrap().unwrap().ok().unwrap();
        let addrs = cmd::MacAddrs::read(&c.desc, &q.response());
        assert_eq!(addrs.lan, Some([2, 0, 0, 0, 0, 1]));
        // The next submit reclaims (and zeroes) slot 0.
        q.submit(&hal, regs, cmd::get_version(), Indirect::None)
            .unwrap();
        assert_eq!(q.state().asq_head, 1);
        q.asq.buffer().read_bytes(0, &mut raw);
        assert_eq!(raw, [0u8; DESC_SIZE]);
    }

    #[test]
    fn a_gone_device_reads_as_gone() {
        let hal = NopHal::new();
        let regs = std::boxed::Box::new(R::new());
        let regs = &*regs;
        let mut q = queue(4);
        q.configure(&hal, regs).unwrap();
        q.submit(&hal, regs, cmd::get_version(), Indirect::None)
            .unwrap();
        regs.set_word(PF_ATQH.offset, u32::MAX);
        assert!(matches!(q.poll(&hal, regs), Some(Err(Error::Gone))));
        q.abandon();
        assert!(matches!(
            q.submit(&hal, regs, cmd::get_version(), Indirect::None),
            Err(Error::Gone)
        ));
    }

    #[test]
    fn abandoned_commands_fill_the_queue() {
        let hal = NopHal::new();
        let regs = std::boxed::Box::new(R::new());
        let regs = &*regs;
        let mut q = queue(4);
        q.configure(&hal, regs).unwrap();
        for _ in 0..3 {
            q.submit(&hal, regs, cmd::get_version(), Indirect::None)
                .unwrap();
            q.abandon();
        }
        assert!(matches!(
            q.submit(&hal, regs, cmd::get_version(), Indirect::None),
            Err(Error::Device(Fault::AdminQueueFull))
        ));
        // Firmware catches up: the slots come back.
        regs.set_word(PF_ATQH.offset, 3);
        q.submit(&hal, regs, cmd::get_version(), Indirect::None)
            .unwrap();
    }

    #[test]
    fn events_are_taken_and_reposted() {
        let hal = NopHal::new();
        let regs = std::boxed::Box::new(R::new());
        let regs = &*regs;
        let mut q = queue(4);
        q.configure(&hal, regs).unwrap();
        let mut msg = [0u8; 8];
        assert_eq!(q.next_event(&hal, regs, &mut msg).unwrap(), None);
        // Firmware posts a link event at 0 with a 3-byte message.
        let ev = cmd::get_link_status(true).with8(4, 1);
        let mut d = ev;
        d.datalen = 3;
        q.arq.write_bytes(0, &d.encode());
        q.arq_bufs.write_bytes(0, &[9, 8, 7]);
        regs.set_word(PF_ARQH.offset, 1);
        let e = q.next_event(&hal, regs, &mut msg).unwrap().unwrap();
        assert_eq!((e.desc.opcode, e.msg_len, e.pending), (0x0607, 3, 0));
        assert_eq!(&msg[..3], &[9, 8, 7]);
        assert_eq!(regs.word(PF_ARQT.offset), 0);
        let mut raw = [0u8; DESC_SIZE];
        q.arq.read_bytes(0, &mut raw);
        assert_eq!(Desc::decode(&raw).datalen, 4096, "re-posted");
        assert_eq!(q.next_event(&hal, regs, &mut msg).unwrap(), None);
    }
}
