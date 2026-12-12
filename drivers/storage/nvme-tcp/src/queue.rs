//! One NVMe/TCP queue: a connection, its PDU framing in both directions,
//! and the commands in flight on it (Linux `struct nvme_tcp_queue`,
//! `nvme_tcp_try_send()`, `nvme_tcp_recv_skb()` and the request state they
//! share).
//!
//! A [`Queue`] owns the caller's [`Stream`] and never blocks: every call
//! moves what bytes it can and returns. The data path is two calls:
//!
//! * [`submit`](Queue::submit) takes an [`Sqe`] and its [`Data`], assigns
//!   a command id (a [`hw::TagSet`] slot, with Linux's 4-bit generation
//!   counter in bits 15:12, `nvme_cid()`), chooses the SGL (in-capsule for
//!   a write that fits, else a transport data block, as
//!   `nvme_tcp_map_data()`), and queues the capsule. Nothing is written
//!   yet.
//! * [`poll`](Queue::poll) sends what is queued (command capsules,
//!   in-capsule data, H2CData PDUs answering R2Ts, digests), reads what
//!   has arrived, puts C2HData straight into the caller's buffers, and
//!   returns at most one [`Completion`]. `Ok(None)` means "nothing more
//!   until the stream is readable or writable again".
//!
//! Payload never passes through the queue: a [`Payload`] the caller passes
//! to `poll` lends the bytes of each command's data by command id and
//! offset, so writes are sent from, and reads land in, the caller's memory
//! (Linux's bio iterator). A completion is never returned while the queue
//! still sends from that command's data, so the caller may reuse its
//! buffer as soon as it has the completion.
//!
//! Any protocol violation, digest failure of a header, termination request
//! or closed stream fails the queue: that call and every later one return
//! the same error until [`reconnect`](Queue::reconnect) (Linux
//! `nvme_tcp_error_recovery()`). A data digest failure is not fatal: the
//! command completes with `DATA_XFER_ERROR`, as in
//! `nvme_tcp_recv_ddgst()`.

use hw::TagSet;
use nvme_spec::sgl::{SglDescriptor, subtype};
use nvme_spec::{Cqe, Sqe, Status, fabrics};

use crate::error::{Error, Fault, Invalid, Result, Unsupported};
use crate::stream::{Stream, StreamError};
use crate::wire::crc32c;
use crate::wire::pdu::{
    self, ADMIN_CCSZ, CH_LEN, DIGEST_LEN, DataPdu, Digests, Header, IC_LEN, IcReq, IcResp, PFV_1_0,
    R2t, RSP_HLEN, TERM_HLEN, TermReq, flags, pdu_type,
};

/// The most command slots a queue can have (one `u64` tag mask).
pub const MAX_DEPTH: usize = 64;

/// Bits 15:12 of a command id are the slot's generation (Linux
/// `nvme_cid()`: `genctr << 12 | tag`), so a completion for a reused slot's
/// previous command is caught.
const GEN_SHIFT: u16 = 12;
const TAG_MASK: u16 = (1 << GEN_SHIFT) - 1;

/// The command id of slot `tag` in generation `generation`.
#[inline(always)]
#[must_use]
pub const fn cid_of(tag: u8, generation: u8) -> u16 {
    ((generation as u16 & 0xf) << GEN_SHIFT) | tag as u16
}

/// The slot and generation a command id names.
#[inline(always)]
#[must_use]
pub const fn split_cid(cid: u16) -> (u16, u8) {
    (cid & TAG_MASK, (cid >> GEN_SHIFT) as u8)
}

/// Which way a command's data moves, and how much.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Data {
    /// No data (Linux `nvme_tcp_set_sg_null()`).
    None,
    /// `n` bytes from host to controller: in the capsule when they fit,
    /// else H2CData PDUs answering R2Ts.
    ToController(u32),
    /// `n` bytes from controller to host, in C2HData PDUs.
    FromController(u32),
}

impl Data {
    /// Bytes of data.
    #[must_use]
    pub const fn len(self) -> u32 {
        match self {
            Self::None => 0,
            Self::ToController(n) | Self::FromController(n) => n,
        }
    }
    /// No bytes at all.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.len() == 0
    }
}

/// A finished command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// The command id [`Queue::submit`] returned.
    pub cid: u16,
    /// The completion status; `DATA_XFER_ERROR` if a data digest failed.
    pub status: Status,
    /// Command specific result (CQE DW0 and DW1; 0 for a C2HData
    /// `SUCCESS` completion).
    pub result: u64,
}

/// Where each command's data is: the caller's buffers, lent per call.
///
/// Both methods get the command id `submit` returned and a byte offset
/// within the command's data, and return the bytes from that offset on:
/// all the rest, or one scatter piece of it (the queue asks again for the
/// next piece). Returning an empty slice while data remains fails the
/// queue ([`Fault::Payload`]).
pub trait Payload {
    /// Host-to-controller data of `cid` from `offset`.
    fn source(&mut self, cid: u16, offset: u32) -> &[u8];
    /// Where controller-to-host data of `cid` from `offset` goes.
    fn sink(&mut self, cid: u16, offset: u32) -> &mut [u8];
}

/// No command in flight moves data.
#[derive(Debug, Clone, Copy, Default)]
pub struct NoData;

impl Payload for NoData {
    #[inline]
    fn source(&mut self, _: u16, _: u32) -> &[u8] {
        &[]
    }
    #[inline]
    fn sink(&mut self, _: u16, _: u32) -> &mut [u8] {
        &mut []
    }
}

/// One command's host-to-controller data in one buffer.
#[derive(Debug)]
pub struct WriteFrom<'a> {
    /// The command.
    pub cid: u16,
    /// Its data.
    pub bytes: &'a [u8],
}

impl Payload for WriteFrom<'_> {
    #[inline]
    fn source(&mut self, cid: u16, offset: u32) -> &[u8] {
        if cid == self.cid {
            self.bytes.get(offset as usize..).unwrap_or(&[])
        } else {
            &[]
        }
    }
    #[inline]
    fn sink(&mut self, _: u16, _: u32) -> &mut [u8] {
        &mut []
    }
}

/// One command's controller-to-host data into one buffer.
#[derive(Debug)]
pub struct ReadInto<'a> {
    /// The command.
    pub cid: u16,
    /// Where its data goes.
    pub bytes: &'a mut [u8],
}

impl Payload for ReadInto<'_> {
    #[inline]
    fn source(&mut self, _: u16, _: u32) -> &[u8] {
        &[]
    }
    #[inline]
    fn sink(&mut self, cid: u16, offset: u32) -> &mut [u8] {
        if cid == self.cid {
            self.bytes.get_mut(offset as usize..).unwrap_or(&mut [])
        } else {
            &mut []
        }
    }
}

/// What a queue is told when it is created.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueParams {
    /// Queue id: 0 for the admin queue.
    pub qid: u16,
    /// The digests to ask for in ICReq (Linux `opts->hdr_digest`,
    /// `opts->data_digest`).
    pub digests: Digests,
    /// In-capsule data limit for commands other than fabrics commands:
    /// [`ADMIN_CCSZ`] on the admin queue, `IOCCSZ * 16 - 64` on I/O queues
    /// (Linux `nvme_tcp_inline_data_size()`).
    pub inline_max: u32,
}

impl QueueParams {
    /// The admin queue's (`cmnd_capsule_len = sizeof(nvme_command) +
    /// NVME_TCP_ADMIN_CCSZ`).
    #[must_use]
    pub const fn admin(digests: Digests) -> Self {
        Self {
            qid: 0,
            digests,
            inline_max: ADMIN_CCSZ,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Link {
    /// Nothing sent.
    Idle,
    /// ICReq queued or sent; waiting for ICResp.
    Handshake,
    /// ICResp accepted.
    Established,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Dir {
    None,
    Out,
    In,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SlotState {
    Free,
    /// Capsule waiting in the send queue.
    Queued,
    /// The PDU being sent belongs to this command.
    Sending,
    /// Everything asked for is sent; waiting for R2T, data or response.
    Waiting,
    /// An R2T arrived; H2CData waits in the send queue.
    H2cQueued,
}

#[derive(Debug, Clone, Copy)]
struct Slot {
    sqe: Sqe,
    state: SlotState,
    generation: u8,
    dir: Dir,
    len: u32,
    inline: bool,
    /// Host-to-controller bytes sent.
    sent: u32,
    /// Controller-to-host bytes received.
    recvd: u32,
    /// The current R2T's transfer tag and window `[next, end)`.
    ttag: u16,
    next: u32,
    end: u32,
    /// A data digest failure (`DATA_XFER_ERROR`), else success.
    status: Status,
    /// A response that arrived while the command's data was still being
    /// sent; returned once the PDU in flight is out.
    done: Option<(Status, u64)>,
}

impl Slot {
    const FREE: Self = Self {
        sqe: Sqe::zeroed(),
        state: SlotState::Free,
        generation: 0,
        dir: Dir::None,
        len: 0,
        inline: false,
        sent: 0,
        recvd: 0,
        ttag: 0,
        next: 0,
        end: 0,
        status: Status::SUCCESS,
        done: None,
    };
}

/// The order PDUs go out in: tags whose capsule or H2CData waits, each at
/// most once (Linux `req_list`/`send_list`).
#[derive(Debug, Clone, Copy)]
pub(crate) struct SendQueue<const N: usize> {
    tags: [u8; N],
    head: usize,
    len: usize,
}

impl<const N: usize> SendQueue<N> {
    pub(crate) const EMPTY: Self = Self {
        tags: [0; N],
        head: 0,
        len: 0,
    };

    pub(crate) fn push(&mut self, tag: u8) {
        // Each tag is queued at most once (a slot is Queued or H2cQueued
        // only while it is in here), so this never overflows.
        if self.len < N {
            self.tags[(self.head + self.len) % N] = tag;
            self.len += 1;
        }
    }

    pub(crate) fn pop(&mut self) -> Option<u8> {
        if self.len == 0 {
            return None;
        }
        let t = self.tags[self.head];
        self.head = (self.head + 1) % N;
        self.len -= 1;
        Some(t)
    }

    pub(crate) fn remove(&mut self, tag: u8) {
        let mut kept = 0;
        for i in 0..self.len {
            let t = self.tags[(self.head + i) % N];
            if t != tag {
                self.tags[(self.head + kept) % N] = t;
                kept += 1;
            }
        }
        self.len = kept;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TxStep {
    Idle,
    /// `buf` holds the ICReq.
    IcReq,
    /// `buf` holds a CapsuleCmd header (and header digest).
    Capsule {
        tag: u8,
    },
    /// `buf` holds an H2CData header for the window up to `end`.
    H2c {
        tag: u8,
        end: u32,
    },
    /// Streaming the command's data `[off, end)` from the payload.
    Data {
        tag: u8,
        off: u32,
        end: u32,
        h2c: bool,
    },
    /// `buf` holds the data digest.
    Digest {
        tag: u8,
        end: u32,
        h2c: bool,
    },
}

#[derive(Debug, Clone, Copy)]
struct Tx {
    buf: [u8; IC_LEN],
    len: u8,
    off: u8,
    step: TxStep,
    crc: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RxStep {
    /// Reading a PDU header (and its digest).
    Header,
    /// C2HData payload `[off, end)` of slot `tag`.
    Data {
        tag: u8,
        off: u32,
        end: u32,
        flags: u8,
        digest: bool,
    },
    /// The data digest after a C2HData payload.
    Digest { tag: u8, have: u8, flags: u8 },
}

#[derive(Debug, Clone, Copy)]
struct Rx {
    buf: [u8; IC_LEN],
    have: u8,
    step: RxStep,
    crc: u32,
}

enum RxOut {
    Blocked,
    Progress,
    Done(Completion),
}

/// One NVMe/TCP queue over the caller's stream `S`, with up to `N`
/// commands in flight (`N` ≤ [`MAX_DEPTH`]). See the [module docs](self).
pub struct Queue<S, const N: usize> {
    stream: S,
    params: QueueParams,
    link: Link,
    maxh2cdata: u32,
    tags: TagSet<u64>,
    slots: [Slot; N],
    sendq: SendQueue<N>,
    /// Slots whose stashed response may now be returned.
    ready: u64,
    tx: Tx,
    rx: Rx,
    error: Option<Error>,
}

impl<S: Stream, const N: usize> Queue<S, N> {
    const DEPTH_OK: () = assert!(N >= 1 && N <= MAX_DEPTH, "a queue has 1..=64 slots");

    /// A queue over a connected `stream`. Sends nothing until
    /// [`start`](Self::start).
    #[must_use]
    pub fn new(stream: S, params: QueueParams) -> Self {
        let () = Self::DEPTH_OK;
        Self {
            stream,
            params,
            link: Link::Idle,
            maxh2cdata: 0,
            tags: TagSet::with_count(N as u32),
            slots: [Slot::FREE; N],
            sendq: SendQueue::EMPTY,
            ready: 0,
            tx: Tx {
                buf: [0; IC_LEN],
                len: 0,
                off: 0,
                step: TxStep::Idle,
                crc: crc32c::SEED,
            },
            rx: Rx {
                buf: [0; IC_LEN],
                have: 0,
                step: RxStep::Header,
                crc: crc32c::SEED,
            },
            error: None,
        }
    }

    /// The queue id.
    #[must_use]
    pub const fn qid(&self) -> u16 {
        self.params.qid
    }
    /// What the queue was created with.
    #[must_use]
    pub const fn params(&self) -> &QueueParams {
        &self.params
    }
    /// Has ICResp been accepted?
    #[must_use]
    pub fn is_established(&self) -> bool {
        self.link == Link::Established
    }
    /// The controller's `MAXH2CDATA` (0 before ICResp).
    #[must_use]
    pub const fn maxh2cdata(&self) -> u32 {
        self.maxh2cdata
    }
    /// The error that failed the queue, if any.
    #[must_use]
    pub const fn error(&self) -> Option<Error> {
        self.error
    }
    /// Commands in flight.
    #[must_use]
    pub fn in_flight(&self) -> u32 {
        self.tags.len()
    }
    /// Is `cid` in flight?
    #[must_use]
    pub fn is_in_flight(&self, cid: u16) -> bool {
        self.lookup(cid).is_some()
    }
    /// The stream, for the caller's readiness polling (`epoll` on its fd).
    pub const fn stream(&self) -> &S {
        &self.stream
    }

    /// Limit the slots to the controller's queue size (`SQSIZE + 1` of the
    /// Connect), when smaller than `N`. Takes effect for slots not in use.
    pub fn limit_depth(&mut self, depth: u32) {
        let reserved = self.tags.reserved();
        // Commands in flight keep their slots.
        let usable = TagSet::<u64>::with_count(depth.clamp(1, N as u32)).usable() | reserved;
        let mut t = TagSet::with_usable(usable);
        for tag in 0..N as u8 {
            if reserved & (1u64 << tag) != 0 {
                t.reserve_tag(tag);
            }
        }
        self.tags = t;
    }

    /// Queue the ICReq (Linux `nvme_tcp_init_connection()`); it goes out
    /// with the next [`poll`](Self::poll), which then waits for ICResp.
    pub fn start(&mut self) -> Result<()> {
        self.check()?;
        if self.link != Link::Idle {
            return Ok(());
        }
        let icreq = IcReq::linux(self.params.digests).to_bytes();
        self.tx.buf = icreq;
        self.tx.len = IC_LEN as u8;
        self.tx.off = 0;
        self.tx.step = TxStep::IcReq;
        self.link = Link::Handshake;
        Ok(())
    }

    /// Give the queue a new connection after a failure (Linux
    /// `nvme_tcp_error_recovery_work()` tears the socket down and
    /// `nvme_tcp_alloc_queue()` makes a new one). Every command in flight
    /// is dropped and listed in the returned [`Aborted`] so the caller can
    /// fail or retry it; the old stream comes back. Call
    /// [`start`](Self::start) (or `Controller::connect_io_queue`) again.
    pub fn reconnect(&mut self, stream: S) -> (S, Aborted<N>) {
        let old = core::mem::replace(&mut self.stream, stream);
        let mut aborted = Aborted {
            cids: [0; N],
            len: 0,
            next: 0,
        };
        let mask = self.tags.take_all();
        for (tag, slot) in self.slots.iter_mut().enumerate() {
            if mask & (1 << tag) != 0 {
                aborted.cids[aborted.len] = cid_of(tag as u8, slot.generation);
                aborted.len += 1;
            }
            *slot = Slot {
                generation: slot.generation,
                ..Slot::FREE
            };
        }
        self.tags = TagSet::with_count(N as u32);
        self.sendq = SendQueue::EMPTY;
        self.ready = 0;
        self.tx.step = TxStep::Idle;
        self.tx.len = 0;
        self.tx.off = 0;
        self.rx.step = RxStep::Header;
        self.rx.have = 0;
        self.link = Link::Idle;
        self.maxh2cdata = 0;
        self.error = None;
        (old, aborted)
    }

    /// Give the stream back.
    pub fn into_stream(self) -> S {
        self.stream
    }

    fn check(&self) -> Result<()> {
        match self.error {
            Some(e) => Err(e),
            None => Ok(()),
        }
    }

    /// The slot `cid` names, if that command is in flight.
    fn lookup(&self, cid: u16) -> Option<u8> {
        let (tag, generation) = split_cid(cid);
        if (tag as usize) < N
            && self.tags.is_reserved(tag as u8)
            && self.slots[tag as usize].generation == generation
            && self.slots[tag as usize].state != SlotState::Free
        {
            Some(tag as u8)
        } else {
            None
        }
    }

    fn cid(&self, tag: u8) -> u16 {
        cid_of(tag, self.slots[tag as usize].generation)
    }

    // ------------------------------------------------------------------
    // Submission
    // ------------------------------------------------------------------

    /// Queue `sqe` with `data`; returns the command id it was given. Sets
    /// the command id, `PSDT` (SGL, `NVME_CMD_SGL_METABUF`) and the SGL
    /// (Linux `nvme_tcp_setup_cmd_pdu()` and `nvme_tcp_map_data()`):
    ///
    /// * no data: a null transport data block (`nvme_tcp_set_sg_null()`);
    /// * a write of at most the in-capsule limit (8 KiB for fabrics
    ///   commands and on the admin queue, `IOCCSZ * 16 - 64` on I/O
    ///   queues): in-capsule data at offset 0 (`nvme_tcp_set_sg_inline()`);
    /// * otherwise a transport data block of the length
    ///   (`nvme_tcp_set_sg_host_data()`): the controller pulls a write with
    ///   R2Ts and pushes a read with C2HData.
    ///
    /// Sends nothing; [`poll`](Self::poll) does.
    #[inline]
    pub fn submit(&mut self, sqe: Sqe, data: Data) -> Result<u16> {
        self.check()?;
        if self.link != Link::Established {
            return Err(Invalid::NotEstablished.into());
        }
        let tag = self.tags.reserve().ok_or(Invalid::QueueFull)?;
        let (dir, len) = match data {
            Data::ToController(n) if n != 0 => (Dir::Out, n),
            Data::FromController(n) if n != 0 => (Dir::In, n),
            _ => (Dir::None, 0),
        };
        let limit = if sqe.opcode() == fabrics::OPCODE {
            ADMIN_CCSZ
        } else {
            self.params.inline_max
        };
        let inline = dir == Dir::Out && len <= limit;
        let sgl = match dir {
            Dir::None => SglDescriptor::transport(0, subtype::TRANSPORT_A),
            Dir::Out if inline => SglDescriptor::in_capsule(0, len),
            _ => SglDescriptor::transport(len, subtype::TRANSPORT_A),
        };
        let slot = &mut self.slots[tag as usize];
        let generation = (slot.generation + 1) & 0xf;
        let cid = cid_of(tag, generation);
        *slot = Slot {
            sqe: sqe.with_cid(cid).with_sgl(sgl.to_bytes()),
            state: SlotState::Queued,
            generation,
            dir,
            len,
            inline,
            ..Slot::FREE
        };
        self.sendq.push(tag);
        Ok(cid)
    }

    // ------------------------------------------------------------------
    // Progress
    // ------------------------------------------------------------------

    /// Send what is queued, receive what has arrived, and return the next
    /// completion, if any. `Ok(None)`: nothing more can happen until the
    /// stream is readable or writable. An error fails the queue (see the
    /// [module docs](self)).
    #[inline]
    pub fn poll<P: Payload + ?Sized>(&mut self, p: &mut P) -> Result<Option<Completion>> {
        self.check()?;
        match self.progress(p) {
            Ok(c) => Ok(c),
            Err(e) => {
                self.error = Some(e);
                Err(e)
            }
        }
    }

    fn progress<P: Payload + ?Sized>(&mut self, p: &mut P) -> Result<Option<Completion>> {
        loop {
            if let Some(c) = self.take_ready() {
                return Ok(Some(c));
            }
            self.flush(p)?;
            if let Some(c) = self.take_ready() {
                return Ok(Some(c));
            }
            match self.receive(p)? {
                RxOut::Done(c) => return Ok(Some(c)),
                RxOut::Progress => {}
                RxOut::Blocked => return Ok(None),
            }
        }
    }

    fn take_ready(&mut self) -> Option<Completion> {
        if self.ready == 0 {
            return None;
        }
        let tag = self.ready.trailing_zeros() as u8;
        self.ready &= !(1 << tag);
        let (status, result) = self.slots[tag as usize].done.take()?;
        Some(self.release(tag, status, result))
    }

    fn release(&mut self, tag: u8, status: Status, result: u64) -> Completion {
        let cid = self.cid(tag);
        let s = &mut self.slots[tag as usize];
        s.state = SlotState::Free;
        s.done = None;
        self.tags.release(tag);
        Completion {
            cid,
            status,
            result,
        }
    }

    // ------------------------------------------------------------------
    // Transmit
    // ------------------------------------------------------------------

    /// Write `tx.buf[off..len]`; `Ok(true)` when all of it is out.
    fn write_buf(&mut self) -> Result<bool> {
        while self.tx.off < self.tx.len {
            match self
                .stream
                .write(&self.tx.buf[self.tx.off as usize..self.tx.len as usize])
            {
                Ok(0) | Err(StreamError::WouldBlock) => return Ok(false),
                Ok(n) => {
                    self.tx.off = (self.tx.off as usize + n).min(self.tx.len as usize) as u8;
                }
                Err(StreamError::Closed) => return Err(Error::Gone),
            }
        }
        Ok(true)
    }

    fn stage_header(&mut self, h: Header, psh: &[u8]) {
        let hlen = h.hlen as usize;
        self.tx.buf[..CH_LEN].copy_from_slice(&h.to_bytes());
        self.tx.buf[CH_LEN..hlen].copy_from_slice(psh);
        let mut len = hlen;
        if self.params.digests.header {
            let d = crc32c::crc32c(&self.tx.buf[..hlen]);
            self.tx.buf[hlen..hlen + DIGEST_LEN].copy_from_slice(&d.to_le_bytes());
            len += DIGEST_LEN;
        }
        self.tx.len = len as u8;
        self.tx.off = 0;
    }

    /// Start the next PDU of slot `tag` (popped from the send queue).
    fn begin(&mut self, tag: u8) {
        let s = self.slots[tag as usize];
        match s.state {
            SlotState::Queued => {
                let inline_len = if s.inline { s.len } else { 0 };
                let h = pdu::capsule_cmd_header(self.params.digests, inline_len);
                self.stage_header(h, s.sqe.as_bytes());
                self.slots[tag as usize].state = SlotState::Sending;
                self.tx.step = TxStep::Capsule { tag };
            }
            SlotState::H2cQueued => {
                self.slots[tag as usize].state = SlotState::Sending;
                self.stage_h2c(tag);
            }
            // Completed while queued (the entry is removed then), or stale.
            _ => {}
        }
    }

    /// Stage the next H2CData PDU of slot `tag`'s R2T window (Linux
    /// `nvme_tcp_setup_h2c_data_pdu()`).
    fn stage_h2c(&mut self, tag: u8) {
        let s = self.slots[tag as usize];
        let len = (s.end - s.next).min(self.maxh2cdata);
        let end = s.next + len;
        let h = pdu::h2c_data_header(self.params.digests, len, end == s.end);
        let d = DataPdu {
            cid: self.cid(tag),
            ttag: s.ttag,
            offset: s.next,
            length: len,
        };
        self.stage_header(h, &d.to_bytes());
        self.tx.step = TxStep::H2c { tag, end };
    }

    /// Linux `nvme_tcp_try_send()`: drain the send queue as far as the
    /// stream takes it.
    fn flush<P: Payload + ?Sized>(&mut self, p: &mut P) -> Result<()> {
        loop {
            match self.tx.step {
                TxStep::Idle => match self.sendq.pop() {
                    Some(tag) => self.begin(tag),
                    None => return Ok(()),
                },
                TxStep::IcReq => {
                    if !self.write_buf()? {
                        return Ok(());
                    }
                    self.tx.step = TxStep::Idle;
                }
                TxStep::Capsule { tag } => {
                    if !self.write_buf()? {
                        return Ok(());
                    }
                    let s = self.slots[tag as usize];
                    if s.inline {
                        self.tx.crc = crc32c::SEED;
                        self.tx.step = TxStep::Data {
                            tag,
                            off: 0,
                            end: s.len,
                            h2c: false,
                        };
                    } else {
                        self.pdu_sent(tag, 0, false);
                    }
                }
                TxStep::H2c { tag, end } => {
                    if !self.write_buf()? {
                        return Ok(());
                    }
                    self.tx.crc = crc32c::SEED;
                    self.tx.step = TxStep::Data {
                        tag,
                        off: self.slots[tag as usize].next,
                        end,
                        h2c: true,
                    };
                }
                TxStep::Data { tag, off, end, h2c } => {
                    let cid = self.cid(tag);
                    let src = p.source(cid, off);
                    let n = src.len().min((end - off) as usize);
                    if n == 0 {
                        return Err(Fault::Payload { cid, offset: off }.into());
                    }
                    let k = match self.stream.write(&src[..n]) {
                        Ok(0) | Err(StreamError::WouldBlock) => return Ok(()),
                        Ok(k) => k.min(n),
                        Err(StreamError::Closed) => return Err(Error::Gone),
                    };
                    if self.params.digests.data {
                        self.tx.crc = crc32c::update(self.tx.crc, &src[..k]);
                    }
                    let off = off + k as u32;
                    if off < end {
                        self.tx.step = TxStep::Data { tag, off, end, h2c };
                    } else if self.params.digests.data {
                        let d = crc32c::finish(self.tx.crc);
                        self.tx.buf[..DIGEST_LEN].copy_from_slice(&d.to_le_bytes());
                        self.tx.len = DIGEST_LEN as u8;
                        self.tx.off = 0;
                        self.tx.step = TxStep::Digest { tag, end, h2c };
                    } else {
                        self.pdu_sent(tag, end, h2c);
                    }
                }
                TxStep::Digest { tag, end, h2c } => {
                    if !self.write_buf()? {
                        return Ok(());
                    }
                    self.pdu_sent(tag, end, h2c);
                }
            }
        }
    }

    /// The PDU of slot `tag` is out: the capsule (with any in-capsule
    /// data), or H2CData up to `end`.
    fn pdu_sent(&mut self, tag: u8, end: u32, h2c: bool) {
        let s = &mut self.slots[tag as usize];
        if h2c {
            s.sent += end - s.next;
            s.next = end;
            if s.next < s.end && s.done.is_none() {
                // Linux nvme_tcp_try_send_data(): more of the R2T window,
                // same request, next PDU straight away.
                self.stage_h2c(tag);
                return;
            }
        } else if s.inline {
            s.sent = s.len;
        }
        s.state = SlotState::Waiting;
        if s.done.is_some() {
            self.ready |= 1 << tag;
        }
        self.tx.step = TxStep::Idle;
    }

    // ------------------------------------------------------------------
    // Receive
    // ------------------------------------------------------------------

    /// Read into `buf` (already `[..have]` full) up to `need` bytes.
    fn read_into_rx(&mut self, need: usize) -> Result<bool> {
        let have = self.rx.have as usize;
        match self.stream.read(&mut self.rx.buf[have..need]) {
            Ok(0) | Err(StreamError::Closed) => Err(Error::Gone),
            Ok(n) => {
                self.rx.have = (have + n).min(need) as u8;
                Ok(true)
            }
            Err(StreamError::WouldBlock) => Ok(false),
        }
    }

    /// One receive step (Linux `nvme_tcp_recv_skb()`'s state machine:
    /// `NVME_TCP_RECV_PDU`, `_DATA`, `_DDGST`).
    fn receive<P: Payload + ?Sized>(&mut self, p: &mut P) -> Result<RxOut> {
        match self.rx.step {
            RxStep::Header => {
                if self.link == Link::Idle {
                    return Ok(RxOut::Blocked);
                }
                let need = if self.link == Link::Handshake {
                    IC_LEN
                } else {
                    RSP_HLEN + self.params.digests.header_len() as usize
                };
                if !self.read_into_rx(need)? {
                    return Ok(RxOut::Blocked);
                }
                let have = self.rx.have as usize;
                // A C2HTermReq never carries digests: act on it at 24 bytes.
                if have >= TERM_HLEN && self.rx.buf[0] == pdu_type::C2H_TERM {
                    return Err(self.terminated());
                }
                if have < need {
                    return Ok(RxOut::Progress);
                }
                self.rx.have = 0;
                if self.link == Link::Handshake {
                    self.on_icresp()?;
                    return Ok(RxOut::Progress);
                }
                self.on_header()
            }
            RxStep::Data {
                tag,
                off,
                end,
                flags,
                digest,
            } => {
                let cid = self.cid(tag);
                let dst = p.sink(cid, off);
                let n = dst.len().min((end - off) as usize);
                if n == 0 {
                    return Err(Fault::Payload { cid, offset: off }.into());
                }
                let k = match self.stream.read(&mut dst[..n]) {
                    Ok(0) | Err(StreamError::Closed) => return Err(Error::Gone),
                    Ok(k) => k.min(n),
                    Err(StreamError::WouldBlock) => return Ok(RxOut::Blocked),
                };
                if digest {
                    self.rx.crc = crc32c::update(self.rx.crc, &dst[..k]);
                }
                self.slots[tag as usize].recvd += k as u32;
                let off = off + k as u32;
                if off < end {
                    self.rx.step = RxStep::Data {
                        tag,
                        off,
                        end,
                        flags,
                        digest,
                    };
                    Ok(RxOut::Progress)
                } else if digest {
                    self.rx.step = RxStep::Digest {
                        tag,
                        have: 0,
                        flags,
                    };
                    Ok(RxOut::Progress)
                } else {
                    self.c2h_done(tag, flags)
                }
            }
            RxStep::Digest { tag, have, flags } => {
                let mut d = [0u8; DIGEST_LEN];
                d[..have as usize].copy_from_slice(&self.rx.buf[..have as usize]);
                let k = match self.stream.read(&mut d[have as usize..]) {
                    Ok(0) | Err(StreamError::Closed) => return Err(Error::Gone),
                    Ok(k) => k.min(DIGEST_LEN - have as usize),
                    Err(StreamError::WouldBlock) => return Ok(RxOut::Blocked),
                };
                let have = have as usize + k;
                self.rx.buf[..DIGEST_LEN].copy_from_slice(&d);
                if have < DIGEST_LEN {
                    self.rx.step = RxStep::Digest {
                        tag,
                        have: have as u8,
                        flags,
                    };
                    return Ok(RxOut::Progress);
                }
                if u32::from_le_bytes(d) != crc32c::finish(self.rx.crc) {
                    // linux: nvme_tcp_recv_ddgst(): req->status = NVME_SC_DATA_XFER_ERROR
                    self.slots[tag as usize].status = Status::DATA_XFER_ERROR;
                }
                self.c2h_done(tag, flags)
            }
        }
    }

    /// Linux `nvme_tcp_handle_c2h_term()`: the controller is closing.
    fn terminated(&self) -> Error {
        let t = TermReq::from_bytes(
            self.rx.buf[CH_LEN..TERM_HLEN]
                .try_into()
                .unwrap_or(&[0; 16]),
        );
        Fault::Terminated {
            fes: t.fes,
            fei: t.fei,
        }
        .into()
    }

    /// Linux `nvme_tcp_init_connection()`'s checks of the ICResp.
    fn on_icresp(&mut self) -> Result<()> {
        let b: &[u8; IC_LEN] = &self.rx.buf;
        let h = Header::from_bytes(b[..CH_LEN].try_into().unwrap_or(&[0; CH_LEN]));
        if h.kind != pdu_type::ICRESP {
            return Err(Fault::UnexpectedPdu(h.kind).into());
        }
        if h.plen != IC_LEN as u32 || h.hlen != IC_LEN as u8 {
            return Err(Fault::Pdu(pdu::PduError::Length {
                kind: h.kind,
                pdo: h.pdo,
                plen: h.plen,
            })
            .into());
        }
        let r = IcResp::from_bytes(b);
        if r.pfv != PFV_1_0 {
            return Err(Unsupported::Pfv(r.pfv).into());
        }
        if r.digests != self.params.digests {
            return Err(Unsupported::Digests {
                header: r.digests.header,
                data: r.digests.data,
            }
            .into());
        }
        if r.cpda != 0 {
            return Err(Unsupported::Cpda(r.cpda).into());
        }
        if !r.maxh2cdata_valid() {
            return Err(Unsupported::MaxH2cData(r.maxh2cdata).into());
        }
        self.maxh2cdata = r.maxh2cdata;
        self.link = Link::Established;
        Ok(())
    }

    /// Linux `nvme_tcp_recv_pdu()` once the header (and digest) is in.
    fn on_header(&mut self) -> Result<RxOut> {
        let h = Header::from_bytes(self.rx.buf[..CH_LEN].try_into().unwrap_or(&[0; CH_LEN]));
        if !matches!(h.kind, pdu_type::RSP | pdu_type::C2H_DATA | pdu_type::R2T) {
            return Err(Fault::UnexpectedPdu(h.kind).into());
        }
        let d = self.params.digests;
        let lay = pdu::layout(&h, RSP_HLEN, d).map_err(Fault::Pdu)?;
        if d.header {
            let want = crc32c::crc32c(&self.rx.buf[..RSP_HLEN]);
            let got = u32::from_le_bytes(
                self.rx.buf[RSP_HLEN..RSP_HLEN + DIGEST_LEN]
                    .try_into()
                    .unwrap_or([0; 4]),
            );
            if got != want {
                return Err(Fault::HeaderDigest { got, want }.into());
            }
        }
        let psh: [u8; 16] = self.rx.buf[CH_LEN..RSP_HLEN].try_into().unwrap_or([0; 16]);
        let no_data = || {
            Fault::Pdu(pdu::PduError::Length {
                kind: h.kind,
                pdo: h.pdo,
                plen: h.plen,
            })
        };
        match h.kind {
            pdu_type::RSP => {
                if lay.data_len != 0 {
                    return Err(no_data().into());
                }
                let mut c = [0u8; Cqe::SIZE];
                c.copy_from_slice(&psh);
                let cqe = Cqe(c);
                let tag = self.lookup(cqe.cid()).ok_or(Fault::BadCid(cqe.cid()))?;
                self.complete(tag, cqe.status(), cqe.result_u64())
            }
            pdu_type::R2T => {
                if lay.data_len != 0 {
                    return Err(no_data().into());
                }
                self.on_r2t(R2t::from_bytes(&psh))?;
                Ok(RxOut::Progress)
            }
            _ => self.on_c2h(
                h.flags,
                DataPdu::from_bytes(&psh),
                lay.data_len,
                lay.data_digest,
            ),
        }
    }

    /// Linux `nvme_tcp_handle_c2h_data()`.
    fn on_c2h(&mut self, f: u8, d: DataPdu, data_len: u32, digest: bool) -> Result<RxOut> {
        let tag = self.lookup(d.cid).ok_or(Fault::BadCid(d.cid))?;
        let s = self.slots[tag as usize];
        let bad = Fault::UnexpectedData {
            cid: d.cid,
            offset: d.offset,
            length: d.length,
        };
        let end = u64::from(d.offset) + u64::from(d.length);
        if s.dir != Dir::In
            || d.length != data_len
            || end > u64::from(s.len)
            || !matches!(s.state, SlotState::Waiting)
        {
            return Err(bad.into());
        }
        if f & flags::DATA_SUCCESS != 0 && f & flags::DATA_LAST == 0 {
            return Err(Fault::SuccessNotLast(d.cid).into());
        }
        self.rx.crc = crc32c::SEED;
        if d.length == 0 {
            return self.c2h_done(tag, f);
        }
        self.rx.step = RxStep::Data {
            tag,
            off: d.offset,
            end: end as u32,
            flags: f,
            digest,
        };
        Ok(RxOut::Progress)
    }

    /// The end of a C2HData PDU: with `SUCCESS` the command is complete
    /// (Linux `nvme_tcp_recv_data()`, `nvme_tcp_recv_ddgst()`).
    fn c2h_done(&mut self, tag: u8, f: u8) -> Result<RxOut> {
        self.rx.step = RxStep::Header;
        if f & flags::DATA_SUCCESS != 0 {
            self.complete(tag, Status::SUCCESS, 0)
        } else {
            Ok(RxOut::Progress)
        }
    }

    /// Linux `nvme_tcp_handle_r2t()`'s checks, then queue the H2CData.
    fn on_r2t(&mut self, r: R2t) -> Result<()> {
        let tag = self.lookup(r.cid).ok_or(Fault::BadCid(r.cid))?;
        let s = &mut self.slots[tag as usize];
        let end = u64::from(r.offset) + u64::from(r.length);
        if s.dir != Dir::Out
            || r.length == 0
            || u64::from(s.sent) + u64::from(r.length) > u64::from(s.len)
            || r.offset < s.sent
            || end > u64::from(s.len)
            || s.state != SlotState::Waiting
        {
            return Err(Fault::UnexpectedR2t {
                cid: r.cid,
                offset: r.offset,
                length: r.length,
            }
            .into());
        }
        s.ttag = r.ttag;
        s.next = r.offset;
        s.end = end as u32;
        s.state = SlotState::H2cQueued;
        self.sendq.push(tag);
        Ok(())
    }

    /// A response for slot `tag` (a CapsuleResp, or C2HData with
    /// `SUCCESS`). Linux `nvme_tcp_process_nvme_cqe()`.
    fn complete(&mut self, tag: u8, status: Status, result: u64) -> Result<RxOut> {
        let s = &mut self.slots[tag as usize];
        // linux: nvme_tcp_data_in_short(): a successful read must have
        // transferred everything.
        if status.is_success() && s.status.is_success() && s.dir == Dir::In && s.recvd < s.len {
            return Err(Fault::ShortRead {
                cid: cid_of(tag, s.generation),
                got: s.recvd,
                want: s.len,
            }
            .into());
        }
        // linux: "if (req->status == cpu_to_le16(NVME_SC_SUCCESS)) req->status = cqe->status"
        let status = if s.status.is_success() {
            status
        } else {
            s.status
        };
        match s.state {
            SlotState::Waiting => Ok(RxOut::Done(self.release(tag, status, result))),
            SlotState::Sending => {
                s.done = Some((status, result));
                Ok(RxOut::Progress)
            }
            SlotState::H2cQueued => {
                self.sendq.remove(tag);
                Ok(RxOut::Done(self.release(tag, status, result)))
            }
            SlotState::Queued | SlotState::Free => {
                Err(Fault::BadCid(cid_of(tag, s.generation)).into())
            }
        }
    }
}

/// The command ids [`Queue::reconnect`] dropped, lowest slot first.
#[derive(Debug, Clone)]
pub struct Aborted<const N: usize> {
    cids: [u16; N],
    len: usize,
    next: usize,
}

impl<const N: usize> Iterator for Aborted<N> {
    type Item = u16;
    fn next(&mut self) -> Option<u16> {
        if self.next < self.len {
            self.next += 1;
            Some(self.cids[self.next - 1])
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cid_packing_matches_linux() {
        // nvme_cid_install_genctr(gen) | tag
        assert_eq!(cid_of(5, 3), 0x3005);
        assert_eq!(split_cid(0x3005), (5, 3));
        assert_eq!(cid_of(63, 0xf), 0xf03f);
    }

    #[test]
    fn send_queue_order_and_removal() {
        let mut q = SendQueue::<4>::EMPTY;
        for t in [3, 1, 2] {
            q.push(t);
        }
        q.remove(1);
        q.push(0);
        assert_eq!(q.pop(), Some(3));
        assert_eq!(q.pop(), Some(2));
        assert_eq!(q.pop(), Some(0));
        assert_eq!(q.pop(), None);
    }

    #[test]
    fn data_lengths() {
        assert_eq!(Data::ToController(5).len(), 5);
        assert!(Data::None.is_empty());
        assert!(Data::FromController(0).is_empty());
    }
}
