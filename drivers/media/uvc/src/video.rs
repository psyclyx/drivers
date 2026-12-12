//! The data path: payloads from isochronous packets or bulk transfers
//! reassembled into the caller's frame buffers, synchronous and
//! allocation-free (`uvc_video_complete`, `uvc_video_decode_isoc`,
//! `uvc_video_decode_bulk`, `uvc_video_decode_start/data/end`,
//! `uvc_video_next_buffers`, the `uvc_queue` buffer list).
//!
//! * [`Reassembler`] is the pure state machine: the frame-buffer queue,
//!   FID tracking (`last_fid`, initialised to "none" so the first payload
//!   synchronises), the sequence counter, the bulk payload state, and the
//!   `STREAM_NO_FID` / `MJPEG_NO_EOF` quirks. It turns one packet's header
//!   and length into [`Event`]s: copies of payload bytes into a frame
//!   buffer (what Linux queues as `uvc_copy_op`s for its work queue) and
//!   finished frames.
//! * [`Capture`] owns the transfer buffer (Linux's URB buffers: equal
//!   slots of one isochronous packet or one bulk URB each), submits the
//!   slots, and on each completion syncs and fences the bytes, reads the
//!   header and runs the reassembler. The caller performs the copies from
//!   [`Capture::buffer`] into its frame memory, then [`Capture::release`]s
//!   the slot so the next [`Capture::fill`] can repost it (Linux resubmits
//!   an URB only after its copies ran).
//!
//! Frame payload never passes through the driver: only offsets.

use hw::{Barrier, DmaBuffer, Fence, Segment};
use usb::host::{Completion, DeviceHandle, HostController, IsochStart, Transfer, TransferError};

use crate::ctrl::Started;
use crate::error::Invalid;
use crate::negotiate::{Transport, UVC_MAX_PACKETS, UVC_URBS};
use crate::quirks::UvcQuirks;
use crate::wire::FourCc;
use crate::wire::payload::{self, Header, MAX_HEADER, bfh};

/// Transfer slots a capture keeps in flight at most (`UVC_URBS ×
/// UVC_MAX_PACKETS` isochronous packets).
pub const MAX_SLOTS: usize = UVC_URBS * UVC_MAX_PACKETS as usize;

/// `JPEG_MARKER_SOI`.
const JPEG_SOI: u8 = 0xd8;

/// A fixed-capacity FIFO of `Copy` items.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Fifo<T: Copy, const N: usize> {
    items: [T; N],
    head: u16,
    len: u16,
}

impl<T: Copy, const N: usize> Fifo<T, N> {
    pub(crate) const fn new(fill: T) -> Self {
        Self {
            items: [fill; N],
            head: 0,
            len: 0,
        }
    }
    #[inline]
    pub(crate) const fn len(&self) -> usize {
        self.len as usize
    }
    #[inline]
    pub(crate) fn push(&mut self, v: T) -> bool {
        if self.len() >= N {
            return false;
        }
        let i = (usize::from(self.head) + self.len()) % N;
        self.items[i] = v;
        self.len += 1;
        true
    }
    #[inline]
    pub(crate) fn front(&self) -> Option<T> {
        (self.len > 0).then(|| self.items[usize::from(self.head)])
    }
    #[inline]
    pub(crate) fn pop(&mut self) -> Option<T> {
        let v = self.front()?;
        self.head = ((usize::from(self.head) + 1) % N) as u16;
        self.len -= 1;
        Some(v)
    }
    pub(crate) fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
    }
}

/// A frame buffer the caller queues (`struct uvc_buffer`): its id and
/// size. The memory is the caller's.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct FrameBuffer {
    /// The caller's id for it.
    pub id: u32,
    /// Its size in bytes (`buf->length`).
    pub len: u32,
}

/// A finished frame (`vb2_buffer_done`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct FrameDone {
    /// The buffer's id.
    pub buffer: u32,
    /// Bytes written (`bytesused`).
    pub bytes: u32,
    /// The frame is damaged (`VB2_BUF_STATE_ERROR`): an error bit, a lost
    /// packet, an overflow, a missed end of frame, or an uncompressed frame
    /// of the wrong size.
    pub error: bool,
    /// The stream's frame counter (`buf.sequence`): gaps are lost frames.
    pub sequence: u32,
    /// The last payload's PTS, when the device sends one.
    pub pts: Option<u32>,
}

/// What a packet asks the caller to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Event {
    /// Copy `len` bytes at `src` in the transfer buffer
    /// ([`Capture::buffer`]) to `offset` in frame buffer `buffer`.
    Copy {
        /// The frame buffer's id.
        buffer: u32,
        /// Where in the frame buffer.
        offset: u32,
        /// Where in the transfer buffer.
        src: u32,
        /// How many bytes.
        len: u32,
    },
    /// A frame buffer is finished: hand it to the application.
    Frame(FrameDone),
    /// A damaged frame's buffer was put back at the end of the queue
    /// (Linux with `nodrop=0`).
    Requeued {
        /// The buffer's id.
        buffer: u32,
    },
}

/// The events of one packet, in order (at most [`Events::CAPACITY`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Events {
    items: [Event; Events::CAPACITY],
    n: u8,
}

impl Events {
    /// The most one packet produces: a frame ended by an FID toggle, a
    /// copy, and a frame ended by EOF or overflow.
    pub const CAPACITY: usize = 4;

    const fn new() -> Self {
        Self {
            items: [Event::Requeued { buffer: 0 }; Self::CAPACITY],
            n: 0,
        }
    }
    #[inline]
    fn push(&mut self, e: Event) {
        if usize::from(self.n) < Self::CAPACITY {
            self.items[usize::from(self.n)] = e;
            self.n += 1;
        }
    }
    /// The events.
    #[must_use]
    pub fn as_slice(&self) -> &[Event] {
        &self.items[..usize::from(self.n)]
    }
    /// The finished frames among them.
    pub fn frames(&self) -> impl Iterator<Item = FrameDone> + '_ {
        self.as_slice().iter().filter_map(|e| match e {
            Event::Frame(f) => Some(*f),
            _ => None,
        })
    }
}

/// The state of the buffer at the head of the queue.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Head {
    bytes: u32,
    error: bool,
    active: bool,
    ready: bool,
    sequence: u32,
    pts: Option<u32>,
}

/// `stream->bulk`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct BulkState {
    header_flags: u8,
    header_size: u8,
    skip: bool,
    payload_size: u32,
    max_payload: u32,
}

enum Start {
    Next,
    Drop,
    Data(u8),
}

/// How a stream is reassembled.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ReassemblyParams {
    /// `UVC_QUIRK_STREAM_NO_FID`.
    pub no_fid: bool,
    /// `UVC_QUIRK_MJPEG_NO_EOF` on an MJPEG stream.
    pub mjpeg_no_eof: bool,
    /// The format is compressed (frames may be shorter than the maximum).
    pub compressed: bool,
    /// `dwMaxVideoFrameSize` (an uncompressed frame of another size is
    /// damaged).
    pub max_frame_size: u32,
    /// Linux's `nodrop`.
    pub nodrop: bool,
    /// Bulk: `dwMaxPayloadTransferSize` (0 for isochronous).
    pub max_payload: u32,
}

impl ReassemblyParams {
    /// What a started stream implies.
    #[must_use]
    pub fn for_stream(s: &Started, quirks: UvcQuirks, nodrop: bool) -> Self {
        Self {
            no_fid: quirks.contains(UvcQuirks::STREAM_NO_FID),
            mjpeg_no_eof: quirks.contains(UvcQuirks::MJPEG_NO_EOF)
                && (s.fourcc == FourCc::MJPEG || s.fourcc == FourCc::JPEG),
            compressed: s.compressed,
            max_frame_size: s.max_frame_size,
            nodrop,
            max_payload: match s.transport {
                Transport::Bulk { max_payload, .. } => max_payload,
                Transport::Isoch { .. } => 0,
            },
        }
    }
}

/// The payload decoder and frame-buffer queue of one stream, `Q` buffers
/// deep.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reassembler<const Q: usize = 8> {
    queue: Fifo<FrameBuffer, Q>,
    head: Head,
    last_fid: u8,
    sequence: u32,
    params: ReassemblyParams,
    bulk: BulkState,
    stopped: bool,
}

impl<const Q: usize> Reassembler<Q> {
    /// A reassembler at stream start (`uvc_video_start_transfer`:
    /// `sequence = -1`, `last_fid = -1`, the bulk state cleared).
    #[must_use]
    pub const fn new(params: ReassemblyParams) -> Self {
        Self {
            queue: Fifo::new(FrameBuffer { id: 0, len: 0 }),
            head: Head {
                bytes: 0,
                error: false,
                active: false,
                ready: false,
                sequence: 0,
                pts: None,
            },
            last_fid: 0xff,
            sequence: u32::MAX,
            params,
            bulk: BulkState {
                header_flags: 0,
                header_size: 0,
                skip: false,
                payload_size: 0,
                max_payload: params.max_payload,
            },
            stopped: false,
        }
    }

    /// Queue a frame buffer (`uvc_buffer_queue`). `Err` gives it back when
    /// the queue is full or the stream was cancelled.
    pub fn queue(&mut self, b: FrameBuffer) -> Result<(), FrameBuffer> {
        if self.stopped || !self.queue.push(b) {
            return Err(b);
        }
        Ok(())
    }
    /// Buffers queued (the head one included).
    #[must_use]
    pub const fn queued(&self) -> usize {
        self.queue.len()
    }
    /// The stream was cancelled (`uvc_queue_cancel`): take the buffers
    /// back, each to be returned with an error.
    pub fn take_queued(&mut self) -> Option<FrameBuffer> {
        let b = self.queue.pop();
        self.head = Head::default();
        b
    }
    /// The stream was cancelled by a transfer error or removal.
    #[must_use]
    pub const fn is_stopped(&self) -> bool {
        self.stopped
    }
    /// `uvc_queue_cancel`: stop accepting payloads and buffers.
    pub fn cancel(&mut self) {
        self.stopped = true;
    }
    /// Does a payload's start need the two bytes after its header (the
    /// JPEG SOI check of `MJPEG_NO_EOF`)?
    #[must_use]
    pub const fn wants_soi(&self) -> bool {
        self.params.mjpeg_no_eof
    }

    /// `uvc_video_decode_start`.
    fn start(&mut self, h: &Header, soi: bool) -> Start {
        let fid = h.fid();
        let has_buf = self.queue.len() > 0;
        // A new frame: the FID toggled with data in the buffer.
        if fid != self.last_fid && has_buf && self.head.bytes != 0 {
            self.head.ready = true;
            return Start::Next;
        }
        // A JPEG SOI at a payload start ends the previous frame.
        if self.params.mjpeg_no_eof && has_buf && self.head.bytes != 0 && soi {
            self.head.ready = true;
            self.head.error = true;
            self.last_fid ^= bfh::FID;
            return Start::Next;
        }
        if self.last_fid != fid {
            self.sequence = self.sequence.wrapping_add(1);
            if has_buf {
                self.head.sequence = self.sequence;
            }
        }
        if has_buf && let Some(p) = h.pts {
            self.head.pts = Some(p);
        }
        if !has_buf {
            self.last_fid = fid;
            return Start::Drop;
        }
        if h.err() {
            self.head.error = true;
        }
        // Synchronise on an FID toggle; a device without FID resyncs on EOF.
        if !self.head.active {
            if fid == self.last_fid {
                if self.params.no_fid && h.eof() {
                    self.last_fid ^= bfh::FID;
                }
                return Start::Drop;
            }
            self.head.active = true;
        }
        self.last_fid = fid;
        Start::Data(h.len)
    }

    /// `uvc_video_decode_data`.
    fn data(&mut self, len: u32, src: u32, ev: &mut Events) {
        let Some(b) = self.queue.front() else {
            return;
        };
        if len == 0 {
            return;
        }
        let maxlen = b.len.saturating_sub(self.head.bytes);
        let n = len.min(maxlen);
        if n > 0 {
            ev.push(Event::Copy {
                buffer: b.id,
                offset: self.head.bytes,
                src,
                len: n,
            });
        }
        self.head.bytes += n;
        if len > maxlen {
            self.head.error = true;
            self.head.ready = true;
        }
    }

    /// `uvc_video_decode_end`.
    fn end(&mut self, flags: u8) {
        if flags & bfh::EOF != 0 && self.head.bytes != 0 {
            self.head.ready = true;
            if self.params.no_fid {
                self.last_fid ^= bfh::FID;
            }
        }
    }

    /// `uvc_video_next_buffers` + `uvc_queue_next_buffer`: validate and
    /// finish the head buffer, requeue it when damaged and `nodrop` is off.
    fn next(&mut self, ev: &mut Events) {
        let Some(b) = self.queue.pop() else {
            return;
        };
        let mut h = self.head;
        if !self.params.compressed && self.params.max_frame_size != h.bytes {
            h.error = true;
        }
        self.head = Head::default();
        if h.error && !self.params.nodrop {
            let _ = self.queue.push(FrameBuffer {
                id: b.id,
                len: b.len,
            });
            ev.push(Event::Requeued { buffer: b.id });
        } else {
            ev.push(Event::Frame(FrameDone {
                buffer: b.id,
                bytes: h.bytes,
                error: h.error,
                sequence: h.sequence,
                pts: h.pts,
            }));
        }
    }

    /// Decode a payload's start, finishing frames on `-EAGAIN`.
    fn start_loop(&mut self, h: &Header, soi: bool, ev: &mut Events) -> Option<u8> {
        // At most one frame ends before the payload lands: after `next`
        // the new head is empty, which neither toggle check fires on.
        for _ in 0..2 {
            match self.start(h, soi) {
                Start::Next => self.next(ev),
                Start::Drop => return None,
                Start::Data(n) => return Some(n),
            }
        }
        None
    }

    /// One isochronous packet (`uvc_video_decode_isoc` for one
    /// `iso_frame_desc`): `ok` is its status, `head` its first
    /// `min(len, 12)` bytes, `soi` whether the two bytes after its header
    /// are a JPEG SOI, `len` its length, `src` where it sits in the
    /// transfer buffer.
    pub fn isoch(&mut self, ok: bool, head: &[u8], soi: bool, len: u32, src: u32) -> Events {
        let mut ev = Events::new();
        if self.stopped {
            return ev;
        }
        if !ok {
            // "USB isochronous frame lost": the frame is damaged.
            if self.queue.len() > 0 {
                self.head.error = true;
            }
            return ev;
        }
        let Some(h) = payload::decode(head, len as usize) else {
            return ev;
        };
        let Some(hl) = self.start_loop(&h, soi, &mut ev) else {
            return ev;
        };
        self.data(len - u32::from(hl), src + u32::from(hl), &mut ev);
        self.end(h.flags);
        if self.head.ready {
            self.next(&mut ev);
        }
        ev
    }

    /// One bulk transfer (`uvc_video_decode_bulk`): `actual` bytes of a
    /// `transfer`-byte URB at `src`. A payload starts with a header and
    /// ends with a short transfer or at `dwMaxPayloadTransferSize`.
    pub fn bulk(&mut self, head: &[u8], soi: bool, actual: u32, transfer: u32, src: u32) -> Events {
        let mut ev = Events::new();
        if self.stopped {
            return ev;
        }
        // A ZLP outside a payload is ignored.
        if actual == 0 && self.bulk.header_size == 0 {
            return ev;
        }
        self.bulk.payload_size = self.bulk.payload_size.saturating_add(actual);
        let (mut off, mut len) = (0u32, actual);
        if self.bulk.header_size == 0 && !self.bulk.skip {
            let h = payload::decode(head, actual as usize);
            match h.and_then(|h| self.start_loop(&h, soi, &mut ev).map(|n| (h, n))) {
                Some((h, n)) => {
                    self.bulk.header_flags = h.flags;
                    self.bulk.header_size = n;
                    off = u32::from(n);
                    len -= u32::from(n);
                }
                None => self.bulk.skip = true,
            }
        }
        if !self.bulk.skip && self.queue.len() > 0 {
            self.data(len, src + off, &mut ev);
        }
        if actual < transfer || self.bulk.payload_size >= self.bulk.max_payload {
            if !self.bulk.skip && self.queue.len() > 0 {
                self.end(self.bulk.header_flags);
                if self.head.ready {
                    self.next(&mut ev);
                }
            }
            self.bulk.header_size = 0;
            self.bulk.skip = false;
            self.bulk.payload_size = 0;
        }
        ev
    }
}

/// A transfer slot's state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Slot {
    Free,
    InFlight(u32),
    Held,
}

/// One completion's outcome.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completed {
    /// The slot: [`Capture::release`] it once the copies are done.
    pub slot: u16,
    /// What to do with the payload.
    pub events: Events,
    /// The transfer ended the stream (cancelled, the device or host gone,
    /// or any bulk error: Linux's `uvc_queue_cancel`). Take the queued
    /// buffers back with [`Capture::take_queued`].
    pub stopped: Option<TransferError>,
}

/// A capture stream's data path over a transfer buffer `D` and `Q` frame
/// buffers.
#[derive(Debug)]
pub struct Capture<D, const Q: usize = 8> {
    dev: DeviceHandle,
    endpoint: u8,
    isoch: bool,
    buf: D,
    slot_bytes: u32,
    slots: u16,
    state: [Slot; MAX_SLOTS],
    order: Fifo<u16, MAX_SLOTS>,
    next_slot: u16,
    next_token: u32,
    reasm: Reassembler<Q>,
    /// Packets lost (an isochronous error status).
    pub lost: u32,
}

impl<D: DmaBuffer, const Q: usize> Capture<D, Q> {
    /// A capture for what [`Controller::start`](crate::Controller::start)
    /// set up on device `dev`, over `buf` cut into slots of
    /// [`Transport::slot_bytes`] (as many as fit, at most [`MAX_SLOTS`];
    /// Linux uses [`Transport::linux_slots`]).
    pub fn new(
        started: &Started,
        dev: DeviceHandle,
        buf: D,
        params: ReassemblyParams,
    ) -> Result<Self, Invalid> {
        let slot_bytes = started.transport.slot_bytes();
        let fit = if slot_bytes == 0 {
            0
        } else {
            buf.len() / slot_bytes as usize
        };
        let slots = fit.min(MAX_SLOTS);
        if slots == 0 {
            return Err(Invalid::BufferTooSmall {
                need: slot_bytes as usize,
                have: buf.len(),
            });
        }
        Ok(Self {
            dev,
            endpoint: started.endpoint,
            isoch: matches!(started.transport, Transport::Isoch { .. }),
            buf,
            slot_bytes,
            slots: slots as u16,
            state: [Slot::Free; MAX_SLOTS],
            order: Fifo::new(0),
            next_slot: 0,
            next_token: 0,
            reasm: Reassembler::new(params),
            lost: 0,
        })
    }

    /// The endpoint.
    #[must_use]
    pub const fn endpoint(&self) -> u8 {
        self.endpoint
    }
    /// The transfer buffer: read the [`Event::Copy`] sources from it.
    #[must_use]
    pub const fn buffer(&self) -> &D {
        &self.buf
    }
    /// Give the transfer buffer back.
    pub fn into_buffer(self) -> D {
        self.buf
    }
    /// The reassembler (queue depth, stopped).
    #[must_use]
    pub const fn reassembler(&self) -> &Reassembler<Q> {
        &self.reasm
    }
    /// Transfers in flight.
    #[must_use]
    pub const fn in_flight(&self) -> usize {
        self.order.len()
    }
    /// Slots.
    #[must_use]
    pub const fn slots(&self) -> u16 {
        self.slots
    }

    /// Queue a frame buffer (`Err` gives it back: queue full or stopped).
    pub fn queue(&mut self, b: FrameBuffer) -> Result<(), FrameBuffer> {
        self.reasm.queue(b)
    }
    /// After the stream stopped: the queued buffers, to return with errors.
    pub fn take_queued(&mut self) -> Option<FrameBuffer> {
        self.reasm.take_queued()
    }

    /// Post every free slot, in order (`usb_submit_urb`): each is synced
    /// for the device and submitted as one isochronous packet
    /// (`URB_ISO_ASAP`) or one bulk transfer. Stops at a held slot, a full
    /// host (`Busy`), or a stopped stream. Returns the number posted.
    pub fn fill<HC: HostController, B: Barrier>(
        &mut self,
        host: &mut HC,
        hal: &B,
    ) -> Result<u32, TransferError> {
        let mut n = 0;
        while !self.reasm.stopped && self.order.len() < usize::from(self.slots) {
            let slot = self.next_slot;
            if self.state[usize::from(slot)] != Slot::Free {
                break;
            }
            let off = usize::from(slot) * self.slot_bytes as usize;
            self.buf.sync_for_device(off, self.slot_bytes as usize);
            let token = self.next_token;
            let xfer = Transfer::new(
                self.endpoint,
                Segment::new(self.buf.bus_addr_at(off), self.slot_bytes),
                token,
            );
            let r = if self.isoch {
                host.submit_isoch(hal, self.dev, xfer, IsochStart::Asap)
            } else {
                host.submit(hal, self.dev, xfer)
            };
            match r {
                Ok(()) => {}
                Err(TransferError::Busy) => break,
                Err(e) => return Err(e),
            }
            self.state[usize::from(slot)] = Slot::InFlight(token);
            let _ = self.order.push(slot);
            self.next_token = self.next_token.wrapping_add(1);
            self.next_slot = (slot + 1) % self.slots;
            n += 1;
        }
        Ok(n)
    }

    /// A completion for this stream's endpoint (`uvc_video_complete`):
    /// `None` when it is not this stream's next transfer. The slot's bytes
    /// are synced for the CPU and fenced before its header is read; the
    /// slot is then held until [`Capture::release`].
    pub fn complete<B: Barrier>(&mut self, hal: &B, c: &Completion) -> Option<Completed> {
        if c.device != self.dev || c.endpoint != self.endpoint {
            return None;
        }
        let slot = self.order.front()?;
        if self.state[usize::from(slot)] != Slot::InFlight(c.token) {
            return None;
        }
        let _ = self.order.pop();
        self.state[usize::from(slot)] = Slot::Held;
        let off = u32::from(slot) * self.slot_bytes;
        let stop = match c.status {
            Err(
                e @ (TransferError::Cancelled
                | TransferError::Disconnected
                | TransferError::ControllerGone),
            ) => Some(e),
            Err(e) if !self.isoch => Some(e),
            _ => None,
        };
        if let Some(e) = stop {
            self.reasm.cancel();
            return Some(Completed {
                slot,
                events: Events::new(),
                stopped: Some(e),
            });
        }
        if c.status.is_err() {
            self.lost = self.lost.saturating_add(1);
            let events = self.reasm.isoch(false, &[], false, 0, off);
            return Some(Completed {
                slot,
                events,
                stopped: None,
            });
        }
        let n = c.transferred.min(self.slot_bytes);
        let mut head = [0u8; MAX_HEADER];
        let mut soi = false;
        let hn = (n as usize).min(MAX_HEADER);
        if n > 0 {
            self.buf.sync_for_cpu(off as usize, n as usize);
            hal.fence(Fence::DmaRead);
            self.buf.read_bytes(off as usize, &mut head[..hn]);
            if self.reasm.wants_soi() {
                let hl = u32::from(head[0]);
                if n >= hl + 2 {
                    let mut m = [0u8; 2];
                    self.buf.read_bytes((off + hl) as usize, &mut m);
                    soi = m == [0xff, JPEG_SOI];
                }
            }
        }
        let events = if self.isoch {
            self.reasm.isoch(true, &head[..hn], soi, n, off)
        } else {
            self.reasm.bulk(&head[..hn], soi, n, self.slot_bytes, off)
        };
        Some(Completed {
            slot,
            events,
            stopped: None,
        })
    }

    /// The caller finished copying out of `slot`: it may be posted again.
    pub fn release(&mut self, slot: u16) {
        if let Some(s) = self.state.get_mut(usize::from(slot))
            && *s == Slot::Held
        {
            *s = Slot::Free;
        }
    }

    /// Forget every transfer in flight (after the host cancelled them):
    /// every slot is free again and the stream accepts payloads from the
    /// next one on, as after `uvc_video_start_transfer`.
    pub fn reset(&mut self, params: ReassemblyParams) {
        self.order.clear();
        self.state = [Slot::Free; MAX_SLOTS];
        self.next_slot = 0;
        let mut r = Reassembler::new(params);
        while let Some(b) = self.reasm.take_queued() {
            let _ = r.queue(b);
        }
        self.reasm = r;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn params(compressed: bool, max: u32) -> ReassemblyParams {
        ReassemblyParams {
            no_fid: false,
            mjpeg_no_eof: false,
            compressed,
            max_frame_size: max,
            nodrop: true,
            max_payload: 0,
        }
    }

    fn pkt(fid: u8, eof: bool, err: bool) -> [u8; 2] {
        [
            2,
            0x80 | fid | if eof { bfh::EOF } else { 0 } | if err { bfh::ERR } else { 0 },
        ]
    }

    #[test]
    fn fid_toggle_and_eof() {
        let mut r: Reassembler<4> = Reassembler::new(params(true, 100));
        r.queue(FrameBuffer { id: 7, len: 100 }).unwrap();
        r.queue(FrameBuffer { id: 8, len: 100 }).unwrap();
        // First payload synchronises (last_fid is "none").
        let e = r.isoch(true, &pkt(0, false, false), false, 12, 0);
        assert_eq!(
            e.as_slice(),
            [Event::Copy {
                buffer: 7,
                offset: 0,
                src: 2,
                len: 10
            }]
        );
        // FID toggles: frame 7 ends, frame 8 starts.
        let e = r.isoch(true, &pkt(1, false, false), false, 7, 100);
        let f = e.frames().next().unwrap();
        assert_eq!((f.buffer, f.bytes, f.error, f.sequence), (7, 10, false, 0));
        assert_eq!(
            e.as_slice()[1],
            Event::Copy {
                buffer: 8,
                offset: 0,
                src: 102,
                len: 5
            }
        );
        // EOF ends frame 8.
        let e = r.isoch(true, &pkt(1, true, false), false, 4, 200);
        let f = e.frames().next().unwrap();
        assert_eq!((f.buffer, f.bytes, f.sequence), (8, 7, 1));
        // No buffer: the payload is dropped, FID still tracked.
        assert_eq!(
            r.isoch(true, &pkt(0, false, false), false, 4, 0).as_slice(),
            []
        );
    }

    #[test]
    fn errors_mark_frames() {
        let mut r: Reassembler<4> = Reassembler::new(params(false, 8));
        r.queue(FrameBuffer { id: 1, len: 8 }).unwrap();
        r.queue(FrameBuffer { id: 2, len: 4 }).unwrap();
        r.isoch(true, &pkt(0, false, true), false, 6, 0);
        let e = r.isoch(true, &pkt(0, true, false), false, 6, 0);
        assert!(e.frames().next().unwrap().error);
        // Overflow: a 4-byte buffer gets 6 bytes.
        let e = r.isoch(true, &pkt(1, false, false), false, 8, 0);
        let f = e.frames().next().unwrap();
        assert_eq!((f.buffer, f.bytes, f.error), (2, 4, true));
        // Lost packet with no buffer queued changes nothing.
        assert_eq!(r.isoch(false, &[], false, 0, 0).as_slice(), []);
    }

    #[test]
    fn requeue_without_nodrop() {
        let mut p = params(false, 10);
        p.nodrop = false;
        let mut r: Reassembler<2> = Reassembler::new(p);
        r.queue(FrameBuffer { id: 1, len: 10 }).unwrap();
        r.isoch(true, &pkt(0, false, false), false, 6, 0);
        let e = r.isoch(true, &pkt(0, true, false), false, 4, 0);
        // 6 bytes != 10: damaged, put back.
        assert_eq!(e.as_slice().last(), Some(&Event::Requeued { buffer: 1 }));
        assert_eq!(r.queued(), 1);
    }

    #[test]
    fn bulk_payload_spans_transfers() {
        let mut p = params(true, 1000);
        p.max_payload = 300;
        let mut r: Reassembler<2> = Reassembler::new(p);
        r.queue(FrameBuffer { id: 1, len: 1000 }).unwrap();
        // 300-byte payload over 128-byte transfers: 128, 128, 44 (short).
        let e = r.bulk(&[2, 0x80 | bfh::EOF], false, 128, 128, 0);
        assert_eq!(
            e.as_slice(),
            [Event::Copy {
                buffer: 1,
                offset: 0,
                src: 2,
                len: 126
            }]
        );
        let e = r.bulk(&[0xaa, 0xbb], false, 128, 128, 128);
        assert_eq!(
            e.as_slice(),
            [Event::Copy {
                buffer: 1,
                offset: 126,
                src: 128,
                len: 128
            }]
        );
        let e = r.bulk(&[0xcc, 0xdd], false, 44, 128, 256);
        let f = e.frames().next().unwrap();
        assert_eq!((f.bytes, f.error), (298, false));
        // A ZLP between payloads is ignored.
        assert_eq!(r.bulk(&[], false, 0, 128, 0).as_slice(), []);
    }

    #[test]
    fn no_fid_quirk_resyncs_on_eof() {
        let mut p = params(true, 100);
        p.no_fid = true;
        let mut r: Reassembler<4> = Reassembler::new(p);
        for id in 0..3 {
            r.queue(FrameBuffer { id, len: 100 }).unwrap();
        }
        let mut frames = Vec::new();
        // FID stays 0; EOF ends each frame.
        for _ in 0..3 {
            for eof in [false, true] {
                let e = r.isoch(true, &pkt(0, eof, false), false, 10, 0);
                frames.extend(e.frames());
            }
        }
        assert_eq!(
            frames
                .iter()
                .map(|f| (f.buffer, f.bytes))
                .collect::<Vec<_>>(),
            [(0, 16), (1, 16), (2, 16)]
        );
    }

    #[test]
    fn mjpeg_soi_splits_frames() {
        let mut p = params(true, 100);
        p.mjpeg_no_eof = true;
        let mut r: Reassembler<4> = Reassembler::new(p);
        r.queue(FrameBuffer { id: 0, len: 100 }).unwrap();
        r.queue(FrameBuffer { id: 1, len: 100 }).unwrap();
        r.isoch(true, &pkt(0, false, false), true, 10, 0);
        r.isoch(true, &pkt(0, false, false), false, 10, 0);
        // Same FID, but an SOI: the frame ends, marked damaged.
        let e = r.isoch(true, &pkt(0, false, false), true, 10, 0);
        let f = e.frames().next().unwrap();
        assert_eq!((f.buffer, f.bytes, f.error), (0, 16, true));
    }

    proptest! {
        /// Whatever the packets, the events stay within the buffers, a
        /// frame's copies are contiguous from offset 0, and every buffer
        /// queued is either in a Frame event or still queued.
        #[test]
        fn reassembly_invariants(
            pkts in proptest::collection::vec((any::<u8>(), any::<u8>(), 0u32..64, any::<bool>()), 0..64),
            bufs in proptest::collection::vec(1u32..80, 1..6),
            compressed: bool, no_fid: bool, nodrop: bool,
        ) {
            let p = ReassemblyParams { no_fid, mjpeg_no_eof: false, compressed, max_frame_size: 40, nodrop, max_payload: 0 };
            let mut r: Reassembler<8> = Reassembler::new(p);
            let mut lens = std::collections::HashMap::new();
            for (i, &l) in bufs.iter().enumerate() {
                r.queue(FrameBuffer { id: i as u32, len: l }).unwrap();
                lens.insert(i as u32, l);
            }
            let mut filled: std::collections::HashMap<u32, u32> = std::collections::HashMap::new();
            let mut done = 0usize;
            for (h0, h1, len, ok) in pkts {
                let e = r.isoch(ok, &[h0, h1], false, len, 0);
                prop_assert!(e.as_slice().len() <= Events::CAPACITY);
                for ev in e.as_slice() {
                    match *ev {
                        Event::Copy { buffer, offset, len, .. } => {
                            let f = filled.entry(buffer).or_insert(0);
                            prop_assert_eq!(*f, offset);
                            *f += len;
                            prop_assert!(*f <= lens[&buffer]);
                        }
                        Event::Frame(fd) => {
                            prop_assert_eq!(fd.bytes, filled.remove(&fd.buffer).unwrap_or(0));
                            done += 1;
                        }
                        Event::Requeued { buffer } => { filled.remove(&buffer); }
                    }
                }
            }
            prop_assert_eq!(done + r.queued(), bufs.len());
        }
    }
}
