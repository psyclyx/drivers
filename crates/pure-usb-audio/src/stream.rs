//! The data path: isochronous packets for a playback or capture stream
//! and the feedback endpoint, synchronous and allocation-free
//! (`prepare_playback_urb`, `retire_playback_urb`, `retire_capture_urb`,
//! `prepare_inbound_urb`, `snd_usb_handle_sync_urb` without the URBs).
//!
//! Each packet is one [`Transfer`] submitted with
//! [`HostController::submit_isoch`] (`IsochStart::Asap`): one entry of
//! Linux's `iso_frame_desc[]`. Payload memory is the caller's; the
//! driver hands out bus addresses inside it and never touches the bytes.
//!
//! * [`Playback`] walks a ring of audio frames ([`FrameRing`]): each
//!   packet starts where the last ended and carries the frames the
//!   [`PacketSizer`] (or, with implicit feedback, the capture stream)
//!   says. A packet that runs past the ring end continues into a guard
//!   area after it; [`Packet::wrap`] says how many bytes of the ring's
//!   start the caller must have mirrored there (`copy_to_urb`'s second
//!   `memcpy`).
//! * [`Capture`] posts packets of `curpacksize` bytes into a ring of
//!   equal slots ([`SlotRing`]): the device decides how much arrives, so
//!   each completion reports the slot and the byte count
//!   (`retire_capture_urb`), and the caller copies out.
//! * [`SyncEndpoint`] keeps four feedback packets queued (`SYNC_URBS`) in
//!   its own DMA buffer and decodes their values for
//!   [`Playback::feedback`].

use pure_hw::{BusAddr, DmaBuffer, Fence, Hal, Segment};
use pure_usb::host::{
    Completion, DeviceHandle, HostController, IsochStart, Transfer, TransferError,
};

use crate::ctrl::Opened;
use crate::error::Invalid;
use crate::format::{Direction, SyncInfo};
use crate::packet::PacketSizer;
use crate::wire::feedback;

/// Packets a stream keeps in flight at most.
pub const MAX_INFLIGHT: usize = 64;
/// Linux `SYNC_URBS`: feedback packets kept queued.
pub const SYNC_URBS: usize = 4;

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

/// The playback buffer: `bytes` of frames at `base`, followed by `guard`
/// bytes the caller keeps equal to the ring's first `guard` bytes (or
/// fills on [`Packet::wrap`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameRing {
    /// Bus address of the first frame.
    pub base: BusAddr,
    /// Ring length in bytes (a multiple of the frame size).
    pub bytes: u32,
    /// Guard bytes after the ring (at least the largest packet).
    pub guard: u32,
}

/// The capture buffer: `slots` packet slots of `slot_bytes` each.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SlotRing {
    /// Bus address of slot 0.
    pub base: BusAddr,
    /// Number of slots (packets in flight at most).
    pub slots: u16,
    /// Bytes per slot (at least the sizer's `curpacksize`).
    pub slot_bytes: u32,
}

/// One planned playback packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet {
    /// The transfer as submitted.
    pub xfer: Transfer,
    /// Frames in it.
    pub frames: u32,
    /// Ring offset of its first byte.
    pub offset: u32,
    /// Bytes past the ring end it covers (the ring's first `wrap` bytes
    /// must be mirrored into the guard); 0 when it does not wrap.
    pub wrap: u32,
}

/// A finished playback packet (`retire_playback_urb`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retired {
    /// Frames it carried.
    pub frames: u32,
    /// A period boundary was crossed (`snd_pcm_period_elapsed`).
    pub period_elapsed: bool,
    /// The host's status for it (isochronous errors never halt).
    pub status: Result<(), TransferError>,
}

/// A finished capture packet (`retire_capture_urb`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Captured {
    /// Offset of the slot in the [`SlotRing`].
    pub offset: u32,
    /// Bytes of whole frames received.
    pub bytes: u32,
    /// Frames received.
    pub frames: u32,
    /// A period boundary was crossed.
    pub period_elapsed: bool,
    /// The host's status.
    pub status: Result<(), TransferError>,
}

/// Period accounting shared by both directions (`transfer_done` against
/// `period_size`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Period {
    frames: u32,
    done: u32,
}

impl Period {
    #[inline]
    fn advance(&mut self, frames: u32) -> bool {
        if self.frames == 0 {
            return false;
        }
        self.done += frames;
        if self.done >= self.frames {
            self.done %= self.frames;
            true
        } else {
            false
        }
    }
}

/// A playback stream's data path (the OUT half of `snd_usb_endpoint` +
/// `snd_usb_substream`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Playback {
    dev: DeviceHandle,
    endpoint: u8,
    stride: u32,
    ring: FrameRing,
    pos: u32,
    committed: u32,
    sizer: PacketSizer,
    inflight: Fifo<(u32, u32), MAX_INFLIGHT>,
    next_token: u32,
    depth: u16,
    period: Period,
    implicit: bool,
    implicit_sizes: Fifo<u32, MAX_INFLIGHT>,
    /// Packets that completed with an error.
    pub errors: u32,
}

impl Playback {
    /// A playback stream over `ring` for what
    /// [`Controller::open`](crate::Controller::open) set up on device `dev`, keeping up to
    /// `depth` packets queued (at most [`MAX_INFLIGHT`]) and reporting a
    /// period every `period_frames` frames (0 for none).
    pub fn new(
        opened: &Opened,
        dev: DeviceHandle,
        ring: FrameRing,
        depth: u16,
        period_frames: u32,
    ) -> Result<Self, Invalid> {
        if opened.format.direction != Direction::Playback {
            return Err(Invalid::Completion);
        }
        let stride = opened.frame_bytes;
        let max_packet = opened.sizer.maxframesize * stride;
        if ring.bytes == 0 || !ring.bytes.is_multiple_of(stride) || ring.bytes < max_packet {
            return Err(Invalid::BufferTooSmall {
                need: max_packet.max(stride) as usize,
                have: ring.bytes as usize,
            });
        }
        if ring.guard < max_packet {
            return Err(Invalid::BufferTooSmall {
                need: (ring.bytes + max_packet) as usize,
                have: (ring.bytes + ring.guard) as usize,
            });
        }
        Ok(Self {
            dev,
            endpoint: opened.format.endpoint,
            stride,
            ring,
            pos: 0,
            committed: 0,
            sizer: opened.sizer,
            inflight: Fifo::new((0, 0)),
            next_token: 0,
            depth: depth.clamp(1, MAX_INFLIGHT as u16),
            period: Period {
                frames: period_frames,
                done: 0,
            },
            implicit: opened.format.sync.is_some_and(|s| s.implicit),
            implicit_sizes: Fifo::new(0),
            errors: 0,
        })
    }

    /// The data endpoint.
    #[must_use]
    pub const fn endpoint(&self) -> u8 {
        self.endpoint
    }
    /// The sizing state (the feedback-adjusted rate is `sizer().freqm`).
    #[must_use]
    pub const fn sizer(&self) -> &PacketSizer {
        &self.sizer
    }
    /// Packets in flight.
    #[must_use]
    pub const fn in_flight(&self) -> usize {
        self.inflight.len()
    }
    /// Frames written by the application and not yet sent.
    #[must_use]
    pub const fn committed(&self) -> u32 {
        self.committed
    }
    /// Ring offset of the next packet (the hardware pointer).
    #[must_use]
    pub const fn position(&self) -> u32 {
        self.pos
    }

    /// The application wrote `frames` more frames after the committed
    /// ones (`appl_ptr` moved). Saturates at the ring size.
    #[inline]
    pub fn commit(&mut self, frames: u32) {
        let cap = self.ring.bytes / self.stride;
        self.committed = self.committed.saturating_add(frames).min(cap);
    }

    /// With implicit feedback: the capture stream received a packet of
    /// `frames` frames, so the next playback packet carries as many
    /// (`snd_usb_handle_sync_urb`'s implicit case, clamped to
    /// `maxframesize`). Ignored without implicit feedback.
    #[inline]
    pub fn implicit_feedback(&mut self, frames: u32) {
        if self.implicit {
            let _ = self
                .implicit_sizes
                .push(frames.min(self.sizer.maxframesize));
        }
    }

    /// A decoded explicit feedback value (from [`SyncEndpoint::complete`]).
    #[inline]
    pub fn feedback(&mut self, value: u32) -> bool {
        self.sizer.feedback(value)
    }

    /// Plan the next packet without changing anything: `None` when the
    /// queue is at `depth`, too few frames are committed, or (implicit
    /// feedback) no size has arrived.
    #[inline]
    #[must_use]
    pub fn peek(&self) -> Option<(Packet, PacketSizer)> {
        if self.inflight.len() >= usize::from(self.depth) {
            return None;
        }
        let mut sizer = self.sizer;
        let frames = if self.implicit {
            let f = self.implicit_sizes.front()?;
            if f > self.committed {
                return None;
            }
            f
        } else {
            sizer.next_frames(self.committed)?
        };
        let bytes = frames * self.stride;
        let wrap = (self.pos + bytes).saturating_sub(self.ring.bytes);
        Some((
            Packet {
                xfer: Transfer {
                    endpoint: self.endpoint,
                    data: Segment::new(self.ring.base.offset(u64::from(self.pos)), bytes),
                    token: self.next_token,
                },
                frames,
                offset: self.pos,
                wrap,
            },
            sizer,
        ))
    }

    /// Plan and submit the next packet (`prepare_outbound_urb` for one
    /// `iso_frame_desc`): fences the caller's frames for the device and
    /// queues the packet. `Ok(None)` when nothing can be sent now
    /// (see [`peek`](Self::peek)) or the host's ring is full (`Busy`);
    /// the state moves only when the host accepted the packet.
    #[inline]
    pub fn submit_next<HC: HostController, H: Hal>(
        &mut self,
        host: &mut HC,
        hal: &H,
    ) -> Result<Option<Packet>, TransferError> {
        let Some((p, sizer)) = self.peek() else {
            return Ok(None);
        };
        hal.fence(Fence::DmaWrite);
        match host.submit_isoch(hal, self.dev, p.xfer, IsochStart::Asap) {
            Ok(()) => {}
            Err(TransferError::Busy) => return Ok(None),
            Err(e) => return Err(e),
        }
        self.sizer = sizer;
        if self.implicit {
            let _ = self.implicit_sizes.pop();
        }
        let _ = self.inflight.push((p.xfer.token, p.frames));
        self.next_token = self.next_token.wrapping_add(1);
        self.committed -= p.frames;
        self.pos = (self.pos + p.xfer.data.len) % self.ring.bytes;
        Ok(Some(p))
    }

    /// Submit until the queue is full or nothing more can be sent;
    /// returns the number submitted.
    pub fn fill<HC: HostController, H: Hal>(
        &mut self,
        host: &mut HC,
        hal: &H,
    ) -> Result<u32, TransferError> {
        let mut n = 0;
        while self.submit_next(host, hal)?.is_some() {
            n += 1;
        }
        Ok(n)
    }

    /// A completion for this stream's endpoint (`retire_playback_urb`):
    /// `None` when it is not this stream's next packet (another endpoint,
    /// or a packet cancelled before).
    #[inline]
    pub fn complete(&mut self, c: &Completion) -> Option<Retired> {
        if c.device != self.dev || c.endpoint != self.endpoint {
            return None;
        }
        let (token, frames) = self.inflight.front()?;
        if token != c.token {
            return None;
        }
        let _ = self.inflight.pop();
        if c.status.is_err() {
            self.errors = self.errors.saturating_add(1);
        }
        Some(Retired {
            frames,
            period_elapsed: self.period.advance(frames),
            status: c.status,
        })
    }

    /// Forget every queued packet (after the host cancelled them) and
    /// rewind to the ring start with nothing committed.
    pub fn reset(&mut self) {
        self.inflight.clear();
        self.implicit_sizes.clear();
        self.pos = 0;
        self.committed = 0;
        self.period.done = 0;
        self.sizer.phase = 0;
        self.sizer.sample_accum = 0;
    }
}

/// A capture stream's data path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capture {
    dev: DeviceHandle,
    endpoint: u8,
    stride: u32,
    ring: SlotRing,
    packet_bytes: u32,
    next_slot: u16,
    inflight: Fifo<(u32, u16), MAX_INFLIGHT>,
    next_token: u32,
    period: Period,
    /// Packets longer than posted (dropped, as Linux drops them) or with
    /// an error status.
    pub errors: u32,
}

impl Capture {
    /// A capture stream posting `curpacksize`-byte packets into `ring`.
    pub fn new(
        opened: &Opened,
        dev: DeviceHandle,
        ring: SlotRing,
        period_frames: u32,
    ) -> Result<Self, Invalid> {
        if opened.format.direction != Direction::Capture {
            return Err(Invalid::Completion);
        }
        let packet_bytes = opened.sizer.curpacksize;
        if ring.slots == 0 || ring.slot_bytes < packet_bytes {
            return Err(Invalid::BufferTooSmall {
                need: packet_bytes as usize,
                have: ring.slot_bytes as usize,
            });
        }
        Ok(Self {
            dev,
            endpoint: opened.format.endpoint,
            stride: opened.frame_bytes,
            ring: SlotRing {
                slots: ring.slots.min(MAX_INFLIGHT as u16),
                ..ring
            },
            packet_bytes,
            next_slot: 0,
            inflight: Fifo::new((0, 0)),
            next_token: 0,
            period: Period {
                frames: period_frames,
                done: 0,
            },
            errors: 0,
        })
    }

    /// The data endpoint.
    #[must_use]
    pub const fn endpoint(&self) -> u8 {
        self.endpoint
    }
    /// Packets in flight.
    #[must_use]
    pub const fn in_flight(&self) -> usize {
        self.inflight.len()
    }
    /// Bytes posted per packet.
    #[must_use]
    pub const fn packet_bytes(&self) -> u32 {
        self.packet_bytes
    }

    /// Post the next free slot (`prepare_inbound_urb`). `Ok(false)` when
    /// every slot is in flight or the host is `Busy`.
    #[inline]
    pub fn submit_next<HC: HostController, H: Hal>(
        &mut self,
        host: &mut HC,
        hal: &H,
    ) -> Result<bool, TransferError> {
        if self.inflight.len() >= usize::from(self.ring.slots) {
            return Ok(false);
        }
        let slot = self.next_slot;
        let off = u32::from(slot) * self.ring.slot_bytes;
        let xfer = Transfer {
            endpoint: self.endpoint,
            data: Segment::new(self.ring.base.offset(u64::from(off)), self.packet_bytes),
            token: self.next_token,
        };
        match host.submit_isoch(hal, self.dev, xfer, IsochStart::Asap) {
            Ok(()) => {}
            Err(TransferError::Busy) => return Ok(false),
            Err(e) => return Err(e),
        }
        let _ = self.inflight.push((self.next_token, slot));
        self.next_token = self.next_token.wrapping_add(1);
        self.next_slot = (slot + 1) % self.ring.slots;
        Ok(true)
    }

    /// Post until every slot is in flight; returns the number posted.
    pub fn fill<HC: HostController, H: Hal>(
        &mut self,
        host: &mut HC,
        hal: &H,
    ) -> Result<u32, TransferError> {
        let mut n = 0;
        while self.submit_next(host, hal)? {
            n += 1;
        }
        Ok(n)
    }

    /// A completion (`retire_capture_urb`): the slot's offset and the
    /// whole frames in it, after a `DmaRead` fence so the caller may read
    /// them. A packet longer than posted is dropped ("exceeds length,
    /// dropping"); a partial frame is cut ("Corrected urb data len").
    #[inline]
    pub fn complete<H: Hal>(&mut self, hal: &H, c: &Completion) -> Option<Captured> {
        if c.device != self.dev || c.endpoint != self.endpoint {
            return None;
        }
        let (token, slot) = self.inflight.front()?;
        if token != c.token {
            return None;
        }
        let _ = self.inflight.pop();
        hal.fence(Fence::DmaRead);
        let mut bytes = c.transferred;
        if bytes > self.packet_bytes || c.status.is_err() {
            self.errors = self.errors.saturating_add(1);
        }
        if bytes > self.packet_bytes {
            bytes = 0;
        }
        let frames = bytes / self.stride;
        Some(Captured {
            offset: u32::from(slot) * self.ring.slot_bytes,
            bytes: frames * self.stride,
            frames,
            period_elapsed: self.period.advance(frames),
            status: c.status,
        })
    }

    /// Forget every queued packet (after the host cancelled them).
    pub fn reset(&mut self) {
        self.inflight.clear();
        self.next_slot = 0;
        self.period.done = 0;
    }
}

/// The explicit feedback endpoint (`SND_USB_ENDPOINT_TYPE_SYNC`): four
/// packets of `min(4, wMaxPacketSize)` bytes queued in its own buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SyncEndpoint<D> {
    dev: DeviceHandle,
    info: SyncInfo,
    buf: D,
    len: u32,
    inflight: Fifo<(u32, u8), SYNC_URBS>,
    next_slot: u8,
    next_token: u32,
}

impl<D: DmaBuffer> SyncEndpoint<D> {
    /// Bytes `buf` needs: four 4-byte slots.
    pub const BUF_BYTES: usize = 4 * SYNC_URBS;

    /// The sync endpoint `info` (from [`Opened`]'s format) over `buf`.
    pub fn new(info: SyncInfo, dev: DeviceHandle, buf: D) -> Result<Self, Invalid> {
        if buf.len() < Self::BUF_BYTES {
            return Err(Invalid::BufferTooSmall {
                need: Self::BUF_BYTES,
                have: buf.len(),
            });
        }
        Ok(Self {
            dev,
            info,
            buf,
            len: u32::from(info.max_size.min(4)),
            inflight: Fifo::new((0, 0)),
            next_slot: 0,
            next_token: 0,
        })
    }

    /// The endpoint.
    #[must_use]
    pub const fn endpoint(&self) -> u8 {
        self.info.endpoint
    }

    /// Give the buffer back.
    pub fn into_buffer(self) -> D {
        self.buf
    }

    /// Keep [`SYNC_URBS`] packets queued; returns the number submitted.
    pub fn fill<HC: HostController, H: Hal>(
        &mut self,
        host: &mut HC,
        hal: &H,
    ) -> Result<u32, TransferError> {
        let mut n = 0;
        while self.inflight.len() < SYNC_URBS {
            let slot = self.next_slot;
            let off = usize::from(slot) * 4;
            self.buf.sync_for_device(off, 4);
            let xfer = Transfer {
                endpoint: self.info.endpoint,
                data: Segment::new(self.buf.bus_addr_at(off), self.len),
                token: self.next_token,
            };
            match host.submit_isoch(hal, self.dev, xfer, IsochStart::Asap) {
                Ok(()) => {}
                Err(TransferError::Busy) => break,
                Err(e) => return Err(e),
            }
            let _ = self.inflight.push((self.next_token, slot));
            self.next_token = self.next_token.wrapping_add(1);
            self.next_slot = (slot + 1) % SYNC_URBS as u8;
            n += 1;
        }
        Ok(n)
    }

    /// A completion: the decoded feedback value (`snd_usb_handle_sync_urb`:
    /// none for an error, fewer than 3 bytes, or zero). `None` also for a
    /// completion that is not this endpoint's next packet.
    #[inline]
    pub fn complete<H: Hal>(&mut self, hal: &H, c: &Completion) -> Option<u32> {
        if c.device != self.dev || c.endpoint != self.info.endpoint {
            return None;
        }
        let (token, slot) = self.inflight.front()?;
        if token != c.token {
            return None;
        }
        let _ = self.inflight.pop();
        if c.status.is_err() {
            return None;
        }
        let off = usize::from(slot) * 4;
        self.buf.sync_for_cpu(off, 4);
        hal.fence(Fence::DmaRead);
        let mut b = [0u8; 4];
        self.buf.read_bytes(off, &mut b);
        feedback::decode(b, c.transferred)
    }

    /// Forget every queued packet.
    pub fn reset(&mut self) {
        self.inflight.clear();
        self.next_slot = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn fifo_wraps() {
        let mut f: Fifo<u32, 3> = Fifo::new(0);
        assert!(f.push(1) && f.push(2) && f.push(3) && !f.push(4));
        assert_eq!(f.pop(), Some(1));
        assert!(f.push(4));
        assert_eq!(
            (f.pop(), f.pop(), f.pop(), f.pop()),
            (Some(2), Some(3), Some(4), None)
        );
    }

    proptest! {
        /// The FIFO behaves like a bounded queue.
        #[test]
        fn fifo_model(ops in proptest::collection::vec(proptest::option::of(any::<u32>()), 0..64)) {
            let mut f: Fifo<u32, 5> = Fifo::new(0);
            let mut m = std::collections::VecDeque::new();
            for op in ops {
                if let Some(v) = op { let ok = f.push(v); prop_assert_eq!(ok, m.len() < 5); if ok { m.push_back(v); } } else { prop_assert_eq!(f.pop(), m.pop_front()); }
                prop_assert_eq!(f.len(), m.len());
                prop_assert_eq!(f.front(), m.front().copied());
            }
        }
    }
}
