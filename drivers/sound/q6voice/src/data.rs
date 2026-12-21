//! Voice packet and PCM buffer ownership. linux: qdsp_cvs_callback,
//! voc_send_cvp_vocpcm_push_buf_evt and msm-pcm-host-voice-v2.c.
use crate::{
    Client, Controller, Result, Session, Window,
    error::{BUSY, EVENT, EXTENT, MAPPING, MEMORY, OWNED, SPACE, STATE, TAP, payload},
};
use hw::{Barrier, ByteSource, Diag, DmaBuffer, DmaBytes, Fence};
use ipc::Packet as Link;
use q6::{
    memory::{PAGE, Region},
    voice::{
        Activity, Area, Buffers, Direction, Event, Frame, Notification, Packet, Signal, Tap,
        Transfer,
    },
};
const PCM_BLOCK: u32 = 128;

/// Writable PCM target within a host PCM window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capture {
    /// Byte offset, aligned to 128 bytes.
    pub offset: u32,
    /// Buffer length, aligned to 128 bytes.
    pub capacity: u16,
}

/// Input PCM data for the next vocoder period.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Play<'a> {
    /// Byte offset, aligned to 128 bytes.
    pub offset: u32,
    /// Channel count.
    pub channels: u16,
    /// Whole signed 16-bit PCM frames. Reserve the entire last 128-byte
    /// block. The driver clears any unused bytes in that block.
    pub samples: &'a [u8],
}

#[derive(Clone, Copy)]
pub(crate) struct Host {
    pub(crate) handle: u32,
    pub(crate) index: usize,
    taps: [Option<Tap>; 2],
}
impl Host {
    pub(crate) fn new(handle: u32, index: usize, taps: &[Tap]) -> Self {
        let mut slots = [None; 2];
        for t in taps {
            slots[t.path as usize] = Some(*t);
        }
        Self {
            handle,
            index,
            taps: slots,
        }
    }
}
#[derive(Default)]
struct Slot {
    input: Option<Region>,
    output: Option<Region>,
    ready: Option<(Region, u16)>,
    tick: Option<Notification>,
}
impl Slot {
    fn on_return(&mut self, n: Notification) -> Result<()> {
        let out_error = n.mask & Notification::OUTPUT_ERROR != 0;
        let in_error = n.mask & Notification::INPUT_ERROR != 0;
        // One notification can return both loans. Validate both addresses
        // and the output length before retiring either reservation.
        let returned = if n.mask & Notification::OUTPUT != 0 || out_error {
            let r = self.output.ok_or(EVENT)?;
            if n.output != r.address && (!out_error || n.output != 0) {
                return Err(EVENT);
            }
            if !out_error && u32::from(n.filled) > r.bytes {
                return Err(EXTENT);
            }
            Some(r)
        } else {
            None
        };
        if n.mask & Notification::INPUT != 0 || in_error {
            let r = self.input.ok_or(EVENT)?;
            if n.input != r.address && (!in_error || n.input != 0) {
                return Err(EVENT);
            }
            self.input = None;
        }
        if let Some(r) = returned {
            if !out_error {
                self.ready = Some((r, n.filled));
            }
            self.output = None;
        }
        if n.tick() {
            self.tick = Some(n);
        }
        Ok(())
    }
    fn collides(&self, r: Region) -> bool {
        [self.input, self.output, self.ready.map(|v| v.0)]
            .into_iter()
            .flatten()
            .any(|a| a.overlaps(r))
    }
}
#[derive(Default)]
pub(crate) struct Transfers {
    pub(crate) host: Option<Host>,
    pub(crate) activity: Option<Area>,
    slots: [Slot; 2],
    encoded: bool,
    requested: bool,
    ready: Option<bool>,
    broken: Option<bool>,
}
impl Transfers {
    pub(crate) fn stream_reset(&mut self) {
        self.encoded = false;
        self.requested = false;
        self.ready = None;
    }
    pub(crate) fn set_host(&mut self, host: Option<Host>) {
        self.host = host;
        self.slots = [Slot::default(), Slot::default()];
    }
    pub(crate) fn notice(&mut self, s: &Session, event: Event<'_>) -> Result<()> {
        match event {
            Event::Microphone(v) => self.broken = Some(v),
            Event::Ready(v) => self.ready = Some(v),
            Event::Tone(_) => {}
            Event::Encoded(_) => {
                if s.shared {
                    return Err(EVENT);
                }
            }
            Event::Request | Event::SharedRequest => {
                if self.requested
                    || matches!(event, Event::SharedRequest) != s.shared
                    || s.shared && s.exchange.is_none()
                {
                    return Err(EVENT);
                }
                self.requested = true;
            }
            Event::SharedEncoded => {
                if self.encoded || s.exchange.is_none() {
                    return Err(EVENT);
                }
                self.encoded = true;
            }
            Event::Pcm(n) => {
                let i = n.path as usize;
                let t = self.host.and_then(|h| h.taps[i]).ok_or(EVENT)?;
                if n.tick() && t.rate != 0 && n.rate != t.rate {
                    return Err(EVENT);
                }
                self.slots[i].on_return(n)?;
            }
        }
        Ok(())
    }
    fn collision(&self, r: Region) -> bool {
        self.slots.iter().any(|slot| slot.collides(r))
    }
}
impl<D: DmaBuffer> Controller<'_, D> {
    /// Last readiness notification.
    pub const fn ready(&self) -> Option<bool> {
        self.data.ready
    }
    /// Last microphone break indication.
    pub const fn microphone_broken(&self) -> Option<bool> {
        self.data.broken
    }
    /// A shared encoded packet is available until explicitly consumed.
    pub const fn encoded(&self) -> bool {
        self.data.encoded
    }
    /// One encoder-side network frame can be delivered to the decoder.
    pub const fn requested(&self) -> bool {
        self.data.requested
    }
    /// Last unserved time tick on a host PCM path.
    pub const fn tick(&self, path: Direction) -> Option<Notification> {
        self.data.slots[path as usize].tick
    }
    /// Number of captured bytes retained for this path.
    pub fn captured(&self, path: Direction) -> Option<u16> {
        self.data.slots[path as usize].ready.map(|pair| pair.1)
    }
    /// Mapping handle of the active host PCM session.
    pub fn host(&self) -> Option<u32> {
        self.data.host.map(|v| v.handle)
    }
    fn page(&self, encoder: bool) -> Result<(usize, usize)> {
        let x = self.session.exchange.ok_or(STATE)?;
        let i = self.index(x.handle)?;
        let base = self.windows[i].region();
        let page = x.page(encoder);
        if !base.contains(page) {
            return Err(MAPPING);
        }
        Ok((i, (page.address - base.address) as usize))
    }
    /// Copy an available uplink packet. A short buffer leaves it available.
    #[inline]
    pub fn read_encoded<'b, B: Barrier + ?Sized>(
        &self,
        h: &B,
        dst: &'b mut [u8],
    ) -> Result<Packet<'b>> {
        self.live()?;
        if !self.data.encoded {
            return Err(STATE);
        }
        let (i, offset) = self.page(true)?;
        let buf = &self.windows[i].data;
        h.fence(Fence::DmaRead);
        buf.sync_for_cpu(offset, PAGE as usize);
        let view = DmaBytes(buf);
        let len = view.u32_at(offset + 8) as usize;
        if len > PAGE as usize - Packet::HEADER {
            return Err(EXTENT);
        }
        let out = dst.get_mut(..len).ok_or(SPACE)?;
        view.read_into(offset + Packet::HEADER, out);
        Ok(Packet {
            timestamp: view.u32_at(offset),
            frame: Frame {
                media: view.u32_at(offset + 4),
                bytes: out,
            },
        })
    }
    /// Acquire a completed CVP source-tracking snapshot into caller storage.
    #[inline]
    pub fn source<'b, B: Barrier + ?Sized>(
        &self,
        h: &B,
        dst: &'b mut [u8; Activity::SIZE],
    ) -> Result<Activity<'b>> {
        self.live()?;
        let a = self.data.activity.ok_or(STATE)?;
        let w = &self.windows[self.index(a.handle)?];
        let offset = (a.data.address - w.region().address) as usize;
        h.fence(Fence::DmaRead);
        w.data.sync_for_cpu(offset, dst.len());
        DmaBytes(&w.data).read_into(offset, dst);
        Activity::parse(dst).map_err(payload)
    }
    /// Copy the last completed PCM buffer and release its reservation.
    #[inline]
    pub fn read_pcm<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        path: Direction,
        dst: &mut [u8],
    ) -> Result<usize> {
        self.live()?;
        let host = self.data.host.ok_or(TAP)?;
        let slot = &mut self.data.slots[path as usize];
        let (r, n) = slot.ready.ok_or(STATE)?;
        let w = &self.windows[host.index];
        let offset = (r.address - w.region().address) as usize;
        let out = dst.get_mut(..usize::from(n)).ok_or(SPACE)?;
        h.fence(Fence::DmaRead);
        w.data.sync_for_cpu(offset, r.bytes as usize);
        w.data.read_bytes(offset, out);
        slot.ready = None;
        Ok(out.len())
    }
}
impl<'a, D: DmaBuffer, P: Link + ?Sized, E: FnMut(Event<'_>)> Client<'_, 'a, D, P, E> {
    /// Re-enter the controller for local access between service operations.
    pub fn storage(&mut self) -> &mut Controller<'a, D> {
        self.c
    }
    /// Verify the current boot before local PCM, vocoder or activity
    /// access. A replacement port fails the client before touching DMA.
    pub fn checked<H: Diag + ?Sized>(&mut self, h: &H) -> Result<&mut Controller<'a, D>> {
        self.c.live()?;
        self.c.verify(h, self.port.generation())?;
        Ok(self.c)
    }
    fn transfer_available<H: Diag + ?Sized>(&mut self, h: &H, pcm: bool) -> Result<()> {
        use crate::session::Effect;
        self.checked(h)?;
        if let Some(pending) = self.c.pending {
            let blocked = match pending.effect {
                Effect::Pcm(None) => pcm,
                Effect::Mode(_) | Effect::Exchange(_) => !pcm,
                Effect::Destroy(_) | Effect::Call(q6::voice::State::Stopped) => true,
                _ => false,
            };
            if blocked {
                return Err(BUSY);
            }
        }
        Ok(())
    }
    /// Return a shared encoder buffer. This may also discard a frame whose
    /// contents the caller chose not to read. Retry on backpressure.
    #[inline]
    pub fn consume<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<bool> {
        self.transfer_available(h, false)?;
        if !self.c.encoded() {
            return Err(STATE);
        }
        let (i, offset) = self.c.page(true)?;
        self.c.windows[i]
            .data
            .sync_for_device(offset, PAGE as usize);
        let sent = self.signal(h, Signal::Consumed)?;
        if sent {
            self.c.data.encoded = false;
        }
        Ok(sent)
    }
    /// Reply to one packet request. In-band transport omits the timestamp.
    /// Retry the same packet after backpressure.
    #[inline]
    pub fn decode<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        packet: Packet<'_>,
    ) -> Result<bool> {
        self.transfer_available(h, false)?;
        if !self.c.requested() {
            return Err(STATE);
        }
        let signal = if self.c.session.shared {
            let (i, offset) = self.c.page(false)?;
            let buf = &mut self.c.windows[i].data;
            let bytes = packet.frame.bytes;
            if bytes.len() > PAGE as usize - Packet::HEADER {
                return Err(SPACE);
            }
            h.fence(Fence::DmaRead);
            buf.sync_for_cpu(offset, PAGE as usize);
            buf.write_u32_le(offset, packet.timestamp);
            buf.write_u32_le(offset + 4, packet.frame.media);
            buf.write_u32_le(offset + 8, bytes.len() as u32);
            buf.write_bytes(offset + Packet::HEADER, bytes);
            buf.sync_for_device(offset, PAGE as usize);
            Signal::Ready
        } else {
            Signal::Decode(packet.frame)
        };
        let sent = self.signal(h, signal)?;
        if sent {
            self.c.data.requested = false;
        }
        Ok(sent)
    }
    /// Provide the next PCM buffers for one time tick. A capture must be
    /// copied before the same path can capture again. Distinct active
    /// paths cannot overlap. Empty input supplies a zero-length period.
    #[inline]
    pub fn push<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        path: Direction,
        capture: Option<Capture>,
        play: Option<Play<'_>>,
    ) -> Result<bool> {
        self.transfer_available(h, true)?;
        let i = path as usize;
        let host = self.c.data.host.ok_or(TAP)?;
        let tap = host.taps[i].ok_or(TAP)?;
        let slot = &self.c.data.slots[i];
        let n = slot.tick.ok_or(STATE)?;
        if capture.is_some() && tap.transfer == Transfer::Playback
            || play.is_some() && tap.transfer == Transfer::Capture
            || capture.is_none() && play.is_none()
        {
            return Err(TAP);
        }
        if capture.is_some() && (slot.output.is_some() || slot.ready.is_some())
            || play.is_some() && slot.input.is_some()
        {
            return Err(BUSY);
        }
        let w = &mut self.c.windows[host.index];
        let output = capture
            .map(|c| capture_range(w, c, n.requested))
            .transpose()?;
        let input = play.map(|p| play_range(w, p)).transpose()?;
        if let (Some(a), Some(b)) = (output, input)
            && a.overlaps(b)
        {
            return Err(MEMORY);
        }
        if output.is_some_and(|r| self.c.data.collision(r))
            || input.is_some_and(|r| self.c.data.collision(r))
        {
            return Err(OWNED);
        }
        if let Some(c) = capture {
            w.data
                .sync_for_device(c.offset as usize, usize::from(c.capacity));
        }
        // linux: hpcm_notify_evt_processing. The wire count is exact,
        // but the DSP reads complete 128-byte blocks. Reserve the padded
        // interval until it returns the input buffer.
        let mut wire = input;
        if let (Some(p), Some(r)) = (play, &mut wire)
            && r.bytes != 0
        {
            let size = r.bytes as usize;
            let start = p.offset as usize;
            let n = p.samples.len();
            h.fence(Fence::DmaRead);
            w.data.sync_for_cpu(start, size);
            w.data.write_bytes(start, p.samples);
            if n != size {
                w.data.zero(start + n, size - n);
            }
            w.data.sync_for_device(start, size);
            r.bytes = n as u32;
        }
        let buffers = Buffers {
            path,
            output,
            input: wire,
            rate: n.rate,
            channels: play.map_or(1, |p| p.channels),
        };
        let sent = self.signal(h, Signal::Push(buffers))?;
        if sent {
            let slot = &mut self.c.data.slots[i];
            slot.tick = None;
            if output.is_some() {
                slot.output = output;
            }
            if input.is_some() {
                slot.input = input;
            }
        }
        Ok(sent)
    }
}
fn capture_range<D: DmaBuffer>(w: &Window<D>, c: Capture, requested: u16) -> Result<Region> {
    if !c.offset.is_multiple_of(PCM_BLOCK)
        || !u32::from(c.capacity).is_multiple_of(PCM_BLOCK)
        || c.capacity < requested
    {
        return Err(MEMORY);
    }
    w.subrange(c.offset, u32::from(c.capacity))
}
fn play_range<D: DmaBuffer>(w: &Window<D>, p: Play<'_>) -> Result<Region> {
    if p.channels == 0 || !p.samples.len().is_multiple_of(2 * usize::from(p.channels)) {
        return Err(MEMORY);
    }
    let bytes = u16::try_from(p.samples.len()).map_err(|_| MEMORY)?;
    playback_span(w.region(), p.offset, bytes)
}

fn playback_span(window: Region, offset: u32, valid: u16) -> Result<Region> {
    if !offset.is_multiple_of(PCM_BLOCK) {
        return Err(MEMORY);
    }
    let bytes = u32::from(valid).next_multiple_of(PCM_BLOCK);
    // Even an empty period must name an address inside the window.
    let mut r = window.subrange(offset, bytes.max(1)).ok_or(MEMORY)?;
    r.bytes = bytes;
    Ok(r)
}

#[cfg(kani)]
#[kani::proof]
fn injection_covers_exactly_the_touched_blocks() {
    let window = Region {
        address: kani::any(),
        bytes: kani::any(),
    };
    let offset: u32 = kani::any();
    let valid: u16 = kani::any();
    let n = u32::from(valid);
    let result = playback_span(window, offset, valid);
    let size = (n + 127) & !127;
    assert_eq!(
        result.is_ok(),
        offset.is_multiple_of(128)
            && u64::from(offset) + u64::from(size.max(1)) <= u64::from(window.bytes)
            && window
                .address
                .checked_add(u64::from(window.bytes))
                .is_some()
    );
    if let Ok(r) = result {
        assert_eq!(r.address, window.address + u64::from(offset));
        assert_eq!(r.bytes, size);
        assert_eq!(r.bytes == 0, n == 0);
        assert!(r.bytes >= n && r.bytes - n < 128);
        assert!(n == 0 || window.contains(r));
    }
}

#[cfg(kani)]
#[kani::proof]
fn pcm_capture_is_bounded_by_the_submission() {
    let output = Region {
        address: kani::any(),
        bytes: kani::any(),
    };
    let input = Region {
        address: kani::any(),
        bytes: 128,
    };
    let paired: bool = kani::any();
    let out_err: bool = kani::any();
    let in_err = paired && kani::any::<bool>();
    let mut slot = Slot {
        input: paired.then_some(input),
        output: Some(output),
        ..Slot::default()
    };
    let n = Notification {
        path: Direction::Tx,
        mask: (if out_err {
            Notification::OUTPUT_ERROR
        } else {
            Notification::OUTPUT
        }) | if in_err {
            Notification::INPUT_ERROR
        } else if paired {
            Notification::INPUT
        } else {
            0
        },
        output: kani::any(),
        input: kani::any(),
        filled: kani::any(),
        requested: 0,
        rate: 16_000,
        channels: 1,
    };
    let result = slot.on_return(n);
    assert_eq!(
        result.is_ok(),
        (n.output == output.address || out_err && n.output == 0)
            && (out_err || u32::from(n.filled) <= output.bytes)
            && (!paired || n.input == input.address || in_err && n.input == 0)
    );
    if result.is_ok() {
        assert_eq!(slot.ready, (!out_err).then_some((output, n.filled)));
        assert!(slot.input.is_none());
        assert!(slot.output.is_none());
        if slot.ready.is_some() {
            assert_eq!(n.output, output.address);
            assert!(u32::from(n.filled) <= output.bytes);
        }
    } else {
        assert!(slot.ready.is_none());
        assert_eq!(slot.input, paired.then_some(input));
        assert_eq!(slot.output, Some(output));
    }
}
#[cfg(kani)]
#[kani::proof]
fn encoder_notification_has_single_ownership() {
    let mut data = Transfers::default();
    let mut session = Session::empty(q6::voice::Version::V22);
    let present: bool = kani::any();
    if present {
        session.exchange = Some(q6::voice::Exchange {
            handle: 1,
            encoder: 4096,
            decoder: 8192,
        });
    }
    assert_eq!(data.notice(&session, Event::SharedEncoded).is_ok(), present);
    assert_eq!(data.encoded, present);
    assert!(data.notice(&session, Event::SharedEncoded).is_err());
    data.stream_reset();
    assert!(!data.encoded);
}
