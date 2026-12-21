//! Real-time AFE proxy ports. Linux msm-pcm-afe-v2.c queues one
//! fixed-size period per timer interval. Use [`Stream::interval`] to
//! schedule that work on the host. Keep dispatching [`Notice`]s
//! between periods, including while stopping a stream.
use crate::{
    Client, Controller, DeviceState, Error, Fault, FrontEnd, Invalid, Mapping, Notice, Payload,
    Result, State,
    error::{BUSY, PEER, STATE},
    memory::{MEMORY, RANGE},
};
use core::time::Duration;
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal};
use ipc::Packet;
use q6::{
    Direction, Service,
    afe::{self, Proxy, ProxyEvent, ProxyMedia, ProxyOp},
    memory::Handle,
};

const PERIOD: Error = Error::Invalid(Invalid::Period);
const SLOT: Error = Error::Invalid(Invalid::Slot);
const MISMATCH: Error = Error::Device(Fault::Mismatch);

/// One submission on a specific stream. Pass this tag back to the
/// same stream to copy or release a captured period.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tag {
    /// DMA period number.
    pub slot: u16,
    /// Token echoed on return by the DSP.
    pub token: u32,
    /// DSP reset generation.
    pub generation: u64,
}
#[derive(Clone, Copy)]
enum Hold {
    Free,
    Pending(Tag),
    Captured(Tag),
}
/// Caller-owned bookkeeping for one cyclic DMA period.
#[derive(Clone, Copy)]
pub struct Period(Hold);
impl Period {
    /// Initial value.
    pub const EMPTY: Self = Self(Hold::Free);
}
/// Event addressed to this proxy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// AFE started, stopped or crossed a watermark.
    Status(ProxyEvent),
    /// One period completed with the given DSP status. Status zero
    /// makes captured samples available until [`Stream::release`].
    Returned(Tag, u32),
}

/// One AP real-time data path. Holds an AFE memory map, status
/// subscription and running port while active. A capture buffer is
/// never reused until the application explicitly returns its tag.
#[must_use]
pub struct Stream<'a, D> {
    mapping: Mapping<D>,
    device: FrontEnd,
    media: ProxyMedia,
    periods: &'a mut [Period],
    next: u16,
    stride: u32,
    registered: Option<u64>,
    active: bool,
}
impl<'a, D: DmaBuffer> Stream<'a, D> {
    /// Reserve four to 384 periods. Each period starts on a 64-byte
    /// boundary so a partial cache line cannot overlap its neighbor.
    pub fn new(buffer: D, media: ProxyMedia, periods: &'a mut [Period]) -> Result<Self> {
        let stride = u32::from(media.period()).next_multiple_of(64);
        Self::with_stride(buffer, media, periods, stride)
    }
    /// Supply a period stride in bytes. Use at least one full period
    /// and a multiple of both the physical cache line and 32 bytes.
    pub fn with_stride(
        buffer: D,
        media: ProxyMedia,
        periods: &'a mut [Period],
        stride: u32,
    ) -> Result<Self> {
        if !(4..=384).contains(&periods.len())
            || stride < u32::from(media.period())
            || !stride.is_multiple_of(32)
            || media.jitter == 0
        {
            return Err(PERIOD);
        }
        let mapping = Mapping::new(buffer, Service::Afe)?;
        if stride
            .checked_mul(periods.len() as u32)
            .is_none_or(|n| n > mapping.region().bytes)
        {
            return Err(MEMORY);
        }
        periods.fill(Period::EMPTY);
        Ok(Self {
            mapping,
            device: FrontEnd::new(media.dai().port()),
            media,
            periods,
            next: 0,
            stride,
            registered: None,
            active: false,
        })
    }
    /// Port format and framing.
    pub const fn media(&self) -> ProxyMedia {
        self.media
    }
    /// Duration of one whole period, rounded up to a nanosecond.
    pub const fn interval(&self) -> Duration {
        match hw::time::tick_duration(self.media.frames() as u32, self.media.media().rate) {
            Some(duration) => duration,
            // Unreachable for a checked ProxyMedia.
            None => Duration::ZERO,
        }
    }
    /// Current lifecycle state of the local AFE device.
    pub const fn state(&self) -> DeviceState {
        self.device.state()
    }
    /// True after matching the start command and its Start notification.
    pub const fn active(&self) -> bool {
        self.active
    }
    /// Outstanding periods, including successful captures held for reading.
    #[inline]
    pub fn occupied(&self) -> usize {
        self.periods
            .iter()
            .filter(|p| !matches!(p.0, Hold::Free))
            .count()
    }
    /// Confirmed remote memory map, if any.
    pub const fn handle(&self) -> Option<Handle> {
        self.mapping.handle()
    }
    /// Return the underlying DMA allocation after a close or reset.
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.mapping.assigned() {
            Err(self)
        } else {
            Ok(self.mapping.buffer)
        }
    }
    fn op(&self, op: ProxyOp) -> Proxy {
        Proxy {
            port: self.device.port(),
            op,
        }
    }
    /// Map the ring, configure the port, register for status and start
    /// the AFE. Dispatch the Start notice before the first submission.
    /// A confirmed rejection retains previous steps for retry or close.
    pub async fn open<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.state() == DeviceState::Running {
            return Err(BUSY);
        }
        let cfg = self.media.config(c.config().layout);
        c.validate(&cfg)?;
        if !self.mapping.assigned() {
            self.mapping.map(h, c).await?;
        }
        self.mapping.checked(c)?;
        if self.state() != DeviceState::Configured {
            self.device.configure(h, c, cfg).await?;
        }
        if self.registered.is_none() {
            c.available()?;
            c.command(h, &self.op(ProxyOp::Register)).await?;
            self.registered = Some(c.claim());
        }
        self.device.start(h, c).await
    }
    #[inline]
    fn submit<P: Packet + ?Sized, H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        data: Option<&[u8]>,
    ) -> Result<Option<Tag>> {
        if self.state() != DeviceState::Running || !self.active {
            return Err(STATE);
        }
        c.checked(h)?;
        self.mapping.checked(c)?;
        let write = self.media.dai().direction() == Direction::Playback;
        if write != data.is_some() {
            return Err(Error::Invalid(Invalid::Direction));
        }
        let size = u32::from(self.media.period());
        if data.is_some_and(|b| b.len() != size as usize) {
            return Err(PERIOD);
        }
        let slot = self.next;
        if !matches!(self.periods[usize::from(slot)].0, Hold::Free) {
            return Ok(None);
        }
        let offset = u32::from(slot) * self.stride;
        let op = if let Some(b) = data {
            ProxyOp::Write(self.mapping.upload(h, offset, b)?)
        } else {
            let range = self.mapping.external(offset, size)?;
            self.mapping
                .buffer
                .sync_for_device(offset as usize, size as usize);
            h.fence(Fence::DmaWrite);
            ProxyOp::Read(range)
        };
        let Some(ticket) = c.try_data(h, &self.op(op))? else {
            return Ok(None);
        };
        let tag = Tag {
            slot,
            token: ticket.header.token,
            generation: ticket.generation,
        };
        self.periods[usize::from(slot)] = Period(Hold::Pending(tag));
        self.next = (slot + 1) % self.periods.len() as u16;
        Ok(Some(tag))
    }
    /// Offer one full PCM playback period. None means the ring or
    /// packet channel was full. Retry with the same bytes.
    #[inline]
    pub fn try_write<P: Packet + ?Sized, H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        data: &[u8],
    ) -> Result<Option<Tag>> {
        self.submit(h, c, Some(data))
    }
    /// Offer an empty capture period. None means backpressure.
    #[inline]
    pub fn try_read<P: Packet + ?Sized, H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<Option<Tag>> {
        self.submit(h, c, None)
    }
    /// Consume a matching notification or DMA completion. Other
    /// streams and duplicates return None. A malformed return leaves
    /// its tag pending until a valid completion or confirmed reset.
    /// A cached notice cannot transfer ownership after controller loss.
    #[inline]
    pub fn complete<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        c: &Controller<'_>,
        notice: Notice,
    ) -> Result<Option<Event>> {
        self.accept(h, c.generation(), c.state(), notice)
    }
    #[inline]
    fn accept<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        owner: u64,
        state: State,
        notice: Notice,
    ) -> Result<Option<Event>> {
        let Some(generation) = self.registered else {
            return Ok(None);
        };
        if generation != owner || notice.generation != generation {
            return Err(PEER);
        }
        if state != State::Running {
            return Err(STATE);
        }
        match notice.payload {
            Payload::Proxy(status) if status.port == self.device.port() => {
                match status.event {
                    ProxyEvent::Start if self.state() == DeviceState::Running => {
                        if !self.active && self.occupied() == 0 {
                            self.next = 0;
                        }
                        self.active = true;
                    }
                    ProxyEvent::Stop => self.active = false,
                    _ => (),
                }
                Ok(Some(Event::Status(status.event)))
            }
            Payload::ProxyDone(op, status) => {
                let Some(tag) = self.periods.iter().find_map(|p| match p.0 {
                    Hold::Pending(t) if t.token == notice.header.token => Some(t),
                    _ => None,
                }) else {
                    return Ok(None);
                };
                let capture = self.media.dai().direction() == Direction::Capture;
                let (expected, dest) = if capture {
                    (
                        afe::AFE_PORT_DATA_CMD_RT_PROXY_PORT_READ_V2,
                        self.device.port().id(),
                    )
                } else {
                    (afe::AFE_PORT_DATA_CMD_RT_PROXY_PORT_WRITE_V2, 0)
                };
                let request = apr::Header::adsp(apr::service::AFE, 0, dest, tag.token, expected);
                if expected != op || notice.header != request.response(apr::BASIC_RSP_RESULT) {
                    return Err(MISMATCH);
                }
                self.periods[usize::from(tag.slot)] = if capture && status == 0 {
                    let offset = u32::from(tag.slot) * self.stride;
                    h.fence(Fence::DmaRead);
                    self.mapping
                        .buffer
                        .sync_for_cpu(offset as usize, usize::from(self.media.period()));
                    Period(Hold::Captured(tag))
                } else {
                    Period::EMPTY
                };
                Ok(Some(Event::Returned(tag, status)))
            }
            _ => Ok(None),
        }
    }
    #[inline]
    fn captured(&self, tag: Tag) -> Result<usize> {
        match self.periods.get(usize::from(tag.slot)) {
            Some(Period(Hold::Captured(t))) if *t == tag => Ok(usize::from(tag.slot)),
            _ => Err(SLOT),
        }
    }
    /// Copy up to the end of one successful capture, excluding stride
    /// padding. The offset is relative to the start of this period.
    #[inline]
    pub fn copy(&self, tag: Tag, offset: usize, dst: &mut [u8]) -> Result<usize> {
        let slot = self.captured(tag)?;
        let remaining = usize::from(self.media.period())
            .checked_sub(offset)
            .ok_or(RANGE)?;
        let n = remaining.min(dst.len());
        if n != 0 {
            self.mapping
                .buffer
                .read_bytes(slot * self.stride as usize + offset, &mut dst[..n]);
        }
        Ok(n)
    }
    /// Make a captured slot available to the producer again.
    #[inline]
    pub fn release(&mut self, tag: Tag) -> Result<()> {
        let slot = self.captured(tag)?;
        self.periods[slot] = Period::EMPTY;
        Ok(())
    }
    /// Stop after all issued periods have returned and all captures
    /// have been released. A confirmed rejection can be retried without
    /// repeating completed teardown steps.
    pub async fn close<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.occupied() != 0 {
            return Err(BUSY);
        }
        self.mapping.checked(c)?;
        if self.state() == DeviceState::Running {
            self.device.stop(h, c).await?;
            self.active = false;
        }
        if self.registered.is_some() {
            c.command(h, &self.op(ProxyOp::Unregister)).await?;
            c.release()?;
            self.registered = None;
        }
        self.mapping.unmap(h, c).await?;
        if self.state() == DeviceState::Configured {
            self.device.discard(h);
        }
        self.next = 0;
        Ok(())
    }
    /// Recover after [`Controller::after_reset`] or after cancelling
    /// the first map before its publication. No in-flight DMA survives.
    pub fn recover<H: Barrier + Diag + ?Sized>(&mut self, h: &H, c: &Controller<'_>) -> Result<()> {
        self.mapping.recover(h, c)?;
        self.device.after_reset(h, c)?;
        self.periods.fill(Period::EMPTY);
        self.active = false;
        self.registered = None;
        self.next = 0;
        Ok(())
    }
}

#[cfg(kani)]
mod proofs {
    use super::{Event, Hold, Notice, Payload, Period, State, Stream, Tag};
    use hw::{BusAddr, NopHal, dma::HostDma};
    use q6::afe::{AFE_PORT_DATA_CMD_RT_PROXY_PORT_READ_V2, ProxyDai};

    #[kani::proof]
    #[kani::unwind(6)]
    fn period_extent() {
        let mut slots = [Period::EMPTY; 4];
        let storage = HostDma::new([0; 4096], BusAddr(4096));
        let media = ProxyDai::Playback.linux(16_000, 2, 320).unwrap();
        let stride: u32 = kani::any();
        let made = Stream::with_stride(storage, media, &mut slots, stride);
        assert_eq!(
            made.is_ok(),
            stride.is_multiple_of(32) && (320..=1024).contains(&stride)
        );
        if let Ok(pcm) = made {
            let index: u32 = kani::any();
            kani::assume(index < 4);
            let offset = index * stride;
            assert!(offset.is_multiple_of(32));
            assert!(offset + 320 <= pcm.mapping.region().bytes);
        }
    }

    #[kani::proof]
    #[kani::unwind(6)]
    fn capture_return_requires_original_route_and_success() {
        let mut slots = [Period::EMPTY; 4];
        let storage = HostDma::new([0; 4096], BusAddr(4096));
        let media = ProxyDai::Capture2.linux(16_000, 2, 320).unwrap();
        let mut pcm = Stream::new(storage, media, &mut slots).unwrap();
        let owner: u64 = kani::any();
        let state = if kani::any() {
            State::Running
        } else {
            State::Failed
        };
        let tag = Tag {
            slot: 2,
            token: 7,
            generation: 1,
        };
        pcm.registered = Some(1);
        pcm.periods[2] = Period(Hold::Pending(tag));
        let source: u16 = kani::any();
        let token: u32 = kani::any();
        let op: u32 = kani::any();
        let status: u32 = kani::any();
        let packet = Notice {
            generation: kani::any(),
            header: apr::Header::adsp(apr::service::AFE, 0, source, token, op)
                .response(apr::BASIC_RSP_RESULT),
            payload: Payload::ProxyDone(op, status),
        };
        let done = pcm.accept(&NopHal, owner, state, packet);
        let matches = state == State::Running
            && owner == 1
            && packet.generation == 1
            && token == 7
            && source == 0x2002
            && op == AFE_PORT_DATA_CMD_RT_PROXY_PORT_READ_V2;
        assert_eq!(done == Ok(Some(Event::Returned(tag, status))), matches);
        assert_eq!(pcm.captured(tag).is_ok(), matches && status == 0);
        if !matches {
            assert!(matches!(pcm.periods[2].0, Hold::Pending(t) if t == tag));
        }
    }
}
