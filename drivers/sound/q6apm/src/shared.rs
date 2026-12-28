//! Rings that the DSP reads or writes on its own clock.
//! linux: q6apm_push_pull_config, q6apm_register_watermark_event and
//! q6apm_dai_pointer.
use crate::{
    Client, Controller, Direction, Error, Fault, Graph, Invalid, Mapping, Result, Wait,
    error::{BUSY, DIRECTION, ENDPOINT, MEMORY, RANGE, STATE},
};
use audioreach::{
    apm,
    data::{POSITION_BYTES, Position},
    param::{Circular, Parameter, Setting},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, wait::Paced};
use ipc::Packet;
/// Active part of the ring and its data rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Active bytes from the start of the ring buffer.
    pub bytes: u32,
    /// Bytes per PCM frame.
    pub frame: u32,
    /// Frames per second.
    pub rate: u32,
}
impl Layout {
    fn check(self, capacity: u32) -> Result<()> {
        if self.frame == 0
            || self.rate == 0
            || self.bytes == 0
            || self.bytes > capacity
            || !self.bytes.is_multiple_of(self.frame)
        {
            return Err(RANGE);
        }
        Ok(())
    }
}
/// One coherent observation of the DSP cursor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Progress {
    /// Byte index and time from the DSP.
    pub position: Position,
    /// Bytes advanced modulo the ring size.
    pub advanced: u32,
    /// Bytes ready for the host.
    pub available: u32,
    /// Bytes by which the DSP overtook the host.
    pub lost: u32,
    /// The time since the last observation could hide a revolution.
    pub late: bool,
}
#[derive(Clone, Copy)]
struct Cursor {
    layout: Layout,
    host: u32,
    available: u32,
    last: Option<Position>,
    aligned: bool,
}
impl Cursor {
    const EMPTY: Self = Self {
        layout: Layout {
            bytes: 0,
            frame: 1,
            rate: 0,
        },
        host: 0,
        available: 0,
        last: None,
        aligned: false,
    };
    const fn credit(layout: Layout, direction: Direction) -> u32 {
        match direction {
            Direction::Playback => layout.bytes,
            Direction::Capture => 0,
        }
    }
    const fn start(layout: Layout, direction: Direction) -> Self {
        Self {
            layout,
            host: 0,
            available: Self::credit(layout, direction),
            last: None,
            aligned: true,
        }
    }
    /// Both references give the index as bytes from the ring start.
    fn update(&mut self, p: Position) -> Result<Progress> {
        let Layout { bytes, frame, rate } = self.layout;
        if p.index >= bytes || !p.index.is_multiple_of(frame) {
            self.aligned = false;
            return Err(Error::Device(Fault::Position));
        }
        let index = self.last.map_or(0, |last| last.index);
        let advanced = if index <= p.index {
            p.index - index
        } else {
            bytes - (index - p.index)
        };
        let late = self.last.is_some_and(|last| {
            let elapsed = p.timestamp.wrapping_sub(last.timestamp);
            elapsed.saturating_mul(u64::from(rate) * u64::from(frame))
                >= u64::from(bytes) * 1_000_000
        });
        let room = bytes - self.available;
        let lost = advanced.saturating_sub(room);
        self.available += advanced.min(room);
        self.aligned &= lost == 0 && !late;
        self.last = Some(p);
        Ok(Progress {
            position: p,
            advanced,
            available: if self.aligned { self.available } else { 0 },
            lost,
            late,
        })
    }
    fn realign(&mut self, p: Position, direction: Direction) {
        self.host = p.index;
        self.available = Self::credit(self.layout, direction);
        self.last = Some(p);
        self.aligned = true;
    }
    fn spans(&self, requested: usize) -> Result<[core::ops::Range<usize>; 2]> {
        if !self.aligned {
            return Err(Error::Invalid(Invalid::Realign));
        }
        if !requested.is_multiple_of(self.layout.frame as usize) {
            return Err(RANGE);
        }
        let n = requested.min(self.available as usize);
        ipc::spans(self.layout.bytes as usize, self.host as usize, n).ok_or(RANGE)
    }
    fn consume(&mut self, n: usize) {
        let n = n as u32;
        let tail = self.layout.bytes - self.host;
        self.host = if n >= tail { n - tail } else { self.host + n };
        self.available -= n;
    }
}
/// A data ring and its position record in two separate mappings. Observe
/// the position at least once per revolution.
#[must_use]
pub struct SharedStream<D> {
    ring: Mapping<D>,
    position: Mapping<D>,
    instance: u32,
    direction: Direction,
    cursor: Cursor,
}
impl<D: DmaBuffer> SharedStream<D> {
    /// Take the buffers of a pull mode (playback) or push mode (capture)
    /// module instance.
    pub fn new(ring: D, position: D, instance: u32, direction: Direction) -> Result<Self> {
        let ring = Mapping::new(ring, 0)?;
        let position = Mapping::new(position, apm::POSITION)?;
        let (a, b) = (ring.region(), position.region());
        if a.contains(b.address, 1) || b.contains(a.address, 1) {
            return Err(MEMORY);
        }
        if instance == 0 {
            return Err(ENDPOINT);
        }
        Ok(Self {
            ring,
            position,
            instance,
            direction,
            cursor: Cursor::EMPTY,
        })
    }
    /// Ring module instance.
    pub const fn instance(&self) -> u32 {
        self.instance
    }
    /// Bytes ready for the host from the last observation. Zero while the
    /// host must realign.
    pub const fn available(&self) -> u32 {
        if self.cursor.aligned {
            self.cursor.available
        } else {
            0
        }
    }
    /// The host lost the DSP cursor and must call [`Self::realign`].
    pub const fn needs_realign(&self) -> bool {
        !self.cursor.aligned
    }
    /// Host read or write offset.
    pub const fn offset(&self) -> u32 {
        self.cursor.host
    }
    /// Return ring and position record after a close or a reset.
    pub fn into_buffers(self) -> core::result::Result<(D, D), Self> {
        if self.ring.assigned() || self.position.assigned() {
            Err(self)
        } else {
            Ok((self.ring.buffer, self.position.buffer))
        }
    }
    /// Clear and map both buffers, then attach them to the ring module of
    /// an open graph. Playback may be prefilled before the start.
    pub async fn open<P: Packet + ?Sized, H: Hal + ?Sized, const G: usize>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        graph: &Graph<'_, G>,
        layout: Layout,
    ) -> Result<()> {
        if self.cursor.layout.bytes != 0 {
            return Err(BUSY);
        }
        layout.check(self.ring.region().bytes)?;
        graph.current(c.channel())?;
        if !graph.owns(self.instance) {
            return Err(ENDPOINT);
        }
        if let Ok(ring) = self.ring.local() {
            ring.zero(0, layout.bytes as usize);
            ring.sync_for_device(0, layout.bytes as usize);
        }
        if let Ok(position) = self.position.local() {
            position.zero(0, POSITION_BYTES);
            position.sync_for_device(0, POSITION_BYTES);
        }
        let map = self.ring.ensure(h, c).await?;
        let position_map = self.position.ensure(h, c).await?;
        let ring = Circular {
            ring: self.ring.region().address,
            bytes: layout.bytes,
            map,
            position: self.position.region().address,
            position_map,
        };
        let settings = [Setting::new(self.instance, Parameter::Circular(ring))];
        graph.set(h, c, &settings).await?;
        self.cursor = Cursor::start(layout, self.direction);
        Ok(())
    }
    fn sample<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
    ) -> Result<Option<Position>> {
        self.position.current(c)?;
        if self.cursor.layout.bytes == 0 {
            return Err(STATE);
        }
        let record = &mut self.position.buffer;
        record.sync_for_cpu(0, 4);
        let before = record.read_u32_le(0);
        if before == 0 {
            return Ok(None);
        }
        h.fence(Fence::DmaRead);
        record.sync_for_cpu(4, 12);
        let words = [
            record.read_u32_le(4),
            record.read_u32_le(8),
            record.read_u32_le(12),
        ];
        h.fence(Fence::DmaRead);
        record.sync_for_cpu(0, 4);
        Ok(Position::new(before, words, record.read_u32_le(0)))
    }
    /// Read the position record once. None means that the DSP has not
    /// published one or changed it during the read. After an overtake or a
    /// late read no data moves until [`Self::realign`].
    pub fn try_position<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
    ) -> Result<Option<Progress>> {
        self.sample(h, c)?
            .map(|p| self.cursor.update(p))
            .transpose()
    }
    /// Bounded wait for a coherent position.
    pub async fn position<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &Controller<'_>,
    ) -> Result<Progress> {
        let mut wait = Paced::start(h, Wait::Position, c.config().timeouts.position);
        loop {
            if let Some(p) = self.try_position(h, c)? {
                return wait.ready(Ok(p));
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Restart the host at the DSP cursor, with a whole ring to fill or
    /// nothing to read. The gap is audible.
    pub fn realign<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
    ) -> Result<Option<Position>> {
        let Some(p) = self.sample(h, c)? else {
            return Ok(None);
        };
        let Layout { bytes, frame, .. } = self.cursor.layout;
        if p.index >= bytes || !p.index.is_multiple_of(frame) {
            return Err(Error::Device(Fault::Position));
        }
        self.cursor.realign(p, self.direction);
        Ok(Some(p))
    }
    /// Copy whole playback frames up to the available space.
    pub fn write<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
        src: &[u8],
    ) -> Result<usize> {
        self.ring.current(c)?;
        if self.direction != Direction::Playback {
            return Err(DIRECTION);
        }
        let mut n = 0;
        for span in self.cursor.spans(src.len())? {
            if !span.is_empty() {
                let next = n + span.len();
                self.ring.buffer.write_bytes(span.start, &src[n..next]);
                self.ring.buffer.sync_for_device(span.start, span.len());
                n = next;
            }
        }
        if n > 0 {
            h.fence(Fence::DmaWrite);
        }
        self.cursor.consume(n);
        Ok(n)
    }
    /// Copy whole captured frames up to the last observed position.
    pub fn read<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
        dst: &mut [u8],
    ) -> Result<usize> {
        self.ring.current(c)?;
        if self.direction != Direction::Capture {
            return Err(DIRECTION);
        }
        let mut n = 0;
        for span in self.cursor.spans(dst.len())? {
            if !span.is_empty() {
                let next = n + span.len();
                h.fence(Fence::DmaRead);
                self.ring.buffer.sync_for_cpu(span.start, span.len());
                self.ring.buffer.read_bytes(span.start, &mut dst[n..next]);
                n = next;
            }
        }
        self.cursor.consume(n);
        Ok(n)
    }
    /// Unregister both buffers. The graph must be closed, because its
    /// module uses the ring without a request.
    pub async fn close<P: Packet + ?Sized, H: Hal + Diag + ?Sized, const G: usize>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        graph: &Graph<'_, G>,
    ) -> Result<()> {
        if !graph.owns(self.instance) {
            return Err(ENDPOINT);
        }
        if graph.active() {
            return Err(BUSY);
        }
        self.cursor = Cursor::EMPTY;
        self.ring.clear(h, c).await?;
        self.position.clear(h, c).await
    }
    /// Recover both buffers after [`Controller::after_reset`].
    pub fn recover<B: Barrier + ?Sized>(&mut self, h: &B, c: &Controller<'_>) -> Result<()> {
        self.ring.recover(h, c)?;
        self.position.recover(h, c)?;
        self.cursor = Cursor::EMPTY;
        Ok(())
    }
}
#[cfg(kani)]
fn cursor() -> Cursor {
    let c = Cursor {
        layout: Layout {
            bytes: kani::any(),
            frame: 1,
            rate: 48000,
        },
        host: kani::any(),
        available: kani::any(),
        last: Some(Position {
            index: kani::any(),
            timestamp: 0,
        }),
        aligned: true,
    };
    kani::assume(c.host < c.layout.bytes && c.available <= c.layout.bytes);
    kani::assume(c.last.unwrap().index < c.layout.bytes);
    c
}
#[cfg(kani)]
#[kani::proof]
fn cursor_conserves_bytes() {
    let mut c = cursor();
    let before = c;
    let index = kani::any();
    let p = Position {
        index,
        timestamp: 1,
    };
    let Ok(got) = c.update(p) else {
        assert!(index >= before.layout.bytes && !c.aligned);
        return;
    };
    assert!(got.advanced < before.layout.bytes && c.available <= c.layout.bytes);
    assert_eq!(
        u64::from(got.advanced) + u64::from(before.available),
        u64::from(c.available) + u64::from(got.lost)
    );
    assert_eq!(c.aligned, got.lost == 0 && !got.late);
    assert_eq!(c.host, before.host);
}
#[cfg(kani)]
#[kani::proof]
fn spans_stay_in_the_ring() {
    let mut c = cursor();
    let n: usize = kani::any();
    let [a, b] = c.spans(n).unwrap();
    let size = c.layout.bytes as usize;
    assert!(a.end <= size && b.end <= size);
    let used = a.len() + b.len();
    assert_eq!(used, n.min(c.available as usize));
    let left = c.available;
    c.consume(used);
    assert!(c.host < c.layout.bytes && c.available == left - used as u32);
}
