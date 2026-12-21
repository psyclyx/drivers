//! Host-managed push and pull mode PCM rings.
//! linux: q6asm_open_shared_io and q6asm_get_shared_pos.
use crate::{
    Client, Controller, Controls, Error, Fault, Invalid, Result, Session, State, StreamState, Wait,
    error::{BUSY, PEER, STATE, payload},
    memory::{MEMORY, RANGE, region},
};
use hw::{Barrier, Bound, Diag, DmaBuffer, Fence, Hal, wait::Paced};
use ipc::Packet;
use q6::{
    Direction,
    asm::{self, Performance, Position},
    pcm,
};
/// Low latency stream and in-ring data layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SharedFormat<'a> {
    /// Low-latency mode.
    pub performance: Performance,
    /// Processing topology.
    pub topology: u32,
    /// PCM v3 format.
    pub format: pcm::Format,
    /// Active ring bytes excluding page padding.
    pub bytes: u32,
    /// Sorted watermark offsets within the active data.
    pub watermarks: &'a [u32],
}

/// One coherent DSP cursor observation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Progress {
    /// Counter, byte position and wall clock.
    pub position: Position,
    /// Bytes advanced modulo the active ring size.
    pub advanced: u32,
    /// Bytes available modulo one revolution. Do not transfer if
    /// [`SharedStream::needs_realign`] is true.
    pub available: u32,
    /// Underflow or overflow bytes observed within this revolution.
    pub lost: u32,
    /// Wall time since the previous observation could hide whole revolutions.
    pub late: bool,
}

struct Cursor {
    size: u32,
    frame: u32,
    rate: u32,
    host: u32,
    available: u32,
    last: Option<Position>,
    rebased: bool,
}
impl Cursor {
    const EMPTY: Self = Self {
        size: 0,
        frame: 1,
        rate: 0,
        host: 0,
        available: 0,
        last: None,
        rebased: false,
    };
    fn start(cfg: SharedFormat<'_>, dir: Direction) -> Self {
        Self {
            size: cfg.bytes,
            frame: cfg.format.frame_bytes() as u32,
            rate: cfg.format.rate,
            available: if dir == Direction::Playback {
                cfg.bytes
            } else {
                0
            },
            ..Self::EMPTY
        }
    }
    fn update(&mut self, p: Position) -> Result<Progress> {
        if p.index >= self.size || !p.index.is_multiple_of(self.frame) {
            return Err(Error::Device(Fault::Position));
        }
        let index = self.last.map_or(0, |last| last.index);
        let advanced = if index <= p.index {
            p.index - index
        } else {
            self.size - (index - p.index)
        };
        let late = !self.rebased
            && self.last.is_some_and(|last| {
                let elapsed = p.micros.wrapping_sub(last.micros);
                elapsed.saturating_mul(u64::from(self.rate) * u64::from(self.frame))
                    >= u64::from(self.size) * 1_000_000
            });
        let lost = advanced.saturating_sub(self.size - self.available);
        if lost != 0 {
            self.host = p.index;
            self.available = self.size;
        } else {
            self.available += advanced;
        }
        self.rebased &= self.last == Some(p);
        self.last = Some(p);
        Ok(Progress {
            position: p,
            advanced,
            available: self.available,
            lost,
            late,
        })
    }
    fn realign(&mut self, position: Position, dir: Direction) {
        self.host = position.index;
        self.available = if dir == Direction::Playback {
            self.size
        } else {
            0
        };
        self.last = Some(position);
        // The next update can include arbitrarily long paused time. Count
        // its modulo advance, then measure the active interval again.
        self.rebased = true;
    }
    fn spans(&self, requested: usize) -> Result<[core::ops::Range<usize>; 2]> {
        if !requested.is_multiple_of(self.frame as usize) {
            return Err(RANGE);
        }
        let n = requested.min(self.available as usize);
        ipc::spans(self.size as usize, self.host as usize, n).ok_or(RANGE)
    }
    fn consume(&mut self, n: usize) {
        let n = n as u32;
        let tail = self.size - self.host;
        self.host = if n >= tail { n - tail } else { self.host + n };
        self.available -= n;
    }
}
/// Two separate page-aligned apertures for the DSP position and
/// circular data, owned until stream close. Poll the cursor at least
/// once per revolution. The wire index alone cannot distinguish full
/// revolutions, so applications should recover explicitly on late polls.
#[must_use]
pub struct SharedStream<D> {
    session: Session,
    position: D,
    ring: D,
    cursor: Cursor,
    generation: u64,
    bound: Bound,
}
impl<D: DmaBuffer> SharedStream<D> {
    /// Take ownership of the position and ring allocations.
    pub fn new(id: asm::Stream, direction: Direction, position: D, ring: D) -> Result<Self> {
        let a = region(&position)?;
        let b = region(&ring)?;
        if a.overlaps(b) {
            return Err(MEMORY);
        }
        Ok(Self {
            session: Session::new(id, direction),
            position,
            ring,
            cursor: Cursor::EMPTY,
            generation: 0,
            bound: crate::Timeouts::LINUX.position,
        })
    }
    /// Stream identity, state and processing controls.
    pub const fn session(&self) -> &Session {
        &self.session
    }
    /// Run, pause, suspend or drain playback.
    pub fn control(&mut self) -> Controls<'_> {
        Controls(&mut self.session)
    }
    /// Number of bytes transferable from the last position observation,
    /// zero when the host must realign.
    pub const fn available(&self) -> u32 {
        if self.needs_realign() {
            0
        } else {
            self.cursor.available
        }
    }
    /// When set, a position update alone cannot re-establish host
    /// ownership. Flush the running or paused stream, or close it.
    pub const fn needs_realign(&self) -> bool {
        self.session.position_lost
    }

    /// Hardware pointer in PCM frames, rounded down to a period boundary.
    /// The result is relative to the start of the active data aperture,
    /// independent of the application's write or read position. The first
    /// observation is absent until the DSP publishes a valid counter.
    /// linux: msm-pcm-q6-noirq.c, msm_pcm_pointer.
    pub fn period_pointer(&self, frames: u32) -> Result<Option<u32>> {
        let period = frames
            .checked_mul(self.cursor.frame)
            .filter(|&n| n != 0 && n <= self.cursor.size)
            .ok_or(RANGE)?;
        Ok(self.cursor.last.map(|p| p.index / period * frames))
    }

    /// Pause if running, issue the shared-I/O stop flush and clear the
    /// active ring only after both acknowledgements. The session remains
    /// open with its original apertures. If the DSP has no stable cursor
    /// yet, None indicates a completed flush with data submission blocked.
    /// Retry [`Self::try_realign`], never the acknowledged flush.
    /// linux: msm-pcm-q6-noirq.c, msm_pcm_trigger.
    pub async fn flush<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<Option<Position>> {
        self.session.check(c)?;
        if self.session.state() == StreamState::Running {
            self.control().pause(h, c).await?;
        }
        if self.session.state() != StreamState::Paused {
            return Err(STATE);
        }
        self.session.flush(h, c).await?;
        self.session.position_lost = true;
        let size = self.cursor.size as usize;
        h.fence(Fence::DmaRead);
        self.ring.sync_for_cpu(0, size);
        self.ring.zero(0, size);
        self.ring.sync_for_device(0, size);
        h.fence(Fence::DmaWrite);
        self.cursor.last = None;
        self.cursor.available = 0;
        self.cursor.host = 0;
        self.try_realign(h, c.channel())
    }
    /// Restore a quiescent stream's host cursor from the DSP's stable
    /// publication. Do not assume the DSP resets its index to zero.
    /// A zero or torn counter keeps the data path blocked. Close and
    /// reopen if the firmware publishes only after run.
    pub fn try_realign<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
    ) -> Result<Option<Position>> {
        self.session.current(c)?;
        if !self.session.position_lost || self.session.state() != StreamState::Ready {
            return Err(STATE);
        }
        let Some(p) = self.try_position(h, c)? else {
            return Ok(None);
        };
        self.cursor.realign(p.position, self.session.direction());
        self.session.position_lost = false;
        Ok(Some(p.position))
    }
    /// Host read or write position.
    pub const fn offset(&self) -> u32 {
        self.cursor.host
    }
    /// Return position and ring after successful close or reset.
    pub fn into_buffers(self) -> core::result::Result<(D, D), Self> {
        if self.generation != 0 {
            Err(self)
        } else {
            Ok((self.position, self.ring))
        }
    }
    /// Clear stale data, publish the apertures and open push or pull mode.
    /// Playback may be prefilled before issuing run.
    pub async fn open<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        cfg: SharedFormat<'_>,
    ) -> Result<()> {
        if self.generation != 0 {
            return Err(BUSY);
        }
        c.checked(h)?;
        c.available()?;
        let cmd = asm::Shared {
            stream: self.session.id(),
            direction: self.session.direction(),
            performance: cfg.performance,
            topology: cfg.topology,
            format: cfg.format,
            position: region(&self.position)?,
            ring: region(&self.ring)?,
            bytes: cfg.bytes,
            watermarks: cfg.watermarks,
        };
        c.validate(&cmd)?;
        self.position.zero(0, 16);
        self.ring.zero(0, cfg.bytes as usize);
        self.position.sync_for_device(0, 16);
        self.ring.sync_for_device(0, cfg.bytes as usize);
        h.fence(Fence::DmaWrite);
        self.generation = c.generation();
        if let Err(e) = c.command(h, &cmd).await {
            if c.channel().state() == State::Running {
                self.generation = 0;
            }
            return Err(e);
        }
        self.generation = c.claim();
        self.session.publish(h, self.generation, true);
        self.cursor = Cursor::start(cfg, self.session.direction());
        self.bound = c.config().timeouts.position;
        Ok(())
    }
    /// Read counter, index, wall clock and counter again in order.
    /// An in-progress update returns None and leaves all cursors unchanged.
    /// If the DSP wall clock suggests a missed revolution, the transfer
    /// path remains blocked until [`Self::flush`] or close, even after
    /// subsequent on-time observations. The same applies to a malformed
    /// stable publication on a running or paused stream. Suspended streams
    /// must be resumed before the position can be sampled.
    pub fn try_position<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
    ) -> Result<Option<Progress>> {
        self.session.current(c)?;
        if self.session.state() == StreamState::Suspended {
            return Err(STATE);
        }
        self.position.sync_for_cpu(0, 4);
        let counter = self.position.read_u32_le(0);
        if counter == 0 {
            return Ok(None);
        }
        h.fence(Fence::DmaRead);
        let mut bytes = [0; 16];
        bytes[..4].copy_from_slice(&counter.to_le_bytes());
        self.position.sync_for_cpu(4, 12);
        self.position.read_bytes(4, &mut bytes[4..]);
        h.fence(Fence::DmaRead);
        self.position.sync_for_cpu(0, 4);
        if self.position.read_u32_le(0) != counter {
            return Ok(None);
        }
        let progress = Position::parse(&bytes, self.cursor.size)
            .map_err(payload)
            .and_then(|position| position.ok_or(Error::Device(Fault::Position)))
            .and_then(|p| self.cursor.update(p))
            .inspect_err(|_| {
                if matches!(
                    self.session.state(),
                    StreamState::Running | StreamState::Paused
                ) {
                    self.session.position_lost = true;
                }
            })?;
        if progress.late {
            self.session.position_lost = true;
        }
        Ok(Some(progress))
    }
    /// Bounded wait for a stable cursor, including during remote startup.
    pub async fn position<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &Controller<'_>,
    ) -> Result<Progress> {
        let mut wait = Paced::start(h, Wait::Position, self.bound);
        loop {
            if let Some(p) = self.try_position(h, c)? {
                return wait.ready(Ok(p));
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Copy whole playback frames up to available space, wrapping once.
    pub fn write<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
        src: &[u8],
    ) -> Result<usize> {
        self.session.current(c)?;
        self.session.can_submit()?;
        if self.session.direction() != Direction::Playback {
            return Err(Error::Invalid(Invalid::Direction));
        }
        let mut n = 0;
        for span in self.cursor.spans(src.len())? {
            if !span.is_empty() {
                self.ring.write_bytes(span.start, &src[n..n + span.len()]);
                self.ring.sync_for_device(span.start, span.len());
                n += span.len();
            }
        }
        if n > 0 {
            h.fence(Fence::DmaWrite);
        }
        self.cursor.consume(n);
        Ok(n)
    }
    /// Copy whole captured frames up to the last coherent DSP position.
    pub fn read<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
        dst: &mut [u8],
    ) -> Result<usize> {
        self.session.current(c)?;
        self.session.can_submit()?;
        if self.session.direction() != Direction::Capture {
            return Err(Error::Invalid(Invalid::Direction));
        }
        let mut n = 0;
        for span in self.cursor.spans(dst.len())? {
            if !span.is_empty() {
                h.fence(Fence::DmaRead);
                self.ring.sync_for_cpu(span.start, span.len());
                self.ring
                    .read_bytes(span.start, &mut dst[n..n + span.len()]);
                n += span.len();
            }
        }
        self.cursor.consume(n);
        Ok(n)
    }
    fn reclaim<B: Barrier + ?Sized>(&mut self, h: &B) {
        h.fence(Fence::DmaRead);
        self.position.sync_for_cpu(0, self.position.len());
        self.ring.sync_for_cpu(0, self.ring.len());
        self.generation = 0;
        self.cursor = Cursor::EMPTY;
    }
    /// Close both implicit DSP mappings by releasing the shared stream.
    pub async fn close<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.session.close(h, c).await?;
        c.release()?;
        self.reclaim(h);
        Ok(())
    }
    /// Restore local ownership after reset or cancellation before publication.
    pub fn recover<H: Barrier + Diag + ?Sized>(&mut self, h: &H, c: &Controller<'_>) -> Result<()> {
        if self.generation == c.generation()
            && (c.state() != State::Running || c.pending().is_some())
        {
            return Err(PEER);
        }
        self.session.recover(h, c)?;
        self.reclaim(h);
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn cursor_advance_conserves_bytes() {
    let size: u32 = kani::any();
    let host: u32 = kani::any();
    let available: u32 = kani::any();
    let old: u32 = kani::any();
    let new: u32 = kani::any();
    kani::assume(host < size && available <= size && old < size && new < size);
    let last = Position {
        index: old,
        counter: 1,
        micros: 0,
    };
    let mut c = Cursor {
        size,
        frame: 1,
        rate: 48000,
        host,
        available,
        last: Some(last),
        rebased: false,
    };
    let p = c
        .update(Position {
            index: new,
            counter: 2,
            micros: 1,
        })
        .unwrap();
    assert!(p.advanced < size);
    assert!(c.available <= size && c.host < size);
    assert_eq!(
        u64::from(p.advanced) + u64::from(available),
        u64::from(c.available) + u64::from(p.lost)
    );
    if p.lost != 0 {
        assert_eq!((c.host, c.available), (new, size));
    } else {
        assert_eq!(c.host, host);
    }
}

#[cfg(kani)]
#[kani::proof]
fn split_preserves_frame_alignment() {
    let available: u32 = kani::any();
    let host: u32 = kani::any();
    let n: usize = kani::any();
    kani::assume(available <= 4096 && host < 4096 && available % 4 == 0 && host % 4 == 0);
    let mut c = Cursor {
        size: 4096,
        frame: 4,
        rate: 48000,
        host,
        available,
        last: None,
        rebased: false,
    };
    if let Ok([a, b]) = c.spans(n) {
        assert!(a.end <= 4096 && b.end <= 4096);
        assert_eq!(a.len() + b.len(), n.min(available as usize));
        let used = a.len() + b.len();
        c.consume(used);
        assert!(c.host < 4096 && c.available <= available);
        assert_eq!(c.available % 4, 0);
        assert_eq!(c.host % 4, 0);
    } else {
        assert_ne!(n % 4, 0);
    }
}

#[cfg(kani)]
#[kani::proof]
fn realign_resets_host_credit() {
    let size: u32 = kani::any();
    let index: u32 = kani::any();
    let playback: bool = kani::any();
    kani::assume(index < size);
    let mut c = Cursor {
        size,
        frame: 1,
        rate: 48000,
        host: kani::any(),
        available: kani::any(),
        ..Cursor::EMPTY
    };
    let p = Position {
        counter: 1,
        index,
        micros: kani::any(),
    };
    let (dir, credit) = if playback {
        (Direction::Playback, size)
    } else {
        (Direction::Capture, 0)
    };
    c.realign(p, dir);
    assert_eq!((c.host, c.available), (index, credit));
    let repeated = c.update(p).unwrap();
    assert!(!repeated.late && c.rebased);
    assert_eq!(
        (repeated.advanced, repeated.lost, repeated.available),
        (0, 0, credit)
    );
    let resumed = c
        .update(Position {
            counter: 2,
            micros: kani::any(),
            ..p
        })
        .unwrap();
    assert!(!resumed.late && !c.rebased);
    assert_eq!(
        (resumed.advanced, resumed.lost, resumed.available),
        (0, 0, credit)
    );
}
