//! Alternating gapless playback. linux: msm_compr_trigger,
//! msm_compr_send_buffer and q6asm_stream_send_meta_data.
use super::{PERIOD, Periods, Tag};
use crate::{
    Client, Controller, Controls, Result, Session,
    error::{BUSY, ENDPOINT, STATE, request},
};
use hw::{Barrier, Diag, DmaBuffer, Hal, Sleep};
use ipc::Packet;
use q6::{
    Direction,
    asm::{
        self, Boundary, Start,
        gapless::{Track, other},
    },
    memory::Handle,
};
mod switch;
use switch::Switch;
pub use switch::{GaplessEvent, Transition};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Step {
    Empty,
    Planned,
    Open,
    Formatted,
    Initial,
    Prepared,
}
struct Slot {
    session: Session,
    track: Option<Track>,
    step: Step,
    frame: usize,
    last: bool,
}
impl Slot {
    const fn new(id: asm::Stream) -> Self {
        Self {
            session: Session::new(id, Direction::Playback),
            track: None,
            step: Step::Empty,
            frame: 1,
            last: false,
        }
    }
    async fn close<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.session.active() {
            self.session.close(h, c).await?;
        }
        self.reset();
        Ok(())
    }
    fn reset(&mut self) {
        self.track = None;
        self.step = Step::Empty;
        self.frame = 1;
        self.last = false;
    }
}

/// Two decoders in one playback session sharing one DMA allocation.
/// Stage the alternate stream with [`Self::next`]. After reclaiming
/// the outgoing track's buffers call [`Self::try_advance`] until the
/// marker is published. Route notices through [`Self::complete`].
/// [`Self::promote`] can start the new stream while the old one
/// renders. Then [`Self::retire`] frees that stream for reuse.
#[must_use]
pub struct Gapless<D, const N: usize> {
    periods: Periods<D, N>,
    slots: [Slot; 2],
    index: usize,
    switch: Option<Switch>,
    closing: bool,
}
impl<D: DmaBuffer, const N: usize> Gapless<D, N> {
    /// Reserve N equal-size playback periods with a 64-byte aligned stride.
    pub fn new(buffer: D, session: u8, period: usize) -> Result<Self> {
        let stride = period.checked_next_multiple_of(64).ok_or(PERIOD)?;
        Self::with_stride(buffer, session, period, stride)
    }
    /// Set the distance between consecutive slots for larger cache lines.
    pub fn with_stride(buffer: D, session: u8, period: usize, stride: usize) -> Result<Self> {
        let first = asm::Stream::new(session, 1).map_err(request)?;
        let second = other(first).map_err(request)?;
        Ok(Self {
            periods: Periods::new(buffer, period, stride)?,
            slots: [Slot::new(first), Slot::new(second)],
            index: 0,
            switch: None,
            closing: false,
        })
    }
    /// Current playback stream.
    pub const fn session(&self) -> &Session {
        &self.slots[self.index].session
    }
    /// Staged or retiring playback stream.
    pub const fn alternate(&self) -> &Session {
        &self.slots[self.index ^ 1].session
    }
    /// Current track, including a partially prepared one.
    pub const fn track(&self) -> Option<Track> {
        self.slots[self.index].track
    }
    /// Parameters of any staged or retiring track.
    pub const fn other_track(&self) -> Option<Track> {
        self.slots[self.index ^ 1].track
    }
    /// Number of occupied DMA periods.
    pub fn occupied(&self) -> u32 {
        self.periods.occupied()
    }
    /// Handle shared across both decoders.
    pub const fn handle(&self) -> Option<Handle> {
        self.periods.mapping.handle()
    }
    /// Return storage after successful close or confirmed reset.
    #[expect(
        clippy::result_large_err,
        reason = "Return the entire decoder pair while firmware owns the shared mapping."
    )]
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.periods.mapping.assigned() {
            Err(self)
        } else {
            Ok(self.periods.mapping.buffer)
        }
    }

    async fn prepare<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        index: usize,
        track: Track,
    ) -> Result<()> {
        if self.closing || self.switch.is_some() {
            return Err(BUSY);
        }
        let slot = &mut self.slots[index];
        if slot.step == Step::Prepared || slot.track.is_some_and(|t| t != track) {
            return Err(BUSY);
        }
        let id = slot.session.id();
        let open = track.open(id).map_err(request)?;
        let media = track.decoder.media(id);
        c.validate(&open)?;
        let frame = if let Some(update) = media {
            c.validate(&update)?;
            self.periods.frame_bytes(open.media, update.format)?
        } else {
            1
        };
        if slot.step == Step::Empty {
            slot.step = Step::Planned;
            slot.track = Some(track);
            slot.frame = frame;
        }
        self.periods.prepare(h, c).await?;
        if slot.step == Step::Planned {
            c.command(h, &open).await?;
            slot.session.publish(h, c.generation(), false);
            slot.step = Step::Open;
        }
        if slot.step == Step::Open {
            if let Some(update) = media {
                c.command(h, &update).await?;
            }
            slot.step = Step::Formatted;
        }
        if slot.step == Step::Formatted {
            slot.session.trim(h, c, true, track.initial).await?;
            slot.step = Step::Initial;
        }
        slot.session.trim(h, c, false, track.trailing).await?;
        slot.session.prepared(h);
        slot.step = Step::Prepared;
        if index == self.index {
            self.periods.frame = frame;
        }
        Ok(())
    }
    /// Open and trim the first track. A confirmed rejection retains the
    /// accepted prefix. Retry with the same track or explicitly close.
    pub async fn open<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        track: Track,
    ) -> Result<()> {
        self.prepare(h, c, self.index, track).await
    }
    /// Preload a compatible second track without touching the running
    /// stream's DMA periods, format or trim. Retry after a rejection with
    /// exactly the same parameters.
    pub async fn next<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        track: Track,
    ) -> Result<()> {
        self.session().can_submit()?;
        if !self.track().is_some_and(|t| t.compatible(track)) {
            return Err(ENDPOINT);
        }
        self.prepare(h, c, self.index ^ 1, track).await
    }
    /// Discard a staged or partially staged track before EOS.
    pub async fn cancel_next<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.closing || self.switch.is_some() {
            return Err(BUSY);
        }
        self.slots[self.index ^ 1].close(h, c).await
    }
    fn available(&self) -> Result<()> {
        if self.closing || self.switch.is_some_and(|s| s.old == self.index || s.failed) {
            return Err(BUSY);
        }
        Ok(())
    }
    /// Start or resume the active track.
    pub async fn run<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        start: Start,
    ) -> Result<()> {
        self.available()?;
        Controls(&mut self.slots[self.index].session)
            .run(h, c, start)
            .await
    }
    /// Pause the current track.
    pub async fn pause<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.available()?;
        Controls(&mut self.slots[self.index].session)
            .pause(h, c)
            .await
    }
    /// Submit one playback buffer. No further writes are accepted after
    /// publishing a buffer with the last flag set for this track.
    pub fn try_write<P: Packet + ?Sized, H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        bytes: &[u8],
        boundary: Boundary,
    ) -> Result<Option<Tag>> {
        self.available()?;
        let slot = &mut self.slots[self.index];
        if slot.last {
            return Err(STATE);
        }
        let tag = self
            .periods
            .submit(h, c, &slot.session, Some((bytes, boundary)))?;
        slot.last = tag.is_some() && boundary.last;
        Ok(tag)
    }
    /// Drain the final track without staging another one.
    pub async fn drain<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.closing
            || self.switch.is_some()
            || self.other_track().is_some()
            || self.occupied() != 0
        {
            return Err(BUSY);
        }
        Controls(&mut self.slots[self.index].session)
            .drain(h, c, true)
            .await
    }

    fn reset(&mut self) {
        self.periods.discard();
        self.switch = None;
        self.closing = false;
        self.index = 0;
    }
    /// Close both decoders and then unmap their common allocation. Also
    /// usable to abort a transition. After a rejection, retry the close.
    pub async fn close<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.closing = true;
        self.slots[self.index ^ 1].close(h, c).await?;
        self.slots[self.index].close(h, c).await?;
        if self.handle().is_some() {
            self.periods.mapping.unmap(h, c).await?;
        } else if self.periods.mapping.assigned() {
            self.periods.mapping.recover(h, c.channel())?;
        }
        self.reset();
        Ok(())
    }
    /// Release both streams and return all period ownership after a
    /// confirmed remote reset and [`Controller::after_reset`].
    pub fn recover<H: Barrier + Diag + ?Sized>(&mut self, h: &H, c: &Controller<'_>) -> Result<()> {
        self.periods.mapping.recover(h, c)?;
        for slot in &mut self.slots {
            slot.session.recover(h, c)?;
            slot.reset();
        }
        self.reset();
        Ok(())
    }
}
