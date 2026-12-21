//! Frame-bound controls. Linux `cam_sensor_apply_settings` matches
//! each request ID in a ring. A second ring can hold frame-skip programs.
use crate::{Buffers, Bus, Command, Controller, Error, Gate, Invalid, Result, State, Target};
use hw::{Diag, Sleep, lifecycle::enter};

mod sequence;
pub use sequence::Storage;

/// Controls for one frame, optionally bracketed by group hold.
#[derive(Debug, Clone, Copy)]
pub struct Frame<'a> {
    /// Nonzero request number.
    pub id: u64,
    /// Group-hold and latch writes.
    pub hold: Option<Gate>,
    /// Register list to apply before exposure.
    pub commands: &'a [Command<'a>],
}

/// Queue of borrowed update programs. A collision never silently
/// discards an unconsumed update. Construct a fresh queue per stream.
#[derive(Debug)]
pub struct FrameQueue<'a, const N: usize> {
    slots: [Option<Frame<'a>>; N],
    flushed: u64,
}
impl<'a, const N: usize> FrameQueue<'a, N> {
    /// All slots free, no cancelled IDs.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            slots: [None; N],
            flushed: 0,
        }
    }

    fn index(&self, id: u64) -> Result<usize> {
        if N == 0 || id <= self.flushed {
            return Err(Invalid::Frame(id).into());
        }
        Ok((id % N as u64) as usize)
    }

    /// Reserve one request. A flush makes older numbers permanently stale.
    pub fn enqueue(&mut self, frame: Frame<'a>) -> Result<()> {
        let slot = self.index(frame.id)?;
        if let Some(pending) = self.slots[slot] {
            return Err(Invalid::Occupied(pending.id).into());
        }
        self.slots[slot] = Some(frame);
        Ok(())
    }
    /// Remove only an exact match. Missing controls allow the
    /// scheduler to reuse the previous frame's settings.
    #[must_use]
    pub fn take(&mut self, id: u64) -> Option<Frame<'a>> {
        let index = self.index(id).ok()?;
        self.slots[index].take_if(|x| x.id == id)
    }
    /// Discard just this request. Returns whether it was present.
    pub fn cancel(&mut self, id: u64) -> bool {
        self.take(id).is_some()
    }
    /// Cancel and reject all request IDs up to and including `id`.
    pub fn flush_through(&mut self, id: u64) {
        self.flushed = self.flushed.max(id);
        for slot in &mut self.slots {
            if slot.is_some_and(|f| f.id <= self.flushed) {
                *slot = None;
            }
        }
    }
}
impl<const N: usize> Default for FrameQueue<'_, N> {
    fn default() -> Self {
        Self::new()
    }
}

/// The release may address a paged register. Remember its selector
/// even while another page is active during a control transaction.
#[derive(Clone, Copy)]
pub(crate) struct Stream {
    pub select: Option<crate::Write>,
    pub release: crate::Write,
    pub standby: Option<crate::Poll>,
}

impl<T: Target> Controller<T> {
    /// Most recent request applied in the current stream.
    #[must_use]
    pub const fn last_frame(&self) -> Option<u64> {
        self.last_frame
    }

    /// Start the stream. The release is recorded before the first
    /// byte in case the adapter cannot confirm the transfer.
    pub async fn stream_on<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        gate: Gate,
    ) -> Result<()> {
        self.stream_on_page(b, h, None, gate).await
    }
    /// Start a stream on a banked target. Re-select the same bank just
    /// before stream-off, including when recovering an interrupted write.
    pub async fn stream_on_page<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        select: Option<crate::Write>,
        gate: Gate,
    ) -> Result<()> {
        self.stream_on_verified(b, h, select, gate, None).await
    }
    pub(crate) async fn stream_on_verified<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        select: Option<crate::Write>,
        gate: Gate,
        standby: Option<crate::Poll>,
    ) -> Result<()> {
        if let Some(p) = standby {
            self.cfg.poll(p)?;
        }
        if self.usable()? != State::Ready {
            return Err(Invalid::State.into());
        }
        self.cfg.gate(gate)?;
        if let Some(op) = select {
            self.cfg.writable(op)?;
        }
        self.applying(h);
        if let Some(op) = select {
            self.put(b, h, self.cfg.target, op)
                .await
                .map_err(|e| self.fail(h, e))?;
        }
        self.stream = Some(Stream {
            select,
            release: gate.release,
            standby,
        });
        if let Err(e) = self.put(b, h, self.cfg.target, gate.enable).await {
            if e != Error::Gone {
                self.cleanup(b, h).await?;
            }
            return Err(self.fail(h, e));
        }
        enter(h, &mut self.state, State::Streaming);
        Ok(())
    }

    /// Release the stream without requiring another identity probe.
    pub async fn stream_off<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.usable()? != State::Streaming {
            return Err(Invalid::State.into());
        }
        self.applying(h);
        self.cleanup(b, h).await?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }

    fn preflight_frame(&self, frame: Frame<'_>) -> Result<crate::Need> {
        if self.usable()? != State::Streaming {
            return Err(Invalid::State.into());
        }
        if frame.id <= self.last_frame.unwrap_or(0) {
            return Err(Invalid::Frame(frame.id).into());
        }
        if let Some(g) = frame.hold {
            self.cfg.gate(g)?;
        }
        self.cfg.requirements(frame.commands)
    }

    /// Apply one request in increasing ID order. Always attempt the
    /// matching group release on errors while the adapter is present.
    pub async fn apply_frame<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        frame: Frame<'_>,
        buffers: Buffers<'_>,
    ) -> Result<usize> {
        buffers.check(self.preflight_frame(frame)?)?;
        self.applying(h);
        let result = async {
            if let Some(g) = frame.hold {
                self.open(b, h, self.cfg.target, g).await?;
            }
            self.run(b, h, frame.commands, buffers).await
        }
        .await;
        self.finish(b, h, State::Streaming, result).await?;
        self.last_frame = Some(frame.id);
        Ok(self.progress.output)
    }
}
