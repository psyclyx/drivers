//! ASM state transitions shared by packet and circular buffer streams.
//! linux: q6asm_cmd, q6asm_run_v2, q6asm_get_session_time and
//! q6asm_set_volume.
use crate::{
    Client, Controller, Error, Invalid, Result, State,
    error::{BUSY, PEER, STATE, payload, status},
};
use hw::{Diag, Sleep, lifecycle};
use ipc::Packet;
use q6::{
    Direction, Target, Values,
    asm::{Control, Gain, Operation, Start, Stream, Timing, Volume, sync},
};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum StreamState {
    /// No remote stream.
    Idle,
    /// Stream awaiting completion of its media configuration.
    Open,
    /// Accepting buffers or waiting to run.
    Ready,
    /// Session running.
    Running,
    /// Session paused.
    Paused,
    /// Session suspended.
    Suspended,
    /// Playback rendered through end of stream.
    Drained,
    /// Stream closed.
    Closed,
}
hw::staged! {
    StreamState {
        Idle => Attached,
        Open => Handoff,
        Ready => Configured,
        Running => Running,
        Paused => Configured,
        Suspended => Configured,
        Drained => Configured,
        Closed => Stopped,
    }
}
/// ASM session control shared by packet and push/pull mode streams.
/// Access through a stream's `session` method. Session-wide operations
/// affect all stream IDs in the same session, including gapless peers.
/// The caller must coordinate those IDs as one group.
pub struct Session {
    id: Stream,
    direction: Direction,
    state: StreamState,
    generation: u64,
    /// Shared PCM ownership requires a stable post-flush position.
    pub(crate) position_lost: bool,
}
impl Session {
    pub(crate) const fn new(id: Stream, direction: Direction) -> Self {
        Self {
            id,
            direction,
            state: StreamState::Idle,
            generation: 0,
            position_lost: false,
        }
    }
    /// Session and stream ID.
    pub const fn id(&self) -> Stream {
        self.id
    }
    /// Data direction.
    pub const fn direction(&self) -> Direction {
        self.direction
    }
    /// Remote stream stage.
    pub const fn state(&self) -> StreamState {
        self.state
    }
    /// Is there a confirmed remote stream?
    pub const fn active(&self) -> bool {
        self.generation != 0
    }
    pub(crate) fn check<P: Packet + ?Sized>(&self, client: &Client<'_, '_, P>) -> Result<()> {
        if !self.active() {
            return Err(STATE);
        }
        client.belongs(self.generation)
    }
    pub(crate) fn current(&self, c: &Controller<'_>) -> Result<()> {
        if self.generation != c.generation() {
            return Err(PEER);
        }
        if c.state() != State::Running {
            return Err(STATE);
        }
        Ok(())
    }
    pub(crate) fn publish<H: Diag + ?Sized>(&mut self, h: &H, generation: u64, ready: bool) {
        self.generation = generation;
        self.position_lost = false;
        lifecycle::enter(
            h,
            &mut self.state,
            if ready {
                StreamState::Ready
            } else {
                StreamState::Open
            },
        );
    }
    pub(crate) fn configuring<H: Diag + ?Sized>(&mut self, h: &H) {
        lifecycle::enter(h, &mut self.state, StreamState::Open);
    }
    pub(crate) fn prepared<H: Diag + ?Sized>(&mut self, h: &H) {
        lifecycle::enter(h, &mut self.state, StreamState::Ready);
    }
    fn positioned(&self) -> Result<()> {
        if self.position_lost {
            Err(Error::Invalid(Invalid::Realign))
        } else {
            Ok(())
        }
    }
    pub(crate) fn can_submit(&self) -> Result<()> {
        self.positioned()?;
        if matches!(
            self.state,
            StreamState::Ready | StreamState::Running | StreamState::Paused
        ) {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    async fn command<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        op: Operation,
    ) -> Result<()> {
        self.check(c)?;
        c.command(
            h,
            &Control {
                stream: self.id,
                op,
            },
        )
        .await?;
        Ok(())
    }
    /// Run, resume or resume a suspended session.
    async fn run<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        start: Start,
    ) -> Result<()> {
        if !matches!(
            self.state,
            StreamState::Ready | StreamState::Paused | StreamState::Suspended
        ) {
            return Err(STATE);
        }
        self.positioned()?;
        self.command(h, c, Operation::Run(start)).await?;
        lifecycle::enter(h, &mut self.state, StreamState::Running);
        Ok(())
    }
    /// Pause, retaining outstanding buffers.
    async fn pause<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.state != StreamState::Running {
            return Err(STATE);
        }
        self.command(h, c, Operation::Pause).await?;
        lifecycle::enter(h, &mut self.state, StreamState::Paused);
        Ok(())
    }
    /// Suspend a paused session.
    async fn suspend<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.state != StreamState::Paused {
            return Err(STATE);
        }
        self.positioned()?;
        self.command(h, c, Operation::Suspend).await?;
        lifecycle::enter(h, &mut self.state, StreamState::Suspended);
        Ok(())
    }
    /// Send end of stream and wait for the matching rendered EOS
    /// notice. Outstanding write completions remain queued for dispatch.
    async fn drain<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        legacy: bool,
    ) -> Result<()> {
        if self.direction != Direction::Playback {
            return Err(Error::Invalid(Invalid::Direction));
        }
        if self.state != StreamState::Running {
            return Err(STATE);
        }
        self.command(
            h,
            c,
            if legacy {
                Operation::EndLegacy
            } else {
                Operation::End
            },
        )
        .await?;
        self.rendered(h);
        Ok(())
    }
    pub(crate) fn rendered<H: Diag + ?Sized>(&mut self, h: &H) {
        lifecycle::enter(h, &mut self.state, StreamState::Drained);
    }
    /// Enable playback underrun or capture overrun notifications.
    pub async fn xruns<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        enable: bool,
    ) -> Result<()> {
        let op = match self.direction {
            Direction::Playback => Operation::Underruns(enable),
            Direction::Capture => Operation::Overruns(enable),
        };
        self.command(h, c, op).await
    }
    /// Remove encoder delay or trailing padding from gapless playback.
    pub async fn trim<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        leading: bool,
        samples: u32,
    ) -> Result<()> {
        if self.direction != Direction::Playback {
            return Err(Error::Invalid(Invalid::Direction));
        }
        let op = if leading {
            Operation::TrimStart(samples)
        } else {
            Operation::TrimEnd(samples)
        };
        self.command(h, c, op).await
    }
    /// Query session time, path delay or adjust the session clock.
    pub async fn timing<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        op: Operation,
    ) -> Result<Timing> {
        self.check(c)?;
        if !matches!(
            op,
            Operation::Time | Operation::Delay | Operation::Adjust(_)
        ) {
            return Err(STATE);
        }
        let data = c
            .command(
                h,
                &Control {
                    stream: self.id,
                    op,
                },
            )
            .await?;
        Timing::parse(op, data).map_err(payload)?.map_err(status)
    }
    /// Set a matrix or stream-router rendering parameter on playback.
    /// Enable or disable smooth clock adjustment before starting.
    pub async fn sync<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        setting: sync::Setting,
    ) -> Result<()> {
        self.check(c)?;
        if self.direction != Direction::Playback {
            return Err(Error::Invalid(Invalid::Direction));
        }
        if matches!(setting, sync::Setting::Smooth(_)) && self.state == StreamState::Running {
            return Err(BUSY);
        }
        c.command(
            h,
            &sync::Control {
                stream: self.id,
                setting,
            },
        )
        .await?;
        Ok(())
    }
    /// Read the receive or transmit matrix session clock and most
    /// recent timestamp. This is the extended v3 time query.
    pub async fn clock<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<sync::Clock> {
        self.check(c)?;
        let data = c
            .command(
                h,
                &sync::Read {
                    stream: self.id,
                    direction: self.direction,
                },
            )
            .await?;
        sync::Clock::parse(data).map_err(payload)?.map_err(status)
    }
    /// Apply a hardware or software gain control.
    pub async fn gain<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        secondary: bool,
        gain: Gain<'_>,
    ) -> Result<()> {
        self.check(c)?;
        c.command(
            h,
            &Volume {
                stream: self.id,
                layout: c.config().layout,
                secondary,
                gain,
            },
        )
        .await?;
        Ok(())
    }
    /// Apply a postprocessing parameter batch.
    pub async fn set<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        values: Values<'_>,
    ) -> Result<()> {
        self.check(c)?;
        c.set(h, Target::Stream(self.id), values).await
    }
    pub(crate) async fn flush<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.state == StreamState::Running {
            return Err(BUSY);
        }
        if matches!(self.state, StreamState::Open | StreamState::Suspended) {
            return Err(STATE);
        }
        self.command(h, c, Operation::Flush).await?;
        self.prepared(h);
        Ok(())
    }
    pub(crate) async fn close<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.command(h, c, Operation::Close).await?;
        self.generation = 0;
        self.position_lost = false;
        lifecycle::enter(h, &mut self.state, StreamState::Closed);
        Ok(())
    }
    pub(crate) fn recover<H: Diag + ?Sized>(&mut self, h: &H, c: &Controller<'_>) -> Result<()> {
        if self.generation == c.generation() {
            return Err(PEER);
        }
        self.generation = 0;
        self.position_lost = false;
        lifecycle::enter(h, &mut self.state, StreamState::Idle);
        Ok(())
    }
}

/// Exclusive stream transitions. The borrow cannot detach a session
/// from the DMA storage or transfer ownership to another stream.
pub struct Controls<'a>(pub(crate) &'a mut Session);
impl Controls<'_> {
    /// Start or resume.
    pub async fn run<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        start: Start,
    ) -> Result<()> {
        self.0.run(h, c, start).await
    }
    /// Pause a running stream.
    pub async fn pause<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.0.pause(h, c).await
    }
    /// Suspend a paused stream.
    pub async fn suspend<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.0.suspend(h, c).await
    }
    /// Wait until the DSP renders playback through end of stream.
    pub async fn drain<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        legacy: bool,
    ) -> Result<()> {
        self.0.drain(h, c, legacy).await
    }
}
