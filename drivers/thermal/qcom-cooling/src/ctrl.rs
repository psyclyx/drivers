//! Track the last acknowledged request independently of the bus.
use crate::{Config, Invalid, Result, Target};
use hw::{Diag, Sleep, lifecycle::enter};
use thermal::Cooling;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No votes yet.
    Attached,
    /// Establishing initial state.
    Starting,
    /// Available for updates.
    Running,
    /// Request or release may be visible.
    Changing,
    /// All votes withdrawn.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Changing => Configured,
        Stopped => Stopped,
    }
}
/// A firmware band or one regulator cooling client.
pub struct Controller<T> {
    cfg: T,
    state: State,
    committed: Option<u32>,
}
impl<T: Config> Controller<T> {
    /// Bind a target without sending any requests.
    pub const fn new(cfg: T) -> Self {
        Self {
            cfg,
            state: State::Attached,
            committed: None,
        }
    }
    /// Lifecycle phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Cooling device configuration.
    pub const fn config(&self) -> &T {
        &self.cfg
    }
    /// Highest valid state.
    pub fn maximum(&self) -> u32 {
        self.cfg.maximum()
    }
    /// Last accepted thermal state. Zero covers an inactive device.
    pub fn current(&self) -> u32 {
        self.committed.unwrap_or(0)
    }

    /// Start in the cold band or attach to a released rail slot.
    /// Repeat after an interrupted start.
    pub async fn start<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        T: Target<B>,
    {
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Starting
        ) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Starting);
        if T::INITIAL.is_some() {
            self.cfg.apply(b, h, T::INITIAL).await?;
        }
        self.committed = T::INITIAL;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Reapply the committed request after firmware restart, failure or
    /// cancellation. Restore the regulator provider first when applicable.
    pub async fn restore<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        T: Target<B>,
    {
        if !matches!(self.state, State::Running | State::Changing) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Changing);
        self.cfg.apply(b, h, self.committed).await?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Return RPM to the normal band or release the entire regulator slot.
    /// Repeat after interrupted teardown.
    pub async fn stop<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        T: Target<B>,
    {
        if matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        if self.committed.is_some() || self.state != State::Running {
            enter(h, &mut self.state, State::Changing);
            self.cfg.apply(b, h, None).await?;
        }
        self.committed = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
impl<T: Target<B>, B: ?Sized> Cooling<B> for Controller<T> {
    type Error = crate::Error;
    fn maximum(&self) -> u32 {
        self.maximum()
    }
    fn current(&self) -> u32 {
        self.current()
    }
    async fn cool<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H, state: u32) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let next = self.cfg.select(state)?;
        if next == self.current() {
            return Ok(());
        }
        enter(h, &mut self.state, State::Changing);
        self.cfg.apply(b, h, Some(next)).await?;
        self.committed = Some(next);
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
}
