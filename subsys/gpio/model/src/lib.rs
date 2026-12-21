//! External pin bank for GPIO clients. Control latency and faults are
//! independent of any particular pin controller.
#![forbid(unsafe_code)]
use core::time::Duration;
use gpio::{Input, Output};
use hw::{Diag, Instant, Kind, Sleep};
use sim::Presence;
/// Initial wire levels and access time.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig<const N: usize> {
    /// Electrical levels at reset.
    pub levels: [bool; N],
    /// Time per access over the supplying bus.
    pub delay: Duration,
}
/// Externally induced changes.
#[derive(Debug, Clone, Copy)]
pub enum Injection {
    /// Set the level of a wire.
    Input(usize, bool),
    /// Reject the next operation on this pin.
    Failure(usize, Kind),
}
/// Bus operation, recorded before any wait.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Access {
    /// Time of submission.
    pub at: Instant,
    /// Physical line number.
    pub pin: usize,
    /// Requested drive level. Absent for read operations.
    pub drive: Option<bool>,
}
/// Bus-backed pins.
pub struct Model<const N: usize> {
    cfg: ModelConfig<N>,
    levels: [bool; N],
    fault: Option<(usize, Kind)>,
    presence: Presence,
    /// All access attempts including failed and cancelled operations.
    pub attempts: Vec<Access>,
}
impl<const N: usize> Model<N> {
    /// Create a connected bank.
    #[must_use]
    pub fn new(cfg: ModelConfig<N>) -> Self {
        Self {
            cfg,
            levels: cfg.levels,
            fault: None,
            presence: Presence::new(N),
            attempts: Vec::new(),
        }
    }
    /// Starting conditions.
    #[must_use]
    pub const fn config(&self) -> ModelConfig<N> {
        self.cfg
    }
    /// Physical level without bus activity.
    #[must_use]
    pub const fn levels(&self) -> &[bool; N] {
        &self.levels
    }
    /// Simulate a change outside the host's control.
    pub fn inject(&mut self, f: Injection) {
        match f {
            Injection::Input(i, v) => self.levels[i] = v,
            Injection::Failure(i, k) => self.fault = Some((i, k)),
        }
    }
    /// Disconnect the supplying chip.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    async fn access(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        pin: usize,
        drive: Option<bool>,
    ) -> Result<bool, Kind> {
        self.attempts.push(Access {
            at: h.now(),
            pin,
            drive,
        });
        hw::wait::delay(h, self.cfg.delay).await;
        if !self.presence.is_present() {
            return Err(Kind::Gone);
        }
        if let Some((i, k)) = self.fault
            && i == pin
        {
            self.fault = None;
            return Err(k);
        }
        let level = self.levels.get_mut(pin).ok_or(Kind::Invalid)?;
        if let Some(v) = drive {
            *level = v;
        }
        Ok(*level)
    }
}
impl<const N: usize, B: ?Sized> Input<B> for Model<N> {
    type Pin = usize;
    type Error = Kind;
    async fn sense<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &mut B,
        h: &H,
        pin: usize,
    ) -> Result<bool, Kind> {
        self.access(h, pin, None).await
    }
}
impl<const N: usize, B: ?Sized> Output<B> for Model<N> {
    type Pin = usize;
    type Error = Kind;
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &mut B,
        h: &H,
        pin: usize,
        level: bool,
    ) -> Result<(), Kind> {
        self.access(h, pin, Some(level)).await.map(|_| ())
    }
}
