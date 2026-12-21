//! Version and reset control over one exclusive SPMI adapter.
//!
//! linux: cp_pmic.c pmic_get_otp, pmic_warm_reset_sequence.
use crate::{Error, Fault, Invalid, Result, regs};
use core::time::Duration;
use hw::{Clock, Diag, Instant, Kind, Sleep, lifecycle::enter, time::ms, wait};
use spmi::{BusError, Peripheral, Spmi};

/// One warm-reset command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step {
    /// Register in the warm-reset window.
    pub register: u16,
    /// Byte to write.
    pub value: u8,
    /// Minimum delay after acknowledgement.
    pub delay: Duration,
}
/// Retry timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Pause between attempts.
    pub retry: Duration,
}
impl Timeouts {
    /// Linux sleeps two milliseconds before retrying.
    pub const LINUX: Self = Self { retry: ms(2) };
}
/// Per-command retry policy for explicit device failures.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Additional OTP reads.
    pub reads: u8,
    /// Additional register writes.
    pub writes: u8,
}
impl Retries {
    /// Two attempts including the initial transfer.
    pub const LINUX: Self = Self {
        reads: 1,
        writes: 1,
    };
}
/// Host-supplied configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a> {
    /// Four-bit slave identifier.
    pub sid: u8,
    /// Read-only use of the OTP version byte.
    pub otp: u16,
    /// Ordered program for warm reset.
    pub reset: &'a [Step],
    /// Retry spacing.
    pub timeouts: Timeouts,
    /// Attempt limits.
    pub retries: Retries,
}
impl<'a> Config<'a> {
    /// Linux retry policy.
    pub const fn new(sid: u8, otp: u16, reset: &'a [Step]) -> Self {
        Self {
            sid,
            otp,
            reset,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
    /// Validate the entire program before any transfer.
    pub fn validate(self) -> Result<()> {
        if self.sid > 15 {
            return Err(Invalid::Slave(self.sid).into());
        }
        if !regs::readable(self.otp) {
            return Err(Invalid::Register(self.otp).into());
        }
        if self.reset.is_empty() {
            return Err(Invalid::Empty.into());
        }
        for step in self.reset {
            if !regs::writable(step.register) {
                return Err(Invalid::Register(step.register).into());
            }
        }
        Ok(())
    }
}
/// PMIC reset phase.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No outstanding commands.
    Ready,
    /// A write can be made after the backoff deadline.
    Waiting,
    /// A write is in progress or was interrupted.
    Writing,
    /// The current write was acknowledged.
    Settling,
    /// The current write returned an error.
    Failed,
}
hw::staged! {State{Ready=>Configured,Waiting=>Handoff,Writing=>Reset,Settling=>Handoff,Failed=>Failed}}
/// Details retained during a reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pending {
    /// Zero-based entry index.
    pub index: usize,
    /// Value and post-write delay.
    pub step: Step,
    /// Earliest retry or completion time in delayed states.
    pub deadline: Option<Instant>,
}
/// Host-confirmed outcome of an interrupted bus operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Resolution {
    /// Apply the post-write delay and continue with the next step.
    Applied,
    /// The target did not apply this step. Submit it again after backoff.
    Unwritten,
}
fn map(r: u16, e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Access(r, k).into(),
    }
}
/// Exclusive owner of the warm-reset sequencer.
#[must_use]
pub struct Controller<'a> {
    cfg: Config<'a>,
    state: State,
    index: usize,
    left: u8,
    deadline: Instant,
}
impl<'a> Controller<'a> {
    /// Validate without touching the PMIC.
    pub fn new(cfg: Config<'a>) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            cfg,
            state: State::Ready,
            index: 0,
            left: 0,
            deadline: Instant::ZERO,
        })
    }
    /// Fixed controller configuration.
    pub const fn config(&self) -> Config<'a> {
        self.cfg
    }
    /// Current command phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Identify the interrupted command or outstanding delay.
    pub fn pending(&self) -> Option<Pending> {
        if self.state == State::Ready {
            return None;
        }
        Some(Pending {
            index: self.index,
            step: self.cfg.reset[self.index],
            deadline: matches!(self.state, State::Waiting | State::Settling)
                .then_some(self.deadline),
        })
    }
    fn page(&self, r: u16) -> Result<Peripheral> {
        if !regs::readable(r) {
            return Err(Invalid::Register(r).into());
        }
        Peripheral::new(self.cfg.sid, (r >> 8) as u8)
            .ok_or_else(|| Invalid::Slave(self.cfg.sid).into())
    }
    /// Read one documented register without retrying. Resolve bus
    /// ownership before inspecting an interrupted write.
    pub async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u16,
    ) -> Result<u8> {
        self.page(r)?
            .byte(b, h, r as u8)
            .await
            .map_err(|e| map(r, e))
    }
    /// Read the OTP version, retrying explicit device failures.
    pub async fn otp_version<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        let mut left = self.cfg.retries.reads;
        loop {
            match self.read(b, h, self.cfg.otp).await {
                Err(Error::Device(Fault::Access(_, Kind::Device))) if left > 0 => {
                    left -= 1;
                    wait::delay(h, self.cfg.timeouts.retry).await;
                }
                result => return result,
            }
        }
    }
    fn schedule(&mut self, h: &(impl Clock + Diag + ?Sized), state: State, duration: Duration) {
        self.deadline = h.now().saturating_add(duration);
        enter(h, &mut self.state, state);
    }
    fn next(&mut self, h: &(impl Clock + Diag + ?Sized)) {
        self.left = self.cfg.retries.writes;
        self.schedule(h, State::Waiting, Duration::ZERO);
    }
    /// Request the configured warm reset. The hardware owner holds
    /// the modem in its reset window through the final delay.
    pub async fn warm_reset<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        self.index = 0;
        self.next(h);
        self.resume(b, h).await
    }
    /// Continue after a cancelled delay or explicit write resolution.
    /// Acknowledged commands and elapsed delays are preserved.
    pub async fn resume<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::Waiting | State::Settling) {
            return Err(Invalid::State.into());
        }
        loop {
            wait::delay(h, self.deadline.since(h.now())).await;
            if self.state == State::Settling {
                self.index += 1;
                if self.index == self.cfg.reset.len() {
                    enter(h, &mut self.state, State::Ready);
                    return Ok(());
                }
                self.next(h);
            }
            let step = self.cfg.reset[self.index];
            let r = step.register;
            let page = self.page(r)?;
            enter(h, &mut self.state, State::Writing);
            match page.write(b, h, r as u8, &[step.value]).await {
                Ok(()) => self.schedule(h, State::Settling, step.delay),
                Err(e) if e.bus_kind() == Kind::Device && self.left > 0 => {
                    self.left -= 1;
                    self.schedule(h, State::Waiting, self.cfg.timeouts.retry);
                }
                Err(e) => {
                    enter(h, &mut self.state, State::Failed);
                    return Err(map(r, e));
                }
            }
        }
    }
    /// Record an interrupted command's verified outcome. Recover the
    /// adapter and determine whether the command reached the target
    /// first. Use [`Self::after_reset`] after an external PMIC reset.
    pub fn resolve(
        &mut self,
        h: &(impl Clock + Diag + ?Sized),
        resolution: Resolution,
    ) -> Result<()> {
        if !matches!(self.state, State::Writing | State::Failed) {
            return Err(Invalid::State.into());
        }
        match resolution {
            Resolution::Applied => {
                self.schedule(h, State::Settling, self.cfg.reset[self.index].delay);
            }
            Resolution::Unwritten => self.schedule(h, State::Waiting, self.cfg.timeouts.retry),
        }
        Ok(())
    }
    /// Forget the partial sequence after a hardware reset of the PMIC.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.index = 0;
        enter(h, &mut self.state, State::Ready);
    }
}
