//! Clock programs and checked SPMI operations.
//!
//! linux: s5910.c s5910_write, s5910_turn_on_sequence and
//! s5910_shutdown_sequence. The caller supplies the program contents.
use crate::{Error, Fault, Invalid, Result, Unsupported, regs};
use clock::{Demand, Provider};
use core::{num::NonZeroU64, time::Duration};
use hw::{Diag, Kind, Sleep, lifecycle::enter, time::us, wait};
use spmi::{BusError, Peripheral, Spmi};

/// One idempotent write, verified by readback.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step {
    /// Minimum delay before the write.
    pub delay: Duration,
    /// Sixteen-bit SPMI address.
    pub register: u16,
    /// Eight-bit value.
    pub value: u8,
}
/// Linux's clock restart timing in modem_ctrl_s5100.c.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Wait before the initial mode sample.
    pub before: Duration,
    /// Wait between the last write and final mode sample.
    pub settle: Duration,
}
impl Timeouts {
    /// linux: gpio_power_off_cp_with_s5910_on.
    pub const LINUX: Self = Self {
        before: us(10),
        settle: us(200),
    };
}
/// Retry budget per step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Additional write and verification attempts on device errors.
    pub writes: u8,
}
impl Retries {
    /// S5910_RETRY_COUNT includes the initial attempt.
    pub const LINUX: Self = Self { writes: 2 };
}
/// Fixed board configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a> {
    /// SPMI slave ID.
    pub sid: u8,
    /// Ordered turn-on program.
    pub on: &'a [Step],
    /// Ordered shutdown program.
    pub off: &'a [Step],
    /// Guaranteed output frequency when enabled, if known.
    pub reference_hz: Option<NonZeroU64>,
    /// Restart timing.
    pub timeouts: Timeouts,
    /// Verification attempts.
    pub retries: Retries,
}
impl<'a> Config<'a> {
    /// Use Linux restart timing and verification attempts.
    pub const fn new(sid: u8, on: &'a [Step], off: &'a [Step]) -> Self {
        Self {
            sid,
            on,
            off,
            reference_hz: None,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
    /// Check both programs before touching the clock.
    pub fn validate(self) -> Result<()> {
        if self.sid >= 16 {
            return Err(Invalid::Slave(self.sid).into());
        }
        if self.on.is_empty() || self.off.is_empty() {
            return Err(Invalid::Empty.into());
        }
        for step in self.on.iter().chain(self.off) {
            if !regs::writable(step.register) {
                return Err(Invalid::Register(step.register).into());
            }
        }
        Ok(())
    }
    pub(crate) fn power(self, demand: Demand) -> Result<Power> {
        match demand {
            Demand::Off => Ok(Power::Off),
            Demand::Gate => Ok(Power::On),
            Demand::Rate(0) => Err(Invalid::Rate.into()),
            Demand::Rate(hz) if self.reference_hz.is_some_and(|f| f.get() >= hz) => Ok(Power::On),
            Demand::Rate(hz) => Err(Unsupported::Rate(hz).into()),
        }
    }
}
/// Program target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Power {
    /// Supply the reference.
    On,
    /// Shut down the reference.
    Off,
}
/// Incomplete program.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pending {
    /// Requested state.
    pub power: Power,
    /// Index of first unverified setting.
    pub index: usize,
}
/// Handoff and program state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Hardware state inherited from another owner.
    New,
    /// In progress or interrupted.
    Switching,
    /// Turn-on program verified.
    On,
    /// Shutdown program verified.
    Off,
    /// Verification incomplete.
    Failed,
}
hw::staged! {State{New=>Attached,Switching=>Handoff,On=>Running,Off=>Stopped,Failed=>Failed}}
/// Mode readings during a clock restart.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Observation {
    /// Initial low-power mode.
    pub before: u8,
    /// Mode after the settling delay.
    pub after: u8,
}
fn error(register: u16, e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Access(register, k).into(),
    }
}
/// Clock buffer and its borrowed register programs.
#[must_use]
pub struct Controller<'a> {
    cfg: Config<'a>,
    state: State,
    pending: Option<Pending>,
}
impl<'a> Controller<'a> {
    /// Validate without performing I/O.
    pub fn new(cfg: Config<'a>) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            cfg,
            state: State::New,
            pending: None,
        })
    }
    /// Last verified state or transition.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current or interrupted program.
    pub const fn pending(&self) -> Option<Pending> {
        self.pending
    }
    /// Fixed slave and programs.
    pub const fn config(&self) -> Config<'a> {
        self.cfg
    }
    fn page(&self, r: u16) -> Result<Peripheral> {
        if !regs::readable(r) {
            return Err(Invalid::Register(r).into());
        }
        Peripheral::new(self.cfg.sid, (r >> 8) as u8)
            .ok_or_else(|| Invalid::Slave(self.cfg.sid).into())
    }
    /// Read one documented byte.
    pub async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u16,
    ) -> Result<u8> {
        self.page(r)?
            .byte(b, h, r as u8)
            .await
            .map_err(|e| error(r, e))
    }
    /// Read the raw DCXO mode.
    pub async fn low_power_mode<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        self.read(b, h, regs::DCXO_LPM).await
    }
    async fn step<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        step: Step,
    ) -> Result<()> {
        let r = step.register;
        let page = self.page(r)?;
        wait::delay(h, step.delay).await;
        let mut left = self.cfg.retries.writes;
        loop {
            let result = async {
                page.write(b, h, r as u8, &[step.value])
                    .await
                    .map_err(|e| error(r, e))?;
                let actual = self.read(b, h, r).await?;
                if actual != step.value {
                    return Err(Fault::Mismatch {
                        register: r,
                        expected: step.value,
                        actual,
                    }
                    .into());
                }
                Ok(())
            }
            .await;
            match result {
                Err(Error::Device(Fault::Mismatch { .. } | Fault::Access(_, Kind::Device)))
                    if left > 0 =>
                {
                    left -= 1;
                }
                other => return other,
            }
        }
    }
    async fn apply<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        power: Power,
    ) -> Result<()> {
        self.pending = Some(Pending { power, index: 0 });
        self.resume(b, h).await
    }
    /// Resume the first unverified setting after adapter recovery.
    /// The delay and idempotent write for that setting are repeated.
    pub async fn resume<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let mut pending = self.pending.ok_or(Invalid::State)?;
        enter(h, &mut self.state, State::Switching);
        let (steps, target) = match pending.power {
            Power::On => (self.cfg.on, State::On),
            Power::Off => (self.cfg.off, State::Off),
        };
        while let Some(&step) = steps.get(pending.index) {
            if let Err(e) = self.step(b, h, step).await {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
            pending.index += 1;
            self.pending = Some(pending);
        }
        self.pending = None;
        enter(h, &mut self.state, target);
        Ok(())
    }
    /// Run the entire turn-on program, replacing any incomplete program.
    pub async fn turn_on<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.apply(b, h, Power::On).await
    }
    /// Run the entire shutdown program, replacing any incomplete program.
    pub async fn shutdown<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.apply(b, h, Power::Off).await
    }
    /// Reapply the clock settings during a modem power cycle and sample
    /// LPM before and after. A failed observation is returned to the host.
    pub async fn restart<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Observation> {
        wait::delay(h, self.cfg.timeouts.before).await;
        let before = self.low_power_mode(b, h).await?;
        self.turn_on(b, h).await?;
        wait::delay(h, self.cfg.timeouts.settle).await;
        let after = self.low_power_mode(b, h).await?;
        Ok(Observation { before, after })
    }
    /// Invalidate verified state after loss of power or external reset.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.pending = None;
        enter(h, &mut self.state, State::New);
    }
}
impl<B: Spmi + ?Sized> Provider<B> for Controller<'_> {
    type Id = ();
    type Error = Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        (): (),
        demand: Demand,
    ) -> Result<()> {
        let target = self.cfg.power(demand)?;
        if matches!(
            (self.state, target),
            (State::On, Power::On) | (State::Off, Power::Off)
        ) {
            return Ok(());
        }
        self.apply(b, h, target).await
    }
}
