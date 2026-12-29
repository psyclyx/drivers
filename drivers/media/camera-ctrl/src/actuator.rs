//! Voice coil focus control. Linux `ak7375.c` and `dw9807-vcm.c`
//! describe the example drive formats, busy poll and soft landing.
pub mod sem1215;
mod split;
use split::Drive;
pub use split::{Ak737x, Travel};

use crate::{
    Bus, Config, Controller, Error, Fault, Gate, Invalid, Poll, Register, Result, State, Target,
    Width, Write,
};
use core::time::Duration;
use hw::{Bound, Diag, Sleep, time::ms, wait::delay};

/// Command format and travel limits for one actuator.
#[derive(Debug, Clone, Copy)]
pub struct Motor {
    /// Enable output and enter standby.
    pub power: Gate,
    /// Optional ready check before each focus command.
    pub ready: Option<Poll>,
    /// Lens drive word.
    pub dac: Register,
    /// Low bit occupied by focus position.
    pub shift: u8,
    /// Required constant bits outside the focus field.
    pub fixed: u32,
    /// Maximum permitted drive code.
    pub max: u16,
    /// Maximum change between ramp commands.
    pub step: u16,
    /// Mechanical settling time after each write.
    pub settle: Duration,
}

const CONTROL: Register = Register::new(2, Width::U8);
impl Motor {
    /// AK7375, 12-bit data in the most significant bits of two bytes.
    pub const AK7375: Self = Self {
        power: Gate {
            enable: CONTROL.set(0),
            release: CONTROL.set(0x40),
        },
        ready: None,
        dac: Register::new(0, Width::U16),
        shift: 4,
        fixed: 0,
        max: 4095,
        step: 64,
        settle: ms(1),
    };
    /// DW9807, 10-bit data and a separate busy register.
    pub const DW9807: Self = Self {
        power: Gate {
            enable: CONTROL.set(0),
            release: CONTROL.set(1),
        },
        ready: Some(Poll {
            reg: Register::new(5, Width::U8),
            mask: 0xff,
            expected: 0,
            bound: Bound::new(ms(10), ms(1)),
        }),
        dac: Register::new(3, Width::U16),
        shift: 0,
        fixed: 0,
        max: 1023,
        step: 16,
        settle: ms(1),
    };

    /// Validate the entire field and encode a single position.
    #[inline]
    pub fn encode(self, position: u16) -> Result<Write> {
        if self.max == 0 || self.step == 0 || self.shift >= 32 {
            return Err(Invalid::Motor.into());
        }
        let variable = (u64::from(u16::MAX >> self.max.leading_zeros())) << self.shift;
        if variable & u64::from(self.fixed) != 0
            || (variable | u64::from(self.fixed)) > u64::from(self.dac.width.mask())
        {
            return Err(Invalid::Motor.into());
        }
        if position > self.max {
            return Err(Invalid::Position(position).into());
        }
        Ok(Write {
            reg: self.dac,
            value: (u32::from(position) << self.shift) | self.fixed,
            delay: self.settle,
        })
    }

    /// One bounded step toward the requested position.
    #[inline]
    #[must_use]
    pub fn next(self, from: u16, to: u16) -> u16 {
        if from < to {
            from.saturating_add(self.step).min(to)
        } else {
            from.saturating_sub(self.step).max(to)
        }
    }
}

/// A second chance for a focus write which the bus refused.
///
/// Oplus `cam_actuator_i2c_modes_util` repeats a write which failed
/// with `-EINVAL`. From the CCI that is a NACK, or a queue or read
/// FIFO error. A timeout is `-ETIMEDOUT` and ends it at once. Here the
/// same failures are repeated, as [`i2c::ErrorKind::NoAck`],
/// [`DataNak`](i2c::ErrorKind::DataNak) and
/// [`Io`](i2c::ErrorKind::Io), and nothing else: no timeout, no
/// removal, no request the adapter rejects, and no failure on SPI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retry {
    /// Writes after the first one, at most.
    pub limit: u8,
    /// Time between two of them. The first follows without a pause.
    pub pause: Duration,
}
impl Retry {
    /// The first failure is final.
    pub const NONE: Self = Self {
        limit: 0,
        pause: Duration::ZERO,
    };
    /// OnePlus 15: ten more writes, 3 ms apart.
    pub const ONEPLUS15: Self = Self {
        limit: 10,
        pause: ms(3),
    };
}

/// Did the bus refuse a transfer it carried out?
// linux: cam_cci_irq(), CCI_IRQ_STATUS_0_I2C_M0_ERROR_BMSK
const fn refused(e: &Error) -> bool {
    use i2c::ErrorKind::{DataNak, Io, NoAck};
    matches!(e, Error::Device(Fault::I2c(NoAck | DataNak | Io)))
}

/// An actuator owns its camera target. The reported position is the
/// last settled command, with no claim of mechanical feedback.
pub struct Actuator<T> {
    pub(crate) controller: Controller<T>,
    drive: Drive,
    loading: bool,
    minimum: u16,
    park: u16,
    motor: Motor,
    retry: Retry,
    position: Option<u16>,
}
impl<T: Target> Actuator<T> {
    /// Validate bus limits, control commands and focus encoding.
    pub fn new(cfg: Config<T>, motor: Motor) -> Result<Self> {
        Self::attach(cfg, motor, Drive::Native, 0, 0)
    }

    fn attach(cfg: Config<T>, motor: Motor, drive: Drive, minimum: u16, park: u16) -> Result<Self> {
        if minimum > park || park > motor.max {
            return Err(Invalid::Motor.into());
        }
        let controller = Controller::new(cfg)?;
        cfg.gate(motor.power)?;
        if let Some(ready) = motor.ready {
            cfg.poll(ready)?;
        }
        let (first, second) = drive.command(motor.encode(motor.max)?);
        cfg.writable(first)?;
        if let Some(op) = second {
            cfg.writable(op)?;
        }
        if let Some(p) = drive.standby() {
            cfg.poll(p)?;
        }
        Ok(Self {
            controller,
            drive,
            loading: false,
            minimum,
            park,
            motor,
            retry: Retry::NONE,
            position: None,
        })
    }
    /// Repeat focus writes which the bus refuses. A new owner has
    /// [`Retry::NONE`]. Enabling and disabling the output are not
    /// repeated.
    #[must_use]
    pub const fn with_retry(mut self, retry: Retry) -> Self {
        self.retry = retry;
        self
    }
    /// The policy in use.
    #[must_use]
    pub const fn retry(&self) -> Retry {
        self.retry
    }

    #[inline]
    fn encode(&self, position: u16) -> Result<Write> {
        if position < self.minimum {
            return Err(Invalid::Position(position).into());
        }
        self.motor.encode(position)
    }

    /// A loader command may have reached the controller, but a reset
    /// and version match have not been confirmed. Keep the target out
    /// of service until externally recovered and reattached.
    #[must_use]
    pub const fn interrupted_update(&self) -> bool {
        self.loading
    }

    fn available(&self) -> Result<()> {
        if self.state() == State::Gone {
            return Err(Error::Gone);
        }
        if self.loading {
            return Err(Invalid::State.into());
        }
        Ok(())
    }

    /// Last settled drive code, unknown after an interrupted command.
    #[must_use]
    pub const fn position(&self) -> Option<u16> {
        self.position
    }
    /// `Streaming` means the drive output is enabled.
    #[must_use]
    pub const fn state(&self) -> State {
        self.controller.state()
    }

    /// Activate after the caller establishes a known starting position.
    /// After interrupted motion recover or reset the hardware first.
    pub async fn start<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        origin: u16,
    ) -> Result<()> {
        self.available()?;
        self.encode(origin)?;
        self.controller.start(b, h).await?;
        self.position = None;
        self.controller
            .stream_on_verified(b, h, None, self.motor.power, self.drive.standby())
            .await?;
        if let Some(check) = self.drive.activated() {
            self.controller.applying(h);
            self.controller
                .poll(b, h, self.controller.cfg.target, check)
                .await
                .map_err(|e| self.controller.fail(h, e))?;
            hw::lifecycle::enter(h, &mut self.controller.state, State::Streaming);
        }
        self.position = Some(origin);
        Ok(())
    }

    /// Both halves of a split command, again from the first if either
    /// is refused, so that the lens never latches half of an old code.
    // linux: cam_actuator_i2c_modes_util()
    async fn command<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        (first, second): (Write, Option<Write>),
    ) -> Result<()> {
        let t = self.controller.cfg.target;
        let mut retries = 0;
        loop {
            let mut sent = self.controller.put(b, h, t, first).await;
            if let (Ok(()), Some(op)) = (sent, second) {
                sent = self.controller.put(b, h, t, op).await;
            }
            match sent {
                Err(e) if retries < self.retry.limit && refused(&e) => {
                    if retries > 0 {
                        delay(h, self.retry.pause).await;
                    }
                    retries += 1;
                }
                _ => return sent,
            }
        }
    }

    /// Send a direct focus command as in Linux `s_ctrl`. For limited
    /// slew use [`Self::move_to`]. A refused write is repeated as
    /// [`Self::with_retry`] allows. If it fails all the same, or is
    /// cancelled, the position is unknown.
    pub async fn set<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        position: u16,
    ) -> Result<()> {
        if self.controller.usable()? != State::Streaming {
            return Err(Invalid::State.into());
        }
        let command = self.drive.command(self.encode(position)?);
        if let Some(p) = self.motor.ready {
            self.controller
                .poll(b, h, self.controller.cfg.target, p)
                .await
                .map_err(|e| self.controller.fail(h, e))?;
        }
        self.position = None;
        self.controller.applying(h);
        self.command(b, h, command)
            .await
            .map_err(|e| self.controller.fail(h, e))?;
        self.controller.progress.completed = 1;
        hw::lifecycle::enter(h, &mut self.controller.state, State::Streaming);
        self.position = Some(position);
        Ok(())
    }

    /// Move in bounded increments and settle at the requested code.
    pub async fn move_to<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        goal: u16,
    ) -> Result<()> {
        if self.controller.usable()? != State::Streaming {
            return Err(Invalid::State.into());
        }
        self.encode(goal)?;
        let mut from = self.position.ok_or(Invalid::State)?;
        while from != goal {
            let next = self.motor.next(from, goal);
            self.set(b, h, next).await?;
            from = next;
        }
        Ok(())
    }

    /// Park if the drive position is known. Attempt standby even
    /// if parking failed, unless the adapter disappeared.
    pub async fn stop<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.available()?;
        let park = if self.state() == State::Streaming && self.position.is_some() {
            self.move_to(b, h, self.park).await
        } else {
            Ok(())
        };
        self.position = None;
        if park != Err(Error::Gone) {
            self.controller.stop(b, h).await?;
        }
        park
    }
}
