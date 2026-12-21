//! Split register protocols. Samsung `is-actuator-ak737x.c` uses
//! two address/data byte pairs. `is-actuator-sem1215s.c` uses two
//! 16-bit register addresses with the least significant byte first.

use super::{Actuator, CONTROL, Motor};
use crate::{
    Bus, Config, Fault, Gate, Identity, Invalid, Poll, Register, Result, State, Unsupported, Width,
    Write,
};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    time::{ms, us},
};
use i2c::Addr;

/// Mechanical limits selected for a specific lens.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Travel {
    /// Smallest permitted code, including the park position.
    pub minimum: u16,
    /// Largest permitted code, including the park position.
    pub maximum: u16,
    /// Position to select before disabling the driver.
    pub park: u16,
    /// Maximum code difference per ramp tick.
    pub step: u16,
    /// Minimum interval after each complete position write.
    pub settle: Duration,
}

/// Product IDs in Samsung `is-actuator-ak737x.h`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Ak737x {
    /// AK7371.
    Ak7371 = 0x09,
    /// AK7372.
    Ak7372 = 0x0c,
    /// AK7374.
    Ak7374 = 0x0e,
    /// AK7377.
    Ak7377 = 0x13,
    /// AK7314.
    Ak7314 = 0x19,
}
impl Ak737x {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u8) -> Option<Self> {
        Some(match value {
            0x09 => Self::Ak7371,
            0x0c => Self::Ak7372,
            0x0e => Self::Ak7374,
            0x13 => Self::Ak7377,
            0x19 => Self::Ak7314,
            _ => return None,
        })
    }

    /// Place the ID check at the product register used by the module.
    #[must_use]
    pub const fn identity(self, offset: u8) -> Identity {
        Identity {
            reg: Register::new(offset as u32, Width::U8),
            mask: 0xff,
            expected: self as u32,
        }
    }
}

#[derive(Clone, Copy)]
pub(super) enum Drive {
    Native,
    Ak737x,
    Sem1215s(Bound),
}

pub(crate) const AF_CONTROL: Register = Register::new(0x200, Width::U8);
pub(crate) const AF_STATUS: Register = Register::new(0x201, Width::U8);

impl Drive {
    /// `write.reg` is the first byte's address for split formats.
    /// Each byte gets a separate transfer. Settle only after latching.
    #[inline]
    pub(super) fn command(self, write: Write) -> (Write, Option<Write>) {
        let bytes = match self {
            Self::Native => return (write, None),
            Self::Ak737x => (write.value as u16).to_be_bytes(),
            Self::Sem1215s(_) => (write.value as u16).to_le_bytes(),
        };
        let first = Register::new(write.reg.offset, Width::U8).set(u32::from(bytes[0]));
        let mut second = Register::new(write.reg.offset + 1, Width::U8).set(u32::from(bytes[1]));
        second.delay = write.delay;
        (first, Some(second))
    }

    pub(super) const fn standby(self) -> Option<Poll> {
        match self {
            Self::Sem1215s(bound) => Some(Poll {
                reg: AF_STATUS,
                mask: 0xff,
                expected: 1,
                bound,
            }),
            _ => None,
        }
    }

    pub(super) const fn activated(self) -> Option<Poll> {
        match self {
            // Samsung's init reads AF_CONTROL, despite the name of
            // its temporary variable. This is not a product ID.
            Self::Sem1215s(bound) => Some(Poll {
                reg: AF_CONTROL,
                mask: 1,
                expected: 1,
                bound,
            }),
            _ => None,
        }
    }
}

impl Actuator<Addr> {
    /// Active-mode drive for the 12-bit split-write AK737x protocol.
    /// The caller handles the sleep-to-standby step if required.
    pub fn ak737x(cfg: Config<Addr>, travel: Travel) -> Result<Self> {
        if cfg.offset != Width::U8 || cfg.value != Width::U8 || travel.maximum > 4095 {
            return Err(Invalid::Motor.into());
        }
        let mut motor = Motor {
            max: travel.maximum,
            step: travel.step,
            settle: travel.settle,
            ..Motor::AK7375
        };
        motor.power.enable.delay = ms(1);
        Self::attach(cfg, motor, Drive::Ak737x, travel.minimum, travel.park)
    }

    /// Voice coil on an SEM1215S. The active status before position
    /// writes is 2, the idle status after AF shutdown is 1. Both the
    /// enable readback and these state transitions use `bound`.
    pub fn sem1215s(cfg: Config<Addr>, travel: Travel, bound: Bound) -> Result<Self> {
        if cfg.offset != Width::U16 || cfg.value != Width::U8 || travel.maximum > 1023 {
            return Err(Invalid::Motor.into());
        }
        let motor = Motor {
            power: Gate {
                enable: AF_CONTROL.set(1),
                release: AF_CONTROL.set(0),
            },
            ready: Some(Poll {
                reg: AF_STATUS,
                mask: 0xff,
                expected: 2,
                bound,
            }),
            dac: Register::new(0x204, Width::U16),
            max: travel.maximum,
            step: travel.step,
            settle: travel.settle,
            shift: 0,
            fixed: 0,
        };
        Self::attach(
            cfg,
            motor,
            Drive::Sem1215s(bound),
            travel.minimum,
            travel.park,
        )
    }

    fn ak_ready(&self) -> Result<()> {
        if !matches!(self.drive, Drive::Ak737x) {
            return Err(Unsupported::Control.into());
        }
        if self.controller.usable()? != State::Streaming {
            return Err(Invalid::State.into());
        }
        Ok(())
    }

    /// Enable the AK737x temperature sensor, wait for conversion
    /// and return the raw ADC byte on variants with this sensor.
    pub async fn temperature<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        self.ak_ready()?;
        let mut on = Register::new(0x99, Width::U8).set(0xc0);
        on.delay = us(300);
        self.controller.write(b, h, on).await?;
        self.controller
            .read(b, h, Register::new(0x90, Width::U8))
            .await
            .map(|v| v as u8)
    }

    async fn pair<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        offset: u8,
    ) -> Result<u16> {
        let a = u32::from(offset);
        let high = self
            .controller
            .read(b, h, Register::new(a, Width::U8))
            .await?;
        let low = self
            .controller
            .read(b, h, Register::new(a + 1, Width::U8))
            .await?;
        Ok(u16::from_be_bytes([high as u8, low as u8]))
    }

    /// Read the AK737x raw ten-bit voltage sample.
    pub async fn voltage<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u16> {
        self.ak_ready()?;
        Ok(self.pair(b, h, 0x8e).await? >> 6)
    }

    /// Read the active AK737x Hall sensor in its native 12-bit scale.
    /// This sample is independent of the requested focus code.
    pub async fn hall<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u16> {
        self.ak_ready()?;
        let mode = self.controller.read(b, h, CONTROL).await? as u8;
        if mode & 0x60 != 0 {
            return Err(Fault::Mode(mode).into());
        }
        Ok(self.pair(b, h, 0x84).await? >> 4)
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn split_focus_words() {
        let n: u16 = kani::any();
        let ak = n & 0xfff;
        let sem = n & 0x3ff;
        let (a, b) = Drive::Ak737x.command(Motor::AK7375.encode(ak).unwrap());
        let b = b.unwrap();
        assert_eq!((a.reg.offset, b.reg.offset), (0, 1));
        assert_eq!((a.value << 8) | b.value, u32::from(ak) << 4);
        assert!(a.delay.is_zero());
        assert_eq!(b.delay, Motor::AK7375.settle);
        let (a, b) = Drive::Sem1215s(Bound::new(ms(1), ms(1)))
            .command(Register::new(0x204, Width::U16).set(u32::from(sem)));
        let b = b.unwrap();
        assert_eq!((a.reg.offset, b.reg.offset), (0x204, 0x205));
        assert_eq!(a.value | (b.value << 8), u32::from(sem));
        assert_eq!(b.value & !3, 0);
    }
}
