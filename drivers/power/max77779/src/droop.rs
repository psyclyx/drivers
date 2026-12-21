//! Battery overcurrent, system undervoltage and their shared droop lines.
//! linux: google_bcl_core.c (intf_pmic_init), max77779_vdroop.c.
//!
//! Mask the parent while reprogramming the comparators. An interrupted
//! multi-register update must be repeated in full before unmasking.
//! Use [`Controller::take_droop`] for interrupt service. Each counter
//! read consumes a value, including one interrupted after the transfer.
use crate::{Charger, Controller, Error, Fault, Invalid, Result, error::bus};
use hw::{Diag, Sleep};
use i2c::I2c;

mod irq;
pub(crate) use irq::Flight;
pub use irq::{Batch, Count};

const INT: u8 = 0x23;
const MASK: u8 = 0x27;
const CNT_CFG: u8 = 0x30;
const THRESHOLD: u8 = 0x31;
const COUNT: u8 = 0x35;
const UVLO: u8 = 0xce;
const OILO: u8 = 0xd2;

/// Comparator, in the order of the counter registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Cause {
    /// Battery overload 1.
    Oilo1,
    /// Battery overload 2.
    Oilo2,
    /// System undervoltage 1.
    Uvlo1,
    /// System undervoltage 2.
    Uvlo2,
}

impl Cause {
    /// Latched comparator interrupt.
    pub const fn bit(self) -> u8 {
        match self {
            Self::Uvlo1 => 0x80,
            Self::Uvlo2 => 0x40,
            Self::Oilo1 => 0x20,
            Self::Oilo2 => 0x10,
        }
    }
    /// Counter threshold interrupt.
    pub const fn counter(self) -> u8 {
        self.bit() >> 4
    }
    /// Interrupts wired to the same line in the Linux configuration.
    pub const fn group(self) -> u8 {
        match self {
            Self::Uvlo1 => 0x80,
            _ => 0x70,
        }
    }
}
/// Highest-priority comparator in an interrupt status snapshot.
pub const fn priority(bits: u8) -> Option<Cause> {
    if bits & 0x40 != 0 {
        Some(Cause::Uvlo2)
    } else if bits & 0x10 != 0 {
        Some(Cause::Oilo2)
    } else if bits & 0x20 != 0 {
        Some(Cause::Oilo1)
    } else if bits & 0x80 != 0 {
        Some(Cause::Uvlo1)
    } else {
        None
    }
}
/// Exact system voltage code, in steps of 50 mV.
pub const fn voltage(mv: u16) -> Option<u8> {
    if mv >= 2600 && mv <= 3350 && mv.is_multiple_of(50) {
        Some(((mv - 2600) / 50) as u8)
    } else {
        None
    }
}
/// Exact OILO threshold. The base current depends on the sense resistor.
pub const fn current(base_ma: u16, ma: u16) -> Option<u8> {
    if base_ma == 0 || ma < base_ma {
        return None;
    }
    let delta = ma - base_ma;
    if delta > 31 * 200 || !delta.is_multiple_of(200) {
        return None;
    }
    Some((delta / 200) as u8)
}

/// System rail detector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Uvlo {
    /// Trip point in mV.
    pub mv: u16,
    /// Two-bit hysteresis.
    pub hysteresis: u8,
    /// DET field.
    pub fast: bool,
    /// Two-bit release debounce.
    pub release: u8,
    /// Drive corresponding VDRP output.
    pub line: bool,
}

impl Uvlo {
    fn words(self) -> Result<(u8, u8)> {
        let v = voltage(self.mv).ok_or(Error::Invalid(Invalid::Droop))?;
        if self.hysteresis > 3 || self.release > 3 {
            return Err(Error::Invalid(Invalid::Droop));
        }
        Ok((
            v | self.hysteresis << 4,
            self.release | u8::from(self.fast) << 4 | u8::from(self.line) << 7,
        ))
    }
}
/// OILO filter settings in hardware codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Debounce {
    /// Five-bit detection delay.
    pub detect: u8,
    /// Three-bit release delay.
    pub release: u8,
}

impl Debounce {
    fn word(self) -> Result<u8> {
        if self.detect > 31 || self.release > 7 {
            return Err(Error::Invalid(Invalid::Droop));
        }
        Ok(self.detect | self.release << 5)
    }
}
/// Overload threshold and battery isolation time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limit {
    /// Current at code zero in mA.
    pub base_ma: u16,
    /// Requested trip current in mA.
    pub ma: u16,
    /// Four-bit battery open timeout.
    pub open: u8,
}

impl Limit {
    fn code(self) -> Result<u8> {
        if self.open > 15 {
            return Err(Error::Invalid(Invalid::Droop));
        }
        current(self.base_ma, self.ma).ok_or(Error::Invalid(Invalid::Droop))
    }
}
/// Battery overload detector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Oilo {
    /// Trip and isolation.
    pub limit: Limit,
    /// Battery protection path.
    pub battery: Debounce,
    /// Interrupt path.
    pub interrupt: Debounce,
    /// Assert VDRP1.
    pub line1: bool,
    /// Assert VDRP2.
    pub line2: bool,
}

impl Oilo {
    fn words(self) -> Result<(u8, u8, u8, u8)> {
        Ok((
            self.limit.code()?,
            self.battery.word()?,
            self.interrupt.word()?,
            self.limit.open | u8::from(self.line1) << 6 | u8::from(self.line2) << 7,
        ))
    }
}
/// Comparator profiles in channel order (1, 2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detectors {
    /// System voltage comparators.
    pub voltage: [Uvlo; 2],
    /// Battery current comparators.
    pub current: [Oilo; 2],
}

impl Charger {
    /// Validate both detector pairs before changing any registers.
    /// On cancellation restore the lock with [`Charger::secure`].
    pub async fn detectors<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        d: Detectors,
    ) -> Result<()> {
        let (v1, f1) = d.voltage[0].words()?;
        let (v2, f2) = d.voltage[1].words()?;
        let (i1, b1, n1, l1) = d.current[0].words()?;
        let (i2, b2, n2, l2) = d.current[1].words()?;
        self.protect(
            b,
            h,
            &[
                (UVLO, 0x3f, v1),
                (UVLO + 2, 0x3f, v2),
                (OILO, 0x1f, i1),
                (OILO + 4, 0x1f, i2),
                (OILO + 1, 0xff, b1),
                (OILO + 2, 0xff, n1),
                (OILO + 5, 0xff, b2),
                (OILO + 6, 0xff, n2),
                (UVLO + 1, 0x93, f1),
                (UVLO + 3, 0x93, f2),
                (OILO + 3, 0xcf, l1),
                (OILO + 7, 0xcf, l2),
            ],
        )
        .await
    }
    /// Change trip currents and timeouts for a new load or source mode,
    /// preserving the configured debounce and VDRP routing.
    pub async fn droop_limits<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        [first, second]: [Limit; 2],
    ) -> Result<()> {
        self.protect(
            b,
            h,
            &[
                (OILO, 0x1f, first.code()?),
                (OILO + 4, 0x1f, second.code()?),
                (OILO + 3, 15, first.open),
                (OILO + 7, 15, second.open),
            ],
        )
        .await
    }
}
impl Controller {
    fn droop_idle(&self) -> Result<()> {
        self.running()?;
        if self.droop.is_some() {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }
    async fn verify<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        mask: u8,
        value: u8,
    ) -> Result<()> {
        if self.c.read_reg8(b, h, reg).await.map_err(bus)? & mask != value & mask {
            return Err(Fault::Mismatch(reg).into());
        }
        Ok(())
    }
    /// Configure the event counters and optional threshold interrupts.
    /// Thresholds are in [`Cause`] order. Keep counting disabled during setup.
    pub async fn counters<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rate: Option<u8>,
        thresholds: [u8; 4],
    ) -> Result<()> {
        self.droop_idle()?;
        let cfg = match rate {
            None => 0,
            Some(r @ 0..=3) => 1 | r << 1,
            _ => return Err(Error::Invalid(Invalid::Droop)),
        };
        self.c.update_reg8(b, h, CNT_CFG, 1, 0).await.map_err(bus)?;
        self.verify(b, h, CNT_CFG, 1, 0).await?;
        for (i, v) in (THRESHOLD..COUNT).zip(thresholds) {
            self.c.write_reg8(b, h, i, v).await.map_err(bus)?;
            self.verify(b, h, i, u8::MAX, v).await?;
        }
        self.c
            .update_reg8(b, h, CNT_CFG, 7, cfg)
            .await
            .map_err(bus)?;
        self.verify(b, h, CNT_CFG, 7, cfg).await
    }
    /// Read and clear one counter without consuming any other counter.
    pub async fn event_count<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cause: Cause,
    ) -> Result<u8> {
        self.droop_idle()?;
        self.c
            .read_reg8(b, h, COUNT + cause as u8)
            .await
            .map_err(bus)
    }
    /// Forward comparator and count events to INTB. The parent must also enable [`crate::Source::Droop`].
    pub async fn droop_unmask<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        enabled: u8,
    ) -> Result<()> {
        self.droop_idle()?;
        self.c.write_reg8(b, h, MASK, !enabled).await.map_err(bus)?;
        self.verify(b, h, MASK, u8::MAX, !enabled).await
    }
    /// Snapshot all comparator and count latches, including masked sources.
    pub async fn droop_pending<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        self.running()?;
        self.c.read_reg8(b, h, INT).await.map_err(bus)
    }
    /// Clear only handled bits from the snapshot, then acknowledge the parent.
    pub async fn droop_ack<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        handled: u8,
    ) -> Result<()> {
        self.droop_idle()?;
        self.c.write_reg8(b, h, INT, handled).await.map_err(bus)
    }
}
