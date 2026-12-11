//! The RTC: configuration from the peripheral id, probe, time and alarm
//! access for the ARM and ST variants, the interrupt handler.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Config::for_amba`] | `amba_lookup` over `pl031_ids[]` |
//! | [`Rtc::new`] | `pl031_probe` up to its first write |
//! | [`Rtc::probe`] | the rest of `pl031_probe`: `CR`, the ST weekday fix |
//! | [`Rtc::read_time`] / [`Rtc::set_time`] | `pl031_read_time` / `pl031_set_time`, `pl031_stv2_read_time` / `pl031_stv2_set_time` |
//! | [`Rtc::read_alarm`] / [`Rtc::set_alarm`] | `pl031_read_alarm` / `pl031_set_alarm` and the `stv2` pair |
//! | [`Rtc::alarm_irq_enable`] | `pl031_alarm_irq_enable` |
//! | [`Rtc::handle_irq`] | `pl031_interrupt` |

use pure_hw::{AmbaId, Mmio};

use crate::error::{Error, Invalid, Result, Unsupported};
use crate::quirks::{self, Variant, Vendor};
use crate::regs::{self, Cr, Irq};
use crate::wire::stv2::{Stv2, Stv2Time, reset_fix};
use crate::wire::time::DateTime;

/// Caller-supplied configuration: the `pl031_ids` row and whether the
/// cell has an interrupt line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The peripheral id matched.
    pub id: AmbaId,
    /// The vendor data for it.
    pub vendor: Vendor,
    /// The cell's interrupt is wired (`adev->irq[0] != 0`); without it the
    /// alarm feature is unavailable.
    pub has_irq: bool,
}

impl Config {
    /// The configuration for a peripheral id, `None` if `rtc-pl031` would
    /// not bind it.
    #[must_use]
    pub fn for_amba(id: AmbaId) -> Option<Self> {
        quirks::vendor_for(id).map(|vendor| Self {
            id,
            vendor,
            has_irq: true,
        })
    }
    /// [`for_amba`](Self::for_amba) with the id read from the cell's
    /// `PeriphID` registers; `None` also when the page is not a PrimeCell.
    pub fn for_regs<M: Mmio + ?Sized>(regs: &M) -> Option<Self> {
        Self::for_amba(AmbaId::read_from(regs)?)
    }
}

/// An alarm as `struct rtc_wkalrm` reports it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Alarm {
    /// The programmed time.
    pub time: DateTime,
    /// `IMSC.AI`: the alarm interrupt is enabled.
    pub enabled: bool,
    /// `RIS.AI`: the alarm has fired and not been acknowledged.
    pub pending: bool,
}

/// The real-time clock.
pub struct Rtc<M: Mmio> {
    regs: M,
    cfg: Config,
}

impl<M: Mmio> Rtc<M> {
    /// Attach: read `CR` to check the cell answers. Writes nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let cr: Cr = regs.read(regs::CR);
        if cr.is_all_ones() {
            return Err(Error::ControllerGone);
        }
        Ok(Self { regs, cfg })
    }

    /// The register handle.
    pub fn regs(&self) -> &M {
        &self.regs
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The variant.
    #[must_use]
    pub const fn variant(&self) -> Variant {
        self.cfg.vendor.variant
    }
    /// `(range_min, range_max)` in seconds since the epoch.
    #[must_use]
    pub const fn range(&self) -> (i64, i64) {
        (self.cfg.vendor.range_min, self.cfg.vendor.range_max)
    }

    /// The rest of `pl031_probe`: start the counter (`CR.EN`, or `CR.CWEN`
    /// on the ST clockwatch variants) and, on the ST silicon whose reset
    /// value mislabels 2000-01-01's weekday, correct it. Returns whether
    /// the fix was applied.
    pub fn probe(&self) -> bool {
        let cr: Cr = self.regs.read(regs::CR);
        let cr = if self.cfg.vendor.clockwatch {
            cr.with(Cr::CWEN, 1)
        } else {
            cr.with(Cr::EN, 1)
        };
        self.regs.write(regs::CR, cr);
        if self.cfg.vendor.st_weekday {
            let ydr = self.regs.read(regs::YDR);
            let dr = self.regs.read(regs::DR);
            if reset_fix::needs_fix(ydr, dr) {
                self.regs.write(regs::YLR, reset_fix::YEAR);
                self.regs.write(regs::LR, reset_fix::fixed(dr));
                return true;
            }
        }
        false
    }

    /// Is the counter enabled (`CR.EN`, or `CR.CWEN` on clockwatch variants)?
    pub fn is_enabled(&self) -> bool {
        let cr: Cr = self.regs.read(regs::CR);
        if self.cfg.vendor.clockwatch {
            cr.is_set(Cr::CWEN)
        } else {
            cr.is_set(Cr::EN)
        }
    }

    /// The raw `DR` word: seconds on ARM/ST v1, the packed date on ST v2.
    #[inline]
    pub fn read_counter(&self) -> u32 {
        self.regs.read(regs::DR)
    }

    /// `pl031_read_time` / `pl031_stv2_read_time`.
    pub fn read_time(&self) -> DateTime {
        match self.variant() {
            Variant::Arm | Variant::StV1 => {
                DateTime::from_secs(i64::from(self.regs.read(regs::DR)))
            }
            Variant::StV2 => {
                let st = Stv2Time {
                    time: Stv2(self.regs.read(regs::DR)),
                    bcd_year: self.regs.read(regs::YDR),
                };
                st.decode().0
            }
        }
    }

    /// `pl031_set_time` / `pl031_stv2_set_time`: write `LR` (and `YLR` on
    /// ST v2, year first as Linux does). Rejects an invalid date or one
    /// outside the variant's range (`rtc_valid_tm`, `rtc_valid_range`).
    pub fn set_time(&self, tm: &DateTime) -> Result<()> {
        let secs = self.check(tm)?;
        match self.variant() {
            Variant::Arm | Variant::StV1 => self.regs.write(regs::LR, secs.cast_unsigned() as u32),
            Variant::StV2 => {
                let st = Stv2Time::encode(tm, None)?;
                self.regs.write(regs::YLR, st.bcd_year);
                self.regs.write(regs::LR, st.time.0);
            }
        }
        Ok(())
    }

    /// `pl031_read_alarm` / `pl031_stv2_read_alarm`.
    pub fn read_alarm(&self) -> Alarm {
        let time = match self.variant() {
            Variant::Arm | Variant::StV1 => {
                DateTime::from_secs(i64::from(self.regs.read(regs::MR)))
            }
            Variant::StV2 => {
                let st = Stv2Time {
                    time: Stv2(self.regs.read(regs::MR)),
                    bcd_year: self.regs.read(regs::YMR),
                };
                st.decode().0
            }
        };
        let ris: Irq = self.regs.read(regs::RIS);
        let imsc: Irq = self.regs.read(regs::IMSC);
        Alarm {
            time,
            enabled: imsc.is_set(Irq::AI),
            pending: ris.is_set(Irq::AI),
        }
    }

    /// `pl031_set_alarm` / `pl031_stv2_set_alarm`: program `MR` (and `YMR`
    /// on ST v2), then enable or disable the alarm interrupt.
    pub fn set_alarm(&self, tm: &DateTime, enabled: bool) -> Result<()> {
        let secs = self.check(tm)?;
        match self.variant() {
            Variant::Arm | Variant::StV1 => self.regs.write(regs::MR, secs.cast_unsigned() as u32),
            Variant::StV2 => {
                let st = Stv2Time::encode(tm, None)?;
                self.regs.write(regs::YMR, st.bcd_year);
                self.regs.write(regs::MR, st.time.0);
            }
        }
        self.alarm_irq_enable(enabled)
    }

    /// `pl031_alarm_irq_enable`: acknowledge any pending alarm (`ICR.AI`),
    /// then set or clear `IMSC.AI`. Fails with `Unsupported::NoAlarm`
    /// when the configuration says there is no interrupt line.
    pub fn alarm_irq_enable(&self, enabled: bool) -> Result<()> {
        if !self.cfg.has_irq {
            return Err(Unsupported::NoAlarm.into());
        }
        self.regs.write(regs::ICR, Irq(0).with(Irq::AI, 1));
        let imsc: Irq = self.regs.read(regs::IMSC);
        let imsc = if enabled {
            imsc.with(Irq::AI, 1)
        } else {
            imsc.without(Irq::AI)
        };
        self.regs.write(regs::IMSC, imsc);
        Ok(())
    }

    /// `pl031_interrupt`: if `MIS.AI` is set, clear it and report `true`
    /// (`RTC_AF | RTC_IRQF`); `false` is `IRQ_NONE`.
    #[inline]
    pub fn handle_irq(&self) -> bool {
        let mis: Irq = self.regs.read(regs::MIS);
        if mis.is_set(Irq::AI) {
            self.regs.write(regs::ICR, Irq(0).with(Irq::AI, 1));
            true
        } else {
            false
        }
    }

    /// Is the alarm interrupt asserted (`MIS.AI`)?
    #[inline]
    pub fn irq_pending(&self) -> bool {
        let mis: Irq = self.regs.read(regs::MIS);
        mis.is_set(Irq::AI)
    }

    fn check(&self, tm: &DateTime) -> Result<i64> {
        if !tm.is_valid() {
            return Err(Invalid::Date.into());
        }
        let secs = tm.to_secs();
        let (min, max) = self.range();
        if secs < min || secs > max {
            return Err(Invalid::OutOfRange { secs, min, max }.into());
        }
        Ok(secs)
    }

    /// Give the register handle back.
    pub fn into_regs(self) -> M {
        self.regs
    }
}
