//! The RTC: configuration from the peripheral id, probe, time and alarm
//! access for the ARM and ST variants, the interrupt handler.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Config::for_amba`] | `amba_lookup` over `pl031_ids[]` |
//! | [`Config::for_amba_regs`] | `amba_read_periphid` (`drivers/amba/bus.c`), then the row above |
//! | [`Controller::new`] | `pl031_probe` up to its first write |
//! | [`Controller::enable`] | the rest of `pl031_probe`: `CR`, the ST weekday fix |
//! | [`Controller::read_time`] / [`Controller::set_time`] | `pl031_read_time` / `pl031_set_time`, `pl031_stv2_read_time` / `pl031_stv2_set_time` |
//! | [`Controller::read_alarm`] / [`Controller::set_alarm`] | `pl031_read_alarm` / `pl031_set_alarm` and the `stv2` pair |
//! | [`Controller::alarm_irq_enable`] | `pl031_alarm_irq_enable` |
//! | [`Controller::take_irq`] | `pl031_interrupt` |

use hw::{AmbaId, Mmio, NotAmba};

use crate::error::{Error, Invalid, Result, Unsupported};
use crate::quirks::{self, Variant, Vendor};
use crate::regs::{self, Cr, Irq};
use crate::wire::stv2::{Stv2, Stv2Time, reset_fix};
use rtc::RtcTime;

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
    /// Read the peripheral id from the cell's register page and look it
    /// up ([`AmbaId::identify`] + [`for_amba`](Self::for_amba)): the
    /// PeriphID path a probe without a firmware-supplied id takes.
    /// [`Error::Gone`] when an id register reads all ones (nothing answers
    /// there); [`Unsupported::NotPl031`] when the page is not a PrimeCell
    /// or the id is not in `pl031_ids[]`. Reads eight registers, writes
    /// nothing.
    // linux: amba_read_periphid() (drivers/amba/bus.c), amba_lookup()
    pub fn for_amba_regs<R: Mmio + ?Sized>(regs: &R) -> Result<Self> {
        match AmbaId::identify(regs) {
            Ok(id) => Self::for_amba(id).ok_or(Unsupported::NotPl031.into()),
            Err(NotAmba::Gone) => Err(Error::Gone),
            Err(NotAmba::NotPrimeCell { .. }) => Err(Unsupported::NotPl031.into()),
        }
    }
}

/// An alarm as `struct rtc_wkalrm` reports it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Alarm {
    /// The programmed time.
    pub time: RtcTime,
    /// `IMSC.AI`: the alarm interrupt is enabled.
    pub enabled: bool,
    /// `RIS.AI`: the alarm has fired and not been acknowledged.
    pub pending: bool,
}

/// The real-time clock.
#[derive(Debug, Clone)]
pub struct Controller<M: Mmio> {
    regs: M,
    cfg: Config,
}

impl<M: Mmio> Controller<M> {
    /// Attach: read `CR` to check the cell answers. Writes nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let cr: Cr = regs.read(regs::CR);
        if cr.is_all_ones() {
            return Err(Error::Gone);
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

    /// Configure: the rest of `pl031_probe`. Start the counter (`CR.EN`, or `CR.CWEN`
    /// on the ST clockwatch variants) and, on the ST silicon whose reset
    /// value mislabels 2000-01-01's weekday, correct it. Returns whether
    /// the fix was applied; [`Error::Gone`] when `CR` reads all ones (its
    /// reserved bits read zero on a live cell).
    pub fn enable(&self) -> Result<bool> {
        let cr = self.cr()?;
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
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// `CR`, or [`Error::Gone`] when it reads all ones.
    #[inline]
    fn cr(&self) -> Result<Cr> {
        let cr: Cr = self.regs.read(regs::CR);
        if cr.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(cr)
    }

    /// A time or alarm word that read all ones is a valid value (2106 on
    /// ARM, an impossible date on ST v2) and what a departed cell reads:
    /// confirm against `CR` before trusting it. Costs one read only on
    /// that value.
    #[inline]
    fn checked(&self, v: u32) -> Result<u32> {
        if v == u32::MAX {
            self.cr()?;
        }
        Ok(v)
    }

    /// Is the counter enabled (`CR.EN`, or `CR.CWEN` on clockwatch variants)?
    pub fn is_enabled(&self) -> Result<bool> {
        let cr = self.cr()?;
        Ok(if self.cfg.vendor.clockwatch {
            cr.is_set(Cr::CWEN)
        } else {
            cr.is_set(Cr::EN)
        })
    }

    /// The raw `DR` word: seconds on ARM/ST v1, the packed date on ST v2.
    #[inline]
    pub fn read_counter(&self) -> u32 {
        self.regs.read(regs::DR)
    }

    /// `pl031_read_time` / `pl031_stv2_read_time`. [`Error::Gone`] when
    /// `DR` reads all ones and so does `CR` (Linux returns the all-ones
    /// time: 2106-02-07 on ARM, month 15 on ST v2).
    #[inline]
    pub fn read_time(&self) -> Result<RtcTime> {
        let dr = self.checked(self.regs.read(regs::DR))?;
        Ok(match self.variant() {
            Variant::Arm | Variant::StV1 => RtcTime::from_secs(i64::from(dr)),
            Variant::StV2 => {
                let st = Stv2Time {
                    time: Stv2(dr),
                    bcd_year: self.checked(self.regs.read(regs::YDR))?,
                };
                st.decode().0
            }
        })
    }

    /// `pl031_set_time` / `pl031_stv2_set_time`: write `LR` (and `YLR` on
    /// ST v2, year first as Linux does). Rejects an invalid date or one
    /// outside the variant's range (`rtc_valid_tm`, `rtc_valid_range`).
    pub fn set_time(&self, tm: &RtcTime) -> Result<()> {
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

    /// `pl031_read_alarm` / `pl031_stv2_read_alarm`. [`Error::Gone`] as
    /// for [`read_time`](Self::read_time), or when `IMSC` or `RIS` reads
    /// all ones (their reserved bits read zero).
    pub fn read_alarm(&self) -> Result<Alarm> {
        let mr = self.checked(self.regs.read(regs::MR))?;
        let time = match self.variant() {
            Variant::Arm | Variant::StV1 => RtcTime::from_secs(i64::from(mr)),
            Variant::StV2 => {
                let st = Stv2Time {
                    time: Stv2(mr),
                    bcd_year: self.checked(self.regs.read(regs::YMR))?,
                };
                st.decode().0
            }
        };
        let ris: Irq = self.regs.read(regs::RIS);
        let imsc: Irq = self.regs.read(regs::IMSC);
        if ris.is_all_ones() || imsc.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(Alarm {
            time,
            enabled: imsc.is_set(Irq::AI),
            pending: ris.is_set(Irq::AI),
        })
    }

    /// `pl031_set_alarm` / `pl031_stv2_set_alarm`: program `MR` (and `YMR`
    /// on ST v2), then enable or disable the alarm interrupt.
    pub fn set_alarm(&self, tm: &RtcTime, enabled: bool) -> Result<()> {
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
        if imsc.is_all_ones() {
            return Err(Error::Gone);
        }
        let imsc = if enabled {
            imsc.with(Irq::AI, 1)
        } else {
            imsc.without(Irq::AI)
        };
        self.regs.write(regs::IMSC, imsc);
        Ok(())
    }

    /// `pl031_interrupt`, the read-and-acknowledge half: read `MIS` and,
    /// if the alarm is among the causes, clear it (`ICR.AI`). Returns the
    /// causes found; `Irq::AI` set is `RTC_AF | RTC_IRQF`, empty is
    /// `IRQ_NONE`. Sync, no logging, nothing to apply afterwards: the
    /// alarm state lives in the registers ([`read_alarm`](Self::read_alarm)).
    /// `MIS` all ones is a departed cell, not every cause at once: that is
    /// `IRQ_NONE` (empty), and nothing is written.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        let mis: Irq = self.regs.read(regs::MIS);
        if mis.is_all_ones() {
            return Irq(0);
        }
        if mis.is_set(Irq::AI) {
            self.regs.write(regs::ICR, Irq(0).with(Irq::AI, 1));
        }
        mis
    }

    /// The asserted causes (`MIS`) without acknowledging them.
    #[inline]
    pub fn irq_status(&self) -> Irq {
        self.regs.read(regs::MIS)
    }

    /// A handle for the interrupt context. The cell keeps all its state in
    /// its registers and every method takes `&self`, so the handle is the
    /// controller itself over a second register handle.
    #[must_use]
    pub fn irq_handle(&self) -> Self
    where
        M: Clone,
    {
        self.clone()
    }

    fn check(&self, tm: &RtcTime) -> Result<i64> {
        if !tm.is_valid() {
            return Err(Invalid::Date.into());
        }
        let secs = tm.to_secs();
        let (min, max) = self.range();
        if !in_range(secs, (min, max)) {
            return Err(Invalid::OutOfRange { secs, min, max }.into());
        }
        Ok(secs)
    }

    /// Give the register handle back.
    pub fn into_regs(self) -> M {
        self.regs
    }
}

/// `rtc_valid_range`: is `secs` within `(min, max)`, both ends included?
#[inline]
pub(crate) const fn in_range(secs: i64, (min, max): (i64, i64)) -> bool {
    min <= secs && secs <= max
}
