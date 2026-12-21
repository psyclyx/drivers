//! Battery limits for the Google charge manager.
//!
//! Attach a [`MultiStep`] to one pack, supply its temperature, voltage
//! and cycle tables, and call [`MultiStep::apply`] before path selection.
//! Each request starts with independent source and pack ceilings. The
//! battery policy can only lower them. Keep hardware protection active.
//! The caller programs any primary charger termination current separately.
//!
//! linux: google_battery.c msc_logic, msc_logic_irdrop,
//! msc_logic_soft_jeita and google_charger.c chg_work_batt_roundtrip.
use crate::{Invalid, Reading, Request, Result};
use core::time::Duration;
use profile::Profile;
mod age;
pub mod defender;
pub mod health;
pub mod sensors;
pub mod ttf;
pub use age::{Aging, Fade, Method};
mod profile;
mod step;
pub use profile::{Config, Table, Timeouts};

/// Highest power rating observed on the current adapter. For estimates
/// only. Always use the live contract for charger and converter limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Adapter {
    /// Units of 100 mV.
    pub voltage: u8,
    /// Units of 100 mA.
    pub amperage: u8,
}
impl Adapter {
    /// Retain the first point with the largest quantized power. Reset to
    /// default on disconnect. linux: google_charger.c UPDATE_ADAPTER_POWER.
    pub fn observe(&mut self, rating: charger::Point) -> Result<()> {
        let voltage = u8::try_from(rating.uv / 100_000).map_err(|_| Invalid::Request)?;
        let amperage = u8::try_from(rating.ua / 100_000).map_err(|_| Invalid::Request)?;
        if u16::from(voltage) * u16::from(amperage)
            > u16::from(self.voltage) * u16::from(self.amperage)
        {
            *self = Self { voltage, amperage };
        }
        Ok(())
    }
}

/// Charge type decoded from the active charger.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Precharge.
    Trickle,
    /// Fast charge.
    Fast,
    /// Constant voltage.
    Taper,
    /// No specific type.
    Other,
}

/// Charger status paired with a fresh pack reading.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Feedback {
    /// Reported charge type.
    pub mode: Mode,
    /// Voltage at the charger, in mV. Zero means unavailable.
    pub charger_mv: u16,
    /// A direct converter is active.
    pub direct: bool,
}

/// Charge table state after applying one observation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// Initial sample or change of temperature band.
    Seed,
    /// Reselect the tier while the pack supplies current.
    Discharge,
    /// A zero current entry prevents charging.
    Disabled,
    /// Fast charge in the last active tier.
    Fast,
    /// The last active tier has not reached constant voltage.
    Other,
    /// Taper in the last active tier.
    Last,
    /// Allow the last change to settle.
    Wait,
    /// Current exceeds the next tier limit.
    Reset,
    /// Confirm low enough current for a tier switch.
    Confirm,
    /// Reevaluate the voltage tier after confirmation.
    Next,
    /// Reached the end of the charge curve.
    Done,
}

/// Voltage correction made before evaluating the tier switch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Adjustment {
    /// Immediate voltage tier change.
    Switch,
    /// Hold off correction for twice the usual time.
    Over,
    /// Drop a voltage step after overshoot.
    Pullback,
    /// Match the voltage drop during fast charge.
    Fast,
    /// Wait for the charger to reach constant voltage.
    Other,
    /// Wait after overshoot.
    Delay,
    /// At target or without correction feedback.
    Steady,
    /// Close to a tier switch.
    Counting,
    /// Increase by one voltage step.
    Raise,
}

/// The pack's own limits before clipping to source and system ceilings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vote {
    /// Selected temperature band.
    pub band: usize,
    /// Selected voltage tier.
    pub tier: usize,
    /// Last tier with a nonzero rate in this band.
    pub last: bool,
    /// Maximum charging current in microamps. Zero disables charging.
    pub charge_ua: u32,
    /// Requested float voltage in microvolts.
    pub float_uv: u32,
    /// Primary charger termination current in mA when supplied.
    pub topoff_ma: Option<u16>,
    /// Schedule the next fresh reading within this interval.
    pub interval: Duration,
    /// Charge table transition.
    pub step: Step,
    /// In-tier correction, when used.
    pub adjustment: Option<Adjustment>,
}

/// One pack and charging session. Reattach for a new pack, effective
/// capacity or cycle group. Use [`Self::reset`] on disconnect.
#[derive(Debug)]
pub struct MultiStep<'a> {
    profile: Profile<'a>,
    position: Option<step::Position>,
    last: Option<(Reading, Option<Vote>)>,
}
impl<'a> MultiStep<'a> {
    /// Validate the tables and select a cycle group. Supply the effective
    /// capacity in mAh as selected by the owner of the pack history.
    pub fn new(table: Table<'a>, cfg: Config, capacity_mah: u16, cycles: u32) -> Result<Self> {
        Ok(Self {
            profile: Profile::new(table, cfg, capacity_mah, cycles)?,
            position: None,
            last: None,
        })
    }
    /// Forget the active tier, counters and last observation.
    pub const fn reset(&mut self) {
        self.position = None;
        self.last = None;
    }

    /// Apply a single observation to both goals. Missing and out-of-range
    /// readings disable charge and return `None`. Repeated timestamps reuse
    /// the original vote on retry. Changed data at the same timestamp, a
    /// reversed timestamp or a zero voltage disables charge and returns an
    /// error. Report a disconnect even if power returns between calls.
    pub fn apply(&mut self, request: &mut Request, feedback: Feedback) -> Result<Option<Vote>> {
        let result = match request.reading {
            Some(r) if request.usb.is_some() || request.wireless.is_some() => {
                self.sample(r, feedback)
            }
            _ => {
                self.reset();
                Ok(None)
            }
        };
        let vote = result.as_ref().ok().copied().flatten();
        for goal in [&mut request.usb, &mut request.wireless]
            .into_iter()
            .flatten()
        {
            if let Some(v) = vote {
                goal.charge_ua = goal.charge_ua.min(v.charge_ua);
                goal.float_uv = goal.float_uv.min(v.float_uv);
            } else {
                goal.charge_ua = 0;
            }
        }
        result
    }
    fn sample(&mut self, r: Reading, feedback: Feedback) -> Result<Option<Vote>> {
        if r.pack.voltage_uv == 0 {
            return Err(Invalid::Request.into());
        }
        if let Some((old, vote)) = self.last {
            if old.at == r.at && old.pack == r.pack {
                return Ok(vote);
            }
            if r.at <= old.at {
                return Err(Invalid::Request.into());
            }
        }
        let p = self.profile;
        let vote = if let Some(band) = p.band(r.pack.temperature_mc) {
            let (next, vote) = step::advance(p, self.position, r.pack, band, feedback);
            self.position = Some(next);
            Some(vote)
        } else {
            self.position = None;
            None
        };
        self.last = Some((r, vote));
        Ok(vote)
    }
}

#[cfg(kani)]
mod proofs {
    use super::{Config, MultiStep, Table};
    const TABLE: Table = Table {
        temperatures_mc: &[-5_000, 10_000, 40_000],
        voltages_uv: &[4_000_000, 4_200_000, 4_400_000],
        rates: &[50, 0, 0, 100, 100, 50],
        topoff_ma: &[],
        cycles: &[],
    };

    #[kani::proof]
    #[kani::unwind(9)]
    fn tiers() {
        let p = MultiStep::new(TABLE, Config::LINUX, 4000, 0)
            .unwrap()
            .profile;
        let uv: u32 = kani::any();
        let mc: i32 = kani::any();
        let band = p.band(mc);
        assert_eq!(band.is_some(), (-5_000..40_000).contains(&mc));
        if let Some(i) = band {
            assert_eq!(i, usize::from(mc >= 10_000));
            let expected = if uv > 4_125_000 {
                2
            } else if uv > 3_925_000 || i == 1 {
                1
            } else {
                0
            };
            assert_eq!(p.seed(uv, i), expected);
            assert_eq!(p.last(i), if i == 1 { 2 } else { 0 });
        }
    }
}
