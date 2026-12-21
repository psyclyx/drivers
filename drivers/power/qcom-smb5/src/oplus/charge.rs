//! Voltage hysteresis, taper and parallel charger debounce.
//! linux: oplus_chg_check_vbatt_higher_than_4180mv,
//! oplus_chg_vfloat_over_check, oplus_chg_check_sw_full,
//! oplus_chg_check_hw_full, oplus_chg_check_rechg_status,
//! oplus_chg_dual_charger_config.
use super::{Band, Feedback, Observation, Profile, Source, Zone};
use charger::secondary::Role;

pub(super) struct Charge {
    // These three counters are specific to the selected thermal band.
    high: bool,
    voltage_count: u8,
    overshoot: u8,
    reduction_mv: u16,
    taper: u8,
    over: u8,
    recharge: u8,
    split: u8,
    parallel: bool,
    full: bool,
}

impl Charge {
    pub(super) const NEW: Self = Self {
        high: false,
        voltage_count: 0,
        overshoot: 0,
        reduction_mv: 0,
        taper: 0,
        over: 0,
        recharge: 0,
        split: 0,
        parallel: false,
        full: false,
    };

    pub(super) fn full(&self) -> bool {
        self.full
    }
    pub(super) fn high(&self) -> bool {
        self.high
    }
    pub(super) fn reduction_mv(&self) -> u16 {
        self.reduction_mv
    }

    pub(super) fn clear_counts(&mut self) {
        self.voltage_count = 0;
        self.overshoot = 0;
        self.taper = 0;
        self.over = 0;
        self.recharge = 0;
        self.split = 0;
    }

    pub(super) fn transition(&mut self) {
        self.clear_counts();
        self.reduction_mv = 0;
        self.high = false;
    }

    pub(super) fn voltage(&mut self, p: &Profile, band: Band, mv: u32) {
        // Observations in the dead band retain the prior count. A high
        // reading while reduced cancels progress towards restoration.
        if self.high && mv > 4180 {
            self.voltage_count = 0;
        } else if (!self.high && mv > 4180) || (self.high && mv < 4000) {
            self.voltage_count += 1;
            if self.voltage_count >= 3 {
                self.voltage_count = 0;
                self.high = !self.high;
            }
        }
        if !self.full && mv >= u32::from(band.over_mv) {
            self.overshoot += 1;
            if self.overshoot >= 3 {
                self.overshoot = 0;
                self.reduction_mv = self.reduction_mv.saturating_add(p.step_mv);
            }
        } else {
            self.overshoot = 0;
        }
    }

    pub(super) fn termination(&mut self, p: &Profile, zone: Zone, s: &Observation, done: bool) {
        let band = p.bands[zone as usize];
        let mv = s.pack.voltage_uv / 1000;
        if self.full {
            let resume = match zone {
                Zone::Cold => band.float_mv - 300,
                Zone::LittleCold => band.float_mv - 200,
                _ => band.float_mv.min(p.bands[Zone::Normal as usize].float_mv) - p.recharge_mv,
            };
            if mv <= u32::from(resume) && !s.activity.inhibit_recharge {
                self.recharge += 1;
                if self.recharge >= 6 {
                    self.full = false;
                    // The voter restarts with the nominal target after
                    // six confirmed low samples.
                    self.reduction_mv = 0;
                    self.recharge = 0;
                }
            } else {
                self.recharge = 0;
            }
            return;
        }
        // QG exports positive current while charging. The original
        // worker compares signed gauge readings in whole mA.
        let ma = s.pack.current_ua / 1000;
        if mv > u32::from(band.full_mv) && ma <= i64::from(p.termination_ma) {
            self.taper += 1;
        } else {
            self.taper = 0;
        }
        let margin = p.full_margin_mv[usize::from(zone != Zone::Normal)];
        if mv >= u32::from(band.float_mv) + u32::from(margin) {
            self.over += 1;
        } else {
            self.over = 0;
        }
        if done || self.over >= 4 || self.taper >= if ma > 0 { 6 } else { 11 } {
            self.full = true;
            self.clear_counts();
        }
    }

    pub(super) fn split(
        &mut self,
        p: &Profile,
        s: &Observation,
        source: Source,
        feedback: Feedback,
        ma: u16,
    ) -> bool {
        let Some(v) = p.parallel else { return false };
        let active = feedback.secondary == Some(Role::Parallel);
        if !matches!(source, Source::Pd | Source::Qc)
            || feedback.limited
            || feedback.secondary.is_some_and(|r| r != Role::Parallel)
            || ma <= v.disable_ma
        {
            self.split = 0;
            self.parallel = false;
            return false;
        }
        if self.parallel != active {
            self.split = 0;
            self.parallel = active;
        }
        let current = s.pack.current_ua / 1000;
        let changed = if active {
            current > 0 && current < i64::from(v.disable_ma)
        } else {
            ma > v.enable_ma && current > i64::from(v.enable_ma)
        };
        if changed {
            self.split += 1;
            if self.split >= 3 {
                self.split = 0;
                self.parallel = !active;
            }
        } else {
            self.split = 0;
        }
        self.parallel
    }
}
