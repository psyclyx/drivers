//! Voltage regulation, overshoot handling and tier confirmation.
use super::{Adjustment, Feedback, Mode, Profile, Step, Vote};
use charger::Pack;
use core::time::Duration;

#[derive(Clone, Copy, Debug)]
pub(super) struct Position {
    band: usize,
    tier: usize,
    float: u32,
    wait: u8,
    over: u16,
    count: u8,
    done: bool,
}

impl Position {
    fn seed(p: Profile<'_>, band: usize, uv: u32) -> Self {
        let tier = p.seed(uv, band);
        Self {
            band,
            tier,
            float: p.voltage(tier),
            wait: p.cfg.debounce,
            over: 0,
            count: 0,
            done: false,
        }
    }

    // linux: msc_logic_irdrop. Direct converters that compensate wire
    // loss retain the previous target when the measured drop shrinks.
    fn compensate(
        &mut self,
        p: Profile<'_>,
        pack: Pack,
        feedback: Feedback,
        interval: &mut Duration,
    ) -> Adjustment {
        let c = p.cfg;
        let tier = p.voltage(self.tier);
        let cc = p.current(self.band, self.tier);
        let direct = c
            .direct_uv_per_ma
            .filter(|_| feedback.direct)
            .map(|ratio| (ratio, cc));
        let charger = if feedback.direct && direct.is_none() {
            0
        } else {
            u32::from(feedback.charger_mv) * 1000
        };
        let uv = pack.voltage_uv;
        let step = c.voltage_step_uv;
        let fast = c.timeouts.constant_voltage;
        if uv.saturating_sub(tier) > c.over_uv {
            let target = self.float.saturating_sub(step);
            let reduced = p.compensate(self.tier, u64::from(target), direct).max(tier);
            *interval = fast;
            self.over = u16::from(c.over_count);
            self.wait = 0;
            if self.count > 0 || charger == 0 {
                self.float = reduced;
                return Adjustment::Switch;
            }
            if pack.current_ua == i64::from(cc) {
                self.float = reduced;
                self.over *= 2;
                return Adjustment::Over;
            }
            if direct.is_none() {
                self.float = reduced;
            }
            return Adjustment::Pullback;
        }
        let below = tier.saturating_sub(uv);
        match feedback.mode {
            Mode::Fast => {
                let mut target = self.float;
                if charger == 0 {
                    target = tier;
                } else if charger > uv {
                    target =
                        p.compensate(self.tier, u64::from(tier) + u64::from(charger - uv), direct);
                }
                self.float = if direct.is_some() {
                    target.max(self.float)
                } else {
                    target
                };
                self.wait = self.wait.max(1);
                Adjustment::Fast
            }
            Mode::Trickle => {
                self.wait = self.wait.max(1);
                Adjustment::Other
            }
            Mode::Other => {
                if uv > tier.saturating_sub(c.accuracy_uv) {
                    *interval = fast;
                    self.wait = 0;
                } else {
                    self.wait = 1;
                }
                Adjustment::Other
            }
            Mode::Taper if self.over > 0 => {
                self.over -= 1;
                *interval = fast;
                Adjustment::Delay
            }
            Mode::Taper if uv > tier || below < c.accuracy_uv => {
                *interval = fast;
                Adjustment::Steady
            }
            Mode::Taper if self.count >= c.switch_count - 1 => {
                *interval = fast;
                Adjustment::Counting
            }
            Mode::Taper if charger != 0 => {
                self.float =
                    p.compensate(self.tier, u64::from(self.float) + u64::from(step), direct);
                *interval = fast;
                self.wait = c.debounce;
                Adjustment::Raise
            }
            Mode::Taper => Adjustment::Steady,
        }
    }

    fn confirm(&mut self, p: Profile<'_>, pack: Pack, mode: Mode) -> Step {
        let next = p.current(self.band, self.tier + 1);
        let above = pack.current_ua > i64::from(next);
        if self.wait > 0 {
            self.wait -= 1;
            if above {
                self.count = 0;
            }
            Step::Wait
        } else if next != 0 && above {
            self.count = 0;
            Step::Reset
        } else if next == 0 && mode == Mode::Taper && pack.temperature_mc >= p.cfg.finish_mc {
            Step::Done
        } else if self.count >= p.cfg.switch_count {
            Step::Next
        } else {
            self.count += 1;
            Step::Confirm
        }
    }
}

pub(super) fn advance(
    p: Profile<'_>,
    previous: Option<Position>,
    pack: Pack,
    band: usize,
    feedback: Feedback,
) -> (Position, Vote) {
    let uv = pack.voltage_uv;
    let last = p.last(band);
    let mut interval = p.cfg.timeouts.update;
    let mut adjustment = None;
    let mut next;
    let step;
    if let Some(mut pos) = previous.filter(|old| old.band == band) {
        let mut change = false;
        step = if pos.done {
            if p.voltage(pos.tier).saturating_sub(uv) > 200_000 {
                Step::Discharge
            } else {
                Step::Done
            }
        } else if pack.current_ua < 0 {
            change = pos.tier != p.seed(uv, band);
            Step::Discharge
        } else if pos.tier > last || p.current(band, pos.tier) == 0 {
            // A row may end with several disabled cells. Never index
            // a next tier outside the row.
            change = pos.tier != p.seed(uv, band);
            Step::Disabled
        } else if pos.tier == last {
            match feedback.mode {
                Mode::Taper => Step::Last,
                Mode::Fast => Step::Fast,
                _ => Step::Other,
            }
        } else {
            let a = pos.compensate(p, pack, feedback, &mut interval);
            adjustment = Some(a);
            let result = pos.confirm(p, pack, feedback.mode);
            change = a == Adjustment::Switch || matches!(result, Step::Done | Step::Next);
            result
        };
        next = if change {
            Position {
                wait: pos.wait,
                ..Position::seed(p, band, uv)
            }
        } else {
            pos
        };
    } else {
        next = Position::seed(p, band, uv);
        if let Some(old) = previous.filter(|old| old.count > 0) {
            next.wait = old.wait;
        }
        step = Step::Seed;
    }
    next.done = step == Step::Done;
    let v = Vote {
        band,
        tier: next.tier,
        step,
        adjustment,
        interval,
        last: next.tier == last,
        charge_ua: p.current(band, next.tier),
        float_uv: next.float,
        topoff_ma: p.topoff(band),
    };
    (next, v)
}
