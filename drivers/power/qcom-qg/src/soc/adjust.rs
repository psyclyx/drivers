//! Linux TCSS, FVSS and BASS. Current is positive on discharge.
//! linux: drivers/power/supply/qcom/qg-soc.c, qg-profile-lib.c.
use super::{Config, Estimate, Health, Power, Status, Taper, Voltage};

// Coordinates are sensor readings or basis points. The ordinate is at
// most 10,000. Widen before subtracting or multiplying so even a full
// ADC excursion across a steep taper is representable.
fn interpolate(y0: u16, x0: u32, y1: u16, x1: u32, x: u32, limit: u16) -> u16 {
    if y0 == y1 || x == x0 {
        return y0;
    }
    if x0 == x1 || x == x1 {
        return y1;
    }
    let dy = i64::from(y1) - i64::from(y0);
    let dx = i64::from(x1) - i64::from(x0);
    let value = i64::from(y0) + dy * (i64::from(x) - i64::from(x0)) / dx;
    value.clamp(0, i64::from(limit)).unsigned_abs() as u16
}

#[derive(Debug, Clone, Copy)]
struct Tail {
    start_bp: u16,
    start_ua: u32,
    previous_ua: u32,
}
impl Tail {
    // Use magnitudes. During taper the reported charging current can
    // decrease by at most ten percent per observation.
    fn adjust(&mut self, system: u16, current: u32, term: u32) -> u16 {
        let last = self.previous_ua;
        self.previous_ua = last.min(current.max(last - last / 10)).max(term);
        let estimate = interpolate(
            self.start_bp,
            self.start_ua,
            10_000,
            term,
            self.previous_ua,
            10_000,
        );
        let weight = u32::from(interpolate(
            1,
            self.start_bp.into(),
            10_000,
            10_000,
            estimate.into(),
            10_000,
        ));
        let sum = u32::from(estimate) * weight + u32::from(system) * (10_000 - weight);
        ((sum + 5000) / 10_000) as u16
    }
}

/// Hysteresis and entry samples belong to one battery.
#[derive(Debug, Default, Clone, Copy)]
pub(super) struct Adjust {
    previous: u8,
    armed: bool,
    tail: Option<Tail>,
    tapered: u16,
    low: Option<(u32, u8)>,
    discharge: Option<u16>,
}
impl Adjust {
    pub(super) fn new(previous: u8) -> Self {
        Self {
            previous,
            ..Self::default()
        }
    }
    pub(super) fn low(&self) -> bool {
        self.low.is_some()
    }

    fn taper(&mut self, opt: Option<Taper>, power: Power, e: Estimate) -> u16 {
        let system = e.system_bp;
        let Some(t) = opt.filter(|t| {
            system >= t.entry_bp
                && (system < 10_000 || self.tapered < 10_000)
                && power.health != Health::Derated
                && e.sample.current_ua < 0
        }) else {
            self.armed = false;
            self.tail = None;
            return system;
        };
        if !self.armed {
            self.armed = true;
            return system;
        }
        let current = e.sample.current_ua.unsigned_abs();
        if self.tail.is_none() {
            self.tapered = system;
        }
        if power.limited {
            self.armed = false;
            self.tail = None;
            return self.tapered.max(system);
        }
        let tail = self.tail.get_or_insert(Tail {
            start_bp: system,
            start_ua: current.max(t.termination_ua),
            previous_ua: current,
        });
        self.tapered = tail.adjust(system, current, t.termination_ua);
        self.tapered
    }

    fn voltage(
        &mut self,
        opt: Option<Voltage>,
        cutoff: u32,
        power: Power,
        uv: u32,
        system: u8,
    ) -> u8 {
        let Some(v) = opt.filter(|v| power.status != Status::Charging && uv <= v.entry_uv) else {
            self.low = None;
            return system;
        };
        let (start, percent) = self
            .low
            .filter(|(base, _)| uv <= *base)
            .unwrap_or((uv.max(cutoff), system));
        self.low = Some((start, percent));
        let voltage = interpolate(percent.into(), start, 0, cutoff, uv, 100);
        let weight = if v.blend {
            interpolate(100, percent.into(), 0, 0, system.into(), 100)
        } else {
            0
        };
        ((voltage * (100 - weight) + u16::from(system) * weight) / 100) as u8
    }

    fn discharge(&mut self, e: Estimate, display: u8, system: u8) -> u8 {
        let Some(raw) = e.battery_bp.filter(|_| {
            !self.low() && system.saturating_sub(display) >= 2 && e.sample.current_ua > 0
        }) else {
            self.discharge = None;
            return system;
        };
        if self.discharge.get_or_insert(raw).saturating_sub(raw) >= 100 {
            self.discharge = None;
            display.saturating_sub(1)
        } else {
            system
        }
    }

    pub(super) fn target(&mut self, cfg: &Config, display: u8, power: Power, e: Estimate) -> u8 {
        let adjusted = self.taper(cfg.taper, power, e);
        let percent = round(adjusted, self.previous);
        let mut next = self.voltage(
            cfg.voltage,
            cfg.cutoff_uv,
            power,
            e.sample.voltage_uv,
            percent,
        );
        if cfg.discharge {
            next = self.discharge(e, display, next);
        }
        if next == 0 && e.average_uv.is_some_and(|uv| uv >= cfg.cutoff_uv + 50_000) {
            next = 1;
        }
        self.previous = next;
        next
    }
}

// Preserve the previous full indication at 99% but never round into it.
pub(super) const fn round(bp: u16, last: u8) -> u8 {
    match bp {
        10_000.. => 100,
        9900..=9999 if last == 100 => 100,
        9900..=9999 => 99,
        _ => ((bp + 50) / 100) as u8,
    }
}
