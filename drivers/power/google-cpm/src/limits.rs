//! Source selection and admissible direct charging conditions.
//! linux: gcpm_chg_select_by_demand, gcpm_chg_select_by_soc,
//! gcpm_chg_select_by_voltage and gcpm_pps_work.
use crate::{Backoff, Ceiling, Fault, Invalid, Level, Result, Taper};
use charger::{Cycle, Envelope, Input, Limits, Load, Pack, Point, Ratio, Route};
use core::time::Duration;
use hw::{
    Instant,
    time::{ms, s},
};

/// Alarm cadences and handoff bounds. The host must also service any
/// earlier watchdog, PPS renewal or device deadlines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Maximum interval between ordinary path checks.
    pub heartbeat: Duration,
    /// Wait for a USB adapter while charging on the fixed PDO.
    pub wired: Duration,
    /// Wait for authorization and discovery of wireless power.
    pub wireless: Duration,
    /// Maximum time for direct preset and enable, or orderly ramp down.
    pub handoff: Duration,
    /// Minimum interval from converter enable to the first feedback sample.
    pub start: Duration,
}
impl Timeouts {
    /// linux: DC_RUN_DELAY_MS, PPS_ACTIVE_USB_TIMEOUT_S,
    /// PPS_ACTIVE_WLC_TIMEOUT_S, PPS_READY_DELTA_TIMEOUT_S and
    /// DC_ENABLE_DELAY_MS.
    pub const LINUX: Self = Self {
        heartbeat: s(9),
        wired: s(25),
        wireless: s(500),
        handoff: s(10),
        start: ms(500),
    };
    pub(crate) const fn discovery(self, i: Input) -> Duration {
        match i {
            Input::Usb => self.wired,
            Input::Wireless => self.wireless,
        }
    }
}
pub(crate) const fn duration(d: Duration) -> bool {
    !d.is_zero() && d.as_nanos() <= u64::MAX as u128
}
pub(crate) fn alarm(now: Instant, d: Duration) -> Result<Instant> {
    alarm_ns(now, d.as_nanos())
}
pub(crate) fn alarm_ns(now: Instant, ns: u128) -> Result<Instant> {
    let n = u64::try_from(ns).map_err(|_| Fault::Clock)?;
    if n == 0 {
        return Err(Fault::Clock.into());
    }
    Ok(Instant::from_nanos(
        now.as_nanos().checked_add(n).ok_or(Fault::Clock)?,
    ))
}
/// Direct charge thresholds, in battery units. The entry window is
/// narrower than or equal to the running window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Thresholds {
    /// Minimum operating cell voltage.
    pub low_uv: u32,
    /// Minimum cell voltage for a new session.
    pub start_uv: u32,
    /// Maximum cell voltage for a new session.
    pub high_uv: u32,
    /// Absolute maximum cell voltage for direct charge.
    pub max_uv: u32,
    /// Do not start a session at or above this state of charge in basis points.
    pub high_soc: u16,
    /// Demand must strictly exceed this power in microwatts.
    pub demand_uw: u32,
    /// Hold on the primary charger at or below this battery current.
    pub hold_ua: u32,
    /// Minimum battery current for releasing a previous hold.
    pub resume_ua: u32,
}
impl Thresholds {
    pub(crate) const fn valid(self) -> bool {
        self.low_uv > 0
            && self.low_uv <= self.start_uv
            && self.start_uv <= self.high_uv
            && self.high_uv <= self.max_uv
            && self.high_soc <= 10_000
            && self.high_soc > 0
            && self.hold_ua < self.resume_ua
    }
    /// Test battery voltage, state of charge and demand. The host must
    /// separately enforce temperature, freshness and source limits.
    pub const fn eligible(self, pack: Pack, desired: Point, running: bool, held: bool) -> bool {
        let v = pack.voltage_uv;
        self.valid()
            && desired.uv > 0
            && desired.ua > self.hold_ua
            && (!held || desired.ua >= self.resume_ua)
            && desired.ua as u64 * desired.uv as u64 > self.demand_uw as u64 * 1_000_000
            && v >= self.low_uv
            && v <= self.max_uv
            && (running
                || v >= self.start_uv
                    && v <= self.high_uv
                    && v < desired.uv
                    && pack.soc() < self.high_soc)
    }
}
/// One input's hardware limits. Apply source-specific thresholds even
/// on systems sharing one physical converter between the two paths.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Profile {
    /// Fixed source voltage, current and power limits at the primary charger.
    pub fixed: Limits,
    /// Minimum realizable primary input current.
    pub min_input_ua: u32,
    /// Minimum realizable primary fast charge current.
    pub min_buck_ua: u32,
    /// Maximum primary fast charge current.
    pub max_buck_ua: u32,
    /// Conditions for using the external converter.
    pub direct: Thresholds,
}
impl Profile {
    fn valid(self) -> bool {
        self.fixed.max_uv > 0
            && self.min_input_ua > 0
            && self.min_input_ua <= self.fixed.max_ua
            && self.fixed.max_uw > 0
            && self.min_buck_ua > 0
            && self.min_buck_ua <= self.max_buck_ua
            && self.direct.valid()
    }
    fn input(self, goal: Goal, cap: Ceiling) -> Option<u32> {
        let ua = goal
            .fixed
            .ua
            .min(cap.input_ua)
            .min(self.fixed.current(goal.fixed.uv));
        (self.valid() && goal.float_uv > 0 && ua >= self.min_input_ua).then_some(ua)
    }
    pub(crate) fn system(self, input: Input, goal: Goal, cap: Ceiling) -> Option<Route> {
        Some(Route::System {
            input,
            input_ua: self.input(goal, cap)?,
            float_uv: goal.float_uv,
        })
    }
    /// Conservative primary path after input and pack derating. Return
    /// no load if either current cannot be represented safely.
    pub fn conventional(self, goal: Goal, cap: Ceiling) -> Option<Load> {
        let charge_ua = goal.charge_ua.min(cap.buck_ua).min(self.max_buck_ua);
        let input_ua = self.input(goal, cap)?;
        (charge_ua >= self.min_buck_ua).then_some(Load {
            float_uv: goal.float_uv,
            charge_ua,
            input_ua,
        })
    }
}
/// Host limits and authorized thermal profiles. A missing input can
/// use the other profile if it never appears in [`Request`].
#[derive(Debug, Clone, Copy)]
pub struct Config<'a> {
    /// Conventional and direct limits for USB.
    pub usb: Profile,
    /// Conventional and direct limits for the wireless receiver.
    pub wireless: Profile,
    /// Lowest permitted battery temperature in millidegrees Celsius.
    pub cold_mc: i32,
    /// First inhibited temperature in millidegrees Celsius.
    pub hot_mc: i32,
    /// Expire loaded routes on reaching this age.
    pub max_age: Duration,
    /// Intermediate cooling states. Level zero removes the request.
    /// The next level after this slice disables both paths.
    pub cooling: &'a [Level],
    /// Optional current backoff for repeated protection warnings.
    pub backoff: Option<Backoff>,
    /// Optional staged direct-to-buck return.
    pub taper: Option<Taper>,
    /// Host alarm limits.
    pub timeouts: Timeouts,
}
impl Config<'_> {
    pub(crate) fn validate(self) -> Result<()> {
        if !self.usb.valid() || !self.wireless.valid() || self.cold_mc >= self.hot_mc {
            return Err(Invalid::Profile.into());
        }
        let t = self.timeouts;
        if ![
            self.max_age,
            t.heartbeat,
            t.wired,
            t.wireless,
            t.handoff,
            t.start,
        ]
        .into_iter()
        .all(duration)
        {
            return Err(Invalid::Intervals.into());
        }
        if self.cooling.len() >= u32::MAX as usize
            || self.taper.is_some_and(|t| !t.valid())
            || self.backoff.is_some_and(|v| !v.valid())
        {
            return Err(Invalid::Cooling.into());
        }
        Ok(())
    }
    pub(crate) const fn profile(self, i: Input) -> Profile {
        match i {
            Input::Usb => self.usb,
            Input::Wireless => self.wireless,
        }
    }
    pub(crate) fn cap(self, level: u32, i: Input) -> Ceiling {
        if level == 0 {
            return Ceiling::OPEN;
        }
        let Some(l) = self.cooling.get((level - 1) as usize) else {
            return Ceiling::OFF;
        };
        match i {
            Input::Usb => l.usb,
            Input::Wireless => l.wireless,
        }
    }
}
/// Direct input profile, including all cable, platform and protection
/// ceilings. A converter may ask for negotiation headroom above
/// `input_ua`, up to the independently enforced limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Program {
    /// Hardware conversion ratio.
    pub ratio: Ratio,
    /// Desired converter input current.
    pub input_ua: u32,
    /// End of charge threshold at the converter input.
    pub topoff_ua: u32,
    /// Programmable adapter safety limits.
    pub limits: Limits,
}
/// Confirmed fixed supply and allowed charging demand. Keep the
/// fallback point constant throughout a direct charge session.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Goal {
    /// Agreed fixed voltage and current.
    pub fixed: Point,
    /// Allowed pack float voltage.
    pub float_uv: u32,
    /// Battery-side fast charge current. Zero disables charge.
    pub charge_ua: u32,
    /// Direct charge permitted or awaiting adapter readiness.
    pub program: Option<Program>,
}
impl Goal {
    pub(crate) fn validate(self) -> Result<()> {
        if self.fixed.uv == 0
            || self.fixed.ua == 0
            || self.charge_ua != 0 && self.float_uv == 0
            || self.program.is_some_and(|p| {
                p.topoff_ua == 0
                    || p.input_ua <= p.topoff_ua
                    || p.limits.max_ua == 0
                    || p.limits.max_uv == 0
                    || p.limits.max_uw == 0
            })
        {
            return Err(Invalid::Request.into());
        }
        Ok(())
    }
}
/// Fresh gauge observation on the host alarm clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reading {
    /// Voltage, current, temperature and state of charge.
    pub pack: Pack,
    /// Measurement time, including suspend.
    pub at: Instant,
}
/// Requested path operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Intent {
    /// Normal source selection.
    Charge,
    /// Keep the system on the fixed source, with charging disabled.
    /// Preserve the independent input and battery voltage limits.
    Hold,
    /// Apply the configured taper to an existing converter session
    /// then remain on the primary charger.
    Taper,
    /// Orderly reduction on a healthy source, then isolate both loads.
    /// Repeat with fresh limits and gauge samples until idle.
    Release,
}
/// One coherent set of host observations and limits. An absent input
/// denotes a physical disconnect, regardless of prior contracts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request {
    /// Wired input wins simultaneous programmable attachment.
    pub usb: Option<Goal>,
    /// Inductive input.
    pub wireless: Option<Goal>,
    /// A missing or expired observation forces an immediate cutoff.
    pub reading: Option<Reading>,
    /// Host charge request.
    pub intent: Intent,
}
impl Request {
    /// Look up a specific attachment even during a handoff.
    pub const fn goal(self, i: Input) -> Option<Goal> {
        match i {
            Input::Usb => self.usb,
            Input::Wireless => self.wireless,
        }
    }
    // linux: gcpm_pps_work checks USB first, then a ready wireless
    // receiver when USB has no programmable agreement.
    pub(crate) fn selected(self, wired: bool, wireless: bool) -> Option<(Input, Goal)> {
        if let Some(g) = self
            .wireless
            .filter(|g| wireless && g.program.is_some() && g.charge_ua != 0)
            && !self
                .usb
                .is_some_and(|u| wired && u.program.is_some() && u.charge_ua != 0)
        {
            return Some((Input::Wireless, g));
        }
        self.usb
            .map(|g| (Input::Usb, g))
            .or_else(|| self.wireless.map(|g| (Input::Wireless, g)))
    }
}
/// A checked, immutable session. The latest pack sample is supplied
/// to the pump on preparation and does not change the session key.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Drive {
    pub envelope: Envelope,
    pub fixed: Point,
    pub ratio: Ratio,
    pub float_uv: u32,
    pub input_ua: u32,
    pub topoff_ua: u32,
}
impl Drive {
    pub(crate) fn select(mut envelope: Envelope, g: Goal, cap: Ceiling) -> Option<Self> {
        let program = g.program?;
        let ratio = program.ratio as u32;
        let limits = &mut envelope.limits;
        *limits = limits.intersect(program.limits);
        limits.max_ua = limits
            .max_ua
            .min(cap.input_ua)
            .min(cap.direct_ua.min(g.charge_ua) / ratio);
        let input_ua = program.input_ua.min(limits.max_ua);
        if input_ua <= program.topoff_ua
            || envelope.min_uv == 0
            || envelope.step_uv == 0
            || envelope.step_ua == 0
            || envelope.min_uv > limits.max_uv
            || limits.current(envelope.min_uv) <= program.topoff_ua
            || g.float_uv == 0
        {
            return None;
        }
        Some(Self {
            envelope,
            fixed: g.fixed,
            ratio: program.ratio,
            float_uv: g.float_uv,
            input_ua,
            topoff_ua: program.topoff_ua,
        })
    }
    /// Conservative battery-side ceiling at the lowest usable point
    /// above the reflected pack voltage. The converter verifies the
    /// actual preset with a fresh ADC scan.
    pub(crate) fn capacity(self, pack_uv: u32) -> Option<u32> {
        let ratio = self.ratio as u32;
        let e = self.envelope;
        let base = pack_uv.checked_mul(ratio)?.checked_add(1)?.max(e.min_uv);
        let uv = base.div_ceil(e.step_uv).checked_mul(e.step_uv)?;
        let available = (e.limits.current(uv) / e.step_ua * e.step_ua).min(self.input_ua);
        (available > self.topoff_ua).then_some(available * ratio)
    }
    pub(crate) const fn cycle(self, pack_uv: u32) -> Cycle {
        Cycle {
            ratio: self.ratio,
            float_uv: self.float_uv,
            input_ua: self.input_ua,
            topoff_ua: self.topoff_ua,
            pack_uv,
        }
    }
    pub(crate) const fn route(self) -> Route {
        Route::Direct {
            input: self.envelope.input,
            input_ua: self.input_ua,
            charge_ua: self.envelope.limits.max_ua * (self.ratio as u32),
        }
    }
}
