//! Independent electrical sequence checker and fault scripts.
#![forbid(unsafe_code)]
use charger::{Envelope, Input, Limits, Mode, Pack, Phase, Point, Ratio, Route, Step};
use charger_model::path::{Action, Buck, Log, Pump, Source};
use google_cpm::{
    Backoff, Ceiling, Config, Goal, Hardware, Intent, Level, Profile, Program, Reading, Request,
    Taper, Thresholds, Timeouts,
};
use hw::{
    Instant,
    time::{ms, s},
};

/// Primary and direct thresholds for a synthetic test cell.
pub const PROFILE: Profile = Profile {
    fixed: Limits {
        max_uv: 12_000_000,
        max_ua: 2_000_000,
        max_uw: 15_000_000,
    },
    min_input_ua: 100_000,
    min_buck_ua: 200_000,
    max_buck_ua: 2_500_000,
    direct: Thresholds {
        low_uv: 3_400_000,
        start_uv: 3_550_000,
        high_uv: 4_200_000,
        max_uv: 4_380_000,
        high_soc: 8_500,
        demand_uw: 6_000_000,
        hold_ua: 1_500_000,
        resume_ua: 1_800_000,
    },
};
/// Two intermediate cooling states before critical cutoff.
pub const LEVELS: [Level; 2] = [
    Level {
        usb: Ceiling {
            buck_ua: 2_000_000,
            direct_ua: 3_000_000,
            input_ua: 1_600_000,
        },
        wireless: Ceiling {
            buck_ua: 1_600_000,
            direct_ua: 2_000_000,
            input_ua: 1_000_000,
        },
    },
    Level {
        usb: Ceiling {
            buck_ua: 1_000_000,
            direct_ua: 0,
            input_ua: 800_000,
        },
        wireless: Ceiling {
            buck_ua: 500_000,
            direct_ua: 0,
            input_ua: 400_000,
        },
    },
];
/// Synthetic alarm, taper and current settings.
pub const TEST: Config<'static> = Config {
    usb: PROFILE,
    wireless: PROFILE,
    cold_mc: 0,
    hot_mc: 48_000,
    max_age: s(30),
    cooling: &LEVELS,
    backoff: Some(Backoff::LINUX),
    taper: Some(Taper {
        min_uv: 3_900_000,
        max_ua: 1_300_000,
        grace: 1,
        steps: 2,
        step_ua: 600_000,
        margin_uv: 30_000,
        interval: s(2),
    }),
    timeouts: Timeouts::LINUX,
};
/// Negotiated fallback.
pub const FIXED: Point = Point {
    uv: 5_000_000,
    ua: 2_000_000,
};
/// Initial converter request.
pub const PRESET: Point = Point {
    uv: 8_500_000,
    ua: 1_000_000,
};
/// Programmable offer.
pub const USB: Envelope = Envelope {
    input: Input::Usb,
    min_uv: 3_300_000,
    step_uv: 20_000,
    step_ua: 50_000,
    limits: Limits {
        max_uv: 11_000_000,
        max_ua: 3_000_000,
        max_uw: 25_000_000,
    },
};
/// Inductive receiver.
pub const WIRELESS: Envelope = Envelope {
    input: Input::Wireless,
    min_uv: 3_520_000,
    step_uv: 10_000,
    step_ua: 1_000,
    ..USB
};
/// Requested current and float voltage.
pub const GOAL: Goal = Goal {
    fixed: FIXED,
    charge_ua: 4_500_000,
    float_uv: 4_350_000,
    program: Some(Program {
        ratio: Ratio::Two,
        input_ua: 2_000_000,
        topoff_ua: 500_000,
        limits: USB.limits,
    }),
};
/// Single attached source with fresh battery observation.
pub fn request(at: Instant, input: Input) -> Request {
    Request {
        usb: (input == Input::Usb).then_some(GOAL),
        wireless: (input == Input::Wireless).then_some(GOAL),
        reading: Some(Reading {
            pack: Pack::new(4_000_000, 1_200_000, 26_000, 7_000).unwrap(),
            at,
        }),
        intent: Intent::Charge,
    }
}
/// Deterministic alarm clock for the scripted providers.
pub fn clock() -> sim::Sim<sim::FlatRegs> {
    sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE)
}
/// Scripted charger domain with independently observable rails.
pub struct Rig {
    /// Fault injection and chronological trace.
    pub log: Log,
    /// Primary charger.
    pub primary: Buck,
    /// Direct converter.
    pub pump: Pump,
    /// USB contract.
    pub usb: Source,
    /// Inductive source.
    pub wireless: Source,
}
impl Default for Rig {
    fn default() -> Self {
        Self {
            log: Log::default(),
            primary: Buck(Route::Off),
            pump: Pump {
                preset: PRESET,
                expected: None,
                on: false,
                reductions: std::collections::VecDeque::default(),
                steps: [
                    Step {
                        phase: Phase::Current,
                        point: Point {
                            uv: 8_540_000,
                            ..PRESET
                        },
                        after: ms(250),
                    },
                    Step {
                        phase: Phase::Done,
                        point: PRESET,
                        after: ms(0),
                    },
                ]
                .into(),
            },
            usb: Source {
                envelope: USB,
                fixed: FIXED,
                point: FIXED,
            },
            wireless: Source {
                envelope: WIRELESS,
                fixed: FIXED,
                point: FIXED,
            },
        }
    }
}
impl Rig {
    /// Borrow all four devices on a single action log.
    pub fn bind(&mut self) -> Hardware<'_, Log, Buck, Pump, Source, Source> {
        Hardware {
            bus: &mut self.log,
            primary: &mut self.primary,
            pump: &mut self.pump,
            usb: Some(&mut self.usb),
            wireless: Some(&mut self.wireless),
        }
    }
}
/// Check a completed trace of successful operations for unsafe
/// switching. Return the index of the first invalid action. After a
/// physical detach, split the trace at the corresponding cutoff.
pub fn check(actions: &[Action]) -> Result<(), usize> {
    let mut route = Route::Off;
    let mut armed: Option<Envelope> = None;
    let mut point = None;
    let mut running = false;
    for (index, &action) in actions.iter().enumerate() {
        let ok = match action {
            Action::Route(next) => {
                let safe = !running
                    && match next {
                        Route::Direct {
                            input,
                            input_ua,
                            charge_ua,
                        } => armed.is_some_and(|e| {
                            route == Route::Isolate(input)
                                && e.input == input
                                && point.is_some()
                                && input_ua <= e.limits.max_ua
                                && charge_ua > 0
                        }),
                        Route::System {
                            input_ua, float_uv, ..
                        } => armed.is_none() && point.is_none() && input_ua != 0 && float_uv != 0,
                        Route::Charge(_, l) => {
                            armed.is_none()
                                && point.is_none()
                                && l.input_ua != 0
                                && l.charge_ua != 0
                        }
                        Route::Isolate(_) | Route::Off => true,
                    };
                route = next;
                safe
            }
            Action::Prepare(e, t) => {
                let safe = armed.is_none()
                    && point.is_none()
                    && route == Route::Isolate(e.input)
                    && t.pack_uv > 0
                    && t.float_uv > t.pack_uv
                    && t.topoff_ua < t.input_ua
                    && t.input_ua <= e.limits.max_ua;
                armed = Some(e);
                safe
            }
            Action::Enable(p) => {
                let safe = !running && point == Some(p) && matches!(route, Route::Direct { .. });
                running = true;
                safe
            }
            Action::Set(Mode::Programmable(p)) => {
                let safe = armed
                    .is_some_and(|e| e.allows(p) && (running || route == Route::Isolate(e.input)));
                point = Some(p);
                safe
            }
            Action::Set(Mode::Fixed) => {
                point = None;
                !running && armed.is_none() && matches!(route, Route::Isolate(_))
            }
            Action::Step(p) | Action::Reduce(p) => running && point == Some(p),
            Action::Stop => {
                running = false;
                armed = None;
                true
            }
            Action::Buck => matches!(
                route,
                Route::Charge(..) | Route::Direct { .. } | Route::System { .. }
            ),
            Action::Check => running && armed.is_some() && point.is_some(),
            Action::Gate(_) | Action::Detect => false,
        };
        if !ok {
            return Err(index);
        }
    }
    Ok(())
}
