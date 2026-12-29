//! Arithmetic bounds and safety predicates.
use crate::{
    Ceiling, Goal, Program, Recovery, Taper, Thresholds,
    hardware::reduction,
    limits::{Drive, alarm_ns},
};
use charger::{Envelope, Input, Limits, Pack, Point, Ratio, Route};
use hw::{Instant, time::s};

fn input() -> Input {
    if kani::any() {
        Input::Usb
    } else {
        Input::Wireless
    }
}
fn source() -> Envelope {
    Envelope {
        input: input(),
        min_uv: 3_300_000,
        step_uv: 20_000,
        step_ua: 50_000,
        limits: Limits {
            max_uv: 11_000_000,
            max_ua: kani::any(),
            max_uw: 25_000_000,
        },
    }
}
fn goal() -> Goal {
    Goal {
        fixed: Point {
            uv: 5_000_000,
            ua: 2_000_000,
        },
        float_uv: kani::any(),
        charge_ua: kani::any(),
        program: None,
    }
}
#[kani::proof]
fn drive_limits() {
    let env = source();
    let program = Program {
        ratio: if kani::any() { Ratio::Two } else { Ratio::Four },
        input_ua: kani::any(),
        topoff_ua: kani::any(),
        limits: Limits {
            max_ua: kani::any(),
            ..env.limits
        },
    };
    let cap = Ceiling {
        direct_ua: kani::any(),
        input_ua: kani::any(),
        buck_ua: kani::any(),
    };
    let g = Goal {
        program: Some(program),
        ..goal()
    };
    if let Some(d) = Drive::select(env, g, cap) {
        let Route::Direct {
            input,
            input_ua,
            charge_ua,
        } = d.route()
        else {
            panic!()
        };
        assert_eq!(input, env.input);
        assert!(input_ua > program.topoff_ua && input_ua <= program.input_ua);
        assert!(input_ua <= cap.input_ua && input_ua <= program.limits.max_ua);
        assert!(input_ua <= env.limits.max_ua);
        assert!(charge_ua >= input_ua * program.ratio as u32);
        assert!(charge_ua <= cap.direct_ua && charge_ua <= g.charge_ua);
    }
}
#[kani::proof]
fn capacity() {
    let env = Envelope {
        step_uv: 1,
        step_ua: 1,
        limits: Limits {
            max_ua: 2_000_000,
            ..source().limits
        },
        ..source()
    };
    let g = Goal {
        program: Some(Program {
            ratio: Ratio::Two,
            input_ua: 2_000_000,
            topoff_ua: 300_000,
            limits: env.limits,
        }),
        float_uv: 4_400_000,
        charge_ua: 4_000_000,
        ..goal()
    };
    let v: u32 = kani::any();
    let d = Drive::select(env, g, Ceiling::OPEN).unwrap();
    if let Some(ua) = d.capacity(v) {
        assert!(v < env.limits.max_uv / 2);
        assert!(ua <= g.charge_ua && ua > 600_000);
    }
}
#[kani::proof]
fn recovery_requires_the_right_input_and_point() {
    let i = input();
    let j = input();
    let p = Point {
        uv: kani::any(),
        ua: kani::any(),
    };
    let q = Point {
        uv: kani::any(),
        ua: kani::any(),
    };
    let pending = Some((i, p));
    assert!(!Recovery::Unchanged.accepts(pending));
    assert_eq!(Recovery::Detached(j).accepts(pending), i == j);
    assert_eq!(Recovery::Fixed(j, q).accepts(pending), i == j && p == q);
}
#[kani::proof]
fn strict_reduction() {
    let e = Envelope {
        step_uv: 1,
        step_ua: 1,
        ..source()
    };
    let from = Point {
        uv: kani::any(),
        ua: kani::any(),
    };
    let to = Point {
        uv: kani::any(),
        ua: kani::any(),
    };
    if reduction(e, from, to) {
        assert!(to.uv < from.uv || to.ua < from.ua);
        assert!(to.uv <= from.uv && to.ua <= from.ua);
        assert!(to.uv >= e.min_uv && to.ua <= e.limits.max_ua);
    }
}
#[kani::proof]
fn taper_ceiling() {
    let t = Taper {
        min_uv: 0,
        max_ua: 0,
        grace: 0,
        steps: kani::any(),
        step_ua: kani::any(),
        margin_uv: kani::any(),
        interval: s(1),
    };
    let g = goal();
    let step: u16 = kani::any();
    let adjusted = t.apply(g, step);
    assert!(adjusted.float_uv <= g.float_uv);
    assert!(adjusted.charge_ua <= g.charge_ua);
    assert!(adjusted.charge_ua >= g.charge_ua.div_ceil(2));
    if step == 0 {
        assert_eq!(adjusted, g);
    }
}
#[kani::proof]
fn direct_never_outside_running_window() {
    let t = Thresholds {
        low_uv: kani::any(),
        start_uv: kani::any(),
        high_uv: kani::any(),
        max_uv: kani::any(),
        high_soc: kani::any(),
        demand_uw: 0,
        hold_ua: kani::any(),
        resume_ua: kani::any(),
    };
    let v: u32 = kani::any();
    let soc: u16 = kani::any();
    kani::assume(v != 0 && soc <= 10_000);
    let p = Pack::new(v, 0, 0, soc).unwrap();
    let desired = Point {
        uv: 4_400_000,
        ua: kani::any(),
    };
    let running = kani::any();
    let held = kani::any();
    if t.eligible(p, desired, running, held) {
        assert!(v >= t.low_uv && v <= t.max_uv);
        assert!(desired.ua > t.hold_ua);
        if held {
            assert!(desired.ua >= t.resume_ua);
        }
        if !running {
            assert!(soc < t.high_soc && v >= t.start_uv && v <= t.high_uv && v < desired.uv);
        }
    }
}
#[kani::proof]
fn exact_alarm() {
    let at: u64 = kani::any();
    let delta: u128 = kani::any();
    let due = alarm_ns(Instant::from_nanos(at), delta);
    assert_eq!(
        due.is_ok(),
        delta != 0 && delta <= u128::from(u64::MAX - at)
    );
    if let Ok(t) = due {
        assert_eq!(u128::from(t.as_nanos()), u128::from(at) + delta);
    }
}

/// The first measurement fills every slot, so one other does not show yet.
#[kani::proof]
#[kani::unwind(6)]
#[kani::stub(crate::battery::sensors::mean, any_mean)]
fn virtual_filter_first() {
    use crate::battery::sensors::Filter;
    let first: i16 = kani::any();
    assert_eq!(Filter::new(first).push(kani::any()), first);
}
// With one more, the output is never outside of the readings, wherever the
// first one lies among the three: it is the least, the most or strictly
// between the others. The mean is replaced by what [`mean_of_three`] proves.
#[kani::proof]
#[kani::unwind(6)]
#[kani::stub(crate::battery::sensors::mean, any_mean)]
fn virtual_filter_rises() {
    virtual_filter(|first, a, b| first <= a && first <= b);
}
#[kani::proof]
#[kani::unwind(6)]
#[kani::stub(crate::battery::sensors::mean, any_mean)]
fn virtual_filter_falls() {
    virtual_filter(|first, a, b| first >= a && first >= b);
}
#[kani::proof]
#[kani::unwind(6)]
#[kani::stub(crate::battery::sensors::mean, any_mean)]
fn virtual_filter_crosses() {
    virtual_filter(|first, a, b| a.min(b) < first && first < a.max(b));
}
fn virtual_filter(case: impl Fn(i16, i16, i16) -> bool) {
    use crate::battery::sensors::Filter;
    let first: i16 = kani::any();
    let second: i16 = kani::any();
    let third: i16 = kani::any();
    kani::assume(case(first, second, third));
    let mut filter = Filter::new(first);
    filter.push(second);
    let filtered = filter.push(third);
    assert!(filtered >= first.min(second).min(third));
    assert!(filtered <= first.max(second).max(third));
}
/// The mean of any three readings is their sum divided by three, toward zero.
#[kani::proof]
fn mean_of_three() {
    let sum: i32 = kani::any();
    kani::assume(SUMS.contains(&sum));
    assert!(is_mean(sum, crate::battery::sensors::mean(sum)));
}
const SUMS: core::ops::RangeInclusive<i32> = 3 * i16::MIN as i32..=3 * i16::MAX as i32;
fn is_mean(sum: i32, mean: i16) -> bool {
    let rest = sum - 3 * i32::from(mean);
    rest.abs() < 3 && (rest == 0 || (rest < 0) == (sum < 0))
}
// All that `mean_of_three` proves, and no more.
fn any_mean(sum: i32) -> i16 {
    assert!(SUMS.contains(&sum));
    let mean = kani::any();
    kani::assume(is_mean(sum, mean));
    mean
}
#[kani::proof]
fn virtual_readings() {
    use crate::battery::sensors::{VirtualTemperature, hda};
    let vote: i32 = kani::any();
    let limit: u32 = kani::any();
    if limit == 0 {
        assert_eq!(hda(vote, limit), vote);
    } else {
        assert_eq!(
            hda(vote, limit),
            i32::from(i64::from(vote) >= i64::from(limit))
        );
    }
    let current = i64::from(kani::any::<i8>()) * 100_000;
    let temp: i16 = kani::any();
    let weight = u16::from(kani::any::<u8>());
    let reading = VirtualTemperature::new(temp, current, weight).unwrap();
    assert!(reading.millicelsius() <= i32::from(temp) * 100);
}
#[kani::proof]
fn virtual_demand() {
    use crate::battery::{
        Adapter,
        sensors::{Limits, MorePower, Status},
    };
    let capacity: u8 = kani::any();
    kani::assume(capacity <= 100);
    let mut sensor = MorePower::new(Limits::LINUX).unwrap();
    let mut adapter = Adapter::default();
    let point = Point {
        uv: u32::from(kani::any::<u8>()) * 100_000,
        ua: u32::from(kani::any::<u8>()) * 100_000,
    };
    adapter.observe(point).unwrap();
    let ratio: u8 = kani::any();
    let active = sensor
        .update(Status {
            charging: true,
            rest_disabled: true,
            capacity,
            current_ua: 500_000,
            demand_ua: 4_000_000,
            adapter,
            thermal: None,
            max_ratio: Some(u32::from(ratio)),
        })
        .unwrap();
    assert_eq!(sensor.held(), capacity >= 80);
    assert_eq!(
        active,
        capacity < 80 && point.uv > 0 && point.ua > 3_000_000 && ratio >= 70
    );
}

#[kani::proof]
fn ttf_limits() {
    use crate::battery::ttf::learn::bounded;
    let reference = u32::from(kani::any::<u8>());
    let current = u32::from(kani::any::<u8>());
    let sample: u32 = kani::any();
    let out = bounded(reference, current, sample, 60);
    assert!(out >= reference * 80 / 100 && out <= reference * 120 / 100);
    if current >= reference * 80 / 100 && current <= reference * 120 / 100 && current != 0 {
        assert!(current.abs_diff(out) <= 60);
    }
}
#[kani::proof]
#[kani::unwind(4)]
fn ttf_intervals() {
    use crate::battery::ttf::{Estimate, Reference, Session};
    let reference = Reference::new(4040, &[(60, 100), (100, 200)]).unwrap();
    let index: u8 = kani::any();
    if index <= 100 {
        let point = reference.point(index).unwrap();
        assert_eq!(point.charge_mah, u32::from(index) * 40);
        assert_eq!(point.seconds, if index <= 60 { 100 } else { 200 });
    } else {
        assert!(reference.point(index).is_none());
    }
    let mut session = Session::new(0).unwrap();
    let soc: u16 = kani::any();
    assert_eq!(session.record(soc, 0, 100).is_ok(), soc <= 10_000);
    let maximum: u32 = kani::any();
    let eta = Estimate {
        seconds: kani::any(),
        max_ratio: kani::any(),
    };
    assert_eq!(
        eta.report(maximum),
        if maximum == 0 || maximum > eta.max_ratio {
            eta.seconds
        } else {
            0
        }
    );
}

#[kani::proof]
fn ttf_active() {
    use crate::battery::{Adapter, ttf::Activity};
    let mut average = Activity::default();
    let seconds = u32::from(kani::any::<u8>());
    let current = i32::from(kani::any::<i8>());
    average.push(seconds, true, 2100, current).unwrap();
    let adapter = Adapter {
        voltage: 90,
        amperage: 30,
    };
    let (limit, cell) = average.currents(adapter);
    if seconds <= 60 {
        assert_eq!((limit, cell), (3000, 0));
    } else {
        assert_eq!(limit, 2100);
        assert_eq!(cell, current.unsigned_abs());
    }
}
