//! Multi-step charge limits over synthetic pack observations.
use charger::{Input, Pack};
use google_cpm::{
    Error, Invalid, Request,
    battery::{Adjustment, Config, Feedback, Mode, MultiStep, Step, Table, Vote},
};
use google_cpm_model::{GOAL, request};
use hw::{Instant, time::s};
use proptest::prelude::*;

const TABLE: Table = Table {
    temperatures_mc: &[0, 20_000, 45_000],
    voltages_uv: &[4_000_000, 4_200_000, 4_400_000],
    rates: &[40, 20, 0, 100, 60, 30],
    cycles: &[],
    topoff_ma: &[200, 350],
};
const CONFIG: Config = Config {
    voltage_step_uv: 10_000,
    current_step_ua: 10_000,
    accuracy_uv: 15_000,
    over_uv: 10_000,
    over_count: 2,
    switch_count: 2,
    ..Config::LINUX
};
const TAPER: Feedback = Feedback {
    mode: Mode::Taper,
    charger_mv: 4100,
    direct: false,
};

fn sample(t: u64, mc: i32, uv: u32, ua: i64) -> Request {
    let mut r = request(Instant::ZERO + s(t), Input::Usb);
    r.reading.as_mut().unwrap().pack = Pack::new(uv, ua, mc, 5000).unwrap();
    r
}
fn observe(b: &mut MultiStep<'_>, t: u64, uv: u32, ua: i64, f: Feedback) -> Vote {
    b.apply(&mut sample(t, 25_000, uv, ua), f).unwrap().unwrap()
}
fn battery() -> MultiStep<'static> {
    MultiStep::new(TABLE, CONFIG, 4000, 0).unwrap()
}

#[test]
fn malformed_profiles() {
    for t in [
        Table {
            temperatures_mc: &[],
            ..TABLE
        },
        Table {
            temperatures_mc: &[0, 0, 1],
            ..TABLE
        },
        Table {
            temperatures_mc: &[0, 2, 1],
            ..TABLE
        },
        Table {
            voltages_uv: &[],
            ..TABLE
        },
        Table {
            voltages_uv: &[0, 1_000_000, 2_000_000],
            ..TABLE
        },
        Table {
            voltages_uv: &[4_100_000, 4_100_001, 4_200_000],
            ..TABLE
        },
        Table {
            rates: &[20, 30],
            ..TABLE
        },
        Table {
            cycles: &[400],
            ..TABLE
        },
        Table {
            cycles: &[0, 0],
            ..TABLE
        },
        Table {
            cycles: &[0, 500],
            ..TABLE
        },
        Table {
            topoff_ma: &[100],
            ..TABLE
        },
        Table {
            rates: &[u16::MAX; 6],
            ..TABLE
        },
    ] {
        assert_eq!(
            MultiStep::new(t, CONFIG, u16::MAX, 0).unwrap_err(),
            Error::Invalid(Invalid::Profile)
        );
    }
    for c in [
        Config {
            voltage_step_uv: 0,
            ..CONFIG
        },
        Config {
            switch_count: 0,
            ..CONFIG
        },
        Config {
            direct_uv_per_ma: Some(0),
            ..CONFIG
        },
        Config {
            margin_permille: 999,
            ..CONFIG
        },
    ] {
        assert!(MultiStep::new(TABLE, c, 4000, 0).is_err());
    }
    assert!(MultiStep::new(TABLE, CONFIG, 0, 0).is_err());
    let mut c = CONFIG;
    c.timeouts.update = s(0);
    assert_eq!(
        MultiStep::new(TABLE, c, 4000, 0).unwrap_err(),
        Error::Invalid(Invalid::Intervals)
    );
}

#[test]
fn cycle_rows_merging_and_disabled_tail() {
    let t = Table {
        cycles: &[0, 200],
        rates: &[50, 0, 0, 90, 90, 90, 40, 0, 0, 70, 40, 30],
        ..TABLE
    };
    for (cycles, tier, ua) in [
        (0, 1, 3_600_000),
        (199, 1, 3_600_000),
        (200, 0, 2_800_000),
        (u32::MAX, 0, 2_800_000),
    ] {
        let mut b = MultiStep::new(t, CONFIG, 4000, cycles).unwrap();
        let v = observe(&mut b, 0, 3_700_000, 0, TAPER);
        assert_eq!((v.tier, v.charge_ua), (tier, ua));
        assert_eq!(v.topoff_ma, Some(350));
        assert!(!v.last);
        for t in 1..=4 {
            let mut r = sample(t, 0, 4_400_000, 0);
            let v = b.apply(&mut r, TAPER).unwrap().unwrap();
            assert_eq!((v.band, v.tier, v.charge_ua), (0, 2, 0));
            assert_eq!(r.usb.unwrap().charge_ua, 0);
            assert_eq!(v.step, if t == 1 { Step::Seed } else { Step::Disabled });
        }
        assert_eq!(
            b.apply(&mut sample(5, 45000, 4_300_000, 0), TAPER),
            Ok(None)
        );
        assert_eq!(observe(&mut b, 6, 4_170_000, 0, TAPER).tier, 1);
        b.reset();
        assert_eq!(observe(&mut b, 7, 4_170_001, 0, TAPER).tier, 2);
    }
}

#[test]
fn repeated_samples_and_switch_confirmation() {
    let mut b = battery();
    let _ = observe(&mut b, 0, 3_800_000, 0, TAPER);
    for (t, step) in [
        Step::Wait,
        Step::Wait,
        Step::Wait,
        Step::Confirm,
        Step::Confirm,
        Step::Next,
    ]
    .into_iter()
    .enumerate()
    {
        let mut r = sample(t as u64 + 1, 25000, 3_990_000, 1_000_000);
        let v = b.apply(&mut r, TAPER).unwrap().unwrap();
        assert_eq!(v.step, step);
        assert_eq!(v.tier, usize::from(step == Step::Next));
        assert_eq!(v.adjustment, Some(Adjustment::Steady));
        assert_eq!(v.interval, s(2));
        for _ in 0..3 {
            assert_eq!(b.apply(&mut r, TAPER), Ok(Some(v)));
        }
        r.reading.as_mut().unwrap().pack.current_ua += 1;
        assert_eq!(b.apply(&mut r, TAPER), Err(Invalid::Request.into()));
        assert_eq!(r.usb.unwrap().charge_ua, 0);
        assert_eq!(
            b.apply(&mut sample(t as u64, 25000, 3_990_000, 0), TAPER),
            Err(Invalid::Request.into())
        );
    }
    let v = observe(
        &mut b,
        7,
        4_220_000,
        2_500_000,
        Feedback {
            charger_mv: 0,
            ..TAPER
        },
    );
    assert_eq!(
        (v.tier, v.step, v.adjustment),
        (2, Step::Reset, Some(Adjustment::Switch))
    );
    let v = observe(&mut b, 8, 3_700_000, -1, TAPER);
    assert_eq!((v.tier, v.step), (0, Step::Discharge));
    let mut r = sample(9, 25_000, 4_000_000, 0);
    r.reading = None;
    assert_eq!(b.apply(&mut r, TAPER), Ok(None));
    assert_eq!(r.usb.unwrap().charge_ua, 0);
    assert_eq!(observe(&mut b, 10, 4_300_000, 0, TAPER).step, Step::Seed);
    assert_eq!(observe(&mut b, 11, 4_300_000, 0, TAPER).step, Step::Last);
}

#[test]
fn fast_drop_limit_and_overshoot_delay() {
    let mut b = battery();
    let fast = Feedback {
        mode: Mode::Fast,
        ..TAPER
    };
    let _ = observe(&mut b, 0, 3_800_000, 0, fast);
    let v = observe(&mut b, 1, 3_800_000, 3_000_000, fast);
    assert_eq!(
        (v.adjustment, v.float_uv),
        (Some(Adjustment::Fast), 4_080_000)
    );
    let v = observe(&mut b, 2, 4_010_001, 4_000_000, fast);
    assert_eq!(
        (v.adjustment, v.float_uv),
        (Some(Adjustment::Over), 4_070_000)
    );
    for t in 3..7 {
        let v = observe(&mut b, t, 3_950_000, 3_000_000, TAPER);
        assert_eq!(
            (v.step, v.adjustment),
            (Step::Reset, Some(Adjustment::Delay))
        );
    }
    let v = observe(&mut b, 7, 3_950_000, 3_000_000, TAPER);
    assert_eq!(
        (v.step, v.adjustment, v.float_uv),
        (Step::Wait, Some(Adjustment::Raise), 4_080_000)
    );
    let v = observe(&mut b, 8, 4_010_001, 3_000_000, TAPER);
    assert_eq!(
        (v.adjustment, v.float_uv),
        (Some(Adjustment::Pullback), 4_070_000)
    );
}

#[test]
fn direct_compensation_requires_opt_in() {
    let fast = Feedback {
        mode: Mode::Fast,
        direct: true,
        charger_mv: 4400,
    };
    for (direct_uv_per_ma, allow_higher, target) in [
        (None, false, 4_000_000),
        (Some(10), false, 4_040_000),
        (Some(110), false, 4_390_000),
        (Some(110), true, 4_440_000),
    ] {
        let cfg = Config {
            direct_uv_per_ma,
            allow_higher,
            ..CONFIG
        };
        let mut b = MultiStep::new(TABLE, cfg, 4000, 0).unwrap();
        let _ = observe(&mut b, 0, 3_800_000, 0, fast);
        let mut r = sample(1, 25000, 3_800_000, 3_000_000);
        let v = b.apply(&mut r, fast).unwrap().unwrap();
        assert_eq!(v.float_uv, target);
        assert_eq!(r.usb.unwrap().float_uv, target.min(GOAL.float_uv));
        let reduced = Feedback {
            charger_mv: 3810,
            ..fast
        };
        let v = observe(&mut b, 2, 3_800_000, 3_000_000, reduced);
        assert_eq!(v.float_uv, target);
    }
}

proptest! {
    #[test]
    fn limits_never_raise_a_vote(
        uv in any::<u32>(), ua in any::<u32>(),
        readings in proptest::collection::vec(
            (-2000i32..49_000, 1u32.., any::<i64>(), any::<u16>(),any::<bool>()),1..40
        )
    ){
        let mut b = battery();
        for (t,(mc,voltage,current,charger_mv,direct)) in readings.into_iter().enumerate() {
            let mut r = sample(t as u64,mc,voltage,current);
            r.wireless = Some(google_cpm::Goal{float_uv:uv,charge_ua:ua,..GOAL});
            let f = Feedback{charger_mv,direct,..TAPER};
            let v = b.apply(&mut r,f).unwrap();
            let usb = r.usb.unwrap();
            let wireless = r.wireless.unwrap();
            prop_assert!(wireless.float_uv <= uv && wireless.charge_ua <= ua);
            prop_assert!(usb.float_uv <= GOAL.float_uv && usb.charge_ua <= GOAL.charge_ua);
            prop_assert_eq!(v.is_some(),(0..45_000).contains(&mc));
            if let Some(v) = v {
                prop_assert!(v.tier < TABLE.voltages_uv.len());
                prop_assert_eq!(v.band,usize::from(mc>=20_000));
                let rate = TABLE.rates[v.band*3+v.tier];
                prop_assert_eq!(v.charge_ua,u32::from(rate)*40_000);
                prop_assert_eq!(wireless.charge_ua,ua.min(v.charge_ua));
                prop_assert_eq!(wireless.float_uv,uv.min(v.float_uv));
                prop_assert_eq!(v.float_uv % CONFIG.voltage_step_uv,0);
            } else {
                prop_assert_eq!((usb.charge_ua,wireless.charge_ua),(0,0));
            }
        }
    }
}

#[test]
fn age_adjustment_with_gauge_feedback() {
    use google_cpm::battery::{Aging, Fade, Method};
    let linear = Aging {
        end: Some(1000),
        method: Method::Reference,
        ..Aging::LINUX
    };
    assert_eq!(linear.capacity(4300, 400, None), Ok(4300));
    assert_eq!(linear.capacity(4300, 700, None), Ok(3870));
    assert_eq!(linear.capacity(4300, 1000, None), Ok(2150));
    let curve = &[
        Fade {
            cycles: 500,
            loss: 100,
        },
        Fade {
            cycles: 1000,
            loss: 400,
        },
    ];
    let a = Aging {
        curve,
        method: Method::Reference,
        ..Aging::LINUX
    };
    assert_eq!(a.capacity(4000, 450, None), Ok(3640));
    assert_eq!(a.capacity(4000, 500, None), Ok(3600));
    assert_eq!(a.capacity(4000, 750, None), Ok(3000));
    assert_eq!(a.capacity(4000, 1250, None), Ok(1800));
    assert!(a.capacity(4000, 2000, None).is_err());
    let lower = Aging {
        method: Method::LowerBound,
        ..a
    };
    let upper = Aging {
        method: Method::UpperBound,
        ..a
    };
    assert_eq!(lower.capacity(4000, 500, Some(3_728_000)), Ok(3700));
    assert_eq!(lower.capacity(4000, 500, Some(3_228_000)), Ok(3600));
    assert_eq!(upper.capacity(4000, 500, Some(3_728_000)), Ok(3600));
    assert_eq!(upper.capacity(4000, 500, Some(3_100_000)), Ok(3200));
    assert_eq!(
        upper.capacity(4000, 500, None),
        Err(Invalid::Request.into())
    );
    for bad in [
        Aging {
            curve: &[Fade { cycles: 0, loss: 0 }],
            ..a
        },
        Aging {
            curve: &[curve[1], curve[0]],
            ..a
        },
        Aging {
            end: Some(a.grace),
            ..a
        },
        Aging { minimum: 101, ..a },
    ] {
        assert!(bad.capacity(4000, 500, None).is_err());
    }
}
