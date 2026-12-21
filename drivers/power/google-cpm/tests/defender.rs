//! Thermal exposure, disconnected monitoring and recharge hysteresis.
use charger::{Input, Pack, Route};
use google_cpm::{
    Controller, Intent, Invalid, Reason, Request, State,
    battery::defender::{Config, Decision, Defender, Recharge, Recovery, Resume, Status, Timeouts},
};
use google_cpm_model::{Rig, TEST, check, clock, request};
use hw::{Instant, time::s};
use proptest::prelude::*;

const RULE: Config = Config {
    trigger_uv: 4_200_000,
    trigger_mc: 35_000,
    exposure: s(12),
    recharge: Recharge::Capacity {
        lower: 70,
        upper: 80,
    },
    resume_percent: 45,
    resume_mc: Some(25_000),
    recovery: Some(Recovery {
        unplugged: s(900),
        max_mc: 30_000,
    }),
    recharge_ua: 200_000,
    timeouts: Timeouts::LINUX,
};
fn input(now: u64, temp: i32, percent: u8, online: bool) -> (Request, Status) {
    let mut r = request(Instant::ZERO + s(now), Input::Usb);
    r.reading.as_mut().unwrap().pack =
        Pack::new(4_000_000, 0, temp, u16::from(percent) * 100).unwrap();
    if !online {
        r.usb = None;
    }
    (
        r,
        Status {
            average_uv: 4_200_000,
            percent,
            paused: false,
        },
    )
}
fn observe(defender: &mut Defender, t: u64, temp: i32, percent: u8, online: bool) -> Decision {
    let (mut r, status) = input(t, temp, percent, online);
    defender.apply(&mut r, status).unwrap()
}

#[test]
fn programmable_to_fixed_and_recharge() {
    let mut defender = Defender::new(RULE).unwrap();
    let h = clock();
    let mut rig = Rig::default();
    let mut controller = Controller::new(TEST).unwrap();
    h.run(rig.bind().start(&mut controller, &h, None)).unwrap();
    for (t, percent, limit, power) in [
        (0, 75, None, false),
        (12, 81, Some(0), true),
        (13, 80, Some(0), false),
        (14, 71, Some(0), false),
        (15, 70, None, false),
        (16, 80, Some(0), false),
        (17, 70, Some(200_000), false),
        (18, 75, Some(200_000), false),
        (19, 69, None, false),
        (20, 40, None, false),
    ] {
        let (mut r, status) = input(t, 36_000, percent, true);
        h.advance(r.reading.unwrap().at.since(h.now()));
        let decision = defender.apply(&mut r, status).unwrap();
        assert_eq!((decision.limit_ua, decision.suspend_input), (limit, power));
        assert_eq!(decision.triggered, (12..20).contains(&t));
        assert_eq!(defender.apply(&mut r, status), Ok(decision));
        let update = h.run(rig.bind().service(&mut controller, &h, r)).unwrap();
        if power {
            assert_eq!(update.route, Route::Off);
            assert_eq!(controller.pending(), None);
        } else if limit == Some(0) {
            assert_eq!(r.intent, Intent::Hold);
            assert_eq!(update.reason, Reason::Paused);
            assert!(matches!(
                update.route,
                Route::System {
                    input: Input::Usb,
                    ..
                }
            ));
            assert_eq!(update.state, State::Buck);
            assert!(update.next.is_some());
        } else if let Some(ua) = limit {
            assert!(matches!(update.route,Route::Charge(_,load) if load.charge_ua==ua));
        } else {
            assert_eq!(r.intent, Intent::Charge);
        }
    }
    h.run(rig.bind().stop(&mut controller, &h)).unwrap();
    check(&rig.log.actions).unwrap();
}

#[test]
fn disconnected_monitor_and_reconnect() {
    let mut defender = Defender::new(RULE).unwrap();
    assert!(!observe(&mut defender, 0, 36_000, 80, true).triggered);
    assert_eq!(observe(&mut defender, 7, 36_000, 80, true).exposure, s(7));
    assert_eq!(observe(&mut defender, 8, 36_000, 80, false).next, None);
    assert_eq!(
        observe(&mut defender, 309, 36_000, 80, true).resume,
        Some(Resume::Timeout)
    );
    assert_eq!(defender.exposure(), s(0));
    assert!(observe(&mut defender, 321, 35_000, 80, true).triggered);
    assert_eq!(
        observe(&mut defender, 322, 30_000, 80, false).next,
        Some(Instant::ZERO + s(622))
    );
    assert!(observe(&mut defender, 1222, 30_000, 80, false).triggered);
    assert!(observe(&mut defender, 1223, 30_001, 80, false).triggered);
    let cleared = observe(&mut defender, 1224, 30_000, 80, false);
    assert_eq!(cleared.resume, Some(Resume::Unplugged));
    assert!(!cleared.triggered);
    assert_eq!(cleared.next, None);
    assert_eq!(defender.exposure(), s(0));
    assert!(!observe(&mut defender, 1225, 36_000, 80, true).triggered);
    assert!(observe(&mut defender, 1240, 36_000, 80, true).triggered);
    assert_eq!(
        observe(&mut defender, 1241, 25_000, 80, true).resume,
        Some(Resume::Cool)
    );
    assert!(!observe(&mut defender, 1242, 36_000, 80, true).triggered);
    assert!(observe(&mut defender, 1255, 36_000, 45, true).triggered);
    assert_eq!(
        observe(&mut defender, 1256, 36_000, 44, true).resume,
        Some(Resume::Capacity)
    );
}

#[test]
fn voltage_hysteresis_and_timer_pause() {
    let mut defender = Defender::new(Config {
        recharge: Recharge::Voltage {
            lower_uv: 4_100_000,
        },
        ..RULE
    })
    .unwrap();
    for (t, percent, uv, limit, power) in [
        (0, 94, 4_190_000, None, false),
        (5, 94, 4_200_000, None, false),
        (20, 94, 4_200_000, None, false),
        (31, 95, 4_200_000, None, false),
        (32, 95, 4_200_001, Some(0), true),
        (33, 95, 4_200_000, Some(0), false),
        (34, 95, 4_100_000, None, false),
        (35, 95, 4_200_000, Some(0), false),
        (36, 95, 4_100_000, Some(200_000), false),
    ] {
        let (mut r, mut status) = input(t, 35_000, percent, true);
        status.average_uv = uv;
        status.paused = true;
        let decision = defender.apply(&mut r, status).unwrap();
        assert_eq!((decision.limit_ua, decision.suspend_input), (limit, power));
        assert_eq!(decision.triggered, t >= 32);
    }
}

#[test]
fn bad_inputs_and_stricter_requests() {
    for cfg in [
        Config {
            resume_percent: 101,
            ..RULE
        },
        Config {
            exposure: s(0),
            ..RULE
        },
        Config {
            recharge: Recharge::Capacity {
                lower: 50,
                upper: 50,
            },
            ..RULE
        },
        Config {
            recharge: Recharge::Voltage {
                lower_uv: 4_200_000,
            },
            ..RULE
        },
        Config {
            resume_mc: None,
            resume_percent: 0,
            recovery: None,
            ..RULE
        },
    ] {
        assert!(Defender::new(cfg).is_err());
    }
    let mut defender = Defender::new(RULE).unwrap();
    observe(&mut defender, 1, 37_000, 80, true);
    assert!(observe(&mut defender, 13, 37_000, 80, true).triggered);
    let (mut r, status) = input(14, 37_000, 80, true);
    r.intent = Intent::Release;
    defender.apply(&mut r, status).unwrap();
    assert_eq!(r.intent, Intent::Release);
    let (mut r, status) = input(15, 37_000, 80, true);
    r.usb.as_mut().unwrap().charge_ua = 0;
    defender.apply(&mut r, status).unwrap();
    assert_eq!(r.intent, Intent::Charge);
    for t in [14, 15, 16] {
        let (mut r, status) = input(t, 24_000, 44, true);
        r.intent = Intent::Hold;
        if t == 16 {
            r.reading = None;
        }
        assert_eq!(defender.apply(&mut r, status), Err(Invalid::Request.into()));
        assert_eq!(r.usb.unwrap().charge_ua, 0);
        assert_eq!(r.intent, Intent::Charge);
        assert!(defender.triggered());
    }
}

proptest! {
    #[test]
    fn recharge_thresholds(trace in proptest::collection::vec(45u8..=100,1..64)){
        let mut defender = Defender::new(RULE).unwrap();
        observe(&mut defender,0,40_000,90,true);
        let mut allow = false;
        for (i,percent) in trace.into_iter().enumerate() {
            let decision = observe(&mut defender,12+i as u64,40_000,percent,true);
            allow = percent<=70 || (allow && percent<80);
            prop_assert!(decision.triggered);
            prop_assert_eq!(decision.limit_ua!=Some(0),allow);
            prop_assert_eq!(decision.suspend_input,percent>80);
        }
    }
}
