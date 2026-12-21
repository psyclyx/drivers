//! Four-component scheduling, derating and ordering.
use charger::{Input, Load, Mode, Pack, Phase, Point, Reduction, Route};
use charger_model::path::Action;
use google_cpm::{Controller, Error, Fault, Intent, Invalid, Reason, State};
use google_cpm_model::{FIXED, GOAL, PRESET, Rig, TEST, check, clock, request};
use hw::{
    Instant,
    time::{ms, s},
};
use thermal::Cooling;

#[test]
fn regulation_and_recharge_latch() {
    let h = clock();
    let mut rig = Rig::default();
    let mut c = Controller::new(TEST).unwrap();
    let request = request(h.now(), Input::Usb);
    h.run(rig.bind().start(&mut c, &h, None)).unwrap();
    let next = h.run(rig.bind().service(&mut c, &h, request)).unwrap();
    assert_eq!(next.point, Some(PRESET));
    assert_eq!(next.phase, Some(Phase::Ramp));
    assert_eq!(next.next, Some(h.now() + ms(500)));
    assert_eq!(
        next.route,
        Route::Direct {
            input: Input::Usb,
            input_ua: 2_000_000,
            charge_ua: 4_500_000
        }
    );
    assert_eq!(c.pending(), Some((Input::Usb, FIXED)));
    h.advance(ms(499));
    assert_eq!(h.run(rig.bind().service(&mut c, &h, request)), Ok(next));
    assert_eq!(&rig.log.actions[6..], [Action::Buck, Action::Check]);
    h.advance(ms(1));
    let up = h.run(rig.bind().service(&mut c, &h, request)).unwrap();
    assert_eq!(up.phase, Some(Phase::Current));
    assert_eq!(up.point.unwrap().uv, 8_540_000);
    assert_eq!(up.next, Some(h.now() + ms(250)));
    h.advance(ms(250));
    let end = h.run(rig.bind().service(&mut c, &h, request)).unwrap();
    assert_eq!(end.reason, Reason::Finished);
    assert_eq!(end.state, State::Complete);
    assert_eq!(end.next, None);
    assert_eq!(c.pending(), None);
    assert_eq!(
        &rig.log.actions[rig.log.actions.len() - 4..],
        [
            Action::Stop,
            Action::Route(Route::Isolate(Input::Usb)),
            Action::Set(Mode::Fixed),
            Action::Route(Route::Off)
        ]
    );
    assert_eq!(h.run(rig.bind().service(&mut c, &h, request)), Ok(end));
    c.recharge().unwrap();
    assert_eq!(
        h.run(rig.bind().service(&mut c, &h, request))
            .unwrap()
            .point,
        Some(PRESET)
    );
    h.run(rig.bind().stop(&mut c, &h)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    check(&rig.log.actions).unwrap();
    assert!(check(&rig.log.actions[2..]).is_err());
}
#[test]
fn late_discovery_remains_fixed_until_demand_withdrawn() {
    for (input, deadline) in [(Input::Usb, s(25)), (Input::Wireless, s(500))] {
        let h = clock();
        let mut rig = Rig::default();
        let mut c = Controller::new(TEST).unwrap();
        h.run(rig.bind().start(&mut c, &h, Some(input))).unwrap();
        let mut path = rig.bind();
        path.usb = None;
        path.wireless = None;
        let observe = h
            .run(path.service(&mut c, &h, request(h.now(), input)))
            .unwrap();
        assert_eq!(observe.state, State::Buck);
        assert_eq!(observe.reason, Reason::Discovery);
        assert_eq!(observe.next, Some(h.now() + s(9)));
        h.advance(deadline.checked_sub(ms(40)).unwrap());
        assert_eq!(
            h.run(path.service(&mut c, &h, request(h.now(), input)))
                .unwrap()
                .next,
            Some(h.now() + ms(40))
        );
        h.advance(ms(40));
        let req = request(h.now(), input);
        let observe = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
        assert_eq!(observe.reason, Reason::Unavailable);
        assert!(!rig.pump.on);
        let mut fixed = req;
        fixed.usb = None;
        fixed.wireless = None;
        assert_eq!(
            h.run(rig.bind().service(&mut c, &h, fixed)).unwrap().state,
            State::Idle
        );
        assert_eq!(
            h.run(rig.bind().service(&mut c, &h, req)).unwrap().state,
            State::Direct
        );
        h.run(rig.bind().stop(&mut c, &h)).unwrap();
        check(&rig.log.actions).unwrap();
    }
}
#[test]
fn dual_attachment_disconnect_and_priority() {
    let h = clock();
    let mut rig = Rig::default();
    let mut c = Controller::new(TEST).unwrap();
    h.run(rig.bind().start(&mut c, &h, Some(Input::Wireless)))
        .unwrap();
    let mut req = request(h.now(), Input::Wireless);
    let u = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
    assert_eq!(u.state, State::Direct);
    assert_eq!(rig.wireless.point, PRESET);
    req.usb = Some(GOAL);
    let wired = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
    assert_eq!(wired.point, Some(PRESET));
    assert_eq!(rig.usb.point, PRESET);
    assert_eq!(rig.wireless.point, FIXED);
    check(&rig.log.actions).unwrap();
    rig.log.actions.clear();
    req.usb = None;
    let mut path = rig.bind();
    path.usb = None;
    let wireless = h.run(path.service(&mut c, &h, req)).unwrap();
    assert_eq!(wireless.state, State::Direct);
    assert_eq!(rig.wireless.point, PRESET);
    assert_eq!(
        rig.log.actions[..2],
        [Action::Stop, Action::Route(Route::Off)]
    );
    assert!(!rig.log.actions.contains(&Action::Set(Mode::Fixed)));
    h.run(rig.bind().stop(&mut c, &h)).unwrap();
    check(&rig.log.actions).unwrap();
}
#[test]
fn voltage_hysteresis_state_of_charge_and_demand_hold() {
    let h = clock();
    let mut rig = Rig::default();
    let mut c = Controller::new(TEST).unwrap();
    h.run(rig.bind().start(&mut c, &h, None)).unwrap();
    for (v, soc, current, expected) in [
        (3_490_000, 3500, 4_500_000, State::Buck),
        (3_550_000, 3500, 4_500_000, State::Direct),
        (3_490_000, 3500, 4_500_000, State::Direct),
        (3_399_999, 3500, 4_500_000, State::Buck),
        (4_000_000, 8500, 4_500_000, State::Buck),
        (4_000_000, 8499, 4_500_000, State::Direct),
        (4_250_000, 8500, 4_500_000, State::Direct),
        (4_000_000, 8000, 1_500_000, State::Buck),
        (4_000_000, 8000, 1_799_999, State::Buck),
        (4_000_000, 8000, 2_000_000, State::Direct),
    ] {
        let mut req = request(h.now(), Input::Usb);
        req.usb.as_mut().unwrap().charge_ua = current;
        req.reading.as_mut().unwrap().pack = Pack::new(v, 1_200_000, 25_000, soc).unwrap();
        let u = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
        assert_eq!(u.state, expected, "voltage {v} SOC {soc} current {current}");
    }
    h.run(rig.bind().stop(&mut c, &h)).unwrap();
    check(&rig.log.actions).unwrap();
}
#[test]
fn withdrawal_on_invalid_readings() {
    for case in 0..5 {
        let h = clock();
        let mut rig = Rig::default();
        let mut c = Controller::new(TEST).unwrap();
        h.run(rig.bind().start(&mut c, &h, None)).unwrap();
        let mut req = request(h.now(), Input::Wireless);
        let u = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
        assert_eq!(u.state, State::Direct);
        let reason = match case {
            0 => {
                req.reading = None;
                Reason::Stale
            }
            1 => {
                h.advance(TEST.max_age);
                Reason::Stale
            }
            2 => {
                req.reading.as_mut().unwrap().at = h.now() + ms(1);
                Reason::Stale
            }
            3 => {
                req.reading.as_mut().unwrap().pack.temperature_mc = -1;
                Reason::Temperature
            }
            _ => {
                req.reading.as_mut().unwrap().pack.temperature_mc = 48_000;
                Reason::Temperature
            }
        };
        let u = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
        assert_eq!(u.reason, reason);
        assert_eq!(u.state, State::Idle);
        assert_eq!(u.next, None);
        assert!(!rig.pump.on);
        assert_eq!(rig.wireless.point, FIXED);
        assert!(
            !rig.log
                .actions
                .iter()
                .any(|a| matches!(a, Action::Reduce(_)))
        );
        check(&rig.log.actions).unwrap();
    }
}
#[test]
fn mitigation_targets_each_output_and_acknowledges_after_io() {
    for input in [Input::Usb, Input::Wireless] {
        let h = clock();
        let mut rig = Rig::default();
        let mut c = Controller::new(TEST).unwrap();
        h.run(rig.bind().start(&mut c, &h, None)).unwrap();
        let req = request(h.now(), input);
        let wired = input == Input::Usb;
        let mut cooler = c.cooler(req);
        assert_eq!(cooler.maximum(), 3);
        assert_eq!(cooler.current(), 0);
        assert_eq!(
            h.run(cooler.cool(&mut rig.bind(), &h, 4)),
            Err(Error::Invalid(Invalid::Cooling))
        );
        h.run(cooler.cool(&mut rig.bind(), &h, 1)).unwrap();
        assert_eq!(cooler.current(), 1);
        let current = if wired { 1_500_000 } else { 1_000_000 };
        assert_eq!(
            rig.primary.0,
            Route::Direct {
                input,
                input_ua: current,
                charge_ua: current * 2
            }
        );
        h.run(cooler.cool(&mut rig.bind(), &h, 2)).unwrap();
        let load = Load {
            float_uv: GOAL.float_uv,
            charge_ua: if wired { 1_000_000 } else { 500_000 },
            input_ua: if wired { 800_000 } else { 400_000 },
        };
        assert_eq!(rig.primary.0, Route::Charge(input, load));
        h.run(cooler.cool(&mut rig.bind(), &h, 3)).unwrap();
        assert_eq!(rig.primary.0, Route::Off);
        h.run(cooler.cool(&mut rig.bind(), &h, 0)).unwrap();
        assert!(rig.pump.on);
        check(&rig.log.actions).unwrap();
        rig.log.fail = Some((rig.log.actions.len() + 1, hw::Kind::Timeout));
        assert!(h.run(cooler.cool(&mut rig.bind(), &h, 3)).is_err());
        assert_eq!(cooler.current(), 0);
        assert_eq!(c.level(), 3);
        assert_eq!(c.state(), State::Failed);
        assert_eq!(rig.primary.0, Route::Off);
    }
}
#[test]
fn overcurrent_windows_derate_and_recover() {
    let h = clock();
    let mut rig = Rig::default();
    let mut c = Controller::new(TEST).unwrap();
    let mut req = request(h.now(), Input::Usb);
    let goal = req.usb.as_mut().unwrap();
    goal.program = None;
    goal.charge_ua = 2_200_000;
    h.run(rig.bind().start(&mut c, &h, None)).unwrap();
    let u = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
    assert_eq!(u.state, State::Buck);
    for (count, offset) in [(3, 100_000), (u32::MAX, 200_000), (2, 0), (0, 0)] {
        assert_eq!(c.warn(h.now(), count).unwrap(), Some(h.now() + s(9)));
        h.advance(s(9));
        req.reading.as_mut().unwrap().at = h.now();
        let u = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
        assert_eq!(c.backoff_ua(), offset);
        let Route::Charge(_, load) = u.route else {
            panic!()
        };
        assert_eq!(load.charge_ua, 2_200_000 - offset);
    }
    check(&rig.log.actions).unwrap();
}
#[test]
fn qualified_taper_observations() {
    let h = clock();
    let mut rig = Rig::default();
    let mut c = Controller::new(TEST).unwrap();
    let mut req = request(h.now(), Input::Usb);
    h.run(rig.bind().start(&mut c, &h, None)).unwrap();
    assert_eq!(
        h.run(rig.bind().service(&mut c, &h, req)).unwrap().state,
        State::Direct
    );
    req.intent = Intent::Taper;
    let u = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
    assert_eq!(u.state, State::Direct);
    for current in [1_800_000, 1_200_000, 1_200_000, 1_200_000] {
        h.advance(s(2));
        req.reading.as_mut().unwrap().pack.current_ua = current;
        let u = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
        assert_ne!(u.state, State::Idle);
    }
    assert_eq!(c.state(), State::Buck);
    assert_eq!(rig.usb.point, FIXED);
    let targets: Vec<_> = rig
        .log
        .actions
        .iter()
        .filter_map(|a| match a {
            Action::Prepare(_, t) => Some((t.float_uv, t.input_ua)),
            _ => None,
        })
        .collect();
    assert_eq!(
        targets,
        [
            (4_350_000, 2_000_000),
            (4_320_000, 1_950_000),
            (4_320_000, 1_650_000)
        ]
    );
    check(&rig.log.actions).unwrap();
}
#[test]
fn orderly_release_can_be_preempted_by_a_new_trip() {
    for emergency in [false, true] {
        let h = clock();
        let mut rig = Rig::default();
        let mut c = Controller::new(TEST).unwrap();
        let mut req = request(h.now(), Input::Wireless);
        rig.pump
            .reductions
            .extend([8_460_000, 8_420_000].map(|uv| Reduction {
                point: Point { uv, ..PRESET },
                after: ms(60),
            }));
        h.run(rig.bind().start(&mut c, &h, None)).unwrap();
        let u = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
        assert_eq!(u.state, State::Direct);
        req.intent = Intent::Release;
        h.advance(ms(500));
        let u = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
        assert_eq!(u.reason, Reason::Releasing);
        assert_eq!(u.state, State::Reducing);
        assert_eq!(u.next, Some(h.now() + ms(60)));
        assert_eq!(u.point.unwrap().uv, 8_460_000);
        if emergency {
            h.run(c.cooler(req).cool(&mut rig.bind(), &h, 3)).unwrap();
            assert_eq!(rig.pump.reductions.len(), 1);
        } else {
            h.advance(ms(60));
            let u = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
            assert_eq!(u.point.unwrap().uv, 8_420_000);
            h.advance(ms(60));
            let u = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
            assert_eq!(u.state, State::Idle);
        }
        assert_eq!(rig.primary.0, Route::Off);
        assert_eq!(rig.wireless.point, FIXED);
        check(&rig.log.actions).unwrap();
    }
}
#[test]
fn invalid_configuration_and_clock_end() {
    let mut cfg = TEST;
    cfg.usb.direct.start_uv = 2;
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Profile))
    ));
    cfg = TEST;
    cfg.timeouts.wired = ms(0);
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Intervals))
    ));
    cfg = TEST;
    cfg.backoff.as_mut().unwrap().trigger = 0;
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Cooling))
    ));
    let h = clock();
    let mut rig = Rig::default();
    let mut c = Controller::new(TEST).unwrap();
    h.run(rig.bind().start(&mut c, &h, None)).unwrap();
    let end = Instant::from_nanos(u64::MAX - 1);
    h.advance(end.since(h.now()));
    assert_eq!(
        h.run(rig.bind().service(&mut c, &h, request(h.now(), Input::Usb))),
        Err(Error::Device(Fault::Clock))
    );
    assert_eq!(c.state(), State::Failed);
}
