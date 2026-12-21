//! Runtime refresh and display-light timing.
use super::{HIGH, fixture, glass};
use dsi_model::CHANNEL;
use gs_cm4::{
    Acl, Config, Controller, Error, Hbm, Idle, Insertion, Invalid, Rate, Revision, Scan, State, Te,
    Te2, Wait, sync::Presentation,
};
use hw::{
    Bound, Instant,
    time::{ms, us},
};

#[test]
fn multi_te_skips_the_single_te_divider() {
    let (s, mut bus, mut panel) = fixture();
    let mut single = HIGH;
    single.mode.scan = Scan::Variable(Te::Hz120);
    for (index, settings) in [HIGH, single, HIGH].into_iter().enumerate() {
        let mark = bus.log.len();
        if index == 0 {
            s.run(panel.enable(&mut bus, &s, settings)).unwrap();
        } else {
            s.run(panel.update(&mut bus, &s, settings)).unwrap();
        }
        let writes = &bus.log[mark..];
        let divider = writes
            .iter()
            .filter(|p| p.data == [0xb0, 0, 2, 0xb9])
            .count();
        let window = writes
            .windows(3)
            .find(|w| w[1].data == [0xb0, 0, 8, 0xb9])
            .unwrap();
        if settings == single {
            assert_eq!(divider, 1);
            assert_eq!(window[0].data, [0xb9, 0x51]);
            assert_eq!(glass(&mut bus).param(0xb9, 2), Some([0].as_slice()));
        } else {
            assert_eq!(divider, 0);
            assert_eq!(window[0].data, [0xb9, 0x61]);
            assert_eq!(
                window[2].data,
                [0xb9, 0x0b, 0x1f, 0, 0x1f, 5, 0x6f, 0, 0x1f]
            );
        }
    }
}

#[test]
fn ambient_exit_waits_before_manual_peak_before_off_and_before_normal() {
    let frame = us(34_334);
    let off = frame * 2 + ms(5);
    let finish = off + frame;
    for blank in [false, true] {
        for (at, commands) in [
            (frame.checked_sub(us(1)).unwrap(), 0),
            (frame, 6),
            (off.checked_sub(us(1)).unwrap(), 6),
            (off, 9),
            (finish.checked_sub(us(1)).unwrap(), 9),
        ] {
            let (s, mut b, mut panel) = fixture();
            let mut lp = HIGH;
            lp.mode.scan = Scan::LowPower;
            s.run(panel.enable(&mut b, &s, lp)).unwrap();
            if blank {
                s.run(panel.blank(&mut b, &s)).unwrap();
            }
            b.log.clear();
            let before = panel.state();
            let start = s.now();
            let outcome = if blank {
                s.run_within(at, panel.unblank(&mut b, &s, HIGH))
            } else {
                s.run_within(at, panel.update(&mut b, &s, HIGH))
            };
            assert_eq!(outcome, None);
            assert_eq!(b.log.len(), commands);
            if commands == 0 {
                assert_eq!(panel.state(), before);
            } else {
                assert_eq!(b.log[1].data, [0xbd, 0x21]);
                assert_eq!(b.log[2].data, [0xb0, 0, 1, 0x60]);
                assert_eq!(b.log[3].data, [0x60, 0]);
                assert_eq!(b.log[4].data, [0xf7, 15]);
                if commands == 9 {
                    assert_eq!(b.log[7].data, [0x53, 0x20]);
                }
                assert_eq!(panel.state(), State::Changing);
                let until = if commands == 6 { off } else { finish };
                s.run(panel.settle_power(&s));
                assert_eq!(s.now().since(start), until);
                assert_eq!(b.log.len(), commands);
            }
        }
    }
}

#[test]
fn unconfirmed_ambient_exit_batch_settles_after_recovering_the_link() {
    // Lose the final F0 lock write in each group. The host may have
    // already transmitted the entire batch, including the mode change.
    let frame = us(34_334);
    for (cut, hold) in [(5, frame + ms(5)), (8, frame)] {
        let (s, mut b, mut panel) = fixture();
        let mut lp = HIGH;
        lp.mode.scan = Scan::LowPower;
        s.run(panel.enable(&mut b, &s, lp)).unwrap();
        b.log.clear();
        b.inject(cut, hw::Kind::Gone);
        assert_eq!(s.run(panel.update(&mut b, &s, HIGH)), Err(Error::Gone));
        assert_eq!(panel.state(), State::Failed);
        s.advance(ms(12));
        let recovered = s.now();
        assert_eq!(s.run_within(ms(2), panel.settle_power(&s)), None);
        s.run(panel.settle_power(&s));
        assert_eq!(s.now().since(recovered), hold);
        assert_eq!(b.log.len(), cut);
    }
}

#[test]
fn floor_and_manual_are_distinct_in_normal_and_always_on_modes() {
    let (s, mut bus, mut panel) = fixture();
    s.run(panel.enable(&mut bus, &s, HIGH)).unwrap();
    let manual = HIGH.with_refresh(Rate::Hz1, true).unwrap();
    assert_eq!(manual.features.insertion, Insertion::Manual(Rate::Hz1));
    s.run(panel.update(&mut bus, &s, manual)).unwrap();
    s.run(panel.insert_frame(&mut bus, &s)).unwrap();
    assert_eq!(glass(&mut bus).param(0xbd, 0x10), Some([0x33].as_slice()));

    for (rate, value) in [
        (Rate::Hz1, 7),
        (Rate::Hz10, 3),
        (Rate::Hz30, 2),
        (Rate::Hz60, 1),
        (Rate::Hz80, 4),
        (Rate::Hz120, 0),
    ] {
        let next = HIGH.with_refresh(rate, false).unwrap();
        s.run(panel.update(&mut bus, &s, next)).unwrap();
        assert_eq!(panel.settings().unwrap().refresh(), rate);
        assert!(s.run(panel.insert_frame(&mut bus, &s)).is_err());
        let p = glass(&mut bus);
        assert_eq!(p.param(0x60, 0), Some([value].as_slice()));
        assert_eq!(p.param(0xbd, 0), Some([0x21, 0x41].as_slice()));
        assert_eq!(p.param(0xbd, 0x80), Some([0x16].as_slice()));
        assert_eq!(p.param(0xbd, 0x10), Some([0].as_slice()));
        let early = if rate == Rate::Hz80 { 0x81 } else { 1 };
        assert_eq!(p.param(0xbd, 1), Some([early].as_slice()));
    }
    let count = bus.log.len();
    s.run(panel.commit(&mut bus, &s, Rate::Hz120, None))
        .unwrap();
    assert_eq!(bus.log.len(), count);
    assert_eq!(
        HIGH.with_refresh(Rate::Hz120, true),
        panel.settings().ok_or(Invalid::State.into())
    );
    assert_eq!(
        HIGH.with_refresh(Rate::Hz80, true),
        Err(Invalid::Mode.into())
    );
    assert_eq!(
        HIGH.with_refresh(Rate::Hz60, true)
            .unwrap()
            .features
            .insertion,
        Insertion::Auto(Idle::Hz1)
    );
    let mut next = HIGH;
    next.features.te2 = Te2::Changeable;
    next = next.with_refresh(Rate::Hz60, true).unwrap();
    assert_eq!(next.features.insertion, Insertion::Auto(Idle::Hz30));
    s.run(panel.update(&mut bus, &s, next)).unwrap();
    assert_eq!(
        glass(&mut bus).param(0xbd, 0x12),
        Some([0, 0, 6].as_slice())
    );
    next.mode.scan = Scan::LowPower;
    for (rate, insertion) in [
        (Rate::Hz1, Insertion::Auto(Idle::Hz1)),
        (Rate::Hz10, Insertion::Auto(Idle::Hz10)),
        (Rate::Hz30, Insertion::Off),
    ] {
        let lp = next.with_refresh(rate, true).unwrap();
        assert_eq!(lp.features.insertion, insertion);
        s.run(panel.update(&mut bus, &s, lp)).unwrap();
    }
}

#[test]
fn clamp_low_light_and_restore_normal_compensation_before_aod() {
    let (s, mut bus, _) = fixture();
    let mut panel = Controller::new(Config::new(CHANNEL, Revision::Proto11)).unwrap();
    panel.prepared(&s);
    let mut next = HIGH;
    next.brightness = 1;
    s.run(panel.enable(&mut bus, &s, next)).unwrap();
    assert_eq!(panel.settings().unwrap().brightness, 1);
    assert_eq!(glass(&mut bus).panel.brightness, 184);
    s.run(panel.brightness(&mut bus, &s, 0)).unwrap();
    assert!(glass(&mut bus).blank);
    s.run(panel.brightness(&mut bus, &s, 183)).unwrap();
    assert_eq!(glass(&mut bus).panel.brightness, 184);
    next.features.hbm = Hbm::FlatZ;
    next.features.acl = Acl::Enhanced;
    next.brightness = 3800;
    glass(&mut bus).ratio = 1000;
    s.run(panel.update(&mut bus, &s, next)).unwrap();
    assert_eq!(glass(&mut bus).acl, 2);
    let mark = bus.log.len();
    let mut lp = next;
    lp.mode.scan = Scan::LowPower;
    s.run(panel.update(&mut bus, &s, lp)).unwrap();
    let writes = &bus.log[mark..];
    let normal = writes.iter().position(|r| r.data == [0x53, 0x20]).unwrap();
    let restore = writes
        .iter()
        .position(|r| r.data == [0x92, 0, 0, 0xff, 0xd0])
        .unwrap();
    let aod = writes.iter().position(|r| r.data == [0x53, 0x24]).unwrap();
    let off = writes.iter().position(|r| r.data == [0x55, 0]).unwrap();
    assert!(normal < restore && restore < aod && off < aod);
    assert_eq!(glass(&mut bus).acl, 0);
    s.run(panel.update(&mut bus, &s, next)).unwrap();
    assert_eq!(glass(&mut bus).acl, 2);
    assert_eq!(glass(&mut bus).panel.control, 0xe0);
}

#[test]
fn presentation_before_and_after_last_update() {
    let (s, mut bus, mut panel) = fixture();
    s.run(panel.enable(&mut bus, &s, HIGH)).unwrap();
    let now = s.now();
    for (future, delta, interval, expected) in [
        (true, 0, 0, 0),
        (true, 6000, 0, 1834),
        (true, 1500, 0, 1500),
        (true, 15000, 20000, 0),
        (false, 1000, 0, 3167),
        (false, 7200, 0, 1133),
        (false, 2300, 16000, 0),
        (false, 6500, 16000, 5334),
        (false, 15000, 16000, 1000),
        (false, 8333 + 1000, 0, 3167),
        (true, 100, 3000, 0),
    ] {
        let before = Instant::from_nanos(now.as_nanos() - 1000 * (273 + delta));
        let after = Instant::from_nanos(now.as_nanos() - 273_000) + us(delta);
        let p = Presentation {
            expected: if future { after } else { before },
            interval_us: interval,
        };
        assert_eq!(p.delay(HIGH, now, ms(2)), Ok(us(expected)));
        let mut base = HIGH;
        base.mode.scan = Scan::Variable(Te::Hz120);
        assert_eq!(p.delay(base, now, ms(2)), Ok(us(0)));
    }
    let p = Presentation {
        expected: now + us(5727),
        interval_us: 0,
    };
    assert_eq!(p.delay(HIGH, now, ms(5)), Err(Invalid::Timing.into()));
    let count = bus.log.len();
    assert!(
        s.run_within(us(50), panel.brightness_at(&mut bus, &s, 7, p))
            .is_none()
    );
    assert_eq!(bus.log.len(), count);
    assert_eq!(panel.state(), State::Running);
    s.run(panel.brightness_at(&mut bus, &s, 7, p)).unwrap();
    assert_eq!(s.now().since(now), us(1834));
    assert_eq!(glass(&mut bus).panel.brightness, 176);
}

#[test]
fn synchronization_rechecks_te_and_can_resume_after_backlight_issue() {
    let (s, mut bus, mut panel) = fixture();
    s.run(panel.enable(&mut bus, &s, HIGH)).unwrap();
    let mut next = HIGH;
    next.brightness += 1;
    let mark = bus.log.len();
    let start = s.now();
    let window = HIGH.command_window(ms(1)).unwrap();
    assert_eq!((window.opens, window.closes), (us(286), us(3166)));
    assert!(
        s.run_within(
            us(50),
            panel.update_on_te(&mut bus, &s, next, || Ok(Some(start)))
        )
        .is_none()
    );
    assert_eq!(bus.log.len(), mark);
    assert_eq!(panel.state(), State::Running);
    assert!(
        s.run_within(
            ms(1),
            panel.update_on_te(&mut bus, &s, next, || Ok(Some(start)))
        )
        .is_none()
    );
    assert_eq!(bus.log.len(), mark + 1);
    assert_eq!(panel.state(), State::Settling);
    assert_eq!(panel.settings(), Some(next));
    assert_eq!(
        s.run(panel.brightness(&mut bus, &s, 5)),
        Err(Invalid::Pending.into())
    );
    assert_eq!(
        s.run(panel.settle(&s, || Err(Error::Gone))),
        Err(Error::Gone)
    );
    assert_eq!(panel.state(), State::Settling);
    let fresh = start + us(4166);
    s.run(panel.update_on_te(&mut bus, &s, next, || Ok(Some(fresh))))
        .unwrap();
    assert!(s.now() >= fresh);
    assert_eq!(bus.log.len(), mark + 1);
    assert_eq!(panel.state(), State::Running);
    let changed = next.with_refresh(Rate::Hz60, false).unwrap();
    s.run(panel.update_on_te(&mut bus, &s, changed, || Ok(Some(fresh))))
        .unwrap();
    assert_eq!(panel.state(), State::Running);
    assert!(window.contains(fresh, s.now()));
}

#[test]
fn stale_or_missing_te_never_sends_a_command() {
    let (s, mut bus, _) = fixture();
    let mut cfg = Config::new(CHANNEL, Revision::Mp);
    cfg.timeouts.te = Bound::new(ms(1), us(0));
    assert!(Controller::new(cfg).is_err());
    cfg.timeouts.te = Bound::new(ms(1), us(100));
    let mut panel = Controller::new(cfg).unwrap();
    panel.prepared(&s);
    s.run(panel.enable(&mut bus, &s, HIGH)).unwrap();
    let mark = bus.log.len();
    let mut next = HIGH;
    next.features.hbm = Hbm::On;
    for edge in [Some(Instant::ZERO), None] {
        assert!(matches!(
            s.run(panel.update_on_te(&mut bus, &s, next, || Ok(edge))),
            Err(Error::Timeout {
                waiting_for: Wait::Command,
                ..
            })
        ));
    }
    assert_eq!(
        s.run(panel.update_on_te(&mut bus, &s, next, || Err(Error::Gone))),
        Err(Error::Gone)
    );
    assert_eq!(bus.log.len(), mark);
    assert_eq!(panel.state(), State::Running);
    let edge = s.now();
    assert!(matches!(
        s.run(panel.update_on_te(&mut bus, &s, next, || Ok(Some(edge)))),
        Err(Error::Timeout {
            waiting_for: Wait::Backlight,
            ..
        })
    ));
    assert_eq!(panel.state(), State::Settling);
    assert_eq!(panel.settings(), Some(next));
    let count = bus.log.len();
    s.run(panel.settle(&s, || Ok(Some(s.now())))).unwrap();
    assert_eq!(bus.log.len(), count);
    assert_eq!(panel.state(), State::Running);
}
