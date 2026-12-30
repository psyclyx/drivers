//! Over-voltage, over-current, temperature, missing data, lost control
//! and unconfirmed shutdown all end with the path open or an error.
mod common;
use common::{BATTERY, S, charge, fast, run, sim};
use hw::{Kind, time::ms};
use proptest::prelude::*;
use qcom_pmic_glink::{
    Charger, Controller, Error, FastLimits, Fault, Invalid, MAX_MESSAGE, Offer, Phase, Property,
    Protocol, Role, Serviced, Session, Timeouts, Trip, Unsupported, VoocEvent, events::code,
};
use qcom_pmic_glink_model::{Fault as Failure, Model, ModelConfig};

const BOTH: [Protocol; 2] = [Protocol::Pps, Protocol::Ufcs];
fn with(m: &mut Model, f: impl FnOnce(&S, &mut Controller<'_>, &mut Model)) {
    let s = sim();
    let mut rx = [0; MAX_MESSAGE];
    let mut c = Controller::new(Role::Router, Timeouts::LINUX, &mut rx).unwrap();
    c.start(&s).unwrap();
    f(&s, &mut c, m);
}
/// Run `f` with a session that charges at 9 V 4 A.
fn charging(p: Protocol, f: impl FnOnce(&S, &mut Controller<'_>, &mut Model, &mut Session)) {
    with(&mut Model::default(), |s, c, m| {
        let mut x = Session::new(p, fast()).unwrap();
        run(s, x.begin(&mut c.client(m), s)).unwrap();
        run(s, x.request(&mut c.client(m), s, 9000, 4000)).unwrap();
        assert_eq!(m.firmware.get(Property::PATH), 0);
        let o = run(s, x.connect(&mut c.client(m), s)).unwrap();
        assert_eq!((o.mv, o.ma, x.phase()), (9000, 4000, Phase::Charging));
        assert_eq!(m.firmware.get(Property::PATH), 1);
        m.firmware.writes.clear();
        f(s, c, m, &mut x);
    });
}
/// The path opened before anything else and the protocol ended.
fn stopped(p: Protocol, m: &Model, x: &Session) {
    assert_eq!(m.firmware.get(Property::PATH), 0);
    assert_eq!(m.firmware.writes[0], (Property::PATH, 0));
    let exit = match p {
        Protocol::Pps => (Property::FIXED_PDO, 5000),
        Protocol::Ufcs => (Property::UFCS_EXIT, 1),
    };
    assert_eq!(m.firmware.writes[1], exit);
    assert_eq!((x.phase(), x.setpoint()), (Phase::Idle, None));
}
#[allow(clippy::needless_pass_by_value)] // takes the call result directly
fn tripped<T: core::fmt::Debug + PartialEq>(r: Result<T, Error>, trip: Trip) {
    assert_eq!(r, Err(Fault::Tripped(trip).into()));
}
#[test]
fn healthy_session_supervises_and_ends() {
    for p in BOTH {
        charging(p, |s, c, m, x| {
            for _ in 0..5 {
                s.advance(ms(500));
                run(s, x.check(&mut c.client(m), s)).unwrap();
            }
            run(s, x.request(&mut c.client(m), s, 9500, 3500)).unwrap();
            assert_eq!(x.phase(), Phase::Charging);
            assert_eq!(run(s, x.check(&mut c.client(m), s)).unwrap().mv, 9500);
            m.firmware.writes.clear();
            run(s, x.end(&mut c.client(m), s)).unwrap();
            stopped(p, m, x);
            run(s, x.end(&mut c.client(m), s)).unwrap();
            run(s, x.begin(&mut c.client(m), s)).unwrap();
        });
    }
}
type Change = Box<dyn Fn(&mut Model)>;
#[test]
fn every_limit_opens_the_path() {
    let set = |p: Property, v: i32| move |m: &mut Model| m.firmware.set(p, v.cast_unsigned());
    let cases: Vec<(Trip, Change)> = vec![
        (
            Trip::BatteryVoltage,
            Box::new(set(Property::VOLTAGE, 4_500_001)),
        ),
        (
            Trip::BatteryCurrent,
            Box::new(set(Property::CURRENT, 9_000_001)),
        ),
        (
            Trip::BatteryCurrent,
            Box::new(set(Property::CURRENT, -9_000_001)),
        ),
        (
            Trip::BatteryCurrent,
            Box::new(set(Property::CURRENT, i32::MIN)),
        ),
        (Trip::Hot, Box::new(set(Property::TEMPERATURE, 4501))),
        (Trip::Cold, Box::new(set(Property::TEMPERATURE, -1))),
        (Trip::Telemetry, Box::new(set(Property::TEMPERATURE, -4000))),
        (Trip::Telemetry, Box::new(set(Property::VOLTAGE, 0))),
        (Trip::Unplugged, Box::new(set(Property::USB_PRESENT, 0))),
        (
            Trip::SourceVoltage,
            Box::new(|m| m.firmware.output(9320, 4000)),
        ),
        (
            Trip::SourceCurrent,
            Box::new(|m| m.firmware.output(9000, 4250)),
        ),
        (Trip::Source, Box::new(|m| m.firmware.output(0, 0))),
    ];
    for p in BOTH {
        for (trip, change) in &cases {
            charging(p, |s, c, m, x| {
                change(m);
                tripped(run(s, x.check(&mut c.client(m), s)), *trip);
                stopped(p, m, x);
            });
            // The same condition refuses to close an open path.
            with(&mut Model::default(), |s, c, m| {
                let mut x = Session::new(p, fast()).unwrap();
                run(s, x.begin(&mut c.client(m), s)).unwrap();
                run(s, x.request(&mut c.client(m), s, 9000, 4000)).unwrap();
                change(m);
                tripped(run(s, x.connect(&mut c.client(m), s)), *trip);
                assert!(!m.firmware.writes.contains(&(Property::PATH, 1)));
            });
        }
    }
    charging(Protocol::Ufcs, |s, c, m, x| {
        m.firmware.set(Property::UFCS_SOURCE_HIGH, 0x8350);
        tripped(
            run(s, x.check(&mut c.client(m), s)),
            Trip::SourceTemperature,
        );
        stopped(Protocol::Ufcs, m, x);
    });
}
#[test]
fn missing_answers_and_notices_open_the_path() {
    for p in BOTH {
        let source = match p {
            Protocol::Pps => Property::PPS_STATUS,
            Protocol::Ufcs => Property::UFCS_SOURCE_LOW,
        };
        for (q, trip) in [
            (Property::VOLTAGE, Trip::Telemetry),
            (Property::CURRENT, Trip::Telemetry),
            (Property::TEMPERATURE, Trip::Telemetry),
            (Property::USB_PRESENT, Trip::Telemetry),
            (source, Trip::Source),
        ] {
            for fault in [Failure::Silent(q), Failure::Status(q, 1)] {
                charging(p, |s, c, m, x| {
                    m.inject(fault);
                    tripped(run(s, x.check(&mut c.client(m), s)), trip);
                    stopped(p, m, x);
                });
            }
        }
        for n in [
            code::VBUS_ADC,
            code::PD_SOFT_RESET,
            code::SWITCH_ERROR,
            code::UFCS_OPEN,
            code::BATTERY_RESET,
            code::UFCS_EXIT,
            code::HARD_RESET,
        ] {
            charging(p, |s, c, m, x| {
                m.notify(n);
                tripped(run(s, x.check(&mut c.client(m), s)), Trip::Notified(n));
                stopped(p, m, x);
                // Only the VBUS measurement still waits for the charger.
                assert_eq!(c.events().contains(n), n == code::VBUS_ADC);
            });
        }
        // The firmware opened the path by itself.
        charging(p, |s, c, m, x| {
            m.firmware.set(Property::PATH, 0);
            tripped(run(s, x.check(&mut c.client(m), s)), Trip::Command);
        });
        charging(p, |s, c, m, x| {
            s.advance(ms(1001));
            tripped(run(s, x.check(&mut c.client(m), s)), Trip::Late);
            stopped(p, m, x);
        });
        charging(p, |s, c, m, x| {
            s.advance(ms(1001));
            tripped(
                run(s, x.request(&mut c.client(m), s, 9000, 4000)),
                Trip::Late,
            );
            stopped(p, m, x);
        });
    }
}
#[test]
fn setpoints_outside_limits_or_offers_send_nothing() {
    for p in BOTH {
        with(&mut Model::default(), |s, c, m| {
            let mut x = Session::new(p, fast()).unwrap();
            let r = run(s, x.request(&mut c.client(m), s, 9000, 4000));
            assert_eq!(r, Err(Invalid::Session.into()));
            run(s, x.begin(&mut c.client(m), s)).unwrap();
            m.firmware.writes.clear();
            for (mv, ma) in [
                (10_020, 1000),
                (9000, 6050),
                (10_000, 5050),
                (0, 1000),
                (9000, 0),
                (u32::MAX, 1000),
                (9000, u32::MAX),
            ] {
                let r = run(s, x.request(&mut c.client(m), s, mv, ma));
                assert_eq!(r, Err(Invalid::Setpoint { mv, ma }.into()));
            }
            for (mv, ma) in [(9005, 1000), (3000, 1000), (9000, 1010)] {
                let r = run(s, x.request(&mut c.client(m), s, mv, ma));
                assert_eq!(r, Err(Invalid::Offer.into()));
            }
            assert_eq!(m.firmware.writes, []);
            assert_eq!(x.phase(), Phase::Offered);
            let r = run(s, x.connect(&mut c.client(m), s));
            assert_eq!(r, Err(Invalid::Session.into()));
        });
    }
}
#[test]
fn an_unconfirmed_path_is_reported_and_the_input_cut() {
    for p in BOTH {
        charging(p, |s, c, m, x| {
            m.inject(Failure::Stuck(Property::PATH));
            m.firmware.set(Property::TEMPERATURE, 6000);
            let r = run(s, x.check(&mut c.client(m), s));
            assert_eq!(r, Err(Fault::Unconfirmed.into()));
            assert_eq!(x.phase(), Phase::Unknown);
            assert_eq!(m.firmware.writes.last(), Some(&(Property::USB_LIMIT, 0)));
            let r = run(s, x.check(&mut c.client(m), s));
            assert_eq!(r, Err(Invalid::Session.into()));
            let r = run(s, x.end(&mut c.client(m), s));
            assert_eq!(r, Err(Fault::Unconfirmed.into()));
        });
        // A lost write acknowledgement is resolved by the switch state.
        charging(p, |s, c, m, x| {
            m.firmware.set(Property::VOLTAGE, 5_000_000);
            m.inject(Failure::Mute(0x300));
            tripped(run(s, x.check(&mut c.client(m), s)), Trip::BatteryVoltage);
            stopped(p, m, x);
        });
        // The path never closed.
        with(&mut Model::default(), |s, c, m| {
            m.inject(Failure::Stuck(Property::PATH));
            let mut x = Session::new(p, fast()).unwrap();
            run(s, x.begin(&mut c.client(m), s)).unwrap();
            run(s, x.request(&mut c.client(m), s, 9000, 4000)).unwrap();
            tripped(run(s, x.connect(&mut c.client(m), s)), Trip::Command);
        });
    }
}
#[test]
fn cancelled_or_rebooted_sessions_only_accept_end() {
    for p in BOTH {
        charging(p, |s, c, m, x| {
            m.inject(Failure::Silent(Property::VOLTAGE));
            assert!(s.run_within(ms(20), x.check(&mut c.client(m), s)).is_none());
            assert_eq!(x.phase(), Phase::Unknown);
            let r = run(s, x.request(&mut c.client(m), s, 9000, 4000));
            assert_eq!(r, Err(Invalid::Session.into()));
            m.firmware.writes.clear();
            run(s, x.end(&mut c.client(m), s)).unwrap();
            stopped(p, m, x);
        });
        charging(p, |s, c, m, x| {
            m.reboot();
            assert_eq!(run(s, x.check(&mut c.client(m), s)), Err(Error::Gone));
            assert_eq!(x.phase(), Phase::Unknown);
            assert_eq!(run(s, x.end(&mut c.client(m), s)), Err(Error::Gone));
            c.start(s).unwrap();
            run(s, x.end(&mut c.client(m), s)).unwrap();
            assert_eq!(x.phase(), Phase::Idle);
        });
    }
}
#[test]
fn adapters_without_a_usable_output_are_refused() {
    with(&mut Model::default(), |s, c, m| {
        m.inject(Failure::NoHandshake);
        let mut x = Session::new(Protocol::Ufcs, fast()).unwrap();
        let r = run(s, x.begin(&mut c.client(m), s));
        assert!(matches!(r, Err(Error::Timeout { .. })));
        assert_eq!(x.phase(), Phase::Idle);
    });
    let cfg = ModelConfig {
        ufcs: vec![0],
        pdos: vec![0x0001_912c],
        ..ModelConfig::default()
    };
    for p in BOTH {
        with(&mut Model::new(cfg.clone()), |s, c, m| {
            let mut x = Session::new(p, fast()).unwrap();
            let r = run(s, x.begin(&mut c.client(m), s));
            assert_eq!(r, Err(Unsupported::Adapter.into()));
            // A path that someone else left closed is opened, not used.
            m.firmware.set(Property::PATH, 1);
            let r = run(s, x.begin(&mut c.client(m), s));
            assert_eq!(r, Err(Fault::Verify(Property::PATH.id).into()));
            assert_eq!(m.firmware.get(Property::PATH), 0);
        });
    }
}
#[test]
fn impossible_limits_are_rejected() {
    for f in [
        |l: &mut FastLimits| l.source.max_uv = 0,
        |l: &mut FastLimits| l.source.max_ua = 0,
        |l: &mut FastLimits| l.source.max_uw = 0,
        |l: &mut FastLimits| l.interval = ms(0),
        |l: &mut FastLimits| l.battery.max_ua = 0,
        |l: &mut FastLimits| l.battery.min_temperature = -4000,
        |l: &mut FastLimits| l.battery.max_temperature = 15_000,
        |l: &mut FastLimits| l.battery.max_temperature = 0,
    ] {
        let mut l = fast();
        f(&mut l);
        assert_eq!(
            Session::new(Protocol::Pps, l).err(),
            Some(Invalid::Limits.into())
        );
    }
    charging(Protocol::Pps, |s, c, m, x| {
        let mut l = fast();
        l.source.max_ua = 3_000_000;
        assert!(x.set_limits(l).is_err());
        l = fast();
        l.battery.max_temperature = 2000;
        x.set_limits(l).unwrap();
        tripped(run(s, x.check(&mut c.client(m), s)), Trip::Hot);
    });
}
#[test]
fn buck_setpoints_are_bounded() {
    with(&mut Model::default(), |s, c, m| {
        let g = Charger::new(charge()).unwrap();
        let mut l = c.client(m);
        assert!(run(s, g.set_input(&mut l, s, 3_000_001)).is_err());
        assert!(run(s, g.set_input(&mut l, s, 0)).is_err());
        assert!(run(s, g.set_current(&mut l, s, 5_000_001)).is_err());
        assert!(run(s, g.set_float(&mut l, s, 4501)).is_err());
        assert!(run(s, g.set_float(&mut l, s, 3999)).is_err());
        assert!(run(s, g.request_fixed(&mut l, s, 12_000)).is_err());
        assert!(run(s, g.request_fixed(&mut l, s, 8000)).is_err());
        run(s, g.set_input(&mut l, s, 2_000_000)).unwrap();
        run(s, g.set_current(&mut l, s, 0)).unwrap();
        run(s, g.set_float(&mut l, s, 4450)).unwrap();
        run(s, g.request_fixed(&mut l, s, 9000)).unwrap();
        run(s, g.suspend(&mut l, s, false)).unwrap();
        run(s, g.enable(&mut l, s, true)).unwrap();
        run(s, g.vooc(&mut l, s, true)).unwrap();
        assert_eq!(
            m.firmware.writes,
            [
                (Property::USB_LIMIT, 2_000_000),
                (Property::FCC, 0),
                (Property::FLOAT_VOLTAGE, 8900),
                (Property::FIXED_PDO, 9000),
                (Property::USB_LIMIT, u32::MAX),
                (Property::CHARGING, 1),
                (Property::VOOC_ENABLE, 1),
            ]
        );
    });
    let mut l = charge();
    l.cells = 0;
    assert!(Charger::new(l).is_err());
}
const STOP: [(Property, u32); 3] = [
    (Property::VOOC_ENABLE, 0),
    (Property::CHARGING, 0),
    (Property::USB_LIMIT, 0),
];
#[test]
fn buck_supervision_and_urgent_notices_stop_everything() {
    let g = Charger::new(charge()).unwrap();
    for (p, v, trip) in [
        (
            Property::VOLTAGE,
            BATTERY.max_cell.uv() + 1,
            Trip::BatteryVoltage,
        ),
        (Property::CURRENT, BATTERY.max_ua + 1, Trip::BatteryCurrent),
        (Property::TEMPERATURE, 4501, Trip::Hot),
        (Property::TEMPERATURE, 0u32.wrapping_sub(500), Trip::Cold),
    ] {
        with(&mut Model::default(), |s, c, m| {
            m.firmware.set(p, v);
            tripped(run(s, g.supervise(&mut c.client(m), s)), trip);
            tripped(run(s, g.enable(&mut c.client(m), s, true)), trip);
            tripped(run(s, g.vooc(&mut c.client(m), s, true)), trip);
            assert_eq!(m.firmware.writes, [STOP, STOP, STOP].concat());
        });
    }
    with(&mut Model::default(), |s, c, m| {
        m.inject(Failure::Silent(Property::CURRENT));
        tripped(run(s, g.supervise(&mut c.client(m), s)), Trip::Telemetry);
        // One failed step does not skip the others.
        m.firmware.writes.clear();
        m.inject(Failure::Status(Property::VOOC_ENABLE, 1));
        let r = run(s, g.stop(&mut c.client(m), s));
        assert_eq!(r, Err(Fault::Unconfirmed.into()));
        assert_eq!(m.firmware.writes, STOP[1..]);
    });
    with(&mut Model::default(), |s, c, m| {
        m.notify(code::VBUS_ADC);
        m.inject(Failure::Status(Property::CHARGING, 1));
        assert!(run(s, g.service(&mut c.client(m), s)).is_err());
        // The notice stays until the stop succeeded.
        m.firmware.writes.clear();
        assert!(run(s, g.service(&mut c.client(m), s)).unwrap().suspended);
        assert_eq!(m.firmware.writes, STOP);
        assert_eq!(
            run(s, g.service(&mut c.client(m), s)),
            Ok(Serviced::default())
        );
    });
    for (raw, event, keep) in [
        (0x1402, VoocEvent::Ongoing, true),
        (0x0007_0004, VoocEvent::ConnectorTemperature, false),
        (0x0f, VoocEvent::BatteryVoltage, false),
        (0x10, VoocEvent::BatteryTemperature, false),
        (0x77, VoocEvent::Other(0x77), false),
    ] {
        with(&mut Model::default(), |s, c, m| {
            m.firmware.set(Property::VOOC_STATUS, raw);
            m.notify(code::VOOC);
            let done = run(s, g.service(&mut c.client(m), s)).unwrap();
            assert_eq!(done.vooc.unwrap().event(), event);
            assert_eq!(m.firmware.writes.is_empty(), keep);
        });
    }
    with(&mut Model::default(), |s, c, m| {
        m.inject(Failure::Status(Property::VOOC_STATUS, 1));
        m.notify(code::VOOC);
        assert!(run(s, g.service(&mut c.client(m), s)).is_err());
        assert_eq!(m.firmware.writes, [(Property::VOOC_ENABLE, 0)]);
    });
}
/// Whole session with the channel removed at each access.
fn removed(p: Protocol, at: Option<u64>) -> (u64, Result<(), Kind>) {
    let mut m = Model::default();
    if let Some(n) = at {
        m.vanish_at(n);
    }
    let mut out = Ok(());
    with(&mut m, |s, c, m| {
        let mut x = Session::new(p, fast()).unwrap();
        out = run(s, async {
            let mut l = c.client(m);
            x.begin(&mut l, s).await?;
            x.request(&mut l, s, 9000, 4000).await?;
            x.connect(&mut l, s).await?;
            x.check(&mut l, s).await?;
            x.end(&mut l, s).await
        })
        .map_err(|e: Error| e.kind());
        if out.is_err() {
            assert_eq!(x.phase(), Phase::Unknown);
        }
    });
    (m.accesses(), out)
}
#[test]
fn removal_at_every_access_is_gone() {
    for p in BOTH {
        let (n, r) = removed(p, None);
        r.unwrap();
        println!("{p:?} removal sweep over {n} accesses");
        for i in 1..=n {
            assert_eq!(removed(p, Some(i)).1, Err(Kind::Gone), "{p:?} at {i}");
        }
    }
}
proptest! {
    /// Whatever the firmware reports, a passing check implies safe readings,
    /// and a failing one leaves the path open.
    #[test]
    fn only_safe_readings_keep_charging(
        uv in 0u32..6_000_000, ua in -12_000_000i32..12_000_000,
        t in -5000i32..16_000, mv in 0u32..12_000, ma in 0u32..7000, ufcs: bool,
    ) {
        let p = if ufcs { Protocol::Ufcs } else { Protocol::Pps };
        charging(p, |s, c, m, x| {
            m.firmware.set(Property::VOLTAGE, uv);
            m.firmware.set(Property::CURRENT, ua.cast_unsigned());
            m.firmware.set(Property::TEMPERATURE, t.cast_unsigned());
            m.firmware.output(mv, ma);
            let r = run(s, x.check(&mut c.client(m), s));
            assert_eq!(m.firmware.get(Property::PATH), u32::from(r.is_ok()));
            if r.is_ok() {
                assert!(uv != 0 && uv <= 4_500_000 && ua.unsigned_abs() <= 9_000_000);
                assert!((0..=4500).contains(&t));
                assert!(mv < 9320 && ma < 4250);
            }
        });
    }
    /// An accepted setpoint is inside one offer and all ceilings.
    #[test]
    fn accepted_setpoints_fit(mv in 0u32..12_000, ma in 0u32..10_000) {
        let offer = Offer::ufcs(ModelConfig::default().ufcs[0]).unwrap();
        with(&mut Model::default(), |s, c, m| {
            let mut x = Session::new(Protocol::Ufcs, fast()).unwrap();
            run(s, x.begin(&mut c.client(m), s)).unwrap();
            let r = run(s, x.request(&mut c.client(m), s, mv, ma));
            let fits = mv <= 10_000 && ma <= 6000 && mv * ma <= 50_000_000;
            assert_eq!(r.is_ok(), fits && offer.allows(mv, ma));
        });
    }
}
