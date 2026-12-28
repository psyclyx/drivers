//! Late replies. The protocol has no transaction number, so a reply that
//! comes after its timeout must never answer a later request.
mod common;
use common::{S, charge, fast, run, sim};
use hw::time::ms;
use qcom_pmic_glink::{
    CellVoltage, Charger, Controller, Error, Fault, MAX_CELL_UV, MAX_MESSAGE, Phase, Property,
    Protocol, Role, Session, Timeouts, Trip,
};
use qcom_pmic_glink_model::{Fault as Failure, Model};

const BOTH: [Protocol; 2] = [Protocol::Pps, Protocol::Ufcs];
const OWED: Error = Error::Device(Fault::Unsynchronised);
fn with(f: impl FnOnce(&S, &mut Controller<'_>, &mut Model)) {
    let s = sim();
    let mut rx = [0; MAX_MESSAGE];
    let mut c = Controller::new(Role::Router, Timeouts::LINUX, &mut rx).unwrap();
    c.start(&s).unwrap();
    f(&s, &mut c, &mut Model::default());
}
fn requested(protocol: Protocol, s: &S, c: &mut Controller<'_>, m: &mut Model) -> Session {
    let mut session = Session::new(protocol, fast()).unwrap();
    run(s, session.begin(&mut c.client(m), s)).unwrap();
    run(s, session.request(&mut c.client(m), s, 9000, 4000)).unwrap();
    session
}
fn charging(protocol: Protocol, s: &S, c: &mut Controller<'_>, m: &mut Model) -> Session {
    let mut session = requested(protocol, s, c, m);
    run(s, session.connect(&mut c.client(m), s)).unwrap();
    session
}
fn reads(m: &Model, p: Property) -> usize {
    m.firmware.reads.iter().filter(|r| **r == p).count()
}

#[test]
fn a_late_reply_never_answers_the_next_request() {
    for cancel in [false, true] {
        for fault in [Failure::LateReply, Failure::Overtake] {
            with(|s, c, m| {
                m.inject(fault(Property::VOLTAGE));
                let mut l = c.client(m);
                let limit = ms(if cancel { 5 } else { 10_000 });
                let first = s.run_within(limit, l.get(s, Property::VOLTAGE));
                assert_eq!(first.is_none(), cancel);
                assert!(!matches!(first, Some(Ok(_))));
                m.firmware.set(Property::VOLTAGE, 4_600_000);
                // The same request is refused without being sent.
                let r = run(s, c.client(m).get(s, Property::VOLTAGE));
                assert_eq!(r, Err(OWED));
                assert_eq!(reads(m, Property::VOLTAGE), 1);
                // Other requests still work and settle nothing.
                let r = run(s, c.client(m).get(s, Property::TEMPERATURE));
                assert_eq!(r, Ok(2500));
                let r = run(s, c.client(m).get(s, Property::VOLTAGE));
                assert_eq!(r, Err(OWED));
                if fault(Property::VOLTAGE) == Failure::LateReply(Property::VOLTAGE) {
                    m.release();
                    let r = run(s, c.client(m).get(s, Property::VOLTAGE));
                    assert_eq!(r, Ok(4_600_000));
                }
            });
        }
    }
}

#[test]
fn only_a_new_channel_generation_forgets_an_owed_reply() {
    with(|s, c, m| {
        m.inject(Failure::LateReply(Property::VOLTAGE));
        assert!(run(s, c.client(m).get(s, Property::VOLTAGE)).is_err());
        // The old reply survives a restart on the caller's side only.
        c.stop(s).unwrap();
        c.start(s).unwrap();
        assert_eq!(run(s, c.client(m).get(s, Property::VOLTAGE)), Err(OWED));
        c.lost(s);
        c.start(s).unwrap();
        assert_eq!(run(s, c.client(m).get(s, Property::VOLTAGE)), Err(OWED));
        m.reboot();
        assert_eq!(
            run(s, c.client(m).get(s, Property::VOLTAGE)),
            Err(Error::Gone)
        );
        c.start(s).unwrap();
        assert_eq!(run(s, c.client(m).get(s, Property::VOLTAGE)), Ok(4_000_000));
    });
}

/// The reply that says "healthy" arrives late, and the battery is not
/// healthy any more. Neither the running session nor a new one may use it.
#[test]
fn a_stale_reading_cannot_keep_or_restart_direct_charging() {
    let cases = [
        (Property::VOLTAGE, 4_600_000, Trip::BatteryVoltage),
        (Property::CURRENT, 9_500_000, Trip::BatteryCurrent),
        (Property::TEMPERATURE, 5000, Trip::Hot),
        (Property::USB_PRESENT, 0, Trip::Unplugged),
    ];
    for p in BOTH {
        for (q, bad, trip) in cases {
            for fault in [Failure::LateReply(q), Failure::Overtake(q)] {
                with(|s, c, m| {
                    let mut x = charging(p, s, c, m);
                    m.firmware.writes.clear();
                    m.firmware.reads.clear();
                    m.inject(fault);
                    let r = run(s, x.check(&mut c.client(m), s));
                    assert_eq!(r, Err(Fault::Tripped(Trip::Telemetry).into()));
                    assert_eq!(m.firmware.get(Property::PATH), 0);
                    m.firmware.set(q, bad);
                    for _ in 0..3 {
                        let r = run(s, x.begin(&mut c.client(m), s));
                        assert_eq!(r, Err(Fault::Tripped(Trip::Telemetry).into()));
                    }
                    assert_eq!(reads(m, q), 1);
                    if fault == Failure::LateReply(q) {
                        m.release();
                        let r = run(s, x.begin(&mut c.client(m), s));
                        assert_eq!(r, Err(Fault::Tripped(trip).into()));
                    }
                    assert!(!m.firmware.writes.contains(&(Property::PATH, 1)));
                });
            }
        }
    }
}

#[test]
fn a_stale_adapter_reading_stops_and_blocks_direct_charging() {
    for (p, q) in [
        (Protocol::Pps, Property::PPS_STATUS),
        (Protocol::Ufcs, Property::UFCS_SOURCE_LOW),
        (Protocol::Ufcs, Property::UFCS_SOURCE_HIGH),
    ] {
        with(|s, c, m| {
            let mut x = charging(p, s, c, m);
            m.inject(Failure::Overtake(q));
            m.firmware.writes.clear();
            let source = Err(Fault::Tripped(Trip::Source).into());
            assert_eq!(run(s, x.check(&mut c.client(m), s)), source);
            run(s, x.begin(&mut c.client(m), s)).unwrap();
            run(s, x.request(&mut c.client(m), s, 9000, 4000)).unwrap();
            assert_eq!(run(s, x.connect(&mut c.client(m), s)), source);
            assert!(!m.firmware.writes.contains(&(Property::PATH, 1)));
        });
    }
}

/// The firmware executes "close the path" after the host gave up. The
/// path reads open in between, so that reading must not be trusted.
#[test]
fn a_late_close_command_is_unconfirmed_until_it_is_answered() {
    for p in BOTH {
        with(|s, c, m| {
            let mut x = requested(p, s, c, m);
            m.inject(Failure::LateWrite(Property::PATH));
            let r = run(s, x.connect(&mut c.client(m), s));
            assert_eq!(r, Err(Fault::Unconfirmed.into()));
            assert_eq!(x.phase(), Phase::Unknown);
            assert_eq!(m.firmware.get(Property::PATH), 0);
            assert_eq!(m.firmware.writes.last(), Some(&(Property::USB_LIMIT, 0)));
            m.release();
            assert_eq!(m.firmware.get(Property::PATH), 1);
            run(s, x.end(&mut c.client(m), s)).unwrap();
            assert_eq!(m.firmware.get(Property::PATH), 0);
            assert_eq!(x.phase(), Phase::Idle);
        });
    }
}

#[test]
fn a_late_switch_reading_does_not_confirm_the_shutdown() {
    for p in BOTH {
        with(|s, c, m| {
            let mut x = charging(p, s, c, m);
            m.inject(Failure::LateReply(Property::PATH));
            m.firmware.writes.clear();
            let r = run(s, x.check(&mut c.client(m), s));
            assert_eq!(r, Err(Fault::Unconfirmed.into()));
            // The path was opened first all the same, and the input cut.
            assert_eq!(m.firmware.writes[0], (Property::PATH, 0));
            assert_eq!(m.firmware.writes.last(), Some(&(Property::USB_LIMIT, 0)));
            m.release();
            run(s, x.end(&mut c.client(m), s)).unwrap();
            assert_eq!(x.phase(), Phase::Idle);
        });
    }
}

#[test]
fn stopping_the_buck_path_needs_every_owed_answer() {
    let g = Charger::new(charge()).unwrap();
    with(|s, c, m| {
        m.inject(Failure::LateWrite(Property::CHARGING));
        assert!(run(s, g.enable(&mut c.client(m), s, true)).is_err());
        assert_eq!(run(s, g.enable(&mut c.client(m), s, true)), Err(OWED));
        let r = run(s, g.stop(&mut c.client(m), s));
        assert_eq!(r, Err(Fault::Unconfirmed.into()));
        // All three stop writes were still sent.
        assert_eq!(m.firmware.writes.len(), 3);
        m.release();
        assert_eq!(m.firmware.get(Property::CHARGING), 1);
        run(s, g.stop(&mut c.client(m), s)).unwrap();
        assert_eq!(m.firmware.get(Property::CHARGING), 0);
    });
}

#[test]
fn a_pack_voltage_is_not_accepted_as_a_cell_limit() {
    for uv in [0, MAX_CELL_UV + 1, 8_900_000, 9_060_000] {
        assert!(CellVoltage::cell(uv).is_err());
    }
    let cell = CellVoltage::pack(9_060_000, 2).unwrap();
    assert_eq!(cell, CellVoltage::cell(4_530_000).unwrap());
    assert!(CellVoltage::pack(9_060_000, 1).is_err());
    assert!(CellVoltage::pack(9_060_000, 0).is_err());
    let mut l = charge();
    l.max_float_mv = 9060;
    assert!(Charger::new(l).is_err());
}
