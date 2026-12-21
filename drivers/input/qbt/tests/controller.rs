//! GPIO, touch snapshots, wake and reset behavior.
mod common;
use common::POLICY;
use google_tbn::{Config as BusConfig, Controller as Bus, Gesture, Owner};
use google_tbn_model::Model as Hub;
use hw::{Instant, Kind, NopHal, time::ms};
use qbt::{
    Config, Controller, Error, Firmware, Interrupts, Invalid, Origin, Phase, Point, Policy, Scale,
    State, Timeouts, Unsupported, Updates, Wake,
};
use qbt_model::{Fault, Model, ModelConfig, Pin};
use sim::{DMA_BASE, FlatRegs, Sim};
use touch::{Active, Contact, Tool, Tracker};
fn setup() -> (Controller<Pin>, Model) {
    let mut pins = Model::new(ModelConfig {
        detector_low: true,
        intr2_low: true,
    });
    let mut client = Controller::new(pins.config().wiring());
    client.start(&mut pins, &NopHal).unwrap();
    client.configure(POLICY).unwrap();
    (client, pins)
}
#[test]
fn region_entry_radius_suppression_and_hysteresis() {
    let (mut client, mut pins) = setup();
    let mut record = Vec::new();
    for (x, y) in [
        (90, 360),
        (100, 360),
        (105, 365),
        (106, 365),
        (111, 372),
        (111, 373),
        (201, 380),
        (250, 380),
        (251, 380),
        (240, 380),
        (200, 300),
    ] {
        client
            .touch(&mut pins, &NopHal, &Model::frame(&[(4, x, y)]), |e| {
                record.push((e.phase, e.point.x, e.point.y));
            })
            .unwrap();
    }
    assert_eq!(
        record,
        [
            (Phase::Down, 100, 360),
            (Phase::Move, 106, 365),
            (Phase::Move, 111, 373),
            (Phase::Move, 201, 380),
            (Phase::Move, 250, 380),
            (Phase::Up, 251, 380),
            (Phase::Down, 200, 300)
        ]
    );
    assert_eq!(pins.writes, [true, false, true, false]);
    assert_eq!(client.active(), 1);
    assert_eq!(
        client.configure(Policy::DISABLED),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(client.suspend(&NopHal), Err(Error::Invalid(Invalid::Busy)));
    client
        .stop(&mut pins, &NopHal, |event| {
            assert_eq!(event.phase, Phase::Up);
            assert_eq!(event.point, Point { x: 200, y: 300 });
        })
        .unwrap();
    assert_eq!(client.state(), State::Stopped);
    assert_eq!(client.active(), 0);
    assert!(!client.output());
}
#[test]
fn aggregate_output_survives_slot_release_and_replacement() {
    let (mut client, mut pins) = setup();
    let mut events = Vec::new();
    for slots in [
        &[(1, 150, 350), (9, 140, 330)][..],
        &[(1, 150, 350)],
        &[(2, 150, 350)],
        &[],
    ] {
        client
            .touch(&mut pins, &NopHal, &Model::frame(slots), |e| {
                events.push((e.origin, e.phase));
            })
            .unwrap();
    }
    assert_eq!(
        events,
        [
            (Origin::Touch(1), Phase::Down),
            (Origin::Touch(9), Phase::Down),
            (Origin::Touch(9), Phase::Up),
            (Origin::Touch(1), Phase::Up),
            (Origin::Touch(2), Phase::Down),
            (Origin::Touch(2), Phase::Up)
        ]
    );
    assert_eq!(pins.writes, [true, false, true]);
}
#[test]
fn version_three_allows_independent_output_and_delivery() {
    let (mut client, mut pins) = setup();
    let frame = Model::frame(&[(5, 100, 300)]);
    client
        .configure(Policy {
            events: false,
            ..POLICY
        })
        .unwrap();
    client
        .touch(&mut pins, &NopHal, &frame, |_| panic!())
        .unwrap();
    assert!(client.output());
    client.clear(&mut pins, &NopHal, |_| panic!()).unwrap();
    client
        .configure(Policy {
            intr2: false,
            ..POLICY
        })
        .unwrap();
    let mut n = 0;
    client
        .touch(&mut pins, &NopHal, &frame, |_| n += 1)
        .unwrap();
    assert_eq!(n, 1);
    assert!(!client.output());
    assert_eq!(pins.writes, [true, false, true]);
}
#[test]
fn gpio_failure_has_no_partial_contact_commit() {
    let (mut client, mut pins) = setup();
    pins.inject(Fault::Write(Kind::Gone));
    let down = Model::frame(&[(4, 130, 350)]);
    assert_eq!(
        client.touch(&mut pins, &NopHal, &down, |_| panic!()),
        Err(Error::Gone)
    );
    assert_eq!(client.state(), State::Failed);
    assert_eq!(client.active(), 0);
    assert!(client.start(&mut pins, &NopHal).is_err());
    assert_eq!(
        client.stop(&mut pins, &NopHal, |_| panic!()),
        Err(Error::Gone)
    );
    pins.recover();
    client.stop(&mut pins, &NopHal, |_| panic!()).unwrap();
    client.start(&mut pins, &NopHal).unwrap();
    client
        .configure(Policy {
            scale: Scale::new(1, u16::MAX).unwrap(),
            ..POLICY
        })
        .unwrap();
    assert_eq!(
        client.touch(&mut pins, &NopHal, &down, |_| panic!()),
        Err(Error::Invalid(Invalid::Coordinate))
    );
    assert_eq!(client.state(), State::Running);
}
#[test]
fn direct_detection_suppresses_touch_and_duplicate_edges() {
    let (mut client, mut pins) = setup();
    assert!(client.connected());
    assert_eq!(client.ipc(), None);
    let gate = Interrupts {
        ipc: true,
        detect: true,
    };
    client.arm(gate).unwrap();
    assert_eq!(client.ipc(), Some(Firmware::Ipc));
    let event = client.sample(&pins, &NopHal).unwrap().unwrap();
    assert_eq!(event.origin, Origin::Detector);
    assert_eq!(event.phase, Phase::Up);
    assert_eq!(client.sample(&pins, &NopHal), Ok(None));
    pins.detect(true);
    assert_eq!(
        client.sample(&pins, &NopHal).unwrap().unwrap().phase,
        Phase::Down
    );
    assert_eq!(
        client.arm(Interrupts::default()),
        Err(Error::Invalid(Invalid::Busy))
    );
    client
        .touch(
            &mut pins,
            &NopHal,
            &Model::frame(&[(3, 120, 320)]),
            |_| panic!(),
        )
        .unwrap();
    pins.detect(false);
    assert_eq!(
        client.sample(&pins, &NopHal).unwrap().unwrap().phase,
        Phase::Up
    );
    assert_eq!(client.suspend(&NopHal), Ok(gate));
    pins.detect(true);
    assert_eq!(
        client.sample(&pins, &NopHal).unwrap().unwrap().phase,
        Phase::Down
    );
    client.resume(&NopHal).unwrap();
    pins.inject(Fault::Read(Kind::Gone));
    assert_eq!(client.sample(&pins, &NopHal), Err(Error::Gone));
}
#[test]
fn optional_lines_and_software_only_filter() {
    let mut client = Controller::<Pin>::new(Config {
        detect: None,
        intr2: None,
        timeouts: Timeouts::LINUX,
    });
    let mut pins = Model::default();
    client.start(&mut pins, &NopHal).unwrap();
    assert!(!client.connected());
    let gate = Interrupts {
        detect: true,
        ipc: false,
    };
    assert_eq!(
        client.arm(gate),
        Err(Error::Unsupported(Unsupported::Detector))
    );
    client.configure(POLICY).unwrap();
    let mut down = false;
    client
        .touch(&mut pins, &NopHal, &Model::frame(&[(3, 120, 320)]), |e| {
            down = e.phase == Phase::Down;
        })
        .unwrap();
    assert!(down);
    assert_eq!(pins.writes.len(), 0);
}
#[test]
fn timed_holds_and_expiry() {
    let (mut client, _) = setup();
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut work = Wake::default();
    assert!(work.acquire(sim.now(), ms(0)).is_err());
    let initial = client.acquire(&sim, None).unwrap();
    assert_eq!(initial.since(sim.now()), ms(5000));
    let shorter = client.acquire(&sim, Some(ms(4))).unwrap();
    assert_eq!(client.deadline(&sim), Some(shorter));
    assert!(!client.release(&sim));
    assert!(client.suspend(&sim).is_err());
    sim.run(hw::wait::delay(&sim, ms(4)));
    assert!(client.deadline(&sim).is_none());
    assert!(client.release(&sim));
    client.suspend(&sim).unwrap();
    client.resume(&sim).unwrap();
    let final_tick = Instant::from_nanos(u64::MAX);
    assert!(work.acquire(final_tick, ms(1)).is_err());
}
#[test]
fn low_power_coordinates_from_aoc_touch_service() {
    let (mut client, _) = setup();
    client
        .configure(Policy {
            scale: Scale::centered(600, POLICY.area).unwrap(),
            ..POLICY
        })
        .unwrap();
    client.suspend(&NopHal).unwrap();
    let mut bus = Bus::new(BusConfig::LINUX).unwrap();
    bus.handoff(&NopHal, Owner::Hub).unwrap();
    let mut peer = Hub::new(Owner::Hub);
    peer.gesture(Gesture {
        id: 14,
        status: 0,
        x: 220,
        y: 740,
        major: 15,
        minor: 4,
        angle: -3,
    });
    let gesture = bus.poll(&mut peer, &NopHal).unwrap().unwrap();
    let native = Point {
        x: gesture.x,
        y: gesture.y,
    };
    for (down, phase) in [(true, Phase::Down), (false, Phase::Up)] {
        let event = client.low_power(&NopHal, native, down).unwrap();
        assert_eq!(event.point, Point { x: 110, y: 370 });
        assert_eq!(event.origin, Origin::LowPower);
        assert_eq!(event.phase, phase);
    }
}

#[test]
fn tracker_emits_only_changed_slots_and_keeps_inactive_neighbors() {
    let (mut client, mut pins) = setup();
    client
        .configure(Policy {
            radius: None,
            ..POLICY
        })
        .unwrap();
    let mut tracker = Tracker::default();
    let mut events = Vec::new();
    let a = (3, 100, 300);
    let b = (8, 200, 400);
    let both = Model::frame(&[a, b]);
    let mut replaced = Model::frame(&[a]);
    assert!(replaced.insert(
        b.0,
        Contact {
            tool: Tool::Glove,
            ..*both.get(b.0).unwrap()
        }
    ));
    for frame in [both, both, replaced, Model::frame(&[a]), Model::frame(&[])] {
        let mut updates = Updates::new();
        tracker.apply(&frame, |slot, active| updates.record(slot, active).unwrap());
        client
            .updates(&mut pins, &NopHal, &updates, |event| {
                events.push((event.origin, event.phase));
            })
            .unwrap();
    }
    assert_eq!(
        events,
        [
            (Origin::Touch(3), Phase::Down),
            (Origin::Touch(8), Phase::Down),
            (Origin::Touch(8), Phase::Down),
            (Origin::Touch(8), Phase::Up),
            (Origin::Touch(3), Phase::Up),
        ]
    );
    assert_eq!(pins.writes, [true, false, true]);
}
fn active(tracking_id: u16, x: u16, y: u16) -> Active {
    Active {
        tracking_id,
        contact: Contact {
            x,
            y,
            ..Contact::default()
        },
    }
}
#[test]
fn a_new_tracking_id_restarts_the_radius_filter() {
    let (mut client, mut pins) = setup();
    let mut events = Vec::new();
    for (id, x) in [
        (u16::MAX, 190),
        (u16::MAX, 193),
        (0, 194),
        (0, 198),
        (0, 200),
        (1, 220),
        (2, 251),
    ] {
        let mut changes = Updates::new();
        changes.record(9, Some(active(id, x, 310))).unwrap();
        client
            .updates(&mut pins, &NopHal, &changes, |e| {
                events.push((e.phase, e.point.x));
            })
            .unwrap();
    }
    assert_eq!(
        events,
        [
            (Phase::Down, 190),
            (Phase::Down, 194),
            (Phase::Move, 200),
            (Phase::Down, 220),
            (Phase::Up, 251)
        ]
    );
    assert_eq!(pins.writes, [true, false, true]);
}
#[test]
fn sparse_reports_reject_bad_indices_and_scaled_overflow_before_commit() {
    let (mut client, mut pins) = setup();
    client
        .configure(Policy {
            scale: Scale::new(1, 2).unwrap(),
            ..POLICY
        })
        .unwrap();
    let mut updates = Updates::new();
    for slot in [10, u8::MAX] {
        assert_eq!(
            updates.record(slot, None),
            Err(Error::Invalid(Invalid::Slot))
        );
    }
    updates.record(0, Some(active(4, 50, 150))).unwrap();
    updates.record(9, Some(active(5, 60, u16::MAX))).unwrap();
    assert_eq!(
        client.updates(&mut pins, &NopHal, &updates, |_| panic!()),
        Err(Error::Invalid(Invalid::Coordinate))
    );
    assert_eq!(client.active(), 0);
    assert_eq!(pins.writes, [true]);
    updates.record(9, None).unwrap();
    client
        .updates(&mut pins, &NopHal, &updates, |e| {
            assert_eq!(e.phase, Phase::Down);
        })
        .unwrap();
    assert!(client.output());
}
#[test]
fn failed_sparse_release_preserves_the_last_committed_position() {
    let (mut client, mut pins) = setup();
    let mut updates = Updates::new();
    updates.record(0, Some(active(1, 125, 350))).unwrap();
    client
        .updates(&mut pins, &NopHal, &updates, |_| {})
        .unwrap();
    pins.inject(Fault::Write(Kind::Gone));
    updates.record(0, Some(active(1, 251, 360))).unwrap();
    assert_eq!(
        client.updates(&mut pins, &NopHal, &updates, |_| panic!()),
        Err(Error::Gone)
    );
    assert_eq!(client.active(), 1);
    assert_eq!(client.state(), State::Failed);
    pins.recover();
    client
        .stop(&mut pins, &NopHal, |e| {
            assert_eq!(e.phase, Phase::Up);
            assert_eq!(e.point, Point { x: 125, y: 350 });
        })
        .unwrap();
    assert!(!client.output());
}
