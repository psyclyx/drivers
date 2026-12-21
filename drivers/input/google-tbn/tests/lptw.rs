//! Wake suppression, tracking boundaries, timeout and sideband routing.
use google_tbn::{
    Config, Controller, Demand, Gesture, Grant, Owner,
    lptw::{Area, Fallback, Notice, Timing, Watcher},
    panel::Active,
};
use google_tbn_model::Model;
use hw::{Instant, time::ms};
use proptest::prelude::*;
use qbt::{Origin, Phase, Point, Scale};
use touch::{Frame, Tracker};
use touch_power_model::clock;

const AREA: Area = Area {
    min_x: 100,
    max_x: 200,
    min_y: 300,
    max_y: 400,
};
const DOWN: Gesture = Gesture {
    id: 1,
    status: 0,
    x: 120,
    y: 360,
    major: 12,
    minor: 5,
    angle: -8,
};
const START: Instant = Instant::from_nanos(1_000_000);
fn watcher() -> Watcher {
    Watcher::new(AREA, Timing::LINUX).unwrap()
}
fn arm(w: &mut Watcher, grant: Grant) -> Option<Notice> {
    w.arm(
        Active {
            claimed_at: START,
            grant,
            asserted: false,
        },
        START.saturating_add(ms(12)),
    )
}
const WAKE: Grant = Grant {
    owner: Owner::Host,
    negotiated: true,
    woke: true,
};
fn ready() -> Watcher {
    let mut w = watcher();
    assert_eq!(
        w.gesture(DOWN),
        Some(Notice {
            contact: DOWN,
            down: true
        })
    );
    assert_eq!(arm(&mut w, WAKE), None);
    w
}
fn frame(data: &[(u8, u16, u16)]) -> Frame {
    qbt_model::Model::frame(data)
}

#[test]
fn wake_through_actual_fingerprint_sideband() {
    let s = clock();
    let mut pins = qbt_model::Model::new(qbt_model::ModelConfig {
        detector_low: true,
        intr2_low: true,
    });
    let mut client = qbt::Controller::new(pins.config().wiring());
    client.start(&mut pins, &s).unwrap();
    client
        .configure(qbt::Policy {
            area: qbt::Area {
                left: 50,
                top: 150,
                right: 100,
                bottom: 200,
            },
            scale: Scale::new(300, 150).unwrap(),
            radius: None,
            events: true,
            intr2: true,
        })
        .unwrap();
    client.suspend(&s).unwrap();
    let mut events = Vec::new();
    let mut w = watcher();
    let mut c = Controller::new(Config::LINUX).unwrap();
    let user = c.register().unwrap();
    c.handoff(&s, Owner::Hub).unwrap();
    let mut peer = Model::new(Owner::Hub);
    peer.gesture(DOWN);
    let grant = s
        .run(c.change(&mut peer, &s, Demand::Acquire(user), |g| {
            let notice = w.gesture(g).unwrap();
            let Gesture { x, y, angle, .. } = notice.contact;
            assert_eq!(angle, -8);
            events.push(client.low_power(&s, Point { x, y }, notice.down).unwrap());
        }))
        .unwrap();
    client.resume(&s).unwrap();
    assert_eq!(
        w.arm(
            Active {
                grant,
                claimed_at: s.now(),
                asserted: true
            },
            s.now()
        ),
        None
    );
    let mut tracker = Tracker::default();
    let mut up = |notice: Notice| {
        let Gesture { x, y, angle, .. } = notice.contact;
        assert_eq!(angle, -8);
        events.push(client.low_power(&s, Point { x, y }, notice.down).unwrap());
        true
    };
    for (x, y) in [(121, 315), (200, 400), (201, 400), (114, 340)] {
        let mut f = frame(&[(5, 151, 380), (0, 100, 366), (2, x, y)]);
        assert_eq!(w.frame(&mut f, s.now(), &mut up), None);
        assert_eq!(w.tracked(), Some(2));
        assert_eq!(f.active(), 1 | 1 << 5);
        tracker.apply(&f, |slot, _| assert_ne!(slot, 2));
    }
    assert_eq!(w.frame(&mut Frame::default(), s.now(), &mut up), None);
    assert_eq!(w.tracked(), None);
    assert_eq!(events.len(), 2);
    assert_eq!(events[0].phase, Phase::Down);
    assert_eq!(events[0].point, Point { x: 60, y: 180 });
    assert_eq!(events[1].phase, Phase::Up);
    assert_eq!(events[1].point, Point { x: 100, y: 200 });
    assert!(events.iter().all(|f| f.origin == Origin::LowPower));
    assert_eq!(w.reset(), None);
}

#[test]
fn negative_wake_duplicate_and_reset() {
    let mut w = watcher();
    assert_eq!(w.gesture(Gesture { status: -1, ..DOWN }), None);
    assert!(w.gesture(DOWN).unwrap().down);
    assert_eq!(w.gesture(DOWN), None);
    let notice = arm(
        &mut w,
        Grant {
            woke: false,
            ..WAKE
        },
    )
    .unwrap();
    assert!(!notice.down);
    assert_eq!(notice.contact, DOWN);
    assert_eq!(w.deadline(), None);
    assert_eq!(w.reset(), None);
    assert!(w.gesture(DOWN).is_some());
    assert_eq!(w.reset(), Some(notice));
    assert_eq!(w.reset(), None);
}
#[test]
fn exact_boundary_and_late_timer() {
    for (x, y) in [(100, 333), (200, 355), (180, 400), (179, 300)] {
        let mut w = ready();
        let mut f = frame(&[(1, x, y)]);
        let mut called = false;
        assert_eq!(
            w.frame(&mut f, START.saturating_add(ms(13)), |notice| {
                assert!(!notice.down);
                called = true;
                false
            }),
            None
        );
        assert!(called);
        assert_eq!(f.active(), 2);
        assert_eq!(w.tracked(), None);
        assert_eq!(w.tick(START.saturating_add(ms(60)), |_| panic!()), None);
    }
}
#[test]
fn timeout_and_delayed_frame() {
    for timer in [true, false] {
        let mut w = ready();
        let deadline = START.saturating_add(ms(52));
        assert_eq!(w.deadline(), Some(deadline));
        assert_eq!(w.tick(START.saturating_add(ms(51)), |_| panic!()), None);
        let mut f = frame(&[(1, 123, 324)]);
        let notify = |n: Notice| {
            assert!(!n.down);
            false
        };
        let fallback = if timer {
            w.tick(deadline, notify)
        } else {
            w.frame(&mut f, deadline, notify)
        };
        assert_eq!(
            fallback,
            Some(Fallback {
                slot: 0,
                x: 150,
                y: 350
            })
        );
        assert_eq!(w.frame(&mut f, deadline, |_| panic!()), None);
        assert_eq!(f.active(), 2);
        assert_eq!(w.deadline(), None);
    }
}
#[test]
fn fallback_lifetime_starts_before_resume() {
    for (when, accepted, expected) in [(499, true, false), (500, false, true), (501, false, false)]
    {
        let mut w = ready();
        let mut f = frame(&[(4, 135, 366)]);
        assert_eq!(
            w.frame(&mut f, START.saturating_add(ms(13)), |_| panic!()),
            None
        );
        assert_eq!(f.active(), 0);
        let result = w.frame(&mut f, START.saturating_add(ms(when)), |n| {
            assert_eq!(n.contact.x, 135);
            assert!(!n.down);
            accepted
        });
        assert_eq!(
            result,
            expected.then_some(Fallback {
                slot: 4,
                x: 150,
                y: 350
            })
        );
        assert_eq!(w.tracked(), None);
        assert_eq!(w.reset(), None);
    }
}

#[test]
fn invalid_tracking_policy() {
    for area in [Area { min_x: 199, ..AREA }, Area { max_y: 290, ..AREA }] {
        assert!(Watcher::new(area, Timing::LINUX).is_err());
    }
    assert!(
        Watcher::new(
            AREA,
            Timing {
                first_frame: ms(0),
                ..Timing::LINUX
            }
        )
        .is_err()
    );
}

proptest! {
    #[test]
    fn suppress_only_lowest_matching_slot(mask in 0u16..1024,eligible in 0u16..1024){
        let mut w=ready();
        let mut f=Frame::default();
        for i in 0..touch::SLOTS as u8{
            if mask&(1<<i)!=0{
                assert!(f.insert(i,touch::Contact{x:if eligible&(1<<i)==0{45}else{145},y:316,..touch::Contact::default()}));
            }
        }
        let now=START.saturating_add(ms(12));
        assert_eq!(w.frame(&mut f,now,|_|true),None);
        let selected=mask&eligible;
        let hidden=selected & selected.wrapping_neg();
        prop_assert_eq!(f.active(),mask^hidden);
        prop_assert_eq!(w.tracked(),(hidden!=0).then_some(hidden.trailing_zeros() as u8));
        prop_assert_eq!(w.deadline(),None);
    }
}
