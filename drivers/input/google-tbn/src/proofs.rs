//! Packed event and host access invariants.
use crate::{
    Config, Controller, Demand, Event, Gesture, Link, Owner, Request, Response, Result, State,
    Step, wire::MAX_EVENT,
};
use hw::NopHal;

fn owner() -> Owner {
    if kani::any() { Owner::Host } else { Owner::Hub }
}
#[kani::proof]
fn packet_roundtrip() {
    let request = Request {
        id: kani::any(),
        owner: owner(),
    };
    assert_eq!(Request::parse(&request.encode()), Ok(request));
    let r = Response {
        request,
        status: kani::any(),
        woke: kani::any(),
    };
    let mut bytes = [0; MAX_EVENT];
    let n = Event::Response(r).encode(&mut bytes);
    assert_eq!(n, 13);
    assert_eq!(Event::parse(&bytes[..n]), Ok(Event::Response(r)));
}
#[kani::proof]
fn gesture_roundtrip() {
    let g = Gesture {
        id: kani::any(),
        status: kani::any(),
        x: kani::any(),
        y: kani::any(),
        major: kani::any(),
        minor: kani::any(),
        angle: kani::any(),
    };
    let mut bytes = [0; MAX_EVENT];
    let n = Event::Gesture(g).encode(&mut bytes);
    assert_eq!(n, 22);
    assert_eq!(Event::parse(&bytes[..n]), Ok(Event::Gesture(g)));
}
#[kani::proof]
fn arbitrary_frame_bounds() {
    let len = usize::from(kani::any::<u8>());
    let buf: [u8; 65] = kani::any();
    kani::assume(len <= buf.len());
    match Event::parse(&buf[..len]) {
        Ok(Event::Gesture(_)) => assert_eq!(len, 22),
        Ok(Event::Response(_)) => assert!(len == 13 && buf[12] <= 1),
        Ok(Event::Reset(..)) => assert!((12..=64).contains(&len)),
        Err(_) => {}
    }
}
#[kani::proof]
fn registration_epochs() {
    let capacity: u8 = kani::any();
    let result = Controller::new(Config {
        capacity,
        ..Config::LINUX
    });
    assert_eq!(result.is_ok(), (1..=32).contains(&capacity));
    if let Ok(mut ctrl) = result {
        let retired = ctrl.register().unwrap();
        ctrl.unregister(retired).unwrap();
        let fresh = ctrl.register().unwrap();
        assert_eq!(retired.mask(), fresh.mask());
        assert_ne!(retired, fresh);
        ctrl.handoff(&NopHal, Owner::Host).unwrap();
        assert!(ctrl.access(retired, &mut ()).is_err());
        assert!(ctrl.access(fresh, &mut ()).is_ok());
    }
}
struct Peer(Response);
impl Link for Peer {
    fn publish(&mut self, _: Request) -> Result<bool> {
        Ok(true)
    }
    fn event(&mut self, _: Option<Request>) -> Result<Option<Event>> {
        Ok(Some(Event::Response(self.0)))
    }
}
#[kani::proof]
fn access_requires_confirmed_response() {
    let h = NopHal;
    let mut ctrl = Controller::new(Config::LINUX).unwrap();
    let user = ctrl.register().unwrap();
    ctrl.handoff(&h, Owner::Hub).unwrap();
    ctrl.begin(&h, Demand::Acquire(user)).unwrap();
    let expected = ctrl.pending().unwrap();
    let r = Response {
        request: Request {
            id: kani::any(),
            owner: owner(),
        },
        status: kani::any(),
        woke: kani::any(),
    };
    let mut peer = Peer(r);
    assert_eq!(ctrl.step(&mut peer, &h), Ok(Step::Published));
    assert!(ctrl.access(user, &mut ()).is_err());
    let result = ctrl.step(&mut peer, &h);
    let success = r.request == expected && r.status == 0;
    assert_eq!(matches!(result, Ok(Step::Done(_))), success);
    assert_eq!(ctrl.state() == State::Host, success);
    assert_eq!(ctrl.access(user, &mut ()).is_ok(), success);
    assert_eq!(ctrl.requested(), u32::from(success));
}
#[kani::proof]
fn only_last_release_is_physical() {
    let h = NopHal;
    let mut ctrl = Controller::new(Config {
        capacity: 2,
        ..Config::LINUX
    })
    .unwrap();
    let a = ctrl.register().unwrap();
    let b = ctrl.register().unwrap();
    ctrl.handoff(&h, Owner::Host).unwrap();
    let (first, last) = if kani::any() { (a, b) } else { (b, a) };
    let grant = ctrl.begin(&h, Demand::Release(first)).unwrap().unwrap();
    assert!(!grant.negotiated && ctrl.pending().is_none());
    assert_eq!(ctrl.requested(), last.mask());
    assert!(ctrl.access(first, &mut ()).is_err());
    assert!(ctrl.access(last, &mut ()).is_ok());
    assert!(ctrl.begin(&h, Demand::Release(last)).unwrap().is_none());
    assert_eq!(ctrl.pending().unwrap().owner, Owner::Hub);
    assert!(ctrl.access(last, &mut ()).is_err());
    ctrl.abort(&h).unwrap();
    assert!(ctrl.access(last, &mut ()).is_ok());
}
struct Reset(bool);
impl Link for Reset {
    fn publish(&mut self, _: Request) -> Result<bool> {
        unreachable!()
    }
    fn event(&mut self, _: Option<Request>) -> Result<Option<Event>> {
        if core::mem::replace(&mut self.0, false) {
            return Ok(Some(Event::Response(Response {
                request: Request {
                    id: kani::any(),
                    owner: owner(),
                },
                status: kani::any(),
                woke: kani::any(),
            })));
        }
        Ok(Some(Event::Reset(kani::any(), kani::any())))
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn stale_packet_cannot_hide_reset() {
    let h = NopHal;
    let mut c = Controller::new(Config::LINUX).unwrap();
    let id = c.register().unwrap();
    c.handoff(&h, Owner::Host).unwrap();
    let limit = core::num::NonZeroU16::new(if kani::any() { 1 } else { 2 }).unwrap();
    assert!(
        c.drain(&mut Reset(kani::any()), &h, limit, |_| unreachable!())
            .is_err()
    );
    assert_eq!(c.state(), State::Lost);
    assert!(c.access(id, &mut ()).is_err());
}

#[kani::proof]
#[kani::unwind(12)]
fn wake_tracking_never_removes_neighbors() {
    use crate::{
        lptw::{Area, Timing, Watcher},
        panel::Active,
    };
    let mut w = Watcher::new(
        Area {
            min_x: 30,
            max_x: 90,
            min_y: 20,
            max_y: 70,
        },
        Timing::LINUX,
    )
    .unwrap();
    let now = hw::Instant::from_nanos(0);
    let active = Active {
        claimed_at: now,
        asserted: kani::any(),
        grant: crate::Grant {
            owner: Owner::Host,
            negotiated: true,
            woke: true,
        },
    };
    assert!(w.arm(active, now).is_none());
    let x: u16 = kani::any();
    let y: u16 = kani::any();
    let valid = 30 < x && x < 90 && 20 < y && y < 70;
    let mut frame = touch::Frame::default();
    assert!(frame.insert(
        0,
        touch::Contact {
            x,
            y,
            ..touch::Contact::default()
        }
    ));
    assert!(frame.insert(
        1,
        touch::Contact {
            x: 44,
            y: 35,
            ..touch::Contact::default()
        }
    ));
    assert!(w.frame(&mut frame, now, |_| unreachable!()).is_none());
    assert_eq!(frame.active(), if valid { 2 } else { 1 });
    assert_eq!(w.tracked(), Some(u8::from(!valid)));
    assert!(w.deadline().is_none());
}
