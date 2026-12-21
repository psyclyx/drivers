//! QMI service correlation and publication lifetime.
mod common;
use common::*;
use hw::time::ms;
use qmi::slimbus::{Mode, Power as Vote, Request, Response};
use slim_ngd::{Controller, Error, Fault, Invalid, Pio, Power, Suspend, Wait};
use slim_ngd_model::{Service, ServiceFault};

fn power() -> Power {
    Power::new(7, fast().timeouts.qmi).unwrap()
}
#[test]
fn both_deferred_reply_orders_are_retired() {
    for reverse in [false, true] {
        let s = world();
        let mut peer = Service::default();
        peer.status_first = reverse;
        let mut session = power();
        s.run(session.acquire(&mut peer, &s)).unwrap();
        assert!(session.active());
        s.run(session.release(&mut peer, &s, Suspend::Deferred))
            .unwrap();
        assert!(!session.active());
        assert!(!peer.active);
        assert!(session.pending().is_some());
        s.run(session.release(&mut peer, &s, Suspend::Deferred))
            .unwrap();
        assert_eq!(peer.calls.len(), 3);
        s.run(session.acquire(&mut peer, &s)).unwrap();
        assert!(session.active());
        assert_eq!(
            peer.calls.iter().map(|c| c.request).collect::<Vec<_>>(),
            [
                Request::Select {
                    instance: 3,
                    mode: Some(Mode::Master)
                },
                Request::Power {
                    power: Vote::Active,
                    response: None
                },
                Request::Power {
                    power: Vote::Inactive,
                    response: Some(Response::Deferred)
                },
                Request::DeferredStatus,
                Request::Power {
                    power: Vote::Active,
                    response: None
                }
            ]
        );
        assert_ne!(
            peer.calls[2].header.transaction,
            peer.calls[3].header.transaction
        );
        assert_eq!(peer.replies.len(), 0);
    }
}
#[test]
fn deferred_failure_and_cancellation_do_not_duplicate_votes() {
    let s = world();
    for fail in [0, 1] {
        let mut peer = Service::default();
        let mut session = power();
        s.run(session.acquire(&mut peer, &s)).unwrap();
        peer.inject(ServiceFault::Reject(fail, 0x22));
        s.run(session.release(&mut peer, &s, Suspend::Deferred))
            .unwrap();
        peer.held = true;
        assert_eq!(
            s.run_within(hw::time::us(50), session.settle(&mut peer, &s)),
            None
        );
        assert_eq!(peer.calls.len(), 4);
        peer.held = false;
        assert_eq!(
            s.run(session.settle(&mut peer, &s)),
            Err(Fault::Status(0x22).into())
        );
        assert_eq!(session.active(), fail == 0);
        assert_eq!(peer.calls.len(), 4);
        assert_eq!(peer.replies.len(), 0);
        s.run(session.release(&mut peer, &s, Suspend::Runtime))
            .unwrap();
        assert!(!peer.active);
    }
}
#[test]
fn powered_probe_and_malformed_reply_are_recoverable() {
    let s = world();
    let mut peer = Service::default();
    peer.inject(ServiceFault::Malformed(1));
    let mut c = Controller::new(s.mmio(), Pio, fast()).unwrap();
    assert_eq!(s.run(c.start(&mut peer, &s)), Err(Fault::Malformed.into()));
    assert!(peer.active);
    s.run(c.stop(&mut peer, &s)).unwrap();
    assert!(!peer.active);
    let (_, _, mut session) = c.into_parts();
    s.run(session.acquire(&mut peer, &s)).unwrap();
    assert_eq!(
        slim_ngd::Identity::read(&s.mmio(), session.id())
            .unwrap()
            .pipes()
            .unwrap()
            .unwrap()
            .rx,
        2
    );
    let mut host = Controller::with_power(s.mmio(), Pio, fast(), session).unwrap();
    let n = peer.calls.len();
    s.run(host.start(&mut peer, &s)).unwrap();
    assert_eq!(peer.calls.len(), n);
    s.run(host.stop(&mut peer, &s)).unwrap();
}
#[test]
fn blocked_start_can_be_cancelled_without_publication() {
    let s = world();
    let mut peer = Service::default();
    peer.blocked = true;
    let mut c = Controller::new(s.mmio(), Pio, fast()).unwrap();
    let r = s.run_within(ms(2), c.start(&mut peer, &s)).unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Qmi,
            ..
        })
    ));
    s.run(c.stop(&mut peer, &s)).unwrap();
    assert_eq!(peer.calls.len(), 0);
    peer.blocked = false;
    peer.inject(ServiceFault::Reject(1, 0x34));
    s.run(c.start(&mut peer, &s)).unwrap();
    assert_eq!(peer.calls.len(), 3);
    s.run(c.stop(&mut peer, &s)).unwrap();
}
#[test]
fn lost_response_never_replays_without_external_reset() {
    let s = world();
    let mut peer = Service::default();
    let mut session = power();
    peer.inject(ServiceFault::Lost(1));
    for _ in 0..2 {
        let result = s.run_within(ms(3), session.acquire(&mut peer, &s)).unwrap();
        assert!(matches!(
            result,
            Err(Error::Timeout {
                waiting_for: Wait::Qmi,
                ..
            })
        ));
        assert_eq!(peer.calls.len(), 2);
        assert_eq!(session.cancel_queued(&s), Err(Invalid::State.into()));
    }
    session.after_reset(&s);
    let mut fresh = Service::default();
    fresh.inject(ServiceFault::Gone(0));
    assert_eq!(s.run(session.acquire(&mut fresh, &s)), Err(Error::Gone));
}
