//! USB service setup, notifications, cancellation and late replies.
mod common;
use aoc_usb::{Controller, Direction, Error, Fault, Invalid, State, Wait, wire::MAX_COMMAND};
use aoc_usb_model::{Fault as Inject, ModelConfig};
use common::*;
use hw::{BusAddr, time::us};

#[test]
fn initial_drain_late_reply_and_counter_wrap() {
    let (s, mut m) = world_with(ModelConfig {
        tx_full: 2,
        latency: 1,
        ..ModelConfig::default()
    });
    m.stale(&[1, 2, 3]);
    m.inject(1, Inject::LateReply);
    let mut bytes = [0xce; MAX_COMMAND];
    let mut c = Controller::new(m, &mut bytes, config());
    bring_up(&s, &mut c);
    assert_eq!(c.state(), State::Ready);
    let (m, counter) = c.into_inner();
    assert_eq!(counter, 1);
    assert_eq!(m.dcbaa, Some(BusAddr(1 << 40)));
    assert!(m.configured && m.host);
    let req = m.requests();
    assert_eq!(req.len(), 3);
    assert_eq!(
        req[0],
        [0, 254, 18, 0, 19, 1, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0]
    );
    assert_eq!(req[1], [0, 255, 16, 0, 16, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0]);
    assert_eq!(req[2].len(), 2071);
    assert_eq!(&req[2][..13], &[0, 0, 23, 8, 235, 0, 0, 0, 0, 0, 0, 0, 2]);
    assert!(req[2][13..].iter().all(|&b| b == 0));
}

#[test]
fn devices_enable_both_directions_and_disconnect() {
    let (s, m) = world();
    let mut bytes = [0; MAX_COMMAND];
    let mut c = Controller::new(m, &mut bytes, config());
    s.run(c.connect(&s)).unwrap();
    assert_eq!(c.state(), State::Host);
    s.run(c.setup(&s, None)).unwrap();
    assert_eq!(
        s.run(c.ring(&s, Direction::Capture, RING)),
        Err(Invalid::Device.into())
    );
    for slot in [1, 63, 64, 127, 128, 191, 192, 255] {
        s.run(c.notify(&s, aoc_usb::Device { slot, ..DEVICE }, true))
            .unwrap();
        assert!(c.connected(slot));
    }
    assert_eq!(c.count(), 8);
    assert_eq!(
        s.run(c.notify(&s, DEVICE, true)),
        Err(Invalid::Device.into())
    );
    s.run(c.offload(&s, true)).unwrap();
    assert_eq!(c.state(), State::Active);
    let other = aoc_usb::Ring {
        first: BusAddr(0x20000),
        max_packet: 64,
        cycle: false,
        ..RING
    };
    s.run(c.ring(&s, Direction::Capture, RING)).unwrap();
    s.run(c.ring(&s, Direction::Playback, other)).unwrap();
    s.run(c.notify(&s, DEVICE, false)).unwrap();
    assert!(!c.connected(255));
    assert_eq!(c.count(), 7);
    let (m, _) = c.into_inner();
    assert!(m.offloading);
    assert_eq!(m.rings, [Some(RING), Some(other)]);
    assert_eq!(m.devices.len(), 7);
    assert_eq!(m.dcbaa, None);
}

#[test]
fn timeouts_for_drain_space_reply() {
    for wait in [Wait::Empty, Wait::Space, Wait::Reply] {
        let (s, mut m) = world_with(ModelConfig {
            tx_full: if wait == Wait::Space { 1000 } else { 0 },
            ..ModelConfig::default()
        });
        if wait == Wait::Empty {
            for _ in 0..10 {
                m.stale(&[0]);
            }
        }
        if wait == Wait::Reply {
            m.inject(0, Inject::Silence);
        }
        let mut bytes = [0; MAX_COMMAND];
        let mut c = Controller::new(m, &mut bytes, config());
        let result = s.run_within(us(12), c.connect(&s)).unwrap();
        assert!(matches!(result,Err(Error::Timeout{waiting_for,..}) if waiting_for==wait));
        if wait == Wait::Reply {
            assert_eq!(c.state(), State::Pending);
            s.run(c.stop(&s)).unwrap();
            assert_eq!(c.state(), State::Stopped);
        } else {
            assert_eq!(c.state(), State::New);
            assert_eq!(c.into_inner().1, 254);
        }
    }
}

#[test]
fn malformed_replies_do_not_complete_setup() {
    for fault in [
        Inject::Reject(-42),
        Inject::WrongSize,
        Inject::Truncate,
        Inject::Oversize,
    ] {
        let (s, mut m) = world();
        m.inject(1, fault);
        let mut bytes = [0; MAX_COMMAND];
        let mut c = Controller::new(m, &mut bytes, config());
        let e = if fault == Inject::Reject(-42) {
            Fault::Reply(-42)
        } else {
            Fault::Framing
        };
        assert_eq!(s.run(c.start(&s, None)), Err(Error::Device(e)));
        assert_eq!(c.state(), State::Pending);
        assert_eq!(s.run(c.offload(&s, true)), Err(Invalid::State.into()));
        s.run(c.stop(&s)).unwrap();
        s.run(c.start(&s, None)).unwrap();
        assert_eq!(c.state(), State::Ready);
    }
}

#[test]
fn cancellation_after_enable_requires_positive_disable() {
    let (s, mut m) = world();
    m.inject(2, Inject::Silence);
    m.inject(3, Inject::Reject(-1));
    let mut bytes = [0; MAX_COMMAND];
    let mut c = Controller::new(m, &mut bytes, config());
    s.run(c.start(&s, None)).unwrap();
    assert!(s.run_within(us(1), c.offload(&s, true)).is_none());
    assert_eq!(c.state(), State::Pending);
    assert_eq!(s.run(c.stop(&s)), Err(Fault::Reply(-1).into()));
    s.run(c.stop(&s)).unwrap();
    s.run(c.stop(&s)).unwrap();
    let (m, _) = c.into_inner();
    assert_eq!(m.requests().len(), 6);
    assert_eq!(m.requests()[4][8], 0);
    assert!(!m.host && !m.offloading);
}

#[test]
fn bad_order_and_bad_pointer_are_rejected_before_io() {
    let (s, m) = world();
    let mut bytes = [0; MAX_COMMAND];
    let mut c = Controller::new(m, &mut bytes, config());
    assert_eq!(s.run(c.setup(&s, None)), Err(Invalid::State.into()));
    for a in [0, 63, u64::MAX] {
        assert_eq!(
            s.run(c.start(&s, Some(BusAddr(a)))),
            Err(Invalid::Dcbaa.into())
        );
    }
    s.run(c.stop(&s)).unwrap();
    c.after_reset(&s);
    assert_eq!(c.state(), State::New);
    assert_eq!(c.into_inner().0.operations(), 0);
}

#[test]
fn maps_port_errors_and_lost_peers() {
    for gone in [true, false] {
        let (s, mut m) = world();
        if gone {
            m.vanish();
        } else {
            m.stale(&[0; MAX_COMMAND + 1]);
        }
        let mut bytes = [0; MAX_COMMAND];
        let mut c = Controller::new(m, &mut bytes, config());
        let e = if gone {
            Error::Gone
        } else {
            Fault::Port(hw::Kind::Invalid).into()
        };
        assert_eq!(s.run(c.start(&s, None)), Err(e));
    }
}
