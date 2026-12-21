//! Root hub traffic and retention.
mod common;
use common::*;
use dp::alt::Pin;
use dwc3_exynos::{Fault, Invalid, Peripheral, Port, Resource as R, Route, State, Topology, Wake};
use dwc3_exynos_model::{Fault as Inject, resources};
use usb::config::{Configuration, ParseContext};
use usb::wire::ch9::Speed;
fn descriptor(class: u8, wake: bool, exception: bool, speed: Speed) -> Peripheral {
    let blob = [
        9,
        2,
        18,
        0,
        1,
        1,
        0,
        if wake { 0xa0 } else { 0x80 },
        50,
        9,
        4,
        0,
        0,
        0,
        class,
        0,
        0,
        0,
    ];
    let cfg = Configuration::<2, 1, 32>::parse(&blob, blob.len(), ParseContext::new(speed, 0x200))
        .unwrap();
    Peripheral::configured(speed, 0, &cfg, exception)
}
fn audio() -> Topology {
    let mut t = Topology::EMPTY;
    t.add(descriptor(1, true, false, Speed::High), true);
    t
}
#[test]
fn audio_votes_and_dp_priority() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    let mut op = resources(&s);
    s.run(c.restart_pipe(&s, &mut op)).unwrap();
    let t = audio();
    s.run(c.ports(&s, &mut op, t)).unwrap();
    assert!(!c.pipe_enabled());
    assert_eq!(
        s.run(c.suspend(&s, &mut op, WAKE)),
        Err(Invalid::Wake.into())
    );
    s.with_device(|m, _| assert!(m.held().contains(&R::PortOff) && !m.held().contains(&R::Awake)));
    let mixed = Route {
        display: Some(Pin::D),
        ..HOST
    };
    s.run(c.switch(&s, &mut op, Some(mixed))).unwrap();
    assert!(c.pipe_enabled());
    s.run(c.ports(&s, &mut op, t)).unwrap();
    assert!(c.pipe_enabled());
    s.run(c.suspend(&s, &mut op, Wake::host(t, None))).unwrap();
    s.with_device(|m, _| assert!(m.held().contains(&R::Clocks) && m.held().contains(&R::Assist)));
    assert_eq!(
        s.run(c.switch(&s, &mut op, Some(HOST))),
        Err(Invalid::State.into())
    );
    s.run(c.resume(&s, &mut op, false)).unwrap();
    s.run(c.switch(&s, &mut op, Some(HOST))).unwrap();
    assert!(!c.pipe_enabled());
    s.run(c.ports(&s, &mut op, Topology::EMPTY)).unwrap();
    assert!(c.pipe_enabled());
    s.with_device(|m, _| assert!(!m.held().contains(&R::PortOff)));
    s.run(c.stop(&s, &mut op)).unwrap();
    clean(&s);
}
#[test]
fn hubs_require_all_configured_children() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    let mut op = resources(&s);
    let mut t = audio();
    let hub = descriptor(9, true, false, Speed::Super);
    t.add(hub, true);
    assert!(t.hs_wake() && !t.drop_pipe() && t.autosuspend());
    assert_eq!(
        descriptor(0x11, true, false, Speed::High).port,
        Port::Billboard
    );
    assert_eq!(descriptor(8, true, false, Speed::Super).port, Port::Usb3);
    t.add(descriptor(3, false, true, Speed::Full), false);
    assert!(t.autosuspend());
    t.add(descriptor(1, false, false, Speed::High), false);
    s.run(c.ports(&s, &mut op, t)).unwrap();
    assert_eq!(
        s.run(c.suspend(&s, &mut op, Wake::host(t, Some(true)))),
        Err(Invalid::Busy.into())
    );
    s.with_device(|m, _| assert!(m.held().contains(&R::Awake)));
    s.run(c.stop(&s, &mut op)).unwrap();
    clean(&s);
}
#[test]
fn retained_sleep_and_cancel() {
    let (s, mut c) = world();
    let mut op = resources(&s);
    s.run(c.start(&s, &mut op, DEVICE)).unwrap();
    s.run(c.suspend(&s, &mut op, WAKE)).unwrap();
    assert_eq!(c.state(), State::Suspended);
    s.with_device(|m, _| {
        assert!(!m.held().contains(&R::Clocks));
        assert!(m.held().contains(&R::WakeIrq));
    });
    s.run(c.resume(&s, &mut op, true)).unwrap();
    s.with_device(|m, _| {
        assert!(
            m.requests()
                .iter()
                .any(|q| q.resource == R::Assist && !q.enable && q.abort)
        );
    });
    s.run(c.suspend(&s, &mut op, Wake::NONE)).unwrap();
    s.run(c.stop(&s, &mut op)).unwrap();
    clean(&s);
}
#[test]
fn failed_suspend_restores_all_votes() {
    for (r, on) in [
        (R::TransportSleep, true),
        (R::CoreSleep, true),
        (R::Assist, true),
        (R::WakeIrq, true),
        (R::Awake, false),
        (R::IdleBus, true),
        (R::Clocks, false),
        (R::Active, false),
    ] {
        let (s, mut c) = world();
        bring_up(&s, &mut c);
        let mut op = resources(&s);
        let before = s.with_device(|m, _| {
            m.inject(Inject::Refuse(r, on));
            m.held().to_vec()
        });
        assert_eq!(
            s.run(c.suspend(&s, &mut op, WAKE)),
            Err(Fault::Resource {
                resource: r,
                enable: on
            }
            .into())
        );
        assert_eq!(c.state(), State::Running);
        s.with_device(|m, _| {
            assert_eq!(m.held().len(), before.len());
            assert!(before.iter().all(|r| m.held().contains(r)));
        });
        s.run(c.stop(&s, &mut op)).unwrap();
        clean(&s);
    }
}
#[test]
fn resume_failure_retry_during_stop() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    let mut op = resources(&s);
    s.run(c.suspend(&s, &mut op, WAKE)).unwrap();
    s.with_device(|m, _| m.inject(Inject::Refuse(R::Clocks, true)));
    assert!(s.run(c.resume(&s, &mut op, false)).is_err());
    assert_eq!(c.state(), State::Failed);
    s.run(c.stop(&s, &mut op)).unwrap();
    clean(&s);
}

#[test]
fn parked_audio_preserves_host_votes_and_blocks_shutdown() {
    for hub in [false, true] {
        let (s, mut c) = world();
        bring_up(&s, &mut c);
        let mut op = resources(&s);
        assert_eq!(c.park_host(&s), Err(Invalid::Busy.into()));
        let mut t = Topology::EMPTY;
        if hub {
            t.add(descriptor(9, true, false, Speed::Super), true);
        }
        t.add(descriptor(1, true, false, Speed::High), !hub);
        assert!(t.allows_offload());
        assert_eq!(t.drop_pipe(), !hub);
        s.run(c.ports(&s, &mut op, t)).unwrap();
        let before = s.with_device(|m, _| (m.held().to_vec(), m.requests().len()));
        for abort in [false, true] {
            c.park_host(&s).unwrap();
            assert_eq!(c.state(), State::Parked);
            assert_eq!(s.run(c.stop(&s, &mut op)), Err(Invalid::Busy.into()));
            assert_eq!(
                s.run(c.switch(&s, &mut op, None)),
                Err(Invalid::Busy.into())
            );
            assert_eq!(
                s.run(c.switch(&s, &mut op, Some(DEVICE))),
                Err(Invalid::State.into())
            );
            assert_eq!(
                s.run(c.ports(&s, &mut op, Topology::EMPTY)),
                Err(Invalid::State.into())
            );
            assert_eq!(
                s.run(c.suspend(&s, &mut op, Wake::NONE)),
                Err(Invalid::State.into())
            );
            s.run(c.resume(&s, &mut op, abort)).unwrap();
            assert_eq!(c.state(), State::Running);
            assert_eq!(
                before,
                s.with_device(|m, _| (m.held().to_vec(), m.requests().len()))
            );
        }
        t.add(descriptor(3, false, false, Speed::High), false);
        assert!(!t.allows_offload());
        s.run(c.ports(&s, &mut op, t)).unwrap();
        assert_eq!(c.park_host(&s), Err(Invalid::Busy.into()));
        s.run(c.switch(&s, &mut op, Some(DEVICE))).unwrap();
        assert_eq!(c.park_host(&s), Err(Invalid::State.into()));
        s.run(c.stop(&s, &mut op)).unwrap();
        clean(&s);
    }
}
