//! IPCC and SMP2P notifications during a live WLFW session.
mod common;
use common::*;
use proptest::prelude::*;
use qcom_icnss::{Crash, Error, State};
use qcom_icnss_model::Fault as Inject;
use qcom_smp2p::{Edges, Name};
use qcom_smp2p_model::{ModelConfig, fixture::World};
use qmi::wlfw::id;

#[test]
fn crash_between_request_and_acknowledgement_preserves_every_grant() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    let handle = c.irq_handle(8, 1 << 27).unwrap();
    let enabled = handle.mask() | 1;
    let edges = Edges {
        rising: enabled,
        falling: 0,
        enabled,
    };
    let mut host = World::new(
        ModelConfig::default(),
        Name::new(b"notify").unwrap(),
        edges,
        &[],
    );
    let mut peer = host.peer();
    let sample = |w: &mut World| {
        let mut port = w.c.input(&mut w.mem, 0, handle.mask()).unwrap();
        w.s.run(handle.take_irq(&mut port, &w.s)).unwrap()
    };
    assert_eq!(sample(&mut host).status(), Crash::default());
    assert!(!c.on_irq(&s, handle.decode(enabled)));
    s.run(bring_up(&mut c, &s, &mut m, &mut p)).unwrap();
    let held = p.held.clone();
    peer.set("notify", 9);
    host.signal(&peer);
    assert!(!c.on_irq(&s, sample(&mut host)));
    assert!(c.notifications().crash.fatal);
    assert_eq!(c.state(), State::Running);
    assert_eq!(host.c.take(0).unwrap().unwrap().pins, 1);
    peer.set("notify", 0);
    host.signal(&peer);
    assert_eq!(sample(&mut host).status(), Crash::default());

    m.inject(id::SOC_WAKE, Inject::Silence);
    cancel(c.wake(&mut m, &s, true));
    assert!(c.pending().is_some());
    peer.set("notify", 1 << 27);
    host.signal(&peer);
    let irq = sample(&mut host);
    assert!(c.on_irq(&s, irq));
    assert!(!c.on_irq(&s, irq));
    assert_eq!(c.state(), State::Removed);
    assert!(!c.notifications().ready);
    assert_eq!(c.notifications().crash, handle.decode(enabled).status());
    assert!(c.pending().is_none());
    assert_eq!(s.run(c.stop(&mut m, &s, &mut accept)), Err(Error::Gone));
    assert_eq!(p.held, held);
    assert_eq!(c.assignments(), 2);
    assert!(c.powered());
    s.run(c.after_reset(&s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert_eq!(p.held, []);
    assert_eq!(c.notifications().crash, Crash::default());
    assert!(!c.on_irq(&s, irq));
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn invalid_masks_and_optional_notifications() {
    let mut work = Work::new();
    let c = work.controller(&config());
    for (fatal, early) in [(0, 0), (1, 1), (2, 7), (3, 0), (0, 3)] {
        assert!(c.irq_handle(fatal, early).is_err());
    }
    for (mask, expected) in [((0, 1), (false, true)), ((4, 0), (true, false))] {
        let handle = c.irq_handle(mask.0, mask.1).unwrap();
        let irq = handle.decode(u32::MAX).status();
        assert_eq!((irq.fatal, irq.early_crash), expected);
    }
}
proptest! {
    #[test]
    fn input_mask_preserves_sibling_notifications(a in 0u8..32,b in 0u8..32,pins:u32){
        let mut work=Work::new();
        let c=work.controller(&config());
        let result=c.irq_handle(1<<a,1<<b);
        prop_assert_eq!(result.is_ok(),a!=b);
        if let Ok(handle)=result {
            prop_assert_eq!(handle.decode(!handle.mask()).status(),Crash::default());
            prop_assert_eq!(handle.decode(pins).status().fatal,pins&(1<<a)!=0);
            prop_assert_eq!(handle.decode(pins).status().early_crash,pins&(1<<b)!=0);
        }
    }
}

#[test]
fn stale_smp2p_capture_cannot_tear_down_a_restarted_peer() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    let handle = c.irq_handle(4, 8).unwrap();
    s.run(bring_up(&mut c, &s, &mut m, &mut p)).unwrap();
    let old = handle.decode(12);
    c.removed(&s);
    s.run(c.after_reset(&s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    let (_, mut restarted, _) = world();
    let new = c.irq_handle(4, 8).unwrap();
    s.run(bring_up(&mut c, &s, &mut restarted, &mut p)).unwrap();
    assert!(!c.on_irq(&s, old));
    assert_eq!(c.notifications().crash, Crash::default());
    assert_eq!(c.state(), State::Running);
    assert!(c.on_irq(&s, new.decode(12)));
    assert!(c.notifications().crash.fatal);
    assert!(c.notifications().crash.early_crash);
    assert_eq!(c.state(), State::Removed);
    s.run(c.after_reset(&s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert_eq!(p.held, []);
}
