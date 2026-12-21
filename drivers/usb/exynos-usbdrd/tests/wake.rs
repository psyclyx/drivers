//! Dedicated wake lines, interrupted handoffs and timeout recovery.
mod common;
use common::{WAKE, bring_up, check_stop, world};
use exynos_usbdrd::{Error, Fault, Invalid, Line, State, Wait, Wake, Wakeup, regs::blk as b};
use exynos_usbdrd_model::{BLK, Fault as F, resources};
use hw::time::ms;
use usb_pd::typec::Orientation;

#[test]
fn wake_and_disconnect_interrupts() {
    for (line, expected) in [
        (Line::Wake, Wakeup::HighSpeed),
        (Line::Connection, Wakeup::Disconnect),
        (Line::SuperSpeed, Wakeup::SuperSpeed),
    ] {
        let (s, mut p) = world();
        bring_up(&s, &mut p);
        let irq = p.irq_handle();
        s.run(p.suspend(&s, WAKE)).unwrap();
        assert_eq!(p.state(), State::Suspended);
        s.with_device(|m, _| {
            assert_eq!(m.get(BLK, b::REWA_CTL) & 1, 1);
            assert_eq!(m.get(BLK, b::U3REWA_CTRL) & 7, 3);
            assert_eq!(m.get(BLK, b::U3REWA_LMT_CNT), 0x3_9219);
            assert_eq!(m.get(BLK, b::HSREWA_INT1_EVNT_MSK), 0x4_0007);
            assert_eq!(m.get(BLK, b::HSREWA_INTR), 0);
            m.wake(line);
        });
        assert!(s.irq_asserted());
        let snapshot = irq.take_irq(line).unwrap();
        assert!(!s.irq_asserted());
        assert_eq!(s.run(p.on_irq(&s, snapshot)), Ok(expected));
        s.run(p.resume(&s)).unwrap();
        assert_eq!(p.state(), State::Running);
        s.with_device(|m, _| {
            assert_eq!(m.get(BLK, b::REWA_CTL) & 1, 0);
            assert_eq!(m.get(BLK, b::U3REWA_CTRL) & 1, 0);
        });
        assert_eq!(s.run(p.on_irq(&s, snapshot)), Err(Invalid::State.into()));
        check_stop(&s, &mut p);
    }
}

#[test]
fn cancel_or_local_resume() {
    let (s, mut p) = world();
    s.run(p.start(&s, Orientation::Cc2, false, &mut resources(&s)))
        .unwrap();
    assert_eq!(s.run(p.suspend(&s, WAKE)), Err(Invalid::State.into()));
    assert_eq!(s.run(p.suspend(&s, Wake::NONE)), Err(Invalid::State.into()));
    let hs = Wake { hs: true, u3: None };
    s.run(p.suspend(&s, hs)).unwrap();
    p.cancel_suspend(&s).unwrap();
    assert_eq!(p.state(), State::Running);
    s.run(p.suspend(&s, hs)).unwrap();
    s.run(p.resume(&s)).unwrap();
    s.run(p.enable_pipe(&s, &mut resources(&s))).unwrap();
    let ss = Wake {
        hs: false,
        u3: Some(false),
    };
    s.run(p.suspend(&s, ss)).unwrap();
    s.with_device(|m, _| assert_eq!(m.get(BLK, b::U3REWA_CTRL) & 7, 1));
    s.run(p.resume(&s)).unwrap();
    check_stop(&s, &mut p);
}

#[test]
fn retention_entry_refusal_masks_irqs() {
    for fault in [F::Active, F::Disconnect, F::Retain] {
        let (s, mut p) = world();
        bring_up(&s, &mut p);
        s.with_device(|m, _| m.inject(fault));
        let r = s.run_within(ms(5), p.suspend(&s, WAKE)).expect("bounded");
        match fault {
            F::Active => assert_eq!(r, Err(Fault::Active.into())),
            F::Disconnect => assert_eq!(r, Err(Fault::Disconnect.into())),
            _ => assert!(matches!(
                r,
                Err(Error::Timeout {
                    waiting_for: Wait::Retain,
                    ..
                })
            )),
        }
        assert_eq!(p.state(), State::Running);
        s.with_device(|m, _| {
            assert_eq!(m.get(BLK, b::REWA_CTL) & 1, 0);
            assert_eq!(m.get(BLK, b::HSREWA_INTR) & 0x1111, 0x1111);
        });
        check_stop(&s, &mut p);
    }
}

#[test]
fn wake_handoff_failures_are_bounded() {
    for (fault, label) in [
        (F::Restore, Wait::Restore),
        (F::Bypass, Wait::Bypass),
        (F::Done, Wait::Wake),
        (F::WakeError, Wait::Wake),
    ] {
        let (s, mut p) = world();
        bring_up(&s, &mut p);
        s.run(p.suspend(&s, WAKE)).unwrap();
        s.with_device(|m, _| m.inject(fault));
        let r = s.run_within(ms(5), p.resume(&s)).expect("bounded");
        if fault == F::WakeError {
            assert_eq!(r, Err(Fault::Wake.into()));
        } else {
            assert!(matches!(r,Err(Error::Timeout{waiting_for,..})if waiting_for==label));
        }
        assert_eq!(p.state(), State::Failed);
        check_stop(&s, &mut p);
    }
}

#[test]
fn wake_capture_is_bound_to_the_armed_lines_and_suspend_cycle() {
    let (s, mut p) = world();
    let hs = Wake { hs: true, u3: None };
    s.run(p.start(&s, Orientation::Cc1, false, &mut resources(&s)))
        .unwrap();
    let inactive = p.irq_handle();
    s.run(p.suspend(&s, hs)).unwrap();
    let irq = p.irq_handle();
    s.clear_trace();
    assert_eq!(inactive.capture(Line::Wake), Err(Invalid::State.into()));
    assert_eq!(irq.capture(Line::SuperSpeed), Err(Invalid::State.into()));
    assert_eq!(s.trace().len(), 0);
    s.with_device(|m, _| m.wake(Line::Connection));
    let old = irq.capture(Line::Connection).unwrap();
    assert_eq!(old.irq().line, Line::Connection);
    p.cancel_suspend(&s).unwrap();
    s.run(p.suspend(&s, hs)).unwrap();
    s.clear_trace();
    assert_eq!(s.run(p.on_capture(&s, old)), Ok(None));
    assert_eq!(s.trace().len(), 0);
    s.with_device(|m, _| m.wake(Line::Wake));
    let event = p.irq_handle().capture(Line::Wake).unwrap();
    assert_eq!(s.run(p.on_capture(&s, event)), Ok(Some(Wakeup::HighSpeed)));
    s.run(p.resume(&s)).unwrap();
    check_stop(&s, &mut p);
}

#[test]
fn independent_lfps_and_hs_sources_survive_dropped_mask_writes() {
    use exynos_usbdrd_model::vector;
    let (s, mut p) = world();
    bring_up(&s, &mut p);
    s.run(p.suspend(&s, WAKE)).unwrap();
    let irq = p.irq_handle();
    s.with_device(|m, _| {
        m.wake(Line::Wake);
        m.wake(Line::Connection);
        m.wake(Line::SuperSpeed);
    });
    assert_eq!(
        s.asserted_vectors(),
        [
            vector(Line::Wake),
            vector(Line::Connection),
            vector(Line::SuperSpeed)
        ]
    );
    for (line, reg, expected) in [
        (Line::Connection, b::HSREWA_INTR.offset, Wakeup::Disconnect),
        (Line::SuperSpeed, b::U3REWA_CTRL.offset, Wakeup::SuperSpeed),
    ] {
        s.with_device(|m, _| m.inject(F::Ignore(BLK + reg)));
        assert!(matches!(
            irq.capture(line),
            Err(Error::Device(Fault::Readback { .. }))
        ));
        assert!(s.asserted_vectors().contains(&vector(line)));
        s.with_device(|m, _| m.clear());
        let captured = irq.capture(line).unwrap();
        assert!(!s.asserted_vectors().contains(&vector(line)));
        assert_eq!(s.run(p.on_capture(&s, captured)), Ok(Some(expected)));
    }
    assert!(!s.irq_asserted());
    s.run(p.resume(&s)).unwrap();
    check_stop(&s, &mut p);
}

#[test]
fn failed_wake_arm_unwinds_and_failed_disable_keeps_votes() {
    let (s, mut p) = world();
    s.run(p.start(&s, Orientation::Cc1, false, &mut resources(&s)))
        .unwrap();
    let hs = Wake { hs: true, u3: None };
    s.with_device(|m, _| m.inject(F::Ignore(BLK + b::HSREWA_INTR.offset)));
    assert!(matches!(
        s.run(p.suspend(&s, hs)),
        Err(Error::Device(Fault::Readback { .. }))
    ));
    assert_eq!(p.state(), State::Running);
    s.with_device(|m, _| m.clear());
    s.run(p.suspend(&s, hs)).unwrap();
    s.with_device(|m, _| m.inject(F::Ignore(BLK + b::REWA_CTL.offset)));
    assert!(matches!(
        p.cancel_suspend(&s),
        Err(Error::Device(Fault::Readback { .. }))
    ));
    assert_eq!(p.state(), State::Failed);
    assert!(s.run(p.stop(&s, &mut resources(&s))).is_err());
    s.with_device(|m, _| {
        assert_eq!(m.votes() & 7, 7);
        m.clear();
    });
    check_stop(&s, &mut p);
}
