//! Handoff and wake ordering at the one untagged HTC endpoint.
use super::{
    Engine, Error, Fault, Inject, Invalid, Owner, Rx, Service, Sleep, State, WAKE_ENGINE, Wait,
};
use ath10k::Result;
use hw::{Bound, time::us};

const ACK: [u8; 4] = (qca_fw::htc::msg::SEND_SUSPEND_COMPLETE as u32).to_le_bytes();
const EARLY: [u8; 4] = [8, 0, 0, 0];

fn blocked(t: &mut Owner) {
    let before = t.s.records().len();
    let s = &t.s;
    let dst = &mut t.memory.rx;
    let c = &mut t.c;
    assert_eq!(
        c.send(s, Service::Wmi, b"blocked"),
        Err(Invalid::State.into())
    );
    assert_eq!(
        s.run(c.send_wait(s, Service::Htt, b"blocked", dst, |_| Ok(()))),
        Err(Invalid::State.into())
    );
    assert_eq!(
        s.run(
            c.wait_for(s, dst, Wait::Suspend, Bound::new(us(5), us(1)), |_| Ok(
                Some(())
            ))
        ),
        Err(Invalid::State.into())
    );
    assert!(matches!(
        c.poll(s, dst),
        Err(Error::Invalid(Invalid::State))
    ));
    assert!(matches!(
        c.poll_engine(s, WAKE_ENGINE, dst),
        Err(Error::Invalid(Invalid::State))
    ));
    assert_eq!(c.reclaim(s, Engine::Command), Err(Invalid::State.into()));
    assert_eq!(s.run(c.drain(s)), Err(Invalid::State.into()));
    assert_eq!(s.records().len(), before);
}

#[test]
fn stale_notifications_do_not_complete_a_new_handshake() {
    let mut t = Owner::new();
    t.s.with_device(|m, cx| {
        m.message(cx, WAKE_ENGINE, 0, &ACK, None);
        m.message(cx, WAKE_ENGINE, 0, &[7, 0, 19, 0], None);
    });
    t.fault(Inject::NoSuspend);
    let mut notifications = Vec::new();
    let interrupted = t.s.run_within(
        us(25),
        t.mlme.suspend(
            &mut t.c,
            &t.s,
            Sleep::Wireless,
            &t.plane,
            &mut t.memory.workspace(),
            |msg| {
                match msg {
                    Rx::Suspended => notifications.push(0),
                    Rx::SuspendRejected(code) => notifications.push(code),
                    _ => {}
                }
                Ok(())
            },
        ),
    );
    assert!(interrupted.is_none());
    assert_eq!(notifications, [0, 19]);
    assert_eq!(t.c.state(), State::Suspending);
    t.s.with_device(|m, cx| m.message(cx, WAKE_ENGINE, 0, &ACK, None));
    blocked(&mut t);
    t.fault(Inject::None);
    t.suspend(Sleep::Wireless).unwrap();
    assert_eq!(t.c.state(), State::Suspended);
    t.fault(Inject::DropEvent(0x13001));
    assert!(
        t.s.run_within(
            us(20),
            t.mlme
                .resume(&mut t.c, &t.s, &mut t.memory.workspace(), |_| Ok(()))
        )
        .is_none()
    );
    assert_eq!(t.c.state(), State::Resuming);
    t.event(0x13001, 49, &[0, 0, 22, 0]);
    blocked(&mut t);
    assert_eq!(t.resume().unwrap().unwrap().reason, 22);
    t.s.with_device(|m, _| assert_eq!(m.radio().commands, [1, 0x13004, 0x13005]));
}

#[test]
fn continuous_ce2_traffic_defers_suspend_before_publication() {
    let mut t = Owner::new();
    let notify = || {
        t.s.with_device(|m, cx| m.message(cx, WAKE_ENGINE, 0, &EARLY, None));
    };
    notify();
    let mut count = 0;
    let result = t.s.run(t.mlme.suspend(
        &mut t.c,
        &t.s,
        Sleep::Wireless,
        &t.plane,
        &mut t.memory.workspace(),
        |msg| {
            if matches!(msg, Rx::InitialWake) {
                count += 1;
                notify();
            }
            Ok(())
        },
    ));
    assert_eq!(result, Err(Invalid::Busy.into()));
    assert!(count > 0);
    assert_eq!(t.c.state(), State::Running);
    t.s.with_device(|m, _| assert_eq!(m.radio().commands, [1]));
    t.suspend(Sleep::Wireless).unwrap();
    t.resume().unwrap();
}

#[test]
fn wake_recheck_drains_only_the_ack_and_retains_a_racing_indication() {
    let mut t = Owner::new();
    assert_eq!(t.c.wake_pending(&t.s), Err(Invalid::State.into()));
    t.suspend(Sleep::Wireless).unwrap();
    let irq = t.c.irq_handle();
    assert_ne!(irq.pending().unwrap() & WAKE_ENGINE.bit(), 0);
    t.s.with_device(|m, _| m.raise(Engine::Data, 1, 0));
    assert_eq!(t.c.wake_pending(&t.s), Ok(false));
    let pending = irq.pending().unwrap();
    assert_eq!(pending & WAKE_ENGINE.bit(), 0);
    assert_ne!(pending & Engine::Data.bit(), 0);
    t.s.with_device(|m, cx| m.message(cx, WAKE_ENGINE, 0, &EARLY, None));
    assert_eq!(t.c.wake_pending(&t.s), Ok(true));
    assert_eq!(irq.pending().unwrap() & WAKE_ENGINE.bit(), 0);
    assert_eq!(t.c.wake_pending(&t.s), Ok(true));
    let mut seen = 0;
    let result: Result<_> =
        t.s.run(
            t.mlme
                .resume(&mut t.c, &t.s, &mut t.memory.workspace(), |msg| {
                    if matches!(msg, Rx::InitialWake) {
                        seen += 1;
                    }
                    Ok(())
                }),
        );
    assert!(result.unwrap().is_some());
    assert_eq!(seen, 1);
    assert_eq!(t.c.state(), State::Running);
}

#[test]
fn lost_target_or_fault_on_sleep_handoff_forbids_resume() {
    for gone in [false, true] {
        let mut t = Owner::new();
        t.suspend(Sleep::Wireless).unwrap();
        if gone {
            t.s.with_device(|m, _| m.vanish());
            assert_eq!(t.c.wake_pending(&t.s), Err(Error::Gone));
            assert_eq!(t.c.state(), State::Removed);
            assert_eq!(t.resume(), Err(Error::Gone));
        } else {
            t.s.with_device(|m, _| m.raise(WAKE_ENGINE, 1, 0x20));
            let fault = Fault::Engine(WAKE_ENGINE as u8, 0x20);
            assert_eq!(t.c.wake_pending(&t.s), Err(fault.into()));
            assert_eq!(t.c.fault(), Some(fault));
            assert_eq!(t.c.state(), State::Failed);
            assert_eq!(t.resume(), Err(Invalid::State.into()));
        }
    }
}

#[test]
fn wake_before_ack_survives_a_cancelled_suspend_wait() {
    for source in 0..3 {
        let mut t = Owner::new();
        t.fault(Inject::NoSuspend);
        let mut seen = 0;
        for pass in 0..2 {
            if pass != 0 {
                match source {
                    0 => {
                        t.s.with_device(|m, cx| m.message(cx, WAKE_ENGINE, 0, &EARLY, None));
                    }
                    1 => t.event(0x13003, 406, &[1]),
                    _ => t.event(0x13001, 49, &[0, 0, 22, 0]),
                }
            }
            let wait = t.s.run_within(
                us(25),
                t.mlme.suspend(
                    &mut t.c,
                    &t.s,
                    Sleep::Wireless,
                    &t.plane,
                    &mut t.memory.workspace(),
                    |msg| {
                        if matches!(msg, Rx::InitialWake | Rx::Wmi(_)) {
                            seen += 1;
                        }
                        Ok(())
                    },
                ),
            );
            assert!(wait.is_none());
            assert_eq!(seen, pass);
            assert_eq!(t.c.state(), State::Suspending);
        }
        t.s.with_device(|m, cx| m.message(cx, WAKE_ENGINE, 0, &ACK, None));
        t.suspend(Sleep::Wireless).unwrap();
        assert_eq!(t.c.wake_pending(&t.s), Ok(true));
        assert_eq!(t.c.irq_handle().pending().unwrap() & WAKE_ENGINE.bit(), 0);
        assert_eq!(t.c.wake_pending(&t.s), Ok(true));
        if source == 2 {
            t.fault(Inject::DropEvent(0x13001));
            assert_eq!(t.resume().unwrap().unwrap().reason, 22);
        } else {
            t.resume().unwrap();
        }
        // Neither this wake nor stale traffic drained before publication
        // may prevent the next suspend.
        t.fault(Inject::None);
        t.s.with_device(|m, cx| m.message(cx, WAKE_ENGINE, 0, &EARLY, None));
        t.suspend(Sleep::Wireless).unwrap();
        assert_eq!(t.c.wake_pending(&t.s), Ok(false));
        t.resume().unwrap();
    }
}

#[test]
fn wake_while_waiting_for_resume_credit_survives_an_observer_error() {
    let mut t = Owner::new();
    t.fault(Inject::NoCredit);
    t.suspend(Sleep::Wireless).unwrap();
    t.fault(Inject::None);
    t.s.with_device(|m, cx| m.message(cx, WAKE_ENGINE, 0, &EARLY, None));
    assert_eq!(
        t.s.run(
            t.mlme
                .resume(&mut t.c, &t.s, &mut t.memory.workspace(), |msg| {
                    assert_eq!(msg, Rx::InitialWake);
                    Err(Invalid::Busy.into())
                })
        ),
        Err(Invalid::Busy.into())
    );
    assert_eq!(t.c.state(), State::Suspended);
    assert_eq!(t.c.wake_pending(&t.s), Ok(true));
    t.s.with_device(|m, cx| m.message(cx, WAKE_ENGINE, 2, &[], Some(2)));
    assert!(t.resume().unwrap().is_some());
    t.s.with_device(|m, _| assert_eq!(m.radio().commands, [1, 0x13004, 0x13005]));
}

#[test]
fn removal_during_sleep_handshake_blocks_retries_until_isolation() {
    for phase in [
        State::Running,
        State::Suspending,
        State::Suspended,
        State::Resuming,
    ] {
        let mut t = Owner::new();
        if phase == State::Suspending {
            t.fault(Inject::NoSuspend);
            assert!(
                t.s.run_within(
                    us(25),
                    t.mlme.suspend(
                        &mut t.c,
                        &t.s,
                        Sleep::Wireless,
                        &t.plane,
                        &mut t.memory.workspace(),
                        |_| Ok(())
                    )
                )
                .is_none()
            );
        }
        if matches!(phase, State::Suspended | State::Resuming) {
            t.suspend(Sleep::Wireless).unwrap();
        }
        if phase == State::Resuming {
            t.fault(Inject::DropEvent(0x13001));
            assert!(
                t.s.run_within(
                    us(25),
                    t.mlme
                        .resume(&mut t.c, &t.s, &mut t.memory.workspace(), |_| Ok(()))
                )
                .is_none()
            );
        }
        assert_eq!(t.c.state(), phase);
        t.s.with_device(|m, _| m.vanish());
        if matches!(phase, State::Running | State::Suspending) {
            assert_eq!(t.suspend(Sleep::Wireless), Err(Error::Gone));
        } else {
            assert_eq!(t.resume(), Err(Error::Gone));
        }
        assert_eq!(t.c.state(), State::Removed);
        let before = t.s.records().len();
        assert_eq!(t.c.wake_pending(&t.s), Err(Error::Gone));
        assert_eq!(t.suspend(Sleep::Wireless), Err(Error::Gone));
        assert_eq!(t.resume(), Err(Error::Gone));
        assert_eq!(t.c.quiesce(&t.s), Err(Error::Gone));
        assert_eq!(t.s.records().len(), before);
        t.s.with_device(|m, _| m.reset());
        t.c.after_reset(&t.s);
        assert_eq!(t.c.state(), State::Stopped);
    }
}
