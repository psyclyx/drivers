//! Cancellations, resource denials and hot removal.
use super::{
    BUS, Bank, Camera, DENIED, Error, Failure, Fault, Frame, Kind, Monitor, Phase, Stall, State,
    Ui, Wait, clean, pin, r, screen, step, us, world,
};

#[test]
fn cancelled_vbif_halt_and_timeout_restore_caller_bits() {
    let s = world();
    let mut c = screen(&s, false);
    let mut mon = Monitor::endpoint(&s);
    let mut bank = Bank::default();
    let halt = r::VBIF_XIN_HALT_CTRL0.at(1, BUS);
    s.with_device(|m, _| {
        m.inject(Some(Stall::Halt));
        m.set(halt, 0x80);
    });
    assert!(step(pin!(c.enter_direct(&s, &mut mon, &mut bank, Ui))).is_pending());
    assert!(c.ui_guarded());
    assert_eq!(c.stream_phase(), Some(Phase::Attached));
    assert_eq!(c.submit(&s, &Frame::BLACK), Err(DENIED));
    assert_eq!(s.with_device(|m, _| m.reg(halt)), 0x81);
    s.run(c.leave_direct(&s, &mut mon, &mut bank)).unwrap();
    assert_eq!(s.with_device(|m, _| m.reg(halt)), 0x80);
    assert!(matches!(
        s.run(c.enter_direct(&s, &mut mon, &mut bank, Ui)),
        Err(Error::Timeout {
            waiting_for: Wait::Halt,
            ..
        })
    ));
    assert_eq!(mon.calls.len(), 0);
    assert_eq!(s.with_device(|m, _| m.reg(halt)), 0x80);
    assert!(!c.ui_guarded());
    s.with_device(|m, _| m.inject(None));
    s.run(c.stop(&s)).unwrap();
    clean(&s);
}

#[test]
fn service_rejection_undoes_guard_lost_reply_retains_it() {
    let s = world();
    let mut c = screen(&s, false);
    let mut mon = Monitor::endpoint(&s);
    let mut bank = Bank::default();
    mon.firmware.status = 71;
    assert!(matches!(
        s.run(c.enter_direct(&s, &mut mon, &mut bank, Ui)),
        Err(Error::Device(Fault::Security(_)))
    ));
    assert_eq!(c.stream_phase(), Some(Phase::Attached));
    assert!(!bank.detached);
    assert!(!c.ui_guarded());
    mon.failures.push_back(Failure::Lost(Kind::Timeout));
    assert!(matches!(
        s.run(c.enter_direct(&s, &mut mon, &mut bank, Ui)),
        Err(Error::Device(Fault::Security(_)))
    ));
    assert_eq!(c.stream_phase(), Some(Phase::Switching(Ui)));
    assert!(bank.detached && c.ui_guarded());
    assert_eq!(c.submit(&s, &Frame::BLACK), Err(DENIED));
    bank.failure = Some(Kind::Device);
    assert!(s.run(c.leave_direct(&s, &mut mon, &mut bank)).is_err());
    assert_eq!(c.stream_phase(), Some(Phase::Attaching(Ui)));
    assert!(c.ui_guarded());
    s.run(c.stop_direct(&s, &mut mon, &mut bank)).unwrap();
    assert_eq!(mon.calls.len(), 3);
    assert!(!c.ui_guarded());
    assert_eq!(c.state(), State::Stopped);
    clean(&s);
}

#[test]
fn cancelled_return_keeps_both_interlocks_until_acknowledged() {
    let s = world();
    let mut c = screen(&s, false);
    let mut mon = Monitor::endpoint(&s);
    let mut bank = Bank::default();
    s.run(c.enter_direct(&s, &mut mon, &mut bank, Ui)).unwrap();
    mon.delay = us(20);
    assert!(step(pin!(c.leave_direct(&s, &mut mon, &mut bank))).is_pending());
    assert_eq!(c.stream_phase(), Some(Phase::Returning(Ui)));
    assert!(c.ui_guarded() && bank.detached);
    assert_eq!(
        s.run(c.enter_direct(&s, &mut mon, &mut bank, Camera)),
        Err(DENIED)
    );
    s.run(c.stop_direct(&s, &mut mon, &mut bank)).unwrap();
    assert!(!c.ui_guarded() && !bank.detached);
    assert_eq!(mon.firmware.requests.len(), 2);
    clean(&s);
}

#[test]
fn lost_aperture_requires_external_isolation() {
    let s = world();
    let mut c = screen(&s, false);
    let mut mon = Monitor::endpoint(&s);
    let mut bank = Bank::default();
    s.run(c.enter_direct(&s, &mut mon, &mut bank, Ui)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(
        s.run(c.leave_direct(&s, &mut mon, &mut bank)),
        Err(Error::Gone)
    );
    assert_eq!(mon.calls.len(), 1);
    assert!(c.ui_guarded() && bank.detached);
    s.clear_trace();
    s.run(c.isolated(&s, &mut mon, &mut bank)).unwrap();
    assert_eq!(sim::trace::count(&s.records(), |r| r.io().is_some()), 0);
    assert!(!c.ui_guarded() && !bank.detached);
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(mon.calls.len(), 2);
}
