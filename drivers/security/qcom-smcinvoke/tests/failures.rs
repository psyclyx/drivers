//! Busy exhaustion, cancellation and authoritative continuation outcomes.
mod common;
use common::{CFG, DONE, UID, open};
use core::pin::pin;
use hw::{Bound, Kind, exec::step, time::ms};
use qcom_smcinvoke::{Call, Controller, Error, Event, Fault, Slot, State, Timeouts, Wait};
use qcom_smcinvoke_model::{Callback, Failure, Model, Reference, Step};
use qtee::{Operation, Status};
use sim::{DMA_BASE, FlatRegs, Sim};
#[test]
fn exhausted_busy_can_retry_or_cancel_direct_request() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut slots = [Slot::EMPTY; 4];
    let mut cfg = CFG;
    cfg.timeouts.busy = Bound::new(ms(20), ms(10));
    let mut c = Controller::new(s.alloc(8192, 4096), &mut slots, cfg).unwrap();
    let mut f = Model::new(&s);
    assert_eq!(s.run(c.start(&mut f, &s)), Ok(DONE));
    f.failures.extend([Failure::Busy; 3]);
    let before = s.now();
    let r = s.run_within(ms(50), c.open(&mut f, &s, UID)).unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Busy,
            ..
        })
    ));
    assert_eq!(s.now() - before, ms(20));
    assert_eq!(c.state(), State::Prepared);
    assert_eq!(f.firmware.commands.len(), 1);
    assert_eq!(s.run(c.drive(&mut f, &s)), Ok(DONE));
    let handle = c.object(0).unwrap().unwrap();
    let cb = c.bind(16).unwrap();
    f.failures.extend([Failure::Busy; 3]);
    let call = Call {
        objects: &[Some(cb), Some(cb)],
        ..Call::default()
    };
    assert!(
        s.run_within(ms(50), c.invoke(&mut f, &s, handle, Operation(9), call))
            .unwrap()
            .is_err()
    );
    assert_eq!(c.bindings().last().unwrap().2.object, 2);
    c.cancel(&s).unwrap();
    c.unbind(cb).unwrap();
    assert_eq!(s.run(c.release(&mut f, &s, handle)), Ok(DONE));
    assert_eq!(s.run(c.stop(&mut f, &s)), Ok(DONE));
}
/// The monitor of SM8850 may stay busy three times as long as the one of
/// the older kernel. linux: SCM_EBUSY_MAX_RETRY.
#[test]
fn canoe_outlasts_a_long_busy_spell() {
    for (timeouts, enough) in [(Timeouts::LINUX, false), (Timeouts::SM8850, true)] {
        let s = Sim::new(FlatRegs::new(4), DMA_BASE);
        let mut slots = [Slot::EMPTY; 4];
        let mut cfg = CFG;
        cfg.timeouts = timeouts;
        let mut c = Controller::new(s.alloc(8192, 4096), &mut slots, cfg).unwrap();
        let mut f = Model::new(&s);
        f.failures.extend([Failure::Busy; 150]);
        let r = s.run_within(ms(7000), c.start(&mut f, &s)).unwrap();
        assert_eq!(r.is_ok(), enough);
        assert_eq!(s.now().as_nanos() >= 150 * 30_000_000, enough);
    }
}
#[test]
fn transport_timeout_after_delivery_cannot_replay_release() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut slots = [Slot::EMPTY; 2];
    let (mut c, mut f, handle) = open(&s, &mut slots);
    f.failures.push_back(Failure::Lost(Kind::Timeout));
    assert_eq!(
        s.run(c.release(&mut f, &s, handle)),
        Err(Error::Device(Fault::Transport(Kind::Timeout)))
    );
    assert_eq!(f.calls.len(), 3);
    assert_eq!(c.state(), State::Pending);
    assert!(s.run(c.release(&mut f, &s, handle)).is_err());
    assert!(s.run(c.drive(&mut f, &s)).is_err());
    assert!(c.cancel(&s).is_err());
    assert_eq!(c.resolve(&s, f.last), Ok(Some(DONE)));
    assert_eq!(c.bindings().count(), 0);
    assert!(c.resolve(&s, f.last).is_err());
    assert_eq!(s.run(c.stop(&mut f, &s)), Ok(DONE));
    assert_eq!(f.calls.len(), 4);
}
#[test]
fn dropped_call_requires_confirmation_before_retry() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut slots = [Slot::EMPTY; 2];
    let (mut c, mut f, handle) = open(&s, &mut slots);
    f.delay = ms(10);
    {
        let task = pin!(c.release(&mut f, &s, handle));
        assert!(step(task).is_pending());
    }
    assert_eq!(c.state(), State::Pending);
    assert!(c.cancel(&s).is_err());
    assert_eq!(c.resolve(&s, None), Ok(None));
    assert_eq!(s.run(c.drive(&mut f, &s)), Ok(DONE));
    assert_eq!(f.firmware.commands.len(), 3);
    assert_eq!(s.run(c.stop(&mut f, &s)), Ok(DONE));
}
#[test]
fn callback_answer_is_not_rebuilt_on_lost_reply() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut slots = [Slot::EMPTY; 3];
    let (mut c, mut f, handle) = open(&s, &mut slots);
    let server = c.bind(16).unwrap();
    let cb = Callback {
        input: vec![vec![0x37]],
        output: vec![4],
        ..Callback::new(Reference::Input(0), Operation(44))
    };
    f.firmware
        .script
        .extend([Step::Callback(cb), Step::release(vec![Reference::Input(0)])]);
    let call = Call {
        objects: &[Some(server)],
        ..Call::default()
    };
    assert!(matches!(
        s.run(c.invoke(&mut f, &s, handle, Operation(8), call)),
        Ok(Event::Callback { .. })
    ));
    f.failures.push_back(Failure::Lost(Kind::Gone));
    assert_eq!(s.run(c.answer(&mut f, &s, &[b"ok"], &[])), Err(Error::Gone));
    assert_eq!(f.firmware.answers.len(), 1);
    assert!(s.run(c.answer(&mut f, &s, &[b"bad"], &[])).is_err());
    assert_eq!(c.resolve(&s, f.last), Ok(Some(DONE)));
    assert_eq!(f.firmware.answers.len(), 1);
    c.unbind(server).unwrap();
}
#[test]
fn resolving_a_callback_continuation_never_cancels_the_original() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut slots = [Slot::EMPTY; 2];
    let (mut c, mut f, handle) = open(&s, &mut slots);
    f.firmware.script.extend([
        Step::Callback(Callback::kernel(Operation::YIELD)),
        Step::result(Status::OK),
    ]);
    f.failures.push_back(Failure::Lost(Kind::Gone));
    assert_eq!(
        s.run(c.invoke(&mut f, &s, handle, Operation(12), Call::default())),
        Err(Error::Gone)
    );
    assert_eq!(c.resolve(&s, f.last), Ok(Some(Event::Yield)));
    f.failures.push_back(Failure::Before(Kind::Gone));
    assert_eq!(s.run(c.drive(&mut f, &s)), Err(Error::Gone));
    c.resolve(&s, None).unwrap();
    assert!(c.cancel(&s).is_err());
    assert_eq!(s.run(c.drive(&mut f, &s)), Ok(DONE));
    assert_eq!(f.firmware.commands.len(), 3);
}
#[test]
fn bounded_callback_chain_requires_reset_at_exhaustion() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut slots = [Slot::EMPTY; 1];
    let mut f = Model::new(&s);
    let mut c = Controller::new(
        s.alloc(8192, 4096),
        &mut slots,
        qcom_smcinvoke::Config { rounds: 2, ..CFG },
    )
    .unwrap();
    for _ in 0..3 {
        f.firmware
            .script
            .push_back(Step::Callback(Callback::kernel(Operation(66))));
    }
    assert_eq!(
        s.run_within(ms(100), c.start(&mut f, &s)).unwrap(),
        Err(Error::Device(Fault::Rounds))
    );
    assert_eq!(f.firmware.answers.len(), 2);
    assert!(
        f.firmware
            .answers
            .iter()
            .all(|r| r.status == Status::INVALID)
    );
    assert_eq!(c.state(), State::Failed);
    f = Model::new(&s);
    c.after_reset(&s);
    assert_eq!(s.run(c.start(&mut f, &s)), Ok(DONE));
    assert_eq!(s.run(c.stop(&mut f, &s)), Ok(DONE));
}
