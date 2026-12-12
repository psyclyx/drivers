//! Recovery against the model: LUN reset and abort (`Recovery`), their
//! failures (`Escalation`), a firmware panic or a hang under a
//! synchronous request, and a device that leaves.

mod common;

use core::time::Duration;

use common::*;
use hw::{DmaBuffer, Kind, Segment};
use scsi::Command;
use smartpqi::ctrl::{Escalation, Recovery, State};
use smartpqi::error::{Error, Fault};
use smartpqi::io::Nexus;
use smartpqi::wire::Host;
use smartpqi::wire::bmic::Device;
use smartpqi::wire::iu::{SOP_TMF_INCORRECT_LOGICAL_UNIT, SOP_TMF_REJECTED};
use smartpqi::{Config, Request};
use smartpqi_model::{Inject, ModelConfig};

#[allow(clippy::large_types_passed_by_value)]
fn setup_with(cfg: Config) -> (S, Ctrl, Up, Vec<Device>) {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    let mut up = bring_up(&sim, &mut ctrl);
    let devs = discover(&sim, &mut ctrl, &mut up);
    (sim, ctrl, up, devs)
}

fn hang_two(sim: &S, up: &mut Up, d: &Device) -> u64 {
    sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
    let mut tags = 0;
    for _ in 0..2 {
        let t =
            up.q.submit(sim, &Request::to(d, 0, 0, Command::test_unit_ready(), &[]))
                .unwrap();
        tags |= 1u64 << t;
    }
    tags
}

fn tmfs(sim: &S) -> usize {
    sim.with_device(|m, _| m.executed().iter().filter(|e| e.iu == 0x13).count())
}

#[test]
fn lun_reset_aborts_hung_commands() {
    let (sim, mut ctrl, mut up, devs) = setup_with(fast());
    let d = devs[0];
    let tags = hang_two(&sim, &mut up, &d);
    let n = Nexus {
        addr: d.addr,
        lun: 0,
        physical: false,
    };
    assert_eq!(up.q.outstanding_for(n), tags);
    let mut done = Vec::new();
    let e = sim
        .run(ctrl.reset_lun(&sim, &up.errs, &mut up.q, n, |c| done.push(c)))
        .unwrap();
    assert_eq!(e, Escalation::Done);
    assert_eq!(done.len(), 2);
    assert!(done.iter().all(|c| c.outcome.host == Host::Abort));
    assert_eq!(up.q.outstanding(), 0);
    assert_eq!(tmfs(&sim), 1);
    // The TMF carried the firmware timeout (TMF_IU_TIMEOUT is enabled).
    sim.with_device(|m, cx| m.inject(cx, Inject::Unhang));
    assert!(
        io(&sim, &mut up, &d, Command::test_unit_ready(), &[])
            .outcome
            .is_good()
    );
}

#[test]
fn abort_resets_the_lun_of_the_command() {
    let (sim, mut ctrl, mut up, devs) = setup_with(fast());
    let tags = hang_two(&sim, &mut up, &devs[1]);
    let tag = tags.trailing_zeros() as u8;
    let mut done = 0;
    let e = sim
        .run(ctrl.abort(&sim, &up.errs, &mut up.q, tag, |_| done += 1))
        .unwrap();
    assert_eq!(e, Escalation::Done);
    assert_eq!(done, 2);
    // A command no longer outstanding is done already: no TMF.
    let before = tmfs(&sim);
    let e = sim
        .run(ctrl.abort(&sim, &up.errs, &mut up.q, tag, |_| {}))
        .unwrap();
    assert_eq!(e, Escalation::Done);
    assert_eq!(tmfs(&sim), before);
}

#[test]
fn rejected_resets_are_retried_then_fail() {
    let (sim, mut ctrl, mut up, devs) = setup_with(fast());
    let d = devs[0];
    hang_two(&sim, &mut up, &d);
    let n = Nexus {
        addr: d.addr,
        lun: 0,
        physical: false,
    };
    // Every attempt rejected: the first and Retries::LINUX.lun_reset more.
    let mut attempts = 0;
    let mut fut = core::pin::pin!(ctrl.reset_lun(&sim, &up.errs, &mut up.q, n, |_| {}));
    let r = loop {
        sim.with_device(|m, cx| m.inject(cx, Inject::Tmf(SOP_TMF_REJECTED)));
        match hw::exec::step(fut.as_mut()) {
            core::task::Poll::Ready(r) => break r,
            core::task::Poll::Pending => {
                attempts += 1;
                sim.advance(Duration::from_millis(1));
            }
        }
        assert!(attempts < 100_000);
    };
    assert_eq!(r.unwrap(), Escalation::DeviceFailed);
    assert_eq!(tmfs(&sim), 4);
}

#[test]
fn wrong_lun_is_not_retried() {
    let (sim, mut ctrl, mut up, devs) = setup_with(fast());
    let d = devs[0];
    sim.with_device(|m, cx| m.inject(cx, Inject::Tmf(SOP_TMF_INCORRECT_LOGICAL_UNIT)));
    let n = Nexus {
        addr: d.addr,
        lun: 0,
        physical: false,
    };
    let e = sim
        .run(ctrl.reset_lun(&sim, &up.errs, &mut up.q, n, |_| {}))
        .unwrap();
    assert_eq!(e, Escalation::DeviceFailed);
    assert_eq!(tmfs(&sim), 1);
}

#[test]
fn manual_recovery_sends_one_tmf() {
    let (sim, mut ctrl, mut up, devs) = setup_with(Config {
        recovery: Recovery::Manual,
        ..fast()
    });
    let d = devs[0];
    sim.with_device(|m, cx| m.inject(cx, Inject::Tmf(SOP_TMF_REJECTED)));
    let n = Nexus {
        addr: d.addr,
        lun: 0,
        physical: false,
    };
    let e = sim
        .run(ctrl.reset_lun(&sim, &up.errs, &mut up.q, n, |_| {}))
        .unwrap();
    assert_eq!(e, Escalation::DeviceFailed);
    assert_eq!(tmfs(&sim), 1);
}

#[test]
fn panic_under_a_synchronous_request() {
    let (sim, mut ctrl, mut up, devs) = setup_with(fast());
    sim.with_device(|m, cx| {
        m.inject(cx, Inject::Hang);
        m.inject(cx, Inject::Panic { code: 0x1234 });
    });
    let e = sim
        .run(ctrl.inquiry(&sim, &up.errs, devs[0].addr, None, &mut up.buf, 36))
        .unwrap_err();
    assert_eq!(e, Error::Device(Fault::KernelPanic { code: 0x1234 }));
}

#[test]
fn a_hung_synchronous_request_times_out_and_leaks_its_id() {
    let (sim, mut ctrl, mut up, devs) = setup_with(fast());
    sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
    let e = sim
        .run(ctrl.inquiry(&sim, &up.errs, devs[0].addr, None, &mut up.buf, 36))
        .unwrap_err();
    assert_eq!(e.kind(), Kind::Timeout);
    // The controller's own LUN still answers.
    sim.run(ctrl.identify_controller(&sim, &up.errs, &mut up.buf))
        .unwrap();
    // The late answer, once released, is consumed and dropped.
    sim.with_device(|m, cx| m.inject(cx, Inject::Unhang));
    sim.advance(Duration::from_millis(1));
    sim.run(ctrl.serial_number(&sim, &up.errs, &mut up.buf))
        .unwrap();
}

#[test]
fn reset_while_offline_fails_the_device() {
    let (sim, mut ctrl, mut up, devs) = setup_with(fast());
    ctrl.take_offline(&sim, smartpqi::regs::ShutdownReason::NoHeartbeat)
        .unwrap();
    let n = Nexus {
        addr: devs[0].addr,
        lun: 0,
        physical: false,
    };
    let e = sim
        .run(ctrl.reset_lun(&sim, &up.errs, &mut up.q, n, |_| {}))
        .unwrap();
    assert_eq!(e, Escalation::DeviceFailed);
    // And the control path refuses.
    let r = sim.run(ctrl.identify_controller(&sim, &up.errs, &mut up.buf));
    assert!(matches!(r, Err(Error::Device(Fault::Offline { .. }))));
}

#[test]
fn device_gone_is_gone() {
    let (sim, mut ctrl, mut up, devs) = setup_with(fast());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(ctrl.heartbeat(&sim, 0), Err(Error::Gone));
    assert_eq!(ctrl.state(), State::Failed);
    let r = sim.run(ctrl.identify_controller(&sim, &up.errs, &mut up.buf));
    assert!(r.is_err());
    // The data path sees nothing complete; it never panics.
    let src = filled(&sim, &[0u8; 512]);
    let _ = up.q.submit(
        &sim,
        &Request::to(
            &devs[0],
            0,
            0,
            Command::write10(0, 1, false, 512),
            &[Segment::new(src.bus_addr(), 512)],
        ),
    );
    assert_eq!(reap(&sim, &mut up.q, &up.errs).len(), 0);
}
