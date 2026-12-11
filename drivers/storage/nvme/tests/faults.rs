//! Fault injection: failed, delayed and dropped completions, controller
//! fatal status and recovery through reset, timeouts, abort, async events.

mod common;

use common::*;
use core::time::Duration;
use nvme::ctrl::{Health, State, Timeouts};
use nvme::error::{Error, Wait};
use nvme::wire::Status;
use nvme::wire::admin::{aer_notice, aer_type, opcode as admin_op};
use nvme::wire::nvm::opcode as nvm_op;
use nvme_model::{Fault, FaultRule, ModelConfig, event};
use sim::DmaBuffer;

fn rule(qid: u16, opcode: u8, fault: Fault) -> FaultRule {
    FaultRule {
        qid: Some(qid),
        opcode: Some(opcode),
        fault,
    }
}

#[test]
fn failed_completion_carries_status() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut pair = make_pair(&sim, &mut ctrl, 1, None);
    let t = transfer(&sim, 0, 512);
    let bad = Status::WRITE_FAULT.with_dnr();
    sim.with_device(|m, _| m.inject(rule(1, nvm_op::WRITE, Fault::Fail(bad))));
    let c = run_io(&sim, &mut pair, &write_cmd(1, 0, 1, t.prps).with_cid(1));
    assert_eq!(c.len(), 1);
    assert_eq!(c[0].status, bad);
    assert!(!c[0].status.is_retryable());
    assert_eq!(c[0].status.name(), "write fault");
    // A retryable one.
    sim.with_device(|m, _| {
        m.inject(rule(
            1,
            nvm_op::WRITE,
            Fault::Fail(Status::NS_NOT_READY.with_crd(1)),
        ));
    });
    let c = run_io(&sim, &mut pair, &write_cmd(1, 0, 1, t.prps).with_cid(2));
    assert!(c[0].status.is_retryable());
    assert_eq!(c[0].status.crd(), 1);
    // The next command is unaffected.
    let c = run_io(&sim, &mut pair, &write_cmd(1, 0, 1, t.prps).with_cid(3));
    assert_ok(&c, 3);
}

#[test]
fn delayed_completion_arrives_later() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut pair = make_pair(&sim, &mut ctrl, 1, None);
    let t = transfer(&sim, 0, 512);
    sim.with_device(|m, _| m.inject(rule(1, nvm_op::READ, Fault::Delay(ms(5)))));
    pair.submit(&sim, &read_cmd(1, 0, 1, t.prps).with_cid(1))
        .unwrap();
    pair.submit(&sim, &read_cmd(1, 0, 1, t.prps).with_cid(2))
        .unwrap();
    sim.tick();
    // The second command completes first; the first is held.
    let c = drain(&sim, &mut pair);
    assert_eq!(c.iter().map(|c| c.cid).collect::<Vec<_>>(), [2]);
    assert_eq!(pair.in_flight(), 0, "SQHD says both were consumed");
    sim.advance(ms(4));
    assert_no_completions(&sim, &mut pair);
    sim.advance(ms(2));
    let c = drain(&sim, &mut pair);
    assert_eq!(c.iter().map(|c| c.cid).collect::<Vec<_>>(), [1]);
}

#[test]
fn dropped_io_completion_then_abort() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut pair = make_pair(&sim, &mut ctrl, 1, None);
    let t = transfer(&sim, 0, 512);
    // A long delay stands in for a hung command the caller times out.
    sim.with_device(|m, _| {
        m.inject(rule(
            1,
            nvm_op::READ,
            Fault::Delay(Duration::from_secs(3600)),
        ));
    });
    pair.submit(&sim, &read_cmd(1, 0, 1, t.prps).with_cid(42))
        .unwrap();
    sim.advance(Timeouts::LINUX.io);
    assert_no_completions(&sim, &mut pair);
    // linux nvme_timeout(): first try an Abort.
    assert_eq!(ctrl.health(), Health::Ok);
    let aborted = sim.run(ctrl.abort(&sim, 1, 42)).unwrap();
    assert!(aborted);
    let c = drain(&sim, &mut pair);
    assert_eq!(c.len(), 1);
    assert_eq!(c[0].cid, 42);
    assert_eq!(c[0].status.sc(), Status::ABORT_REQ.sc());
    // Aborting something unknown: "not aborted".
    assert!(!sim.run(ctrl.abort(&sim, 1, 7)).unwrap());
    // Truly dropped: nothing ever comes.
    sim.with_device(|m, _| m.inject(rule(1, nvm_op::READ, Fault::Drop)));
    pair.submit(&sim, &read_cmd(1, 0, 1, t.prps).with_cid(43))
        .unwrap();
    sim.advance(Duration::from_secs(120));
    assert_no_completions(&sim, &mut pair);
    assert!(!sim.run(ctrl.abort(&sim, 1, 43)).unwrap());
}

#[test]
fn admin_timeout_marks_controller_failed() {
    // 60 s at a 100 us poll interval is 600k iterations: fine natively, slow
    // under Miri, where a shorter configured timeout exercises the same path.
    let admin_timeout = if cfg!(miri) {
        ms(200)
    } else {
        Timeouts::LINUX.admin.limit
    };
    let config = nvme::Config {
        timeouts: Timeouts {
            admin: Timeouts::LINUX.admin.with_limit(admin_timeout),
            ..Timeouts::LINUX
        },
        ..config()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), config);
    sim.run(ctrl.enable(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(rule(0, admin_op::IDENTIFY, Fault::Drop)));
    let mut buf = sim.alloc(4096, 4096);
    let t0 = sim.now();
    let r = sim.run(ctrl.identify_controller(&sim, &mut buf));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::AdminCompletion { opcode: 0x06 },
                ..
            })
        ),
        "{r:?}"
    );
    assert!(sim.now() - t0 >= admin_timeout);
    assert_eq!(ctrl.state(), State::Failed);
    assert!(ctrl.needs_reset());
    // Recovery: enable again, identify works.
    sim.run(ctrl.enable(&sim)).unwrap();
    sim.run(ctrl.identify_controller(&sim, &mut buf)).unwrap();
    assert_eq!(ctrl.state(), State::Ready);
}

#[test]
fn stale_admin_completion_is_ignored() {
    // A command whose completion arrives after we gave up must not be
    // mistaken for anything; Linux logs "invalid id %d completed on queue".
    let config = fast(ms(10));
    let (sim, mut ctrl) = world_with(ModelConfig::default(), config);
    sim.run(ctrl.enable(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(rule(0, admin_op::GET_FEATURES, Fault::Delay(ms(50)))));
    let r = sim.run(ctrl.get_features(&sim, 0x07, 0));
    assert!(matches!(r, Err(Error::Timeout { .. })));
    assert_eq!(ctrl.state(), State::Failed);
    // The late completion lands; servicing the admin queue hands it back
    // to the caller, whose id table no longer has it.
    sim.advance(ms(100));
    let stale: Vec<_> = ctrl.poll_admin(&sim).collect();
    assert_eq!(stale.len(), 1, "{stale:?}");
    assert_eq!(ctrl.take_event(), None);
    assert!(!ctrl.aer_outstanding());
}

#[test]
fn fatal_status_detected_and_recovered_by_reset() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 2);
    let mut p1 = make_pair(&sim, &mut ctrl, 1, None);
    let mut t = transfer(&sim, 0, 4096);
    t.data.write_bytes(0, &[0x5a; 4096]);
    let c = run_io(&sim, &mut p1, &write_cmd(1, 0, 8, t.prps).with_cid(1));
    assert_ok(&c, 1);

    // The controller dies mid-flight (the read is still being processed).
    sim.with_device(|m, _| m.inject(rule(1, nvm_op::READ, Fault::Delay(ms(5)))));
    p1.submit(&sim, &read_cmd(1, 0, 8, t.prps).with_cid(2))
        .unwrap();
    sim.with_device(|m, _| m.crash());
    sim.tick();
    assert_no_completions(&sim, &mut p1);
    assert_eq!(ctrl.health(), Health::Fatal);
    assert!(ctrl.needs_reset());
    // An admin command now fails fast with the fatal status, not a 60 s timeout.
    let t0 = sim.now();
    let r = sim.run(ctrl.get_features(&sim, 0x07, 0));
    assert!(
        matches!(r, Err(Error::Device(nvme::error::Fault::Fatal { .. }))),
        "{r:?}"
    );
    assert!(sim.now() - t0 <= Timeouts::LINUX.admin.limit + ms(1));

    // linux nvme_reset_work(): disable, enable, identify, queues again.
    sim.run(ctrl.enable(&sim)).unwrap();
    assert_eq!(ctrl.health(), Health::Ok);
    let mut idbuf = sim.alloc(4096, 4096);
    sim.run(ctrl.identify_controller(&sim, &mut idbuf)).unwrap();
    sim.run(ctrl.set_io_queue_count(&sim, 2)).unwrap();
    p1.reset();
    sim.run(ctrl.create_io_queue_pair(&sim, &mut p1, Some(1)))
        .unwrap();
    // Data written before the crash survives; the lost read is simply gone.
    let r = transfer(&sim, 0, 4096);
    let c = run_io(&sim, &mut p1, &read_cmd(1, 0, 8, r.prps).with_cid(3));
    assert_ok(&c, 3);
    let mut got = vec![0u8; 4096];
    r.data.read_bytes(0, &mut got);
    assert!(got.iter().all(|&b| b == 0x5a));
}

#[test]
fn cfs_during_ready_wait_is_reported_as_fatal() {
    let (sim, mut ctrl) = world(ModelConfig {
        rdy_latency: Duration::from_secs(100),
        to: 2,
        ..ModelConfig::default()
    });
    sim.with_device(|m, _| m.set_fatal());
    let r = sim.run(ctrl.enable(&sim));
    assert!(
        matches!(r, Err(Error::Device(nvme::error::Fault::Fatal { .. }))),
        "{r:?}"
    );
}

#[test]
fn async_events_flow_through_the_admin_queue() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    assert!(ctrl.aer_outstanding());
    assert_eq!(ctrl.poll_admin(&sim).count(), 0);
    assert!(ctrl.take_event().is_none());
    // A namespace change notice.
    let ev = event(aer_type::NOTICE, aer_notice::NS_CHANGED, 0x04);
    sim.with_device(|m, _| m.raise_event(ev));
    sim.tick();
    assert_eq!(ctrl.poll_admin(&sim).count(), 0, "only the AER completed");
    let got = ctrl.take_event().expect("event");
    assert_eq!(got.event_type, aer_type::NOTICE);
    assert_eq!(got.info, aer_notice::NS_CHANGED);
    assert_eq!(got.log_page, 4);
    assert!(got.should_resubmit());
    assert!(!ctrl.aer_outstanding());
    assert!(ctrl.submit_aer(&sim).unwrap());
    assert!(!ctrl.submit_aer(&sim).unwrap(), "only one outstanding");
    // An event that completes while a synchronous command is in flight is
    // stashed and not confused with that command.
    sim.with_device(|m, _| {
        m.inject(rule(0, admin_op::GET_FEATURES, Fault::Delay(ms(3))));
        m.raise_event(event(aer_type::ERROR, 0x03, 0x01));
    });
    let v = sim.run(ctrl.get_features(&sim, 0x07, 0)).unwrap();
    assert_eq!(nvme::wire::features::NumberOfQueues::from_dword(v).nsq, 1);
    let got = ctrl.take_event().expect("stashed event");
    assert!(got.requires_reset());
    assert!(!got.should_resubmit());
}

#[test]
fn delete_queue_errors_are_reported_but_pair_is_reset() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut p = make_pair(&sim, &mut ctrl, 1, None);
    sim.with_device(|m, _| {
        m.inject(rule(
            0,
            admin_op::DELETE_CQ,
            Fault::Fail(Status::INVALID_QUEUE.with_dnr()),
        ));
    });
    let r = sim.run(ctrl.delete_io_queue_pair(&sim, &mut p));
    assert!(matches!(
        r,
        Err(Error::Device(nvme::error::Fault::Command {
            opcode: 0x04,
            ..
        }))
    ));
    assert!(!p.is_live());
    assert_eq!(p.in_flight(), 0);
}
