//! Device-reported faults: command errors, Service Failure Mode, event
//! queue overflow, a full command queue, queue wrap-around.

mod common;

use common::*;
use hw::DmaBuffer;
use smmu_v3::regs::Gerror;
use smmu_v3::wire::cmd::CMDQ_OP_CMD_SYNC;
use smmu_v3::{Cmd, Error, Escalation, Fault, Perms, State};
use smmu_v3_model::{Abort, Fault as ModelFault, ModelConfig};

#[test]
fn an_illegal_command_is_skipped_and_reported() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let bogus = Cmd::op(0x7f);
    let e = w
        .sim
        .run(w.cmdq.issue(&w.sim, [bogus, Cmd::cfgi_ste(1, true)]))
        .unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::Command {
            opcode: 0x7f,
            cerror: 1
        })
    );
    // The command after it still ran, and the queue keeps working.
    let ops: Vec<u8> = w
        .sim
        .with_device(|m, _| m.commands.iter().map(|c| c[0] as u8).collect());
    assert_eq!(
        &ops[ops.len() - 3..],
        [CMDQ_OP_CMD_SYNC, 0x03, CMDQ_OP_CMD_SYNC]
    );
    w.sim
        .run(w.cmdq.issue(&w.sim, [Cmd::cfgi_all()]))
        .expect("queue recovered");
    // GERROR.CMDQ_ERR was acknowledged by the queue, nothing is active.
    let irq = w.ctrl.irq_handle().take_irq();
    assert_eq!(irq.gerror, Gerror(0));
}

#[test]
fn a_fetch_abort_is_retried() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim.with_device(|m, _| m.inject(ModelFault::FetchAbort));
    w.sim
        .run(w.cmdq.issue(&w.sim, [Cmd::cfgi_all()]))
        .expect("retried fetch");
}

#[test]
fn service_failure_escalates_to_disable() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim
        .with_device(|m, _| m.inject(ModelFault::ServiceFailure));
    assert!(
        w.sim.with_device(|m, _| sim::Device::irq_asserted(m)),
        "GERROR interrupt"
    );
    let h = w.ctrl.irq_handle();
    let irq = h.take_irq();
    assert!(irq.gerror.is_set(Gerror::SFM_ERR) && !irq.cmdq_error());
    assert_eq!(w.ctrl.on_irq(irq), Escalation::Disable);
    assert_eq!(w.ctrl.state(), State::Failed);
    w.sim.run(w.ctrl.disable(&w.sim)).unwrap();
    // take_irq acknowledged it.
    assert_eq!(h.take_irq().gerror, Gerror(0));
    assert!(!w.sim.with_device(|m, _| sim::Device::irq_asserted(m)));
}

#[test]
fn event_queue_overflow_is_reported_and_acknowledged() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let (_cdt, _dom) = attach_s1(&mut w, SID, 1, 4);
    let n = w.evtq.entries();
    for i in 0..u64::from(n) + 3 {
        assert_eq!(
            dev_read(&w.sim, SID, 0x1000 * i, 4),
            Err(Abort::Event(0x10))
        );
    }
    let irq = w.ctrl.irq_handle().take_irq();
    assert!(irq.overflow);
    let mut got = 0;
    while let Some(e) = w.evtq.pop(&w.sim).unwrap() {
        assert_eq!(e.iova, 0x1000 * got);
        got += 1;
    }
    assert_eq!(got, u64::from(n), "the queue held all it could");
    assert!(w.evtq.take_overflow());
    assert!(!w.ctrl.irq_handle().take_irq().overflow);
    assert!(!w.evtq.take_overflow());
    // New records flow again.
    assert!(dev_read(&w.sim, SID, 0x7000_0000, 4).is_err());
    assert_eq!(w.evtq.pop(&w.sim).unwrap().unwrap().iova, 0x7000_0000);
}

#[test]
fn the_command_queue_wraps_and_reports_full() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let entries = w.cmdq.entries();
    // Many issues: the producer index wraps several times.
    for i in 0..(entries * 3) {
        w.sim
            .run(w.cmdq.issue(&w.sim, [Cmd::cfgi_ste(i, true)]))
            .unwrap();
    }
    // Without the SMMU consuming, submits fill the queue then refuse.
    w.sim.with_device(|m, _| m.inject(ModelFault::StallCmdq));
    let mut n = 0;
    loop {
        match w.cmdq.submit(&w.sim, [Cmd::cfgi_all()].into_iter(), false) {
            Ok(_) => n += 1,
            Err(e) => {
                assert_eq!(e, Error::Device(Fault::CmdqFull));
                break;
            }
        }
    }
    assert_eq!(n, entries, "every slot is usable");
    let too_many = (0..=entries).map(|_| Cmd::cfgi_all()).collect::<Vec<_>>();
    assert!(w.cmdq.submit(&w.sim, too_many.into_iter(), false).is_err());
}

#[test]
fn a_long_invalidation_goes_out_in_batches() {
    // Without range invalidation, unmapping 200 pages is 200 TLBIs: more
    // than the 256-entry queue takes with syncs in one go is fine, and
    // more than 512 falls back to the whole ASID.
    let m = ModelConfig {
        idr3: 0,
        cmdqs: 6,
        ..ModelConfig::default()
    };
    let mut w = world(m);
    bring_up(&mut w);
    let (_cdt, mut dom) = attach_s1(&mut w, SID, 3, 8);
    let buf = w.sim.alloc(200 * 4096, 4096);
    dom.map(&w.sim, 0x10_0000, buf.bus_addr().0, 200 * 4096, Perms::READ)
        .unwrap();
    for p in 0..200 {
        dev_read(&w.sim, SID, 0x10_0000 + p * 4096, 1).unwrap();
    }
    let f = dom.unmap(0x10_0000, 200 * 4096).unwrap();
    w.sim.run(w.cmdq.invalidate(&w.sim, &f.request)).unwrap();
    dom.flushed(f);
    assert_eq!(w.sim.with_device(|m, _| m.cached_translations()), 0);
    for p in [0, 99, 199] {
        assert_eq!(
            dev_read(&w.sim, SID, 0x10_0000 + p * 4096, 1),
            Err(Abort::Event(0x10))
        );
    }
}
