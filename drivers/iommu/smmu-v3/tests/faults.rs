//! Device-reported faults: command errors, Service Failure Mode, event
//! queue overflow, a full command queue, queue wrap-around.

mod common;

use common::*;
use core::task::Poll;
use hw::DmaBuffer;
use iommu::Prot;

use smmu_v3::regs::{ARM_SMMU_GERRORN, Gerror};
use smmu_v3::wire::cmd::CMDQ_OP_CMD_SYNC;
use smmu_v3::{Cmd, CmdError, Error, Escalation, Fault, State, Ticket};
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
    // take_irq acknowledged nothing; the queue's owner does.
    assert!(h.take_irq().gerror.is_set(Gerror::SFM_ERR));
    assert_eq!(w.cmdq.acknowledge(&w.sim, irq.gerror), Ok(None));
    assert_eq!(h.take_irq().gerror, Gerror(0));
    assert!(!w.sim.with_device(|m, _| sim::Device::irq_asserted(m)));
}

/// Regression: `GERRORN` was written by both `IrqHandle::take_irq` and the
/// command queue, each a read-modify-write, so an interrupt on one CPU and
/// a command-error recovery on another could undo each other's
/// acknowledgement. Now the interrupt side only reads.
#[test]
fn take_irq_never_writes_gerrorn() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim
        .with_device(|m, _| m.inject(ModelFault::ServiceFailure));
    let h = w.ctrl.irq_handle();
    w.sim.clear_trace();
    let irq = h.take_irq();
    assert!(irq.gerror.is_set(Gerror::SFM_ERR));
    assert!(sim::trace::only_reads(&w.sim.trace()), "take_irq wrote");
    assert_eq!(
        sim::trace::count_writes(&w.sim.trace(), ARM_SMMU_GERRORN.offset),
        0
    );
}

fn wait_ticket(w: &mut World, t: Ticket) -> Result<(), Error> {
    loop {
        if let Poll::Ready(r) = w.cmdq.poll(&w.sim, t) {
            return r;
        }
        w.sim.tick();
    }
}

/// Regression: the interrupt reported a command error and a service
/// failure; by the time its owner acknowledges, the queue's poll has
/// already skipped and acknowledged the command error. The late
/// acknowledgement must clear the service failure only and leave the
/// command error acknowledged (toggling it again would re-raise it and
/// stall the queue).
#[test]
fn a_stale_irq_acknowledges_only_what_is_still_active() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim
        .with_device(|m, _| m.inject(ModelFault::ServiceFailure));
    let t = w
        .cmdq
        .submit(&w.sim, [Cmd::op(0x7f)].into_iter(), true)
        .unwrap()
        .expect("ticket");
    w.sim.tick();
    let irq = w.ctrl.irq_handle().take_irq();
    assert!(irq.cmdq_error() && irq.gerror.is_set(Gerror::SFM_ERR));
    // The waiter gets there first: skip, acknowledge CMDQ_ERR, report.
    assert_eq!(
        wait_ticket(&mut w, t),
        Err(Error::Device(Fault::Command {
            opcode: 0x7f,
            cerror: 1
        }))
    );
    let after_poll = w.ctrl.irq_handle().take_irq();
    assert!(!after_poll.cmdq_error() && after_poll.gerror.is_set(Gerror::SFM_ERR));
    // Then the interrupt's owner, with the stale value.
    assert_eq!(w.cmdq.acknowledge(&w.sim, irq.gerror), Ok(None));
    assert_eq!(w.ctrl.irq_handle().take_irq().gerror, Gerror(0));
    w.sim
        .run(w.cmdq.issue(&w.sim, [Cmd::cfgi_all()]))
        .expect("queue still runs");
}

/// The interrupt's owner acknowledges a command error before any waiter
/// polls: the failed command is skipped first, then acknowledged, and the
/// waiter still learns which command failed.
#[test]
fn the_irq_owner_skips_and_acknowledges_a_command_error() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let t = w
        .cmdq
        .submit(
            &w.sim,
            [Cmd::op(0x7f), Cmd::cfgi_ste(1, true)].into_iter(),
            true,
        )
        .unwrap()
        .expect("ticket");
    w.sim.tick();
    let irq = w.ctrl.irq_handle().take_irq();
    assert!(irq.cmdq_error());
    let failed = CmdError {
        opcode: 0x7f,
        cerror: 1,
    };
    assert_eq!(w.cmdq.acknowledge(&w.sim, irq.gerror), Ok(Some(failed)));
    assert_eq!(w.ctrl.irq_handle().take_irq().gerror, Gerror(0));
    assert_eq!(
        wait_ticket(&mut w, t),
        Err(Error::Device(Fault::Command {
            opcode: 0x7f,
            cerror: 1
        }))
    );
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
    dom.map(&w.sim, 0x10_0000, buf.bus_addr().0, 200 * 4096, Prot::READ)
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
