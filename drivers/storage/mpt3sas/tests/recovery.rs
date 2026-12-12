//! The error-handling ladder: abort, LUN reset, target reset, host reset;
//! the manual policy; task management directly; hard reset with
//! outstanding I/O; the IOC faulting under a control request.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use mpt3sas::ctrl::{Config, Escalation, Health, Recovery, State, Stuck};
use mpt3sas::error::{Error, Fault};
use mpt3sas::io::{Completion, Request};
use mpt3sas::wire::Outcome;
use mpt3sas::wire::scsi_io::{MSGFLAGS_LINK_RESET, TaskMgmt, TaskType};
use mpt3sas_model::{Inject, ModelConfig};
use scsi::Command;

fn stuck_read(sim: &S, up: &mut Up, handle: u16) -> Stuck {
    sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
    let buf = sim.alloc(512, 512);
    let smid = up
        .mu
        .submit(
            sim,
            &Request {
                dev_handle: handle,
                lun: 0,
                command: Command::read10(0, 1, false, 512),
                data: &[Segment::new(buf.bus_addr(), 512)],
                queue: 0,
            },
        )
        .unwrap();
    assert!(scsi(&reap(sim, &mut up.mu)).is_empty(), "held by the IOC");
    Stuck {
        smid,
        dev_handle: handle,
        lun: 0,
    }
}

#[test]
fn abort_task_ends_a_held_command() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let s = stuck_read(&sim, &mut up, 9);
    let mut done = Vec::new();
    let step = sim
        .run(ctrl.recover(&sim, &mut up.mu, s, |c| done.push(c)))
        .unwrap();
    assert_eq!(step, Escalation::AbortTask);
    let d = scsi(&done);
    assert_eq!(d.len(), 1);
    assert_eq!((d[0].smid, d[0].outcome), (s.smid, Outcome::Reset));
    assert!(!up.mu.is_outstanding(s.smid));
    sim.with_device(|m, cx| m.inject(cx, Inject::Unhang));
    let c = run(&sim, &mut up.mu, 9, Command::test_unit_ready(), &[]);
    assert!(c.outcome.is_good());
}

#[test]
fn failing_task_management_climbs_to_a_host_reset() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let s = stuck_read(&sim, &mut up, 10);
    // A second command to the other disk is outstanding too.
    let other = up
        .mu
        .submit(
            &sim,
            &Request {
                dev_handle: 9,
                lun: 0,
                command: Command::test_unit_ready(),
                data: &[],
                queue: 0,
            },
        )
        .unwrap();
    sim.with_device(|m, cx| m.inject(cx, Inject::TaskMgmtFails));
    let mut done = Vec::new();
    let step = sim
        .run(ctrl.recover(&sim, &mut up.mu, s, |c| done.push(c)))
        .unwrap();
    assert_eq!(step, Escalation::HostReset);
    assert_eq!(ctrl.state(), State::Running);
    assert_eq!(ctrl.detected().diag_resets, 1);
    let d = scsi(&done);
    let mut ended: Vec<u16> = d.iter().map(|x| x.smid).collect();
    ended.sort_unstable();
    assert_eq!(ended, [s.smid, other]);
    assert!(d.iter().all(|x| x.outcome == Outcome::Reset));
    assert_eq!(up.mu.outstanding(), 0);
    // The re-initialised unit works and discovery ran again.
    assert!(
        done.iter()
            .any(|c| matches!(c, Completion::Event(e) if e.topology().is_some()))
    );
    let c = run(&sim, &mut up.mu, 9, Command::test_unit_ready(), &[]);
    assert!(c.outcome.is_good());
    // The task management requests it tried, in order.
    let tms: Vec<u8> = sim.with_device(|m, _| {
        m.executed()
            .iter()
            .filter(|e| e.function == mpt3sas::wire::function::SCSI_TASK_MGMT)
            .map(|e| e.smid as u8)
            .collect()
    });
    assert_eq!(tms.len(), 3, "abort, LUN reset, target reset");
}

#[test]
fn manual_recovery_names_the_rung() {
    let cfg = Config {
        recovery: Recovery::Manual,
        ..fast()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let s = stuck_read(&sim, &mut up, 9);
    let step = sim.run(ctrl.recover(&sim, &mut up.mu, s, |_| {})).unwrap();
    assert_eq!(step, Escalation::AbortTask);
    assert!(up.mu.is_outstanding(s.smid), "manual takes no step");
    // The caller performs it.
    let r = sim
        .run(ctrl.task_management(
            &sim,
            &mut up.mu,
            TaskMgmt {
                dev_handle: 9,
                task_type: TaskType::LogicalUnitReset,
                lun: 0,
                task_mid: 0,
                tr_method: MSGFLAGS_LINK_RESET,
            },
            |_| {},
        ))
        .unwrap();
    assert!(r.succeeded());
    assert_eq!(r.termination_count, 1);
    assert!(!up.mu.is_outstanding(s.smid));
    let step = sim.run(ctrl.recover(&sim, &mut up.mu, s, |_| {})).unwrap();
    assert_eq!(step, Escalation::Done, "nothing outstanding: nothing to do");
    // A faulted IOC goes straight to a host reset.
    let s2 = stuck_read(&sim, &mut up, 10);
    sim.with_device(|m, cx| m.inject(cx, Inject::Fault { code: 3 }));
    assert_eq!(ctrl.health(), Health::Fault { code: 3 });
    let step = sim.run(ctrl.recover(&sim, &mut up.mu, s2, |_| {})).unwrap();
    assert_eq!(step, Escalation::HostReset);
}

#[test]
fn a_fault_under_a_config_request_ends_it() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    sim.with_device(|m, cx| m.inject(cx, Inject::Fault { code: 0x55 }));
    let mut page = sim.alloc(4096, 4096);
    let e = sim
        .run(ctrl.ioc_page8(&sim, &mut up.mu, &mut page, |_| {}))
        .unwrap_err();
    assert_eq!(e, Error::Device(Fault::Ioc { code: 0x55 }));
    // The watchdog's answer: a hard reset brings it back.
    let failed = sim.run(ctrl.hard_reset(&sim, &mut up.mu, |_| {})).unwrap();
    assert_eq!(failed, 0);
    sim.run(ctrl.ioc_page8(&sim, &mut up.mu, &mut page, |_| {}))
        .unwrap();
}

#[test]
fn a_vanished_ioc_ends_a_control_request_and_frees_the_slot() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    sim.with_device(|m, _| m.vanish());
    let mut page = sim.alloc(4096, 4096);
    let e = sim
        .run(ctrl.ioc_page8(&sim, &mut up.mu, &mut page, |_| {}))
        .unwrap_err();
    assert_eq!(e, Error::Gone);
    assert!(!up.mu.slot_busy(mpt3sas::Slot::Control));
}
