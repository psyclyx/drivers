//! The reset ladder (`megasas_wait_for_outstanding()`): drain, online
//! controller reset with reissue, kill; firmware fault interrupts.

mod common;

use common::*;
use hw::{DmaBuffer, Kind, Segment};
use megaraid_sas::ctrl::{Config, Escalation, Health, Recovery, State};
use megaraid_sas::error::{Error, Fault};
use megaraid_sas::io::{IoQueue, Request, Target};
use megaraid_sas::regs::FwState;
use megaraid_sas::wire::frame::cmd;
use megaraid_sas_model::{Inject, ModelConfig};
use scsi::Command;

const BLOCK: usize = 512;

fn write_req(seg: &[Segment]) -> Request<'_> {
    Request {
        target: Target::Logical(0),
        lun: 0,
        command: Command::write10(7, 1, false, 512),
        data: seg,
    }
}

#[test]
fn nothing_outstanding_needs_no_reset() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let mut up = bring_up(&sim, &mut ctrl, 8);
    let step = sim.run(ctrl.recover(&sim, &mut up.q, |_| {})).unwrap();
    assert_eq!(step, Escalation::Done);
}

#[test]
fn a_hung_command_is_reissued_after_an_adapter_reset() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let mut up = bring_up(&sim, &mut ctrl, 8);
    let data = pattern(BLOCK, 5);
    let src = filled(&sim, &data);
    let seg = [Segment::new(src.bus_addr(), BLOCK as u32)];
    sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
    let tag = up.q.submit(&sim, &write_req(&seg)).unwrap();
    let mut done = Vec::new();
    let step = sim
        .run(ctrl.recover(&sim, &mut up.q, |c| done.push(c)))
        .unwrap();
    assert_eq!(step, Escalation::Done);
    assert_eq!(done.len(), 1);
    assert_eq!(done[0].tag, tag);
    assert!(done[0].outcome.is_good());
    assert_eq!(ctrl.state(), State::Running);
    sim.with_device(|m, _| {
        let writes = m
            .executed()
            .iter()
            .filter(|e| e.cmd == cmd::LD_WRITE)
            .count();
        assert_eq!(writes, 2, "posted, then reposted after the reset");
        let inits = m.executed().iter().filter(|e| e.cmd == cmd::INIT).count();
        assert_eq!(inits, 2);
        assert!(m.ld(0).store(0)[7 * BLOCK..8 * BLOCK] == data[..]);
    });
    let ev = sim.events();
    assert!(ev.iter().any(|e| e.contains("Outstanding")), "{ev:?}");
}

#[test]
fn ocr_disabled_kills_the_adapter() {
    let m = ModelConfig {
        ocr_disabled: true,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world_with(m, fast());
    let mut up = bring_up(&sim, &mut ctrl, 8);
    assert!(ctrl.detected().ocr_disabled);
    let buf = sim.alloc(BLOCK, 4096);
    let seg = [Segment::new(buf.bus_addr(), BLOCK as u32)];
    sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
    up.q.submit(&sim, &write_req(&seg)).unwrap();
    let e = sim.run(ctrl.recover(&sim, &mut up.q, |_| {})).unwrap_err();
    assert_eq!(e, Error::from(Fault::Killed));
    assert_eq!(up.q.outstanding(), 0);
    assert_eq!(ctrl.state(), State::Failed);
    assert!(sim.with_device(|m, _| m.killed()));
}

#[test]
fn manual_recovery_returns_the_step() {
    let cfg = Config {
        recovery: Recovery::Manual,
        ..fast()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    let mut up = bring_up(&sim, &mut ctrl, 8);
    let buf = sim.alloc(BLOCK, 4096);
    let seg = [Segment::new(buf.bus_addr(), BLOCK as u32)];
    sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
    up.q.submit(&sim, &write_req(&seg)).unwrap();
    let step = sim.run(ctrl.recover(&sim, &mut up.q, |_| {})).unwrap();
    assert_eq!(step, Escalation::AdapterReset);
    assert_eq!(ctrl.state(), State::Running);
    // The caller takes the step.
    let tags = sim.run(ctrl.adapter_reset(&sim, &mut up.q)).unwrap();
    assert_eq!(tags.count_ones(), 1);
    assert_eq!(reap(&sim, &mut up.q).len(), 1);
}

#[test]
fn a_fault_interrupt_reports_and_recovers() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let mut up = bring_up(&sim, &mut ctrl, 8);
    let irq = ctrl.irq_handle();
    sim.with_device(|m, cx| m.inject(cx, Inject::Fault { code: 0x42 }));
    assert!(sim.irq_asserted());
    let i = irq.take_irq();
    assert!(i.fw_state_change());
    assert_eq!(
        ctrl.on_irq(i),
        Health::Fault {
            code: 0x42,
            ocr_disabled: false
        }
    );
    let step = sim.run(ctrl.recover(&sim, &mut up.q, |_| {})).unwrap();
    assert_eq!(step, Escalation::Done);
    assert_eq!(sim.with_device(|m, _| m.state()), FwState::Operational);
}

#[test]
fn a_device_gone_during_recovery_is_gone() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let mut up = bring_up(&sim, &mut ctrl, 8);
    let buf = sim.alloc(BLOCK, 4096);
    let seg = [Segment::new(buf.bus_addr(), BLOCK as u32)];
    sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
    up.q.submit(&sim, &write_req(&seg)).unwrap();
    sim.with_device(|m, _| m.vanish());
    let e = sim.run(ctrl.recover(&sim, &mut up.q, |_| {})).unwrap_err();
    assert_eq!(e.kind(), Kind::Gone);
    assert!(irq_gone(&ctrl));
}

fn irq_gone(ctrl: &Ctrl) -> bool {
    ctrl.irq_handle().take_irq().gone()
}

#[test]
fn a_reset_that_does_not_take_kills_the_adapter() {
    // A firmware that never comes back from the reset: Linux kills the
    // adapter when the post-reset handoff fails (process_fw_state_change_wq()).
    let m = ModelConfig {
        reset_boot: vec![megaraid_sas_model::BootStep {
            state: FwState::FwInit,
            lasts: core::time::Duration::from_secs(3600),
        }],
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world_with(m, fast());
    let mut up = bring_up(&sim, &mut ctrl, 8);
    let buf = sim.alloc(BLOCK, 4096);
    let seg = [Segment::new(buf.bus_addr(), BLOCK as u32)];
    sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
    up.q.submit(&sim, &write_req(&seg)).unwrap();
    let e = sim.run(ctrl.recover(&sim, &mut up.q, |_| {})).unwrap_err();
    assert_eq!(e.kind(), Kind::Timeout, "{e:?}");
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(up.q.outstanding(), 0);
}

/// A queue rebuilt with `from_parts` while a command hangs reposts it
/// after the adapter reset with the frame count `submit` used: it reads
/// the count back from the frame header (a multi-frame SGL here).
#[test]
fn a_moved_queue_reissues_after_an_adapter_reset() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let up = bring_up(&sim, &mut ctrl, 8);
    let data = pattern(8 * BLOCK, 6);
    let src = filled(&sim, &data);
    // Eight segments: more than the main frame holds.
    let seg: Vec<Segment> = (0..8)
        .map(|i| Segment::new(src.bus_addr().offset((i * BLOCK) as u64), BLOCK as u32))
        .collect();
    sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
    let mut q = up.q;
    let tag = q
        .submit(
            &sim,
            &Request {
                target: Target::Logical(0),
                lun: 0,
                command: Command::write10(40, 8, false, 512),
                data: &seg,
            },
        )
        .unwrap();
    let state = q.state();
    let geo = ctrl.geometry();
    let (frames, reply) = q.into_buffers();
    let mut q = IoQueue::from_parts(ctrl.mmio_handle(), frames, reply, &geo, 8, state).unwrap();
    let mut done = Vec::new();
    let step = sim
        .run(ctrl.recover(&sim, &mut q, |c| done.push(c)))
        .unwrap();
    assert_eq!(step, Escalation::Done);
    assert_eq!(done.len(), 1);
    assert_eq!(done[0].tag, tag);
    assert!(done[0].outcome.is_good());
    sim.with_device(|m, _| {
        let writes: Vec<_> = m
            .executed()
            .iter()
            .filter(|e| e.cmd == cmd::LD_WRITE)
            .collect();
        assert_eq!(writes.len(), 2, "posted, then reposted after the reset");
        assert!(writes[0].frames > 1, "{writes:?}");
        assert_eq!(
            writes[0].frames, writes[1].frames,
            "same frame count reposted"
        );
        assert!(m.ld(0).store(0)[40 * BLOCK..48 * BLOCK] == data[..]);
    });
}
