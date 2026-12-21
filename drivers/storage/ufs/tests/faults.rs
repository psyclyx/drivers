//! Error handling scenarios: what `ufshcd_err_handler()` does, driven by
//! injected faults.

mod common;

use common::*;
use scsi::Command;
use ufs::ctrl::State;
use ufs::eh::{Recovered, uic_err};
use ufs::queue::Outcome;
use ufs::regs::{self, Intr};
use ufs::wire::upiu::{tm_function, tm_response};
use ufs::{Completion, Error, McqQueues, Queue, Quirks};
use ufs_model::{Executed, Fault, ModelConfig};

const BS: u32 = 4096;

/// What the caller's interrupt handler does with error bits.
fn irq(sim: &S, ctrl: &mut Ctrl) -> bool {
    sim.tick();
    let irq = ctrl.irq_handle().take_irq();
    ctrl.on_irq(irq)
}

#[test]
fn nonfatal_uic_error_aborts_nothing_and_recovers() {
    let (sim, mut ctrl, mut list, mut dev, mut tasks, _info) = ready(ModelConfig::default());
    sim.with_device(|d, _| d.raise_uic_error(0, 0, 0x8000_0001, 0, 0));
    assert!(irq(&sim, &mut ctrl));
    assert_eq!(ctrl.errors().saved_uic_err, uic_err::NL);
    assert_eq!(ctrl.state(), State::EhScheduledNonFatal);
    let mut done = Vec::new();
    let r = sim.run(ctrl.err_handler(&sim, &mut list, &mut dev, &mut tasks, &mut |c| done.push(c)));
    assert_eq!(r.map(|h| h.recovered), Ok(Recovered::Aborted));
    assert_eq!(ctrl.state(), State::Operational);
    assert_eq!(done, [] as [ufs::Completion; 0]);
    // Still works.
    let c = run_scsi(&sim, &mut list, &Command::test_unit_ready(), &[]);
    assert!(c.outcome(Quirks::NONE).is_good());
}

#[test]
fn uic_error_without_a_code_is_ignored() {
    let (sim, mut ctrl, _list, _dev, _tasks, _info) = ready(ModelConfig::default());
    sim.with_device(|d, _| d.raise_uic_error(0x8000_0001, 0, 0, 0, 0));
    assert!(
        !irq(&sim, &mut ctrl),
        "a lane error alone does not schedule recovery"
    );
    assert_eq!(ctrl.state(), State::Operational);
}

#[test]
fn fatal_error_resets_and_requeues_in_flight() {
    let (sim, mut ctrl, mut list, mut dev, mut tasks, _info) = ready(ModelConfig::default());
    let mut out = alloc(&sim, 4096);
    fill(&mut out, 9);
    let c = run_scsi(
        &sim,
        &mut list,
        &Command::write10(3, 1, false, BS),
        &[seg(&out)],
    );
    assert!(c.outcome(Quirks::NONE).is_good());
    // One request the device sits on, then a fatal controller error.
    sim.with_device(|d, _| d.inject(Fault::Hold));
    let buf = alloc(&sim, 4096);
    let t = list.reserve().unwrap();
    list.issue(
        &sim,
        t,
        0,
        &Command::read10(3, 1, false, BS),
        false,
        &[seg(&buf)],
    )
    .unwrap();
    sim.advance(ms(1));
    sim.with_device(|d, _| d.raise(regs::CONTROLLER_FATAL_ERROR));
    assert!(irq(&sim, &mut ctrl));
    assert_eq!(ctrl.state(), State::EhScheduledFatal);
    let mut done: Vec<Completion> = Vec::new();
    let r = sim.run(ctrl.err_handler(&sim, &mut list, &mut dev, &mut tasks, &mut |c| done.push(c)));
    assert_eq!(r.map(|h| h.recovered), Ok(Recovered::Reset));
    assert_eq!(ctrl.state(), State::Operational);
    assert_eq!(done.len(), 1);
    assert_eq!(done[0].tag, t);
    assert_eq!(done[0].outcome(Quirks::NONE), Outcome::Requeue { ocs: 0xF });
    assert!(!ctrl.errors().pending());
    // The device came back with its data.
    let c = run_scsi(
        &sim,
        &mut list,
        &Command::read10(3, 1, false, BS),
        &[seg(&buf)],
    );
    assert!(c.outcome(Quirks::NONE).is_good());
    assert_eq!(read_all(&buf), read_all(&out));
    // The reset re-ran the whole sequence: two link startups in total.
    let ls = sim.with_device(|d, _| {
        d.executed()
            .iter()
            .filter(|e| matches!(e, Executed::Uic { opcode: 0x16, .. }))
            .count()
    });
    assert_eq!(ls, 2);
}

#[test]
fn transport_error_aborts_the_held_request() {
    let (sim, mut ctrl, mut list, mut dev, mut tasks, _info) = ready(ModelConfig::default());
    sim.with_device(|d, _| d.inject(Fault::Hold));
    let buf = alloc(&sim, 4096);
    let t = list.reserve().unwrap();
    list.issue(
        &sim,
        t,
        0,
        &Command::read10(0, 1, false, BS),
        false,
        &[seg(&buf)],
    )
    .unwrap();
    sim.advance(ms(1));
    assert!(!list.has_completions());
    sim.with_device(|d, _| d.raise_uic_error(0, 0, 0, 0x8000_0002, 0));
    assert!(irq(&sim, &mut ctrl));
    let mut done = Vec::new();
    let r = sim.run(ctrl.err_handler(&sim, &mut list, &mut dev, &mut tasks, &mut |c| done.push(c)));
    assert_eq!(r.map(|h| h.recovered), Ok(Recovered::Aborted));
    assert_eq!(done.len(), 1);
    assert_eq!(done[0].tag, t);
    assert!(matches!(
        done[0].outcome(Quirks::NONE),
        Outcome::Requeue { .. }
    ));
    let tms: Vec<_> = sim.with_device(|d, _| {
        d.executed()
            .iter()
            .filter_map(|e| match e {
                Executed::Task {
                    function, response, ..
                } => Some((*function, *response)),
                _ => None,
            })
            .collect()
    });
    assert_eq!(
        tms,
        [
            (tm_function::QUERY_TASK, tm_response::SUCCEEDED),
            (tm_function::ABORT_TASK, tm_response::COMPL)
        ]
    );
    assert_eq!(sim.with_device(|d, _| d.held()), 0);
    assert!(list.is_idle());
    assert_eq!(ctrl.state(), State::Operational);
}

#[test]
fn linereset_checks_the_power_mode_and_skips_when_unchanged() {
    let (sim, mut ctrl, mut list, mut dev, mut tasks, _info) = ready(ModelConfig::default());
    sim.with_device(|d, _| d.raise_uic_error(0x8000_0010, 0, 0, 0, 0));
    assert!(irq(&sim, &mut ctrl));
    assert_eq!(ctrl.errors().saved_uic_err, uic_err::PA_GENERIC);
    let r = sim.run(ctrl.err_handler(&sim, &mut list, &mut dev, &mut tasks, &mut |_| {}));
    assert_eq!(r.map(|h| h.recovered), Ok(Recovered::Nothing));
    assert_eq!(ctrl.state(), State::Operational);
    assert!(!ctrl.errors().pending());
}

#[test]
fn linereset_with_changed_power_mode_restores_it() {
    let (sim, mut ctrl, mut list, mut dev, mut tasks, _info) = ready(ModelConfig::default());
    // The link fell back to SLOWAUTO behind the driver's back.
    sim.run(ctrl.dme_set(&sim, ufs::wire::uic::attr::PA_PWRMODE, 0x55))
        .unwrap();
    sim.with_device(|d, _| d.raise_uic_error(0x8000_0010, 0, 0x8000_0001, 0, 0));
    assert!(irq(&sim, &mut ctrl));
    let r = sim.run(ctrl.err_handler(&sim, &mut list, &mut dev, &mut tasks, &mut |_| {}));
    assert_eq!(r.map(|h| h.recovered), Ok(Recovered::PowerModeRestored));
    assert_eq!(
        sim.with_device(|d, _| d.unipro(ufs::wire::uic::attr::PA_PWRMODE)),
        Some(0x11)
    );
}

#[test]
fn broken_link_after_failed_hibernate_is_reset() {
    let (sim, mut ctrl, mut list, mut dev, mut tasks, _info) = ready(ModelConfig::default());
    sim.with_device(|d, _| d.inject(Fault::HibernFail));
    assert!(sim.run(ctrl.hibern8_enter(&sim)).is_err());
    let r = sim.run(ctrl.err_handler(&sim, &mut list, &mut dev, &mut tasks, &mut |_| {}));
    assert_eq!(r.map(|h| h.recovered), Ok(Recovered::Reset));
    assert_eq!(ctrl.link(), ufs::LinkState::Active);
    let c = run_scsi(&sim, &mut list, &Command::test_unit_ready(), &[]);
    assert!(c.outcome(Quirks::NONE).is_good());
}

#[test]
fn reset_that_keeps_failing_ends_dead() {
    let (sim, mut ctrl, mut list, mut dev, mut tasks, _info) = ready(ModelConfig::default());
    sim.with_device(|d, _| {
        d.raise(regs::DEVICE_FATAL_ERROR);
        d.inject(Fault::HceStuck);
    });
    assert!(irq(&sim, &mut ctrl));
    let r = sim.run(ctrl.err_handler(&sim, &mut list, &mut dev, &mut tasks, &mut |_| {}));
    assert_eq!(r, Err(Error::Device(ufs::Fault::Dead)));
    assert_eq!(ctrl.state(), State::Error);
    assert!(
        ctrl.errors().saved_err & regs::DEVICE_FATAL_ERROR != 0,
        "saved errors restored"
    );
    // MAX_HOST_RESET_RETRIES attempts of three HCE writes each.
    let sets = writes(&sim.trace(), regs::REG_CONTROLLER_ENABLE.offset)
        .iter()
        .filter(|(_, v)| v & 1 != 0)
        .count();
    assert_eq!(sets, 1 + 5 * 3);
    assert_eq!(
        sim.run(ctrl.err_handler(&sim, &mut list, &mut dev, &mut tasks, &mut |_| {})),
        Err(Error::Device(ufs::Fault::Dead))
    );
}

#[test]
fn forced_reset_runs_without_errors() {
    let (sim, mut ctrl, mut list, mut dev, mut tasks, _info) = ready(ModelConfig::default());
    ctrl.force_reset();
    assert_eq!(ctrl.state(), State::EhScheduledFatal);
    let r = sim.run(ctrl.err_handler(&sim, &mut list, &mut dev, &mut tasks, &mut |_| {}));
    assert_eq!(r.map(|h| h.recovered), Ok(Recovered::Reset));
}

#[test]
fn nothing_pending_is_a_no_op() {
    let (sim, mut ctrl, mut list, mut dev, mut tasks, _info) = ready(ModelConfig::default());
    sim.clear_trace();
    let r = sim.run(ctrl.err_handler(&sim, &mut list, &mut dev, &mut tasks, &mut |_| {}));
    assert_eq!(r.map(|h| h.recovered), Ok(Recovered::Nothing));
    assert_eq!(sim.trace(), [] as [sim::Access; 0]);
}

#[test]
fn logical_unit_reset() {
    let (sim, ctrl, _list, _dev, mut tasks, _info) = ready(ModelConfig::default());
    assert_eq!(
        sim.run(ctrl.lu_reset(&sim, &mut tasks, 0)),
        Ok(tm_response::COMPL)
    );
    assert_eq!(tasks.outstanding(), 0);
}

#[test]
fn mcq_abort_uses_sq_cleanup() {
    let (sim, mut ctrl, mut qs, mut dev, mut tasks, _info) = ready_mcq(ModelConfig::mcq(), 2, 4);
    sim.with_device(|d, _| d.inject(Fault::Hold));
    let buf = alloc(&sim, 4096);
    let t = qs[0].reserve().unwrap();
    qs[0]
        .issue(
            &sim,
            t,
            0,
            &Command::read10(0, 1, false, BS),
            false,
            &[seg(&buf)],
        )
        .unwrap();
    sim.advance(ms(1));
    sim.with_device(|d, _| d.raise_uic_error(0, 0, 0, 0x8000_0002, 0));
    assert!(irq(&sim, &mut ctrl));
    let mut done = Vec::new();
    let r = sim.run(ctrl.err_handler(
        &sim,
        &mut McqQueues { queues: &mut qs },
        &mut dev,
        &mut tasks,
        &mut |c| done.push(c),
    ));
    assert_eq!(r.map(|h| h.recovered), Ok(Recovered::Aborted));
    assert_eq!(done.len(), 1);
    assert_eq!(done[0].outcome(Quirks::NONE), Outcome::Requeue { ocs: 6 });
    // Stop/search/start first. A fetched request needs task management,
    // then a second stop for cleanup and restart.
    let tr = sim.trace();
    let sqrtc = ufs_model::OPR_BASE + 8;
    let w: Vec<u64> = writes(&tr, sqrtc).iter().map(|(_, v)| *v).collect();
    assert_eq!(w, [1, 0, 1, 1 | 2, 0]);
    // And the queue still works.
    let t = qs[0].reserve().unwrap();
    qs[0]
        .issue(
            &sim,
            t,
            0,
            &Command::read10(0, 1, false, BS),
            false,
            &[seg(&buf)],
        )
        .unwrap();
    assert_eq!(wait_q(&sim, &mut qs[0], 1, ms(1)).len(), 1);
}

#[test]
fn mcq_fatal_reset_reprograms_queues() {
    let (sim, mut ctrl, mut qs, mut dev, mut tasks, _info) = ready_mcq(ModelConfig::mcq(), 2, 4);
    sim.with_device(|d, _| d.raise(regs::SYSTEM_BUS_FATAL_ERROR));
    assert!(irq(&sim, &mut ctrl));
    let r = sim.run(ctrl.err_handler(
        &sim,
        &mut McqQueues { queues: &mut qs },
        &mut dev,
        &mut tasks,
        &mut |_| {},
    ));
    assert_eq!(r.map(|h| h.recovered), Ok(Recovered::Reset));
    assert!(sim.with_device(|d, _| d.mcq_mode() && d.queue_enabled(1)));
    let buf = alloc(&sim, 4096);
    let t = qs[1].reserve().unwrap();
    qs[1]
        .issue(
            &sim,
            t,
            0,
            &Command::read10(0, 1, false, BS),
            false,
            &[seg(&buf)],
        )
        .unwrap();
    assert_eq!(wait_q(&sim, &mut qs[1], 1, ms(1)).len(), 1);
}

#[test]
fn interrupt_line_follows_is_and_ie() {
    let (sim, ctrl, mut list, _dev, _tasks, _info) = ready(ModelConfig::default());
    let handle = ctrl.irq_handle();
    let _ = handle.take_irq();
    assert!(!sim.irq_asserted());
    let t = list.reserve().unwrap();
    list.issue(&sim, t, 0, &Command::test_unit_ready(), false, &[])
        .unwrap();
    sim.advance(ms(1));
    assert!(sim.irq_asserted());
    assert!(handle.irq_status().is_set(Intr::UTRCS));
    let irq = handle.take_irq();
    assert!(irq.transfers_done() && !irq.errors());
    assert!(!sim.irq_asserted());
    assert_eq!(list.completions(&sim).count(), 1);
}

#[test]
fn manual_recovery_stops_before_escalating_to_a_reset() {
    let (sim, mut ctrl) = world_with(
        ModelConfig::default(),
        ufs::Config {
            recovery: ufs::Recovery::Manual,
            ..config()
        },
    );
    let mut list = make_list(&sim, &ctrl);
    let mut dev = make_dev(&sim, &ctrl);
    let mut tasks = make_tasks(&sim, &ctrl);
    bring_up(&sim, &mut ctrl, &mut list, &mut dev, &mut tasks);
    // The link fell back behind the driver's back, and restoring it fails.
    sim.run(ctrl.dme_set(&sim, ufs::wire::uic::attr::PA_PWRMODE, 0x55))
        .unwrap();
    sim.with_device(|d, _| {
        d.raise_uic_error(0x8000_0010, 0, 0x8000_0001, 0, 0);
        d.inject(Fault::PwrModeFail);
    });
    assert!(irq(&sim, &mut ctrl));
    let r = sim.run(ctrl.err_handler(&sim, &mut list, &mut dev, &mut tasks, &mut |_| {}));
    assert_eq!(
        r,
        Ok(ufs::Handled {
            recovered: Recovered::Aborted,
            next: ufs::Escalation::Reset,
        })
    );
    assert_eq!(ctrl.state(), State::EhScheduledFatal);
    let link_startups = |sim: &S| {
        sim.with_device(|d, _| {
            d.executed()
                .iter()
                .filter(|e| matches!(e, Executed::Uic { opcode: 0x16, .. }))
                .count()
        })
    };
    assert_eq!(link_startups(&sim), 1, "no reset yet");
    // The caller takes the next rung.
    let r = sim.run(ctrl.err_handler(&sim, &mut list, &mut dev, &mut tasks, &mut |_| {}));
    assert_eq!(
        r,
        Ok(ufs::Handled {
            recovered: Recovered::Reset,
            next: ufs::Escalation::Nothing,
        })
    );
    assert_eq!(ctrl.state(), State::Operational);
    assert_eq!(link_startups(&sim), 2);
}
