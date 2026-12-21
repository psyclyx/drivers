//! Host-managed VII references remain owned until explicit disposition.
mod common;
use common::{World, bring_up, close, open, stop, work, world};
use gcip::vii;
use gcip_mailbox_model::{Faults, Outcome};
use google_edgetpu::{Error, Fault, Invalid, State, Unsupported};
use google_edgetpu_model::Model;
use iif::{Completion, Definition, Failure, Grants, Ip, Manager, Mask, TABLE_BYTES, Tables};
use sim::SimDma;

fn tables(sim: &World) -> Manager<SimDma<Model>, SimDma<Model>, 12> {
    let dma = Tables::new(sim.alloc(TABLE_BYTES, 4096), sim.alloc(TABLE_BYTES, 4096)).unwrap();
    Manager::new(dma, Grants::EXCLUSIVE).unwrap()
}

#[test]
fn waiting_inputs_do_not_take_output_or_queue_credits() {
    let sim = world();
    let (mut controller, mut p) = bring_up(&sim);
    let mut mgr = tables(&sim);
    let a = open(&sim, &mut controller, &mut p, 1);
    let input = mgr.create(&sim, Definition::single(Ip::Host, 2)).unwrap();
    let output = mgr.create(&sim, Definition::single(Ip::Host, 1)).unwrap();
    for _ in 0..2 {
        assert_eq!(
            controller.submit_fenced(&sim, &mut mgr, a, work(), &[input], &[output]),
            Err(Invalid::Waiting.into())
        );
        assert_eq!(controller.outstanding(), 0);
        assert_eq!(mgr.state(output).unwrap().submitted, 0);
        assert!(mgr.state(input).unwrap().active.is_empty());
        let mut producer = mgr.submit::<1>(&sim, Ip::Host, &[], &[input]).unwrap();
        mgr.finish(&sim, &mut producer, Completion::Host(None))
            .unwrap();
    }
    let ticket = controller
        .submit_fenced(&sim, &mut mgr, a, work(), &[input], &[output])
        .unwrap();
    assert!(mgr.state(input).unwrap().active.contains(Mask::HOST));
    assert_eq!(mgr.state(output).unwrap().outstanding(), 1);
    assert_eq!(
        controller.finish(&sim, &mut mgr, ticket),
        Err(Invalid::Busy.into())
    );
    let completion = sim.run(controller.wait(&sim)).unwrap();
    assert!(completion.fenced);
    assert_eq!(controller.in_flight(a), 1);
    assert!(!mgr.refresh(&sim, output).unwrap().ready(0));
    assert_eq!(
        sim.run(controller.pause(&sim, &mut p.power, a)),
        Err(Invalid::Busy.into())
    );
    assert_eq!(controller.finish(&sim, &mut mgr, ticket), Ok(completion));
    assert!(mgr.refresh(&sim, output).unwrap().ready(0));
    assert_eq!(controller.outstanding(), 0);
    assert_eq!(
        controller.finish(&sim, &mut mgr, ticket),
        Err(Invalid::Client.into())
    );
    mgr.retire(input).unwrap();
    mgr.retire(output).unwrap();
    close(&sim, &mut controller, &mut p, a);
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn failed_output_becomes_a_failed_input_without_publishing_new_work() {
    let sim = world();
    let (mut controller, mut p) = bring_up(&sim);
    let mut mgr = tables(&sim);
    let a = open(&sim, &mut controller, &mut p, 1);
    let signal = mgr.create(&sim, Definition::single(Ip::Host, 1)).unwrap();
    sim.with_device(|m, _| {
        m.user.result(Outcome {
            status: 4,
            ..Outcome::default()
        });
    });
    let t = controller
        .submit_fenced(&sim, &mut mgr, a, work(), &[], &[signal])
        .unwrap();
    let completion = sim.run(controller.wait(&sim)).unwrap();
    assert_eq!(completion.response.code, 4);
    controller.finish(&sim, &mut mgr, t).unwrap();
    assert_eq!(
        controller.submit_fenced(&sim, &mut mgr, a, work(), &[signal], &[]),
        Err(Invalid::Dependency(Failure::Unknown).into())
    );
    sim.with_device(|m, _| assert_eq!(m.user.commands().len(), 1));
    mgr.retire(signal).unwrap();
    close(&sim, &mut controller, &mut p, a);
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn bad_dependencies_and_rejected_packet_are_atomic() {
    let sim = world();
    let (mut controller, mut p) = bring_up(&sim);
    let mut mgr = tables(&sim);
    let a = open(&sim, &mut controller, &mut p, 1);
    let signal = mgr.create(&sim, Definition::single(Ip::Host, 1)).unwrap();
    let timeline = mgr
        .create(&sim, Definition::reusable(Ip::Dsp, 1, 16))
        .unwrap();
    let dsp = mgr.create(&sim, Definition::single(Ip::Dsp, 1)).unwrap();
    assert_eq!(
        controller.submit_fenced(&sim, &mut mgr, a, work(), &[], &[]),
        Err(Invalid::Capacity.into())
    );
    assert_eq!(
        controller.submit_fenced(&sim, &mut mgr, a, work(), &[signal; 9], &[]),
        Err(Invalid::Capacity.into())
    );
    assert_eq!(
        controller.submit_fenced(&sim, &mut mgr, a, work(), &[timeline], &[]),
        Err(Unsupported::Fence.into())
    );
    for bad in [signal, dsp] {
        assert!(matches!(
            controller.submit_fenced(&sim, &mut mgr, a, work(), &[], &[signal, bad]),
            Err(Error::Device(Fault::Fence(_)))
        ));
    }
    let mut invalid = work();
    invalid.command.priority = vii::PRIORITIES;
    assert!(matches!(
        controller.submit_fenced(&sim, &mut mgr, a, invalid, &[], &[signal]),
        Err(Error::Invalid(_))
    ));
    assert_eq!(controller.outstanding(), 0);
    assert_eq!(controller.state(), State::Running);
    for f in [signal, timeline, dsp] {
        assert_eq!(mgr.state(f).unwrap().submitted, 0);
        mgr.retire(f).unwrap();
    }
    close(&sim, &mut controller, &mut p, a);
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn halt_required_for_lost_work_known_completions_keep_their_result() {
    let sim = world();
    let (mut controller, mut p) = bring_up(&sim);
    let mut mgr = tables(&sim);
    let a = open(&sim, &mut controller, &mut p, 1);
    let completed = mgr.create(&sim, Definition::single(Ip::Host, 1)).unwrap();
    let unresolved = mgr.create(&sim, Definition::single(Ip::Host, 1)).unwrap();
    let t = controller
        .submit_fenced(&sim, &mut mgr, a, work(), &[], &[completed])
        .unwrap();
    let done = sim.run(controller.wait(&sim)).unwrap();
    sim.with_device(|m, _| {
        m.user.inject(Faults {
            stall: true,
            ..Faults::default()
        });
    });
    let dropped = controller
        .submit_fenced(&sim, &mut mgr, a, work(), &[], &[unresolved])
        .unwrap();
    let plain = controller.submit(&sim, a, work()).unwrap();
    let cancelled = Failure::Cancelled;
    assert_eq!(
        controller.abort(&sim, &mut mgr, dropped, cancelled),
        Err(Invalid::State.into())
    );
    assert_eq!(controller.discard(plain), Err(Invalid::State.into()));
    sim.run(controller.quiesce(&sim, &mut p.services()))
        .unwrap();
    assert_eq!(
        sim.run(controller.release(&sim, &mut p.services())),
        Err(Invalid::Busy.into())
    );
    assert_eq!(
        controller.abort(&sim, &mut mgr, t, cancelled),
        Err(Invalid::Busy.into())
    );
    assert_eq!(controller.discard(dropped), Err(Invalid::Busy.into()));
    assert_eq!(controller.abort(&sim, &mut mgr, dropped, cancelled), Ok(a));
    assert_eq!(controller.discard(plain), Ok(a));
    assert_eq!(controller.finish(&sim, &mut mgr, t), Ok(done));
    assert_eq!(mgr.refresh(&sim, completed).unwrap().error, None);
    assert_eq!(
        mgr.refresh(&sim, unresolved).unwrap().error,
        Some(cancelled)
    );
    for f in [completed, unresolved] {
        mgr.retire(f).unwrap();
    }
    sim.run(controller.release(&sim, &mut p.services()))
        .unwrap();
    p.end(&sim);
}
