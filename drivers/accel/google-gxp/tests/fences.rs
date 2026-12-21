//! UCI, direct coherent fences, host wakeups and device completion.
mod common;
use common::{Core, PlatformPorts, World, cfg, close, make, open, ports, stop, work, world};
use gcip::{extra::View, uci};
use gcip_mailbox_model::Operation;
use google_gxp::{Boot, Dependencies, Error, Fault, Invalid, State};
use google_gxp_model::{Faults, Model, Tables, fixture::Files};
use hw::time::us;
use iif::{Completion, Definition, Failure, Grants, Ip, Manager, Mask, Progress, TABLE_BYTES};
use sim::SimDma;

type Fences = Manager<SimDma<Model>, SimDma<Model>, 16>;
fn tables(s: &World) -> Fences {
    let dma = iif::Tables::new(s.alloc(TABLE_BYTES, 4096), s.alloc(TABLE_BYTES, 4096)).unwrap();
    Manager::new(dma, Grants::EXCLUSIVE).unwrap()
}
fn ready(s: &World, dedicated: bool, capacity: u16) -> (Core, PlatformPorts<'_>, Fences) {
    let mut config = cfg();
    if !dedicated {
        config.fences = None;
    }
    config.user.commands = capacity;
    config.user.responses = capacity;
    let mut owner = make(s, s.mmio(), &config);
    let mut p = ports(s);
    let mgr = tables(s);
    let files = Files::new(3);
    let images = files.parse().unwrap();
    let mut boot = Boot::new(&images);
    boot.fences = Some(mgr.tables().mappings());
    s.with_device(|m, _| m.tables(Tables::new(mgr.tables().mappings())));
    s.run(owner.start(s, &mut p.services(), &boot)).unwrap();
    (owner, p, mgr)
}

#[test]
fn ordinary_and_intermediate_dependencies_wake_on_both_mailbox_profiles() {
    for dedicated in [false, true] {
        let s = world();
        let (mut owner, mut ports, mut mgr) = ready(&s, dedicated, 8);
        let client = open(&s, &mut owner, &mut ports, 1);
        let a = mgr.create(&s, Definition::single(Ip::Host, 1)).unwrap();
        let b = mgr.create(&s, Definition::single(Ip::Host, 1)).unwrap();
        let output = mgr.create(&s, Definition::single(Ip::Dsp, 1)).unwrap();
        let intermediate = mgr.create(&s, Definition::reusable(Ip::Dsp, 1, 8)).unwrap();
        let mut producers = mgr.submit::<2>(&s, Ip::Host, &[], &[a, b]).unwrap();
        let deps = Dependencies {
            inputs: &[a],
            outputs: &[output],
            mid_inputs: &[(91, b)],
            mid_outputs: &[(92, intermediate)],
        };
        let mut cmd = work();
        cmd.timeout_ms = 500;
        cmd.runtime = b"units";
        let ticket = owner
            .submit_fenced(&s, &mut mgr, client, cmd, deps)
            .unwrap();
        assert!(mgr.required().contains(Mask::DSP));
        assert_eq!(
            owner.finish(&s, &mut mgr, ticket),
            Err(Invalid::Busy.into())
        );
        s.advance(us(35));
        assert_eq!(owner.poll(&s), Ok(None));
        mgr.finish(&s, &mut producers, Completion::Host(None))
            .unwrap();
        assert_eq!(owner.unblock(&s, &mut mgr), Ok(true));
        assert_eq!(owner.unblock(&s, &mut mgr), Ok(true));
        assert_eq!(owner.unblock(&s, &mut mgr), Ok(false));
        s.advance(us(45));
        let done = owner.wait(&s);
        let reply = s.run(done).unwrap();
        assert!(reply.fenced);
        assert_eq!(reply.ticket, ticket);
        assert_eq!(owner.in_flight(client), 1);
        assert_eq!(owner.finish(&s, &mut mgr, ticket).unwrap(), reply);
        assert!(mgr.required().is_empty());
        assert_eq!(
            mgr.state(output).unwrap().sample.progress,
            Progress::Remaining(0)
        );
        assert_eq!(
            mgr.state(intermediate).unwrap().sample.progress,
            Progress::Timeline(1)
        );
        s.with_device(|m, _| {
            let unblocks = if dedicated {
                m.fences.commands()
            } else {
                &m.user.commands()[1..]
            };
            assert_eq!(unblocks.len(), 2);
            for item in unblocks {
                assert_eq!(item.operation, Operation::Uci(uci::Kind::Unblock));
                assert_eq!(item.sequence == 0, dedicated);
            }
            let extra = View::parse(&m.user.commands()[0].data).unwrap();
            assert_eq!(extra.runtime(), b"units");
            assert_eq!(extra.timeout_ms(), 500);
            assert_eq!(extra.mid_outputs().next().unwrap().handle, 92);
            assert_eq!(extra.mid_inputs().next().unwrap().id, b.id());
        });
        for f in [a, b, output, intermediate] {
            mgr.retire(f).unwrap();
        }
        close(&s, &mut owner, &mut ports, client);
        stop(&s, &mut owner, &mut ports);
    }
}
#[test]
fn late_device_signal_pins_replied_job_but_preserves_queue_progress() {
    let s = world();
    let (mut owner, mut ports, mut mgr) = ready(&s, true, 8);
    let client = open(&s, &mut owner, &mut ports, 2);
    let out = mgr.create(&s, Definition::single(Ip::Dsp, 1)).unwrap();
    s.with_device(|m, _| {
        m.inject(Faults {
            late: true,
            ..Faults::default()
        });
    });
    let ticket = owner
        .submit_fenced(
            &s,
            &mut mgr,
            client,
            work(),
            Dependencies {
                outputs: &[out],
                ..Dependencies::default()
            },
        )
        .unwrap();
    let reply = s.run(owner.wait(&s)).unwrap();
    assert_eq!(reply.ticket, ticket);
    assert_eq!(
        owner.finish(&s, &mut mgr, ticket),
        Err(Error::Device(Fault::Fence(iif::Invalid::Pending.into())))
    );
    assert_eq!(owner.outstanding(), 1);
    let next = owner.submit(&s, client, work()).unwrap();
    assert_eq!(next.slot(), ticket.slot());
    assert_eq!(s.run(owner.wait(&s)).unwrap().ticket, next);
    assert_eq!(owner.outstanding(), 1);
    s.with_device(google_gxp_model::Model::publish);
    owner.finish(&s, &mut mgr, ticket).unwrap();
    mgr.retire(out).unwrap();
    close(&s, &mut owner, &mut ports, client);
    stop(&s, &mut owner, &mut ports);
}
#[test]
fn unpublished_job_withdraws_the_producer_on_hardware_backpressure() {
    let s = world();
    let (mut owner, mut ports, mut mgr) = ready(&s, false, 4);
    let client = open(&s, &mut owner, &mut ports, 1);
    for _ in 0..2 {
        let mut spec = Definition::single(Ip::Host, 1);
        spec.waiters = Mask::DSP;
        let wake = mgr.create(&s, spec).unwrap();
        let mut signal = mgr.submit::<1>(&s, Ip::Host, &[], &[wake]).unwrap();
        mgr.finish(&s, &mut signal, Completion::Host(None)).unwrap();
        assert!(owner.unblock(&s, &mut mgr).unwrap());
        mgr.retire(wake).unwrap();
    }
    let out = mgr.create(&s, Definition::single(Ip::Dsp, 1)).unwrap();
    for _ in 0..2 {
        owner.submit(&s, client, work()).unwrap();
    }
    let deps = Dependencies {
        outputs: &[out],
        ..Dependencies::default()
    };
    assert_eq!(
        owner.submit_fenced(&s, &mut mgr, client, work(), deps),
        Err(Invalid::Queue(gcip_mailbox::Invalid::Full).into())
    );
    assert_eq!(mgr.state(out).unwrap().submitted, 0);
    assert_eq!(owner.state(), State::Running);
    for _ in 0..2 {
        s.run(owner.wait(&s)).unwrap();
    }
    let ticket = owner
        .submit_fenced(&s, &mut mgr, client, work(), deps)
        .unwrap();
    s.run(owner.wait(&s)).unwrap();
    owner.finish(&s, &mut mgr, ticket).unwrap();
    mgr.retire(out).unwrap();
    close(&s, &mut owner, &mut ports, client);
    stop(&s, &mut owner, &mut ports);
}
#[test]
fn wrong_fence_identity_and_duplicate_wait_are_rejected_before_submission() {
    let s = world();
    let (mut owner, mut ports, mut mgr) = ready(&s, true, 8);
    let client = open(&s, &mut owner, &mut ports, 1);
    let mut foreign = tables(&s);
    let f = mgr.create(&s, Definition::single(Ip::Host, 1)).unwrap();
    let deps = Dependencies {
        inputs: &[f, f],
        ..Dependencies::default()
    };
    assert_eq!(
        owner.submit_fenced(&s, &mut foreign, client, work(), deps),
        Err(Invalid::Memory.into())
    );
    assert_eq!(
        owner.submit_fenced(&s, &mut mgr, client, work(), deps),
        Err(Error::Device(Fault::Fence(iif::Invalid::Duplicate.into())))
    );
    assert_eq!(owner.outstanding(), 0);
    assert!(mgr.required().is_empty());
    mgr.retire(f).unwrap();
    close(&s, &mut owner, &mut ports, client);
    stop(&s, &mut owner, &mut ports);
}
#[test]
fn reset_substitutes_failure_only_after_halt() {
    let s = world();
    let (mut owner, mut ports, mut mgr) = ready(&s, true, 8);
    let client = open(&s, &mut owner, &mut ports, 1);
    let f = mgr.create(&s, Definition::single(Ip::Dsp, 1)).unwrap();
    let deps = Dependencies {
        outputs: &[f],
        ..Dependencies::default()
    };
    s.with_device(|m, _| {
        m.user.inject(gcip_mailbox_model::Faults {
            stall: true,
            ..gcip_mailbox_model::Faults::default()
        });
    });
    let ticket = owner
        .submit_fenced(&s, &mut mgr, client, work(), deps)
        .unwrap();
    assert_eq!(
        owner.abort(&s, &mut mgr, ticket, Failure::Aborted),
        Err(Invalid::State.into())
    );
    s.run(owner.quiesce(&s, &mut ports.services())).unwrap();
    assert_eq!(owner.discard(ticket), Err(Invalid::Busy.into()));
    owner.abort(&s, &mut mgr, ticket, Failure::Aborted).unwrap();
    let sample = mgr.refresh(&s, f).unwrap();
    assert_eq!(sample.progress, Progress::Remaining(0));
    assert_eq!(sample.error, Some(Failure::Aborted));
    mgr.retire(f).unwrap();
    s.run(owner.release(&s, &mut ports.services())).unwrap();
    ports.end(&s);
}
