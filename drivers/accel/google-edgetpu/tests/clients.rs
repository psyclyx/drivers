//! PASID and virtual group isolation, quota and external mailbox ownership.
mod common;
use common::{bring_up, close, context, open, payload, stop, work, world};
use gcip::kci::{self, Opcode};
use gcip_mailbox_model::{Faults, Outcome};
use gcip_runtime::{Access, Domain, Grant};
use google_edgetpu::{CREDITS, Error, Fault, Invalid, Link, State};
use gs_ssmt::Field;
use hw::{BusAddr, Segment, time::us};

#[test]
fn permission_mask_and_generation_guard_every_client() {
    let sim = world();
    let (mut controller, mut p) = bring_up(&sim);
    for (id, vcid, privilege) in [
        (0, 1, 0),
        (1, 1, 1),
        (4, 3, 0),
        (2, 16, 0),
        (16, 3, 0),
        (u8::MAX, 0, 0),
    ] {
        let mut ctx = context(id, vcid, &[]);
        ctx.privilege = privilege;
        assert_eq!(
            sim.run(controller.open(&sim, &mut p.power, ctx)),
            Err(Invalid::Client.into())
        );
    }
    assert_eq!(controller.clients().count(), 0);
    let a = open(&sim, &mut controller, &mut p, 1);
    let mut elevated = context(2, 15, &[]);
    elevated.privilege = 0x9000;
    let b = sim
        .run(controller.open(&sim, &mut p.power, elevated))
        .unwrap();
    assert_eq!(b.privilege(), 0x9000);
    for id in [1, 2] {
        assert_eq!(
            sim.run(controller.open(&sim, &mut p.power, context(id, 7, &[]))),
            Err(Invalid::Client.into())
        );
    }
    assert_eq!(
        sim.run(controller.open(&sim, &mut p.power, context(3, b.vcid(), &[]))),
        Err(Invalid::Client.into())
    );
    assert_eq!(
        sim.run(controller.open(&sim, &mut p.power, context(3, 7, &[]))),
        Err(Invalid::Capacity.into())
    );
    assert_eq!(
        sim.run(controller.suspend(&sim, &mut p.services())),
        Err(Invalid::Busy.into())
    );
    close(&sim, &mut controller, &mut p, a);
    let next = open(&sim, &mut controller, &mut p, 1);
    assert_ne!(a, next);
    assert_eq!(
        controller.submit(&sim, a, work()),
        Err(Invalid::Client.into())
    );
    assert_eq!(
        sim.run(controller.close(&sim, &mut p.power, a)),
        Err(Invalid::Client.into())
    );
    assert!(controller.active(next).unwrap());
    close(&sim, &mut controller, &mut p, b);
    close(&sim, &mut controller, &mut p, next);
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn same_device_address_names_independent_writable_ranges() {
    let sim = world();
    let (mut controller, mut p) = bring_up(&sim);
    let a = open(&sim, &mut controller, &mut p, 1);
    assert_eq!(
        sim.run(controller.open(&sim, &mut p.power, context(2, 11, &[payload(1)]))),
        Err(Invalid::Memory.into())
    );
    let ro = Grant::new(
        payload(2).device(),
        payload(2).physical(),
        4096,
        Access::Read,
    )
    .unwrap();
    let b = sim
        .run(controller.open(&sim, &mut p.power, context(2, 11, &[ro])))
        .unwrap();
    let mut task = work();
    let segment = task.command.buffers.unwrap();
    for (id, grant) in [(1, payload(1)), (2, ro)] {
        assert_eq!(
            p.power.translate(Domain::Client(id), segment, false),
            Some(grant.physical() + 64)
        );
    }
    task.writable = true;
    assert_eq!(
        controller.submit(&sim, b, task),
        Err(Invalid::Memory.into())
    );
    let ticket = controller.submit(&sim, a, task).unwrap();
    task.writable = false;
    task.command.buffers = Some(Segment::new(BusAddr(ro.device() + 4080), 17));
    assert_eq!(
        controller.submit(&sim, b, task),
        Err(Invalid::Memory.into())
    );
    task.command.buffers = None;
    task.command.clusters = 0x80;
    assert_eq!(
        controller.submit(&sim, b, task),
        Err(Invalid::Config.into())
    );
    assert_eq!(controller.tickets().collect::<Vec<_>>(), [ticket]);
    assert_eq!(sim.run(controller.wait(&sim)).unwrap().client, a);
    close(&sim, &mut controller, &mut p, b);
    close(&sim, &mut controller, &mut p, a);
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn virtual_queue_refusal_detaches_both_banks_and_resumes_cleanly() {
    let sim = world();
    let (mut controller, mut p) = bring_up(&sim);
    let reject = |opcode| {
        sim.with_device(|m, _| {
            m.control.inject(Faults {
                reject: Some((opcode, 6)),
                ..Faults::default()
            });
        });
    };
    let denied = Error::Device(Fault::Status(6));
    reject(Opcode::Allocate);
    assert_eq!(
        sim.run(controller.open(&sim, &mut p.power, context(3, 7, &[payload(3)]))),
        Err(denied)
    );
    assert_eq!(controller.clients().count(), 0);
    assert!(!p.power.attached(Domain::Client(3)));
    sim.with_device(|m, _| {
        for bank in &m.routes {
            assert_eq!(bank.word(Field::WriteVid, 3), Some(0));
        }
    });
    let a = open(&sim, &mut controller, &mut p, 3);
    reject(Opcode::Release);
    assert_eq!(
        sim.run(controller.pause(&sim, &mut p.power, a)),
        Err(denied)
    );
    assert!(controller.active(a).unwrap());
    sim.run(controller.pause(&sim, &mut p.power, a)).unwrap();
    reject(Opcode::Allocate);
    assert_eq!(
        sim.run(controller.resume(&sim, &mut p.power, a)),
        Err(denied)
    );
    assert!(!controller.active(a).unwrap());
    assert!(!p.power.attached(Domain::Client(3)));
    assert_eq!(
        controller.submit(&sim, a, work()),
        Err(Invalid::Client.into())
    );
    sim.run(controller.resume(&sim, &mut p.power, a)).unwrap();
    assert!(p.power.attached(Domain::Client(3)));
    close(&sim, &mut controller, &mut p, a);
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn shared_reverse_completion_replenishes_only_the_right_ticket() {
    let sim = world();
    let (mut controller, mut p) = bring_up(&sim);
    let a = open(&sim, &mut controller, &mut p, 1);
    let b = open(&sim, &mut controller, &mut p, 2);
    sim.with_device(|m, _| {
        m.user.inject(Faults {
            hold: true,
            ..Faults::default()
        });
    });
    let mut outstanding = Vec::new();
    for i in 0..12 {
        let client = if i < CREDITS { a } else { b };
        sim.with_device(|m, _| {
            m.user.result(Outcome {
                status: i as u16,
                value: 0x4000 + i as u64,
                cluster: 2,
                ..Outcome::default()
            });
        });
        outstanding.push(controller.submit(&sim, client, work()).unwrap());
    }
    assert_eq!(controller.in_flight(a), CREDITS);
    for client in [a, b] {
        assert_eq!(
            controller.submit(&sim, client, work()),
            Err(Invalid::Credit.into())
        );
        assert_eq!(
            sim.run(controller.pause(&sim, &mut p.power, client)),
            Err(Invalid::Busy.into())
        );
        assert_eq!(
            sim.run(controller.close(&sim, &mut p.power, client)),
            Err(Invalid::Busy.into())
        );
    }
    assert_eq!(
        sim.run(controller.stop(&sim, &mut p.services())),
        Err(Invalid::Busy.into())
    );
    assert!(matches!(
        sim.run(controller.wait(&sim)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(controller.state(), State::Running);
    assert_eq!(controller.outstanding(), 12);
    sim.advance(us(200));
    for (i, &ticket) in outstanding.iter().enumerate().rev() {
        sim.with_device(|m, cx| assert!(m.user.release(cx, true)));
        let done = sim.run(controller.wait(&sim)).unwrap();
        assert_eq!(done.ticket, ticket);
        assert_eq!(done.client, if i < CREDITS { a } else { b });
        assert_eq!(done.response.code, i as u16);
        assert_eq!(done.response.cluster, 2);
        assert_eq!(done.response.value, 0x4000 + i as u64);
        assert_eq!(controller.outstanding(), i);
        if i > CREDITS {
            assert_eq!(
                controller.submit(&sim, a, work()),
                Err(Invalid::Credit.into())
            );
        }
    }
    close(&sim, &mut controller, &mut p, a);
    close(&sim, &mut controller, &mut p, b);
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn lockup_uses_virtual_context_and_client_fatal_uses_pasid() {
    let sim = world();
    let (mut controller, mut p) = bring_up(&sim);
    let a = open(&sim, &mut controller, &mut p, 1);
    let b = open(&sim, &mut controller, &mut p, 2);
    for (code, value) in [(0x8001, u32::from(a.vcid())), (5, u32::from(b.pasid()))] {
        sim.with_device(|m, cx| {
            m.control.reverse(
                cx,
                kci::Response {
                    sequence: kci::REVERSE | u64::from(code),
                    code,
                    value,
                    argument: 0,
                },
            );
        });
        assert!(controller.service(&sim, &mut p.power).unwrap());
        assert!(controller.faulted(a).unwrap());
        assert_eq!(controller.faulted(b).unwrap(), code == 5);
    }
    assert_eq!(controller.lockups(), 1 << a.vcid());
    for client in [a, b] {
        assert_eq!(
            controller.submit(&sim, client, work()),
            Err(Invalid::Client.into())
        );
        close(&sim, &mut controller, &mut p, client);
    }
    let next = open(&sim, &mut controller, &mut p, 1);
    assert!(!controller.faulted(next).unwrap());
    assert_eq!(controller.lockups(), 0);
    close(&sim, &mut controller, &mut p, next);
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn external_mailbox_masks_are_exclusive_and_refusals_transactional() {
    let sim = world();
    let (mut controller, mut p) = bring_up(&sim);
    let a = open(&sim, &mut controller, &mut p, 1);
    let b = open(&sim, &mut controller, &mut p, 2);
    for mask in [0, 8, 255] {
        assert_eq!(
            sim.run(controller.connect(&sim, &mut p.power, a, mask)),
            Err(Invalid::Peer.into())
        );
    }
    let reject = |opcode| {
        sim.with_device(|m, _| {
            m.control.inject(Faults {
                reject: Some((opcode, 9)),
                ..Faults::default()
            });
        });
    };
    reject(Opcode::Open);
    assert_eq!(
        sim.run(controller.connect(&sim, &mut p.power, a, 5)),
        Err(Fault::Status(9).into())
    );
    assert_eq!(controller.link_state(a), Ok(Link::Idle));
    let peer = sim
        .run(controller.connect(&sim, &mut p.power, a, 5))
        .unwrap();
    assert_eq!(controller.link_state(a), Ok(Link::Active(5)));
    assert_eq!(peer.client(), a);
    assert_eq!(peer.id(), 1);
    assert!(peer.queue(0).is_some());
    assert!(peer.queue(1).is_none());
    assert!(peer.queue(2).is_some());
    assert_eq!(controller.peer_errors(&sim, a, 0), Ok((0, 0)));
    assert_eq!(
        controller.peer_errors(&sim, a, 1),
        Err(Invalid::Peer.into())
    );
    assert_eq!(
        sim.run(controller.connect(&sim, &mut p.power, b, 1)),
        Err(Invalid::Busy.into())
    );
    sim.run(controller.connect(&sim, &mut p.power, b, 2))
        .unwrap();
    sim.with_device(|m, _| assert_eq!(m.control.opened(), 7 << 16));
    reject(Opcode::Close);
    assert_eq!(
        sim.run(controller.disconnect(&sim, &mut p.power, a)),
        Err(Fault::Status(9).into())
    );
    assert_eq!(controller.link_state(a), Ok(Link::Active(5)));
    assert_eq!(
        sim.run(controller.close(&sim, &mut p.power, a)),
        Err(Invalid::Busy.into())
    );
    let job = controller.submit(&sim, a, work()).unwrap();
    assert_eq!(
        sim.run(controller.disconnect(&sim, &mut p.power, a)),
        Err(Invalid::Busy.into())
    );
    assert_eq!(sim.run(controller.wait(&sim)).unwrap().ticket, job);
    sim.run(controller.disconnect(&sim, &mut p.power, a))
        .unwrap();
    sim.with_device(|m, _| assert_eq!(m.control.opened(), 2 << 16));
    sim.run(controller.disconnect(&sim, &mut p.power, b))
        .unwrap();
    close(&sim, &mut controller, &mut p, a);
    close(&sim, &mut controller, &mut p, b);
    stop(&sim, &mut controller, &mut p);
}
