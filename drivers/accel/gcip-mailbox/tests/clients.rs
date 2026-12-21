//! Client queues, ownership, IRQ split and fault handling.
mod common;
use common::{bring_up, cfg, open, world};
use gcip::{
    extra::{Additional, View},
    uci, vii,
};
use gcip_mailbox::{
    Error, Event, Fault, Invalid, Port, State, Unsupported,
    regs::{callisto as d, rio as t},
};
use gcip_mailbox_model::{Faults, Operation, Outcome};
use hw::{ByteSource, time::us};
use proptest::prelude::*;

fn command() -> uci::Command {
    uci::Command::wakelock(uci::Power { dsp: 4, memory: 2 })
}

#[test]
fn out_of_order_uci_completion_releases_exactly_one_supplementary_slot() {
    let s = world(Port::Uci);
    let mut c = bring_up::<_, 3>(&s, s.mmio(), Port::Uci).unwrap();
    s.with_device(|m, _| {
        m.inject(Faults {
            hold: true,
            ..Faults::default()
        });
    });
    let mut tickets = Vec::new();
    for id in [6, 9, 6] {
        let x = Additional {
            inputs: &[id],
            runtime: &[45; 60],
            ..Additional::default()
        };
        tickets.push(c.submit_uci(&s, u32::from(id), command(), Some(x)).unwrap());
    }
    assert_eq!(c.credits_used(6), 2);
    assert_eq!(c.free(&s), Ok(0));
    assert_eq!(
        c.submit_uci(&s, 3, command(), None),
        Err(Invalid::Credit.into())
    );
    assert_eq!(c.unblock(&s, 99), Err(Invalid::Full.into()));
    s.advance(us(20));
    assert_eq!(c.free(&s), Ok(3));
    assert_eq!(c.outstanding(), 3);
    s.with_device(|m, cx| {
        assert!(m.release(cx, true));
    });
    let Event::Uci(last, _) = c.poll(&s).unwrap().unwrap() else {
        panic!()
    };
    assert_eq!(last, tickets[2]);
    assert!(c.owns(tickets[0]));
    assert!(!c.owns(last));
    let newer = c
        .submit_uci(
            &s,
            6,
            command(),
            Some(Additional {
                outputs: &[88],
                ..Additional::default()
            }),
        )
        .unwrap();
    assert_eq!(last.slot(), newer.slot());
    assert_ne!(last.sequence(), newer.sequence());
    assert!(!c.owns(last));
    s.advance(us(20));
    s.with_device(|m, cx| {
        for _ in 0..3 {
            assert!(m.release(cx, false));
        }
        let commands = m.commands();
        assert_eq!(commands.len(), 4);
        assert_ne!(commands[0].raw.u32_at(4), commands[1].raw.u32_at(4));
        assert_eq!(commands[2].raw.u32_at(4), commands[3].raw.u32_at(4));
        assert!(View::parse(&commands[0].data).unwrap().inputs().eq([6]));
        assert!(View::parse(&commands[3].data).unwrap().outputs().eq([88]));
    });
    for t in [tickets[0], tickets[1], newer] {
        let Event::Uci(returned, _) = s.run(c.wait(&s)).unwrap() else {
            panic!()
        };
        assert_eq!(returned, t);
    }
    assert_eq!(c.outstanding(), 0);
    c.stop(&s).unwrap();
}

#[test]
fn inter_ip_unblock_with_and_without_a_dedicated_port() {
    for port in [Port::Iif, Port::Uci] {
        let s = world(port);
        let mut c = bring_up::<_, 1>(&s, s.mmio(), port).unwrap();
        for id in [1, 9, 65535] {
            c.unblock(&s, id).unwrap();
        }
        assert_eq!(c.stop(&s), Err(Invalid::Busy.into()));
        assert_eq!(c.unblock(&s, 2), Err(Invalid::Full.into()));
        s.advance(us(30));
        s.with_device(|m, _| {
            assert_eq!(m.violation(), None);
            let last = &m.commands()[2];
            assert_eq!(last.sequence, if port == Port::Iif { 0 } else { 3 });
            assert_eq!(last.operation, Operation::Uci(uci::Kind::Unblock));
            assert_eq!(last.raw.u16_at(16), 65535);
        });
        if port == Port::Iif {
            assert_eq!(c.poll(&s), Err(Unsupported::Port.into()));
            assert_eq!(
                c.submit_uci(&s, 2, command(), None),
                Err(Unsupported::Port.into())
            );
        } else {
            let ticket = c.submit_uci(&s, 2, command(), None).unwrap();
            assert_eq!(ticket.sequence(), 4);
            s.run(c.wait(&s)).unwrap();
        }
        c.stop(&s).unwrap();
    }
}

#[test]
fn split_dsp_interrupt_coalesces_auxiliary_and_response_bits() {
    let s = world(Port::Uci);
    let mut c = bring_up::<_, 2>(&s, s.mmio(), Port::Uci).unwrap();
    let top = c.irq_handle();
    assert_eq!(top.take_irq(), Ok(None));
    s.with_device(|m, _| {
        m.result(Outcome {
            status: 0x1234,
            opaque: [7; 16],
            ..Outcome::default()
        });
    });
    let ticket = c.submit_uci(&s, 9, command(), None).unwrap();
    s.advance(us(20));
    s.with_device(|m, _| m.auxiliary(0x12));
    let irq = top.take_irq().unwrap().unwrap();
    assert_eq!(irq.bits(), 0x13);
    assert!(c.on_irq(irq).unwrap());
    assert_eq!(top.take_irq(), Ok(None));
    assert_eq!(c.take_auxiliary(), 0x12);
    assert_eq!(c.take_auxiliary(), 0);
    let Event::Uci(got, r) = c.drain(&s).unwrap().unwrap() else {
        panic!()
    };
    assert_eq!(got, ticket);
    assert_eq!(r.code, 0x1234);
    assert_eq!(r.opaque, [7; 16]);
    assert_eq!(c.drain(&s), Ok(None));
    c.stop(&s).unwrap();
}

#[test]
fn rio_full_response_ring_pokes_firmware_and_recovers_lost_irq() {
    let s = world(Port::Vii);
    let mut policy = cfg(Port::Vii);
    policy.responses = 1;
    let mut c = open::<_, 3>(&s, s.mmio(), policy).unwrap();
    c.start(&s).unwrap();
    let top = c.irq_handle();
    s.with_device(|m, _| {
        m.inject(Faults {
            mute: true,
            ..Faults::default()
        });
    });
    for client in 0..3 {
        s.with_device(|m, _| {
            m.result(Outcome {
                cluster: 2,
                value: u64::from(client) + 44,
                ..Outcome::default()
            });
        });
        c.submit_vii(
            &s,
            client,
            vii::Command {
                code: 88,
                ..vii::Command::default()
            },
        )
        .unwrap();
    }
    s.advance(us(30));
    assert_eq!(top.take_irq(), Ok(None));
    for client in 0..3 {
        let Event::Vii(ticket, result) = s.run(c.wait(&s)).unwrap() else {
            panic!()
        };
        assert_eq!(ticket.client(), client);
        assert_eq!(result.value, u64::from(client) + 44);
        assert_eq!(result.cluster, 2);
    }
    s.with_device(|m, _| {
        assert_eq!(m.violation(), None);
        assert!(m.kicks() >= 6);
    });
    c.stop(&s).unwrap();
}

#[test]
fn failed_validation_does_not_publish_the_command() {
    let s = world(Port::Uci);
    let mut c = bring_up::<_, 1>(&s, s.mmio(), Port::Uci).unwrap();
    let too_large = Additional {
        runtime: &[0; 200],
        ..Additional::default()
    };
    assert_eq!(
        c.submit_uci(&s, 1, command(), Some(too_large)),
        Err(Invalid::Space.into())
    );
    let invalid = Additional {
        outputs: &[0; 5],
        ..Additional::default()
    };
    assert_eq!(
        c.submit_uci(&s, 1, command(), Some(invalid)),
        Err(Invalid::Command(gcip::Error::Size).into())
    );
    assert_eq!(s.with_device(|m, _| m.kicks()), 0);
    assert_eq!(c.outstanding(), 0);
    let ticket = c.submit_uci(&s, 1, command(), None).unwrap();
    assert_eq!(ticket.sequence(), 1);
    s.run(c.wait(&s)).unwrap();
    c.stop(&s).unwrap();
}

#[test]
fn wrong_client_does_not_release_the_real_owner() {
    let s = world(Port::Vii);
    let mut c = bring_up::<_, 2>(&s, s.mmio(), Port::Vii).unwrap();
    s.with_device(|m, _| {
        m.inject(Faults {
            client: true,
            ..Faults::default()
        });
    });
    let ticket = c.submit_vii(&s, 12, vii::Command::default()).unwrap();
    assert_eq!(s.run(c.wait(&s)), Err(Fault::Response.into()));
    assert_eq!(c.state(), State::Failed);
    assert!(c.owns(ticket));
    c.stop_after_reset(&s).unwrap();
    assert!(!c.owns(ticket));
    c.start(&s).unwrap();
    assert_ne!(
        ticket,
        c.submit_vii(&s, 12, vii::Command::default()).unwrap()
    );
    s.run(c.wait(&s)).unwrap();
    c.stop(&s).unwrap();
}

#[test]
fn malformed_and_rewound_device_cursors_are_terminal() {
    let s = world(Port::Vii);
    let mut c = bring_up::<_, 2>(&s, s.mmio(), Port::Vii).unwrap();
    s.with_device(|m, _| m.set(t::COMMAND_HEAD, 1));
    assert_eq!(c.free(&s), Err(Fault::Ring.into()));
    c.stop_after_reset(&s).unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, _| m.set(t::RESPONSE_TAIL, 4));
    assert_eq!(c.poll(&s), Err(Fault::Ring.into()));
    c.stop_after_reset(&s).unwrap();
    let s = world(Port::Uci);
    let mut c = bring_up::<_, 2>(&s, s.mmio(), Port::Uci).unwrap();
    c.submit_uci(&s, 9, command(), None).unwrap();
    s.advance(us(20));
    assert_eq!(c.free(&s), Ok(3));
    s.with_device(|m, _| m.set(d::DEVICE, 1));
    assert_eq!(c.free(&s), Err(Fault::Ring.into()));
    c.stop_after_reset(&s).unwrap();
}

#[test]
fn disappearance_and_stalled_client_keep_leases_until_external_reset() {
    let s = world(Port::Vii);
    let mut c = bring_up::<_, 2>(&s, s.mmio(), Port::Vii).unwrap();
    s.with_device(|m, _| {
        m.inject(Faults {
            stall: true,
            ..Faults::default()
        });
    });
    let ticket = c.submit_vii(&s, 1, vii::Command::default()).unwrap();
    assert!(matches!(s.run(c.wait(&s)), Err(Error::Timeout { .. })));
    assert!(c.owns(ticket));
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
    assert_eq!(c.stop_after_reset(&s), Err(Error::Gone));
    assert!(c.owns(ticket));
    c.quiesced(&s);
    assert!(!c.owns(ticket));
    assert_eq!(c.start(&s), Err(Error::Gone));
}

proptest! {
    #[test]
    fn user_completion_order_and_credit_invariants(ids in prop::collection::vec(0u32..16,1..=3),reverse in any::<bool>()){
        let s=world(Port::Vii);
        let mut c=bring_up::<_,3>(&s,s.mmio(),Port::Vii).unwrap();
        s.with_device(|m,_|m.inject(Faults{hold:true,..Faults::default()}));
        let mut submitted=ids.iter().map(|&id|c.submit_vii(&s,id,vii::Command::default()).unwrap()).collect::<Vec<_>>();
        s.advance(us(40));
        if reverse{submitted.reverse();}
        for (i,ticket)in submitted.into_iter().enumerate(){
            prop_assert!(s.with_device(|m,cx|m.release(cx,reverse)));
            let Event::Vii(done,_)=s.run(c.wait(&s)).unwrap()else{panic!()};
            prop_assert_eq!(done,ticket);
            prop_assert_eq!(c.outstanding(),ids.len()-1-i);
        }
        c.stop(&s).unwrap();
        prop_assert_eq!(s.with_device(|m,_|m.violation()),None);
    }
}
