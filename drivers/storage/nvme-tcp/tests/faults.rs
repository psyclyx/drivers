//! Fault scenarios: what the target can do wrong, what Linux does about
//! it, and the reconnect path.

mod common;

use core::time::Duration;

use common::*;
use hw::time::ms;
use nvme_spec::Status;
use nvme_spec::admin::{AsyncEvent, aer_notice, aer_type, opcode as admin_op};
use nvme_spec::nvm::{ReadWrite, flush};
use nvme_tcp::Data;
use nvme_tcp::ctrl::{Escalation, State, escalation};
use nvme_tcp::error::{Error, Fault, Wait};
use nvme_tcp::queue::{NoData, Queue};
use nvme_tcp::wire::Digests;
use nvme_tcp::wire::pdu::fes;
use nvme_tcp_model::{Fault as TFault, ModelConfig, Target};

fn up(m: ModelConfig, digests: Digests) -> (S, Ctrl, IoQ) {
    let cfg = nvme_tcp::Config {
        digests,
        ..config_for(&m)
    };
    let (sim, mut ctrl) = world_with(m, cfg);
    bring_up(&sim, &mut ctrl, 1);
    let q = io_queue(&sim, &ctrl, 1);
    (sim, ctrl, q)
}

fn read(q: &mut IoQ, p: &mut Bufs, slba: u64, len: usize) -> u16 {
    let cid = q
        .submit(
            ReadWrite::new(1, slba, (len / 512) as u32).read().unwrap(),
            Data::FromController(len as u32),
        )
        .unwrap();
    p.inn.insert(cid, vec![0; len]);
    cid
}

#[test]
fn header_digest_error_fails_the_queue() {
    let (sim, ctrl, mut q) = up(ModelConfig::default(), Digests::BOTH);
    sim.with_device(|t, _| t.inject(TFault::HeaderDigest { qid: 1 }));
    let mut p = Bufs::default();
    read(&mut q, &mut p, 0, 512);
    let e = drive(&sim, &mut q, &mut p, 1).unwrap_err();
    assert!(
        matches!(e, Error::Device(Fault::HeaderDigest { .. })),
        "{e:?}"
    );
    // Every later call reports the same failure until a reconnect.
    assert_eq!(q.poll(&mut p), Err(e));
    assert_eq!(q.submit(flush(1), Data::None), Err(e));
    assert_eq!(
        escalation(&e, 0, ctrl.config()),
        Escalation::Reconnect {
            after: fast().reconnect_delay
        }
    );
}

#[test]
fn data_digest_error_fails_only_the_command() {
    let (sim, _ctrl, mut q) = up(ModelConfig::default(), Digests::BOTH);
    sim.with_device(|t, _| t.inject(TFault::DataDigest { qid: 1 }));
    let mut p = Bufs::default();
    let cid = read(&mut q, &mut p, 0, 2048);
    let c = drive(&sim, &mut q, &mut p, 1).unwrap();
    // linux: nvme_tcp_recv_ddgst(): req->status = NVME_SC_DATA_XFER_ERROR
    assert_eq!((c[0].cid, c[0].status), (cid, Status::DATA_XFER_ERROR));
    read(&mut q, &mut p, 0, 2048);
    let c = drive(&sim, &mut q, &mut p, 1).unwrap();
    assert!(c[0].status.is_success());
}

#[test]
fn termination_request_is_reported() {
    let (sim, _ctrl, mut q) = up(ModelConfig::default(), Digests::BOTH);
    sim.with_device(|t, _| {
        t.inject(TFault::Terminate {
            qid: 1,
            fes: fes::PDU_SEQ_ERR,
        });
    });
    let mut p = Bufs::default();
    q.submit(flush(1), Data::None).unwrap();
    let e = drive(&sim, &mut q, &mut p, 1).unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::Terminated {
            fes: fes::PDU_SEQ_ERR,
            fei: 0
        })
    );
    assert_eq!(fes::name(fes::PDU_SEQ_ERR), "PDU Sequence Error");
}

#[test]
fn unknown_command_id_fails_the_queue() {
    let (sim, _ctrl, mut q) = up(ModelConfig::default(), Digests::NONE);
    sim.with_device(|t, _| t.inject(TFault::BadCid { qid: 1 }));
    let mut p = Bufs::default();
    let cid = q.submit(flush(1), Data::None).unwrap();
    let e = drive(&sim, &mut q, &mut p, 1).unwrap_err();
    assert_eq!(e, Error::Device(Fault::BadCid(cid ^ 0x0800)));
}

#[test]
fn short_read_is_a_protocol_error() {
    let (sim, _ctrl, mut q) = up(ModelConfig::default(), Digests::NONE);
    sim.with_device(|t, _| t.inject(TFault::ShortRead { qid: 1 }));
    let mut p = Bufs::default();
    let cid = read(&mut q, &mut p, 0, 4096);
    let e = drive(&sim, &mut q, &mut p, 1).unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::ShortRead {
            cid,
            got: 2048,
            want: 4096
        })
    );
}

#[test]
fn failed_admin_command_keeps_the_controller() {
    let (sim, mut ctrl, _q) = up(ModelConfig::default(), Digests::NONE);
    sim.with_device(|t, _| {
        t.inject(TFault::Status {
            qid: 0,
            opcode: admin_op::IDENTIFY,
            status: Status::INTERNAL,
        });
    });
    let mut buf = vec![0u8; 4096];
    let e = sim
        .run(ctrl.identify_namespace(&sim, 1, &mut buf))
        .unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::Command {
            opcode: admin_op::IDENTIFY,
            status: Status::INTERNAL
        })
    );
    assert_eq!(escalation(&e, 0, ctrl.config()), Escalation::None);
    assert_eq!(ctrl.state(), State::Live);
    let ns = sim.run(ctrl.identify_namespace(&sim, 1, &mut buf)).unwrap();
    assert_eq!(ns.block_size(), Some(512));
    assert_eq!(ns.size_bytes(), 2048 * 512);
}

#[test]
fn silent_admin_queue_times_out_and_fails() {
    let (sim, mut ctrl, _q) = up(ModelConfig::default(), Digests::NONE);
    sim.with_device(|t, _| t.inject(TFault::Silence { qid: 0 }));
    let mut buf = vec![0u8; 4096];
    let e = sim
        .run(ctrl.identify_namespace(&sim, 1, &mut buf))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::AdminCompletion { opcode: 0x06 },
                ..
            }
        ),
        "{e:?}"
    );
    assert_eq!(ctrl.state(), State::Failed);
    assert!(matches!(
        escalation(&e, 3, ctrl.config()),
        Escalation::Reconnect { .. }
    ));
}

#[test]
fn keep_alive_runs_at_half_kato() {
    let (sim, mut ctrl, _q) = up(ModelConfig::default(), Digests::NONE);
    assert_eq!(sim.with_device(|t, _| t.kato_ms(0)), Some(5000));
    let start = sim.now();
    // Armed when identify finished, a moment ago.
    let mut next = ctrl.keep_alive(start).unwrap().expect("armed");
    assert!(next > start && next - start <= ms(2500));
    for _ in 0..4 {
        sim.advance_to(next);
        next = ctrl.keep_alive(sim.now()).unwrap().unwrap();
        // nvme_keep_alive_work_period(): KATO / 2.
        assert_eq!(next - sim.now(), ms(2500));
        // It goes out with the next poll_admin; the completion comes back
        // through poll_admin too, which keeps it.
        assert_eq!(ctrl.poll_admin(&mut NoData), Ok(None));
        sim.advance(ms(1));
        assert_eq!(ctrl.poll_admin(&mut NoData), Ok(None));
    }
    assert_eq!(sim.with_device(|t, _| t.keep_alives()), 4);
}

#[test]
fn traffic_based_keep_alive_is_postponed_by_completions() {
    let (sim, mut ctrl, _q) = up(
        ModelConfig {
            tbkas: true,
            ..ModelConfig::default()
        },
        Digests::NONE,
    );
    let start = sim.now();
    let next = ctrl.keep_alive(start).unwrap().unwrap();
    assert!(
        next > start && next - start <= ms(1250),
        "KATO / 4 with TBKAS"
    );
    // An admin completion before the deadline postpones the Keep Alive.
    sim.run(ctrl.set_io_queue_count(&sim, 1)).unwrap();
    sim.advance_to(next);
    ctrl.keep_alive(sim.now()).unwrap();
    assert_eq!(sim.with_device(|t, _| t.keep_alives()), 0);
    sim.advance(ms(1250));
    ctrl.keep_alive(sim.now()).unwrap();
    sim.advance(ms(1));
    ctrl.poll_admin(&mut NoData).unwrap();
    assert_eq!(sim.with_device(|t, _| t.keep_alives()), 1);
}

#[test]
fn unanswered_keep_alive_is_a_timeout() {
    let (sim, mut ctrl, _q) = up(ModelConfig::default(), Digests::NONE);
    sim.with_device(|t, _| t.inject(TFault::Silence { qid: 0 }));
    let next = ctrl.keep_alive(sim.now()).unwrap().unwrap();
    sim.advance_to(next);
    // Sent now; it goes out with the next poll_admin and is never answered.
    let sent = sim.now();
    let mut t = ctrl.keep_alive(sent).unwrap().unwrap();
    let e = loop {
        sim.advance_to(t);
        ctrl.poll_admin(&mut NoData).unwrap();
        match ctrl.keep_alive(sim.now()) {
            Ok(n) => t = n.unwrap(),
            Err(e) => break e,
        }
    };
    assert_eq!(sim.now() - sent, ms(5000), "the whole KATO");
    assert_eq!(e, Error::Device(Fault::KeepAlive));
    assert!(matches!(
        escalation(&e, 0, ctrl.config()),
        Escalation::Reconnect { .. }
    ));
}

#[test]
fn asynchronous_events_are_kept_by_poll_admin() {
    let (sim, mut ctrl, _q) = up(ModelConfig::default(), Digests::NONE);
    sim.run(ctrl.configure_async_events(&sim)).unwrap();
    // The AER goes out with the next poll.
    assert_eq!(ctrl.poll_admin(&mut NoData), Ok(None));
    assert_eq!(ctrl.submit_aer(), Ok(false), "one is outstanding");
    let dw0 = AsyncEvent::to_result(aer_type::NOTICE, aer_notice::NS_CHANGED, 4);
    assert!(sim.with_device(|t, _| t.raise_event(0, dw0)));
    sim.advance(ms(1));
    assert_eq!(ctrl.poll_admin(&mut NoData), Ok(None));
    let ev = ctrl.take_event().expect("event");
    assert_eq!(
        (ev.event_type, ev.info, ev.log_page),
        (aer_type::NOTICE, aer_notice::NS_CHANGED, 4)
    );
    assert!(ev.should_resubmit());
    assert_eq!(ctrl.submit_aer(), Ok(true));
}

#[test]
fn lost_connection_then_reconnect() {
    let (sim, mut ctrl, mut q) = up(ModelConfig::default(), Digests::NONE);
    let mut p = Bufs::default();
    let pending = read(&mut q, &mut p, 0, 512);
    // The network goes away: every connection closes.
    sim.with_device(|t, _| t.vanish());
    let e = drive(&sim, &mut q, &mut p, 1).unwrap_err();
    assert_eq!(e, Error::Gone);
    let Escalation::Reconnect { after } = escalation(&e, 0, ctrl.config()) else {
        panic!("Gone reconnects");
    };
    sim.advance(after);

    // A fresh target process on the same storage would be a new Target;
    // here the old one comes back with new connections.
    let sim2 = sim::Sim::new(Target::new(ModelConfig::default()), sim::DMA_BASE);
    let _old = ctrl.reconnect(&sim2, Target::connect(&sim2));
    assert_eq!(ctrl.state(), State::New);
    sim2.run(ctrl.connect(&sim2)).unwrap();
    sim2.run(ctrl.enable(&sim2)).unwrap();
    let mut buf = vec![0u8; 4096];
    sim2.run(ctrl.identify_controller(&sim2, &mut buf)).unwrap();
    sim2.run(ctrl.set_io_queue_count(&sim2, 1)).unwrap();
    let (_old, aborted) = q.reconnect(Target::connect(&sim2));
    assert_eq!(aborted.collect::<Vec<_>>(), [pending]);
    sim2.run(ctrl.connect_io_queue(&sim2, &mut q)).unwrap();
    let cid = q
        .submit(
            ReadWrite::new(1, 0, 1).read().unwrap(),
            Data::FromController(512),
        )
        .unwrap();
    p.inn.insert(cid, vec![1; 512]);
    let end = sim2.now() + Duration::from_millis(10);
    loop {
        if let Some(c) = q.poll(&mut p).unwrap() {
            assert_eq!(c.cid, cid);
            break;
        }
        assert!(sim2.now() < end);
        sim2.advance(ms(1));
    }
    assert_eq!(p.inn[&cid], vec![0; 512]);
    let _ = Queue::<nvme_tcp_model::TargetStream, 4>::new;
}
