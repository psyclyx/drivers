//! Bring-up scenarios: the handshake, Connect, property bring-up, identify,
//! queue negotiation, I/O queue Connect and shutdown against the target
//! model, and their failure modes.

mod common;

use common::*;
use hw::Kind;
use nvme_spec::Status;
use nvme_spec::fabrics::{self, Connect, PropertyGet, PropertySet, fctype};
use nvme_spec::property::{self as prop, CSTS_SHST_COMPLETE, Cc, Csts};
use nvme_spec::sgl::{SglDescriptor, SglType, subtype};
use nvme_tcp::ctrl::{Escalation, State, escalation};
use nvme_tcp::error::{Error, Fault, Invalid, Unsupported, Wait};
use nvme_tcp::queue::Queue;
use nvme_tcp::wire::Digests;
use nvme_tcp_model::{Fault as TFault, ModelConfig, Target};

#[test]
fn full_bring_up_matches_linux_sequence() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let (id, n) = bring_up(&sim, &mut ctrl, 4);
    assert_eq!(ctrl.state(), State::Live);
    assert_eq!(n, 4);
    assert_eq!(id.cntlid, ctrl.cntlid());
    assert_eq!(id.ioccsz, (64 + 4096) / 16);
    assert_eq!(
        nvme_spec::identify::trim_ascii(&id.mn),
        b"halos-nvme-tcp-model"
    );

    let cmds = sim.with_device(|t, _| t.commands().to_vec());
    // nvmf_connect_admin_queue(): qid 0, SQSIZE = NVME_AQ_DEPTH - 1,
    // KATO = 5 s in ms; data in the capsule.
    let (q, connect) = cmds[0];
    let c = Connect::decode(&connect).expect("first command is Connect");
    assert_eq!((q, c.qid, c.sqsize, c.kato_ms), (0, 0, 31, 5000));
    let sgl = SglDescriptor::from_bytes(connect.dptr());
    assert_eq!(
        (sgl.kind, sgl.subtype, sgl.addr, sgl.length),
        (SglType::DataBlock, subtype::OFFSET, 0, 1024)
    );
    assert!(connect.uses_sgl());

    // nvme_enable_ctrl(): CAP, (VS), CC write, CAP again, CC.EN, CSTS polls.
    let props: Vec<String> = cmds[1..]
        .iter()
        .take_while(|(_, s)| fabrics::fctype_of(s).is_some())
        .map(|(_, s)| match fabrics::fctype_of(s).unwrap() {
            fctype::PROPERTY_GET => format!("get {:#x}", PropertyGet::decode(s).unwrap().offset),
            fctype::PROPERTY_SET => {
                let p = PropertySet::decode(s).unwrap();
                format!("set {:#x}={:#x}", p.offset, p.value)
            }
            t => format!("fctype {t}"),
        })
        .collect();
    assert_eq!(
        props[..5],
        [
            "get 0x0",
            "get 0x8",
            "set 0x14=0x460000",
            "get 0x0",
            "set 0x14=0x460001"
        ]
    );
    assert!(props[5..].iter().all(|p| p == "get 0x1c"), "{props:?}");
    assert!(props.len() > 5, "CSTS polled at least once");
    let cc = sim.with_device(|t, _| t.cc(0)).unwrap();
    assert!(cc.is_set(Cc::EN));

    // The waits are labelled and end Ready.
    let events = sim.events();
    assert!(
        events.iter().any(|e| e.contains("wait IcResp ready")),
        "{events:?}"
    );
    assert!(
        events.iter().any(|e| e.contains("wait Ready ready")),
        "{events:?}"
    );
    assert!(
        events
            .iter()
            .any(|e| e.contains("New -> Connected (Reset)")),
        "{events:?}"
    );
}

#[test]
fn io_queues_connect_with_the_controller_id() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 2);
    let q1 = io_queue(&sim, &ctrl, 1);
    let q2 = io_queue(&sim, &ctrl, 2);
    assert!(q1.is_established() && q2.is_established());
    let connects: Vec<Connect> = sim.with_device(|t, _| {
        t.commands()
            .iter()
            .filter_map(|(_, s)| Connect::decode(s))
            .collect()
    });
    assert_eq!(connects.len(), 3);
    // nvmf_connect_io_queue(): sqsize = queue_size - 1 (128 clamped by
    // MAXCMD 128 and MQES 127 + 1), no KATO.
    assert_eq!(
        (connects[1].qid, connects[1].sqsize, connects[1].kato_ms),
        (1, 127, 0)
    );
    assert_eq!(connects[2].qid, 2);
    // A third queue was not granted: the target refuses its Connect.
    let mut q3: IoQ = Queue::new(Target::connect(&sim), ctrl.io_queue_params(3).unwrap());
    let r = sim.run(ctrl.connect_io_queue(&sim, &mut q3));
    match r {
        Err(Error::Device(Fault::Connect {
            qid: 3,
            status,
            info,
        })) => {
            assert_eq!(status, Status::CONNECT_INVALID_PARAM.with_dnr());
            assert_eq!(
                fabrics::InvalidParam::from_result(info),
                fabrics::InvalidParam::Sqe { offset: 42 }
            );
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn digests_on_bring_up_and_identify() {
    let m = ModelConfig::default();
    let cfg = nvme_tcp::Config {
        digests: Digests::BOTH,
        ..config_for(&m)
    };
    let (sim, mut ctrl) = world_with(m, cfg);
    let (id, _) = bring_up(&sim, &mut ctrl, 1);
    assert_eq!(id.cntlid, 1);
    let q = io_queue(&sim, &ctrl, 1);
    assert_eq!(q.params().digests, Digests::BOTH);
}

#[test]
fn shutdown_waits_for_shst() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    sim.run(ctrl.shutdown(&sim)).expect("shutdown");
    assert_eq!(ctrl.state(), State::ShutDown);
    let cc = sim.with_device(|t, _| t.cc(0)).unwrap();
    assert_eq!(cc.get(Cc::SHN), prop::CC_SHN_NORMAL);
    let csts = sim.run(ctrl.property_get(&sim, prop::offset::CSTS));
    assert!(matches!(
        csts,
        Err(Error::Invalid(Invalid::NotReady { .. }))
    ));
    let _ = (CSTS_SHST_COMPLETE, Csts(0));
}

#[test]
fn controller_never_ready_times_out() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|t, _| t.inject(TFault::NeverReady));
    sim.run(ctrl.connect(&sim)).expect("connect");
    let r = sim.run(ctrl.enable(&sim));
    match r {
        Err(Error::Timeout {
            waiting_for,
            timeout,
        }) => {
            assert_eq!(waiting_for, Wait::Ready);
            assert_eq!(timeout.after, core::time::Duration::from_secs(10));
            assert_eq!(timeout.last, Some(0));
        }
        other => panic!("{other:?}"),
    }
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn fatal_status_is_reported() {
    let (sim, mut ctrl) = world(ModelConfig {
        cap_to: 1,
        ..ModelConfig::default()
    });
    sim.with_device(|t, _| t.inject(TFault::Fatal));
    sim.run(ctrl.connect(&sim)).expect("connect");
    let r = sim.run(ctrl.enable(&sim));
    assert!(
        matches!(r, Err(Error::Device(Fault::Fatal { csts: 2 }))),
        "{r:?}"
    );
}

#[test]
fn connect_refused_with_dnr_is_removal() {
    let m = ModelConfig::default();
    let mut cfg = config_for(&m);
    cfg.subsys_nqn = nvme_spec::fabrics::Nqn::new(b"nqn.2024-12.io.pure:other").unwrap();
    let (sim, mut ctrl) = world_with(m, cfg);
    let r = sim.run(ctrl.connect(&sim));
    let e = r.unwrap_err();
    match e {
        Error::Device(Fault::Connect {
            qid: 0,
            status,
            info,
        }) => {
            assert_eq!(status.fabrics_name(), Some("connect invalid parameters"));
            assert_eq!(
                fabrics::InvalidParam::from_result(info),
                fabrics::InvalidParam::Data { offset: 256 }
            );
        }
        other => panic!("{other:?}"),
    }
    assert_eq!(escalation(&e, 0, ctrl.config()), Escalation::Remove);
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn icresp_mismatches_are_unsupported() {
    for (fault, want) in [
        (TFault::Cpda, Unsupported::Cpda(1)),
        (
            TFault::FlipDigests,
            Unsupported::Digests {
                header: true,
                data: true,
            },
        ),
    ] {
        let (sim, mut ctrl) = world(ModelConfig::default());
        sim.with_device(|t, _| t.inject(fault));
        let r = sim.run(ctrl.connect(&sim));
        assert_eq!(r, Err(Error::Unsupported(want)));
        assert_eq!(ctrl.state(), State::Failed);
    }
    let (sim, mut ctrl) = world(ModelConfig {
        maxh2cdata: 1000,
        ..ModelConfig::default()
    });
    assert_eq!(
        sim.run(ctrl.connect(&sim)),
        Err(Error::Unsupported(Unsupported::MaxH2cData(1000)))
    );
}

#[test]
fn authentication_is_unsupported() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|t, _| t.inject(TFault::AuthRequired));
    assert_eq!(
        sim.run(ctrl.connect(&sim)),
        Err(Error::Unsupported(Unsupported::Authentication { qid: 0 }))
    );
}

#[test]
fn closed_connection_is_gone() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|t, _| t.close(0));
    let r = sim.run(ctrl.connect(&sim));
    assert_eq!(r.unwrap_err().kind(), Kind::Gone);
}

#[test]
fn small_controller_queue_limits_the_slots() {
    let (sim, mut ctrl) = world(ModelConfig {
        maxcmd: 4,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl, 1);
    assert_eq!(ctrl.io_sqsize(), 3);
    let mut q = io_queue(&sim, &ctrl, 1);
    for _ in 0..4 {
        q.submit(nvme_spec::nvm::flush(1), nvme_tcp::Data::None)
            .unwrap();
    }
    assert_eq!(
        q.submit(nvme_spec::nvm::flush(1), nvme_tcp::Data::None),
        Err(Error::Invalid(Invalid::QueueFull))
    );
}

#[test]
fn admin_before_connect_is_refused() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut buf = vec![0u8; 4096];
    let r = sim.run(ctrl.identify_controller(&sim, &mut buf));
    assert!(matches!(
        r,
        Err(Error::Invalid(Invalid::NotReady { state: State::New }))
    ));
    assert_eq!(
        ctrl.submit_admin(nvme_spec::Sqe::new(0x18), nvme_tcp::Data::None),
        Err(Error::Invalid(Invalid::NotReady { state: State::New }))
    );
}

#[test]
fn control_futures_are_send() {
    use hw::NopHal;
    use hw::testing::assert_send;
    use nvme_tcp::stream::{Stream, StreamError};

    /// A stream with nothing behind it; `Send` like a socket.
    struct Null;
    impl Stream for Null {
        fn read(&mut self, _: &mut [u8]) -> Result<usize, StreamError> {
            Err(StreamError::WouldBlock)
        }
        fn write(&mut self, b: &[u8]) -> Result<usize, StreamError> {
            Ok(b.len())
        }
    }

    let hal = NopHal::new();
    let m = ModelConfig::default();
    let mut ctrl: nvme_tcp::Controller<Null, 32> = nvme_tcp::Controller::new(Null, config_for(&m));
    {
        let f = ctrl.connect(&hal);
        assert_send(&f);
        eprintln!("connect future: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let f = ctrl.enable(&hal);
        assert_send(&f);
        eprintln!("enable future: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let mut buf = [0u8; 4096];
        let f = ctrl.identify_controller(&hal, &mut buf);
        assert_send(&f);
        eprintln!(
            "identify_controller future: {} bytes",
            core::mem::size_of_val(&f)
        );
    }
    {
        let f = ctrl.set_io_queue_count(&hal, 4);
        assert_send(&f);
        eprintln!(
            "set_io_queue_count future: {} bytes",
            core::mem::size_of_val(&f)
        );
    }
    {
        let f = ctrl.shutdown(&hal);
        assert_send(&f);
        eprintln!("shutdown future: {} bytes", core::mem::size_of_val(&f));
    }
    let mut q: Queue<Null, 64> = Queue::new(
        Null,
        nvme_tcp::QueueParams {
            qid: 1,
            digests: Digests::NONE,
            inline_max: 4096,
        },
    );
    let f = ctrl.connect_io_queue(&hal, &mut q);
    assert_send(&f);
    eprintln!(
        "connect_io_queue future: {} bytes",
        core::mem::size_of_val(&f)
    );
    eprintln!(
        "Controller<_, 32>: {} bytes, Queue<_, 64>: {} bytes",
        core::mem::size_of::<nvme_tcp::Controller<Null, 32>>(),
        core::mem::size_of::<Queue<Null, 64>>()
    );
}
