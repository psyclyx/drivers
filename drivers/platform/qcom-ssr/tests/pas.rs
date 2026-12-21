//! Explicit integration boundary with the authenticated processor driver.
use hw::{DmaBuffer, time::ms};
use mdt::Segment;
use qcom_pas::{Buffers, Config, Controller as PasController, Ports, Signals, State, Stop};
use qcom_pas_model::{Firmware, Link, Model, Power};
use qcom_ssr::{Action, Controller, Demand, Node, User};
use scm::service::Pas;
use sim::{DMA_BASE, FlatRegs, Sim};
#[test]
fn restart_authenticated_remote() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let cfg = Config::processor(Pas(77));
    let mem = Buffers {
        image: sim.alloc(4096, 4096),
        metadata: sim.alloc(4096, 4096),
        assignment: None,
        extra: &mut [],
    };
    let firmware = Firmware::new(0, true, b"test", 60);
    let mut slots = [Segment::EMPTY];
    let plan = firmware.plan(mem.image.bus_addr().0, &mut slots);
    let mut pas = PasController::new(mem, cfg).unwrap();
    let mut ports = Ports {
        secure: &mut Model::new(&sim, cfg.pas, plan),
        power: &mut Power::default(),
        sideband: &mut Link::default(),
    };
    let mut table = [Node::new(b"remote", None, None, false)];
    let mut users = [User::new(0, false); 2];
    let mut c = Controller::with_users(&mut table, &[], &mut users).unwrap();
    sim.run_within(ms(100), async {
        for command in [
            Demand::Boot(0),
            Demand::Restart(0),
            Demand::Crash(0),
            Demand::Shutdown(0),
        ] {
            if command == Demand::Crash(0) {
                ports.sideband.events.push_back(Signals::WATCHDOG);
                assert!(pas.poll(&mut ports, &sim).await.is_err());
            }
            match command {
                Demand::Boot(_) => assert_eq!(c.vote(&sim, 0, true).unwrap(), Some(command)),
                Demand::Restart(_) | Demand::Crash(_) => {
                    assert_eq!(c.vote(&sim, 1, true).unwrap(), None);
                    assert_eq!(c.holders(0), Some(2));
                    c.begin(&sim, command).unwrap();
                }
                Demand::Shutdown(_) => {
                    assert_eq!(c.vote(&sim, 0, false).unwrap(), None);
                    assert_eq!(pas.state(), State::Running);
                    assert_eq!(c.vote(&sim, 1, false).unwrap(), Some(command));
                }
            }
            while let Some(t) = c.next(&sim).unwrap() {
                match t.action {
                    Action::Boot => {
                        *ports.sideband = Link::responding();
                        pas.boot(&mut ports, &sim, plan).await.unwrap();
                        pas.poll(&mut ports, &sim).await.unwrap();
                        assert_eq!(pas.state(), State::Running);
                    }
                    Action::Stop { force_stop } => {
                        let mode = if force_stop {
                            Stop::Graceful
                        } else {
                            Stop::Immediate
                        };
                        pas.shutdown(&mut ports, &sim, mode).await.unwrap();
                        assert_eq!(ports.sideband.outputs.len(), if force_stop { 2 } else { 0 });
                    }
                    Action::Dump | Action::Release => assert_eq!(pas.state(), State::Stopped),
                    Action::Local(_) => (),
                    _ => panic!(),
                }
                c.complete(t.ticket).unwrap();
            }
            assert_eq!(c.node(0).unwrap().online(), pas.state() == State::Running);
            assert_eq!(c.ready(0), pas.state() == State::Running);
        }
    })
    .unwrap();
    assert_eq!(ports.power.active, [false; 3]);
    assert!(pas.into_buffers().is_ok());
}

#[test]
fn cancelled_boot_and_lost_reclaim_keep_dma_pinned() {
    use hw::Fence;
    use probe::{DmaOp, Record};
    use qcom_pas::Operation;
    use qcom_pas_model::Injection;
    use scm::{Reply, memory::HLOS, service};

    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let cfg = Config {
        vm: Some(9),
        ..Config::processor(Pas(77))
    };
    let mem = Buffers {
        image: s.alloc(4096, 4096),
        metadata: s.alloc(4096, 4096),
        assignment: Some(s.alloc(192, 64)),
        extra: &mut [],
    };
    let image = mem.image.bus_addr();
    let firmware = Firmware::new(0, true, b"test", 60);
    let mut slots = [Segment::EMPTY];
    let plan = firmware.plan(image.0, &mut slots);
    let mut pas = PasController::new(mem, cfg).unwrap();
    let mut ports = Ports {
        secure: &mut Model::new(&s, cfg.pas, plan),
        power: &mut Power::default(),
        sideband: &mut Link::default(),
    };
    let mut table = [Node::new(b"remote", None, None, false)];
    let mut users = [User::new(0, false)];
    let mut c = Controller::with_users(&mut table, &[], &mut users).unwrap();
    c.vote(&s, 0, true).unwrap();
    let boot = loop {
        let task = c.next(&s).unwrap().unwrap();
        if task.action == Action::Boot {
            break task;
        }
        assert!(matches!(task.action, Action::Local(_)));
        c.complete(task.ticket).unwrap();
    };
    assert!(
        s.run_within(ms(3), pas.boot(&mut ports, &s, plan))
            .is_none()
    );
    assert_eq!(pas.state(), State::Starting);
    assert_eq!(ports.secure.owners, 1 << 9);
    assert!(!c.ready(0));
    assert_eq!(c.next(&s).unwrap(), Some(boot));
    c.abort(&s);
    assert!(c.complete(boot.ticket).is_err());
    assert!(c.next(&s).is_err());
    let transfers = || {
        s.records()
            .into_iter()
            .filter_map(|r| match r.record {
                Record::Dma(d) if d.base == image => Some(Ok((d.op, d.offset, d.len))),
                Record::Fence(f) => Some(Err(f)),
                _ => None,
            })
            .collect::<Vec<_>>()
    };
    assert!(
        transfers()
            .windows(2)
            .any(|v| v == [Ok((DmaOp::SyncForDevice, 0, 64)), Err(Fence::DmaWrite),])
    );
    s.clear_trace();
    ports.secure.inject(service::ASSIGN, Injection::Lost);
    assert!(
        s.run(pas.shutdown(&mut ports, &s, Stop::Immediate))
            .is_err()
    );
    assert_eq!(pas.uncertain(), Some(Operation::Reclaim));
    assert_eq!(pas.owners(), 1 << 9);
    assert_eq!(ports.secure.owners, 1 << HLOS);
    assert!(!transfers().iter().any(Result::is_ok));
    pas = pas.into_buffers().err().unwrap();
    assert!(c.next(&s).is_err());
    pas.resolve(Some(Reply::default())).unwrap();
    s.clear_trace();
    s.run(pas.shutdown(&mut ports, &s, Stop::Immediate))
        .unwrap();
    assert_eq!(
        transfers(),
        [Err(Fence::DmaRead), Ok((DmaOp::SyncForCpu, 0, 4096)),]
    );
    assert_eq!(ports.secure.assignments.len(), 3);
    assert_eq!(ports.power.active, [false; 3]);
    assert!(pas.into_buffers().is_ok());

    c.recover(&s, &[false]).unwrap();
    assert_eq!(c.holders(0), Some(0));
    assert!(!c.ready(0));
    assert_eq!(c.next(&s).unwrap(), None);
}
