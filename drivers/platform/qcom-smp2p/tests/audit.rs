//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_ipcc::{Config as Protocol, Controller as Ipcc, regs::IPCC};
use qcom_smem::{Config as MemoryConfig, Controller as Smem, Target};
use qcom_smp2p::{
    Controller, Edges, Entry, Error, Name,
    sleep::{Config, SleepState},
    smq::{Queue, Receive, SendResult, Slot},
};
use qcom_smp2p_model::fixture::{LEN, ROUTE, fast};
use qcom_smp2p_model::{Model, Peer, firmware};
use sim::{DMA_BASE, Sim};
fn bus(e: impl core::fmt::Debug, kind: hw::Kind) -> Error {
    if kind == hw::Kind::Gone {
        Error::Gone
    } else {
        panic!("{e:?}")
    }
}

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut memory = Smem::new(&m, s.alloc(LEN, 4096), MemoryConfig::APPS).unwrap();
            s.with_bus(|b| firmware::partitioned(b.region_mut(DMA_BASE), &[2], 512));
            memory.start(&s).await.map_err(|e| bus(e, e.kind()))?;
            let mut ipcc = Ipcc::new(&m, Protocol::MPROC).unwrap();
            ipcc.start(&s).map_err(|e| bus(e, e.kind()))?;
            ipcc.enable(ROUTE, true).map_err(|e| bus(e, e.kind()))?;
            let mut controller = Controller::new(ipcc.doorbell(ROUTE).unwrap(), fast())?;
            let cfg = Config::linux(1);
            let input = controller.watch(Name::new(b"b")?, cfg.edges(Edges::default()))?;
            let mut pm = SleepState::new(input, 0, cfg)?;
            controller
                .start(
                    &s,
                    &mut memory,
                    &[Entry::new(b"a", 0)?, Entry::new(b"data", 0)?],
                )
                .await?;
            pm.start(&controller, &s, memory.memory().unwrap())?;
            assert!(pm.prepare(&mut controller, &s, memory.memory().unwrap())?);
            let item = memory
                .ensure(&s, Target::Remote(2), 40, 340)
                .await
                .map_err(|e| bus(e, e.kind()))?;
            let mut peer = Peer::new(item, 2, 0);
            peer.set("b", 1);
            s.with_device(|d, cx| {
                peer.publish(cx.bus());
                d.raise(ROUTE);
            });
            let irq = ipcc.irq_handle().unwrap();
            assert_eq!(irq.take_irq().map_err(|e| bus(e, e.kind()))?, Some(ROUTE));
            controller.connect(&s, &mut memory).await?;
            assert!(pm.resume(&mut controller, &s, memory.memory().unwrap())?);
            controller.update(&s, memory.memory().unwrap(), 0, 2, 2)?;
            pm.stop(&controller, &s, memory.memory().unwrap())?;
            let item = memory
                .ensure(&s, Target::Global, 470, 2048)
                .await
                .map_err(|e| bus(e, e.kind()))?;
            let endpoint = qcom_smp2p_model::smq::Endpoint::new(item);
            s.with_bus(|b| endpoint.offer(b, 1));
            let mut slots = [Slot::EMPTY; 7];
            let mem = memory.memory().unwrap();
            let mut q = Queue::open(&controller, &s, mem, 1, item, &mut slots)?;
            assert_eq!(q.send(&controller, &s, mem, &[4; 135])?, SendResult::Sent);
            s.with_bus(|b| {
                let (first, frame) = endpoint.take(b).unwrap();
                assert_eq!(&frame[..135], &[4; 135]);
                endpoint.release(b, first);
                endpoint.post(b, 1, &[6; 128]);
            });
            let mut rx = [0; 128];
            assert_eq!(
                q.receive(&controller, &s, mem, &mut rx)?,
                Receive::Message(128)
            );
            assert_eq!(rx, [6; 128]);
            assert_eq!(q.send(&controller, &s, mem, &[5])?, SendResult::Sent);
            q.close(&s, mem)?;
            controller.stop(&s, memory.memory().unwrap())?;
            ipcc.stop(&s).map_err(|e| bus(e, e.kind()))?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, IPCC).count(), 0);
    assert_eq!(audit::sync(&trace, IPCC).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
