//! Surviving processor receives GLINK cleanup and SSCTL service notifications.
use qcom_glink_model::fixture as glink;
use qcom_qrtr_model::fixture::{self as router, kind, sweep};
use qcom_ssr::{
    CleanupClient, Driven, Event, Outcome, Protocol, Request, Stage, Sysmon, Timeouts, wire,
};
use qcom_ssr_model::{Command, Model, Service};
use qmi::ssctl;
#[test]
fn cleanup_and_removal() {
    let count = sweep(&async |s, plan| {
        let mut model = Model::new(Service::Cleanup);
        s.with_device(|link, _| {
            link.peer.respond_with(move |_, raw| {
                model.process(raw).unwrap();
                assert_eq!(model.requests, [Command::Cleanup(b"remote".to_vec(), 1)]);
                model.queue.pop_front()
            });
        });
        glink::exercise(s, plan, wire::CHANNEL, async |port| {
            let mut client = CleanupClient::new(Timeouts::LINUX.cleanup);
            client.execute(port, s, b"remote").await.map_err(kind)
        })
        .await
    });
    println!("GLINK {count} accesses");
    assert!(count > 20);
}
#[test]
fn ssctl_and_removal() {
    let count = sweep(&async |s, plan| {
        let mut model = Model::new(Service::Ssctl);
        model.reason = Some(b"failure".to_vec());
        let service = qrtr::Service::qmi(ssctl::SERVICE, ssctl::VERSION, 3).unwrap();
        router::exercise(
            s,
            plan,
            service,
            move |bytes| {
                model.process(bytes).unwrap();
                model.queue.pop_front()
            },
            async |port| {
                let mut monitor = Sysmon::new(Protocol::Confirmed, Timeouts::LINUX).unwrap();
                let event = Event {
                    name: b"remote",
                    stage: Stage::BeforeShutdown,
                    driven: Some(Driven::Forced),
                };
                monitor
                    .execute(port, s, Request::Event(event))
                    .await
                    .map_err(kind)?;
                let Outcome::Failure(Some(reason)) = monitor
                    .execute(port, s, Request::FailureReason)
                    .await
                    .map_err(kind)?
                else {
                    panic!()
                };
                assert_eq!(reason.bytes(), b"failure");
                monitor.begin(s, Request::Shutdown).unwrap();
                monitor.step(port, s).map_err(kind)?;
                assert!(monitor.acknowledge());
                monitor.finish(port, s).await.map_err(kind)?;
                Ok(())
            },
        )
        .await
    });
    println!("QRTR {count} accesses");
    assert!(count > 40);
}

#[test]
fn crash_reason_is_bounded_to_the_smem_lease() {
    use hw::{Fence, time::ms};
    use probe::{DmaOp, Faulty, Record, Removal, audit};
    use qcom_smem::{Config, Controller, Error, Target, regs::TCSR};
    use qcom_smem_model::{Model as Mutex, firmware};
    use qcom_ssr::{FAILURE_BYTES, snapshot};
    use sim::{DMA_BASE, Sim};

    fn session(plan: &Removal) -> Result<(), Error> {
        let s = Sim::new(Mutex::default(), DMA_BASE);
        let m = Faulty::new(s.mmio(), plan);
        let mut c = Controller::new(m, s.alloc(16384, 4096), Config::APPS)?;
        let offset = s.with_bus(|bus| {
            let b = bus.region_mut(DMA_BASE);
            let part = firmware::partitioned(b, &[2], 640)[1];
            firmware::uncached(b, part, 77, &[0x6b; 313], 16)
        });
        s.run_within(ms(1000), async {
            c.start(&s).await?;
            let item = c.get(&s, Target::Private(2), 77).await?.unwrap();
            assert_eq!(item.offset(), offset);
            let mut bytes = [0; FAILURE_BYTES];
            let start = s.records().len();
            let value = snapshot(&s, &c.view(item)?, &mut bytes).unwrap();
            assert_eq!(value, [0x6b; FAILURE_BYTES - 1]);
            let trace = s.records();
            assert_eq!(audit::fences(&trace, TCSR).count(), 0);
            assert_eq!(audit::sync(&trace, TCSR).count(), 0);
            let accesses = trace[start..]
                .iter()
                .map(|r| match r.record {
                    Record::Dma(d) => {
                        assert_eq!(d.base, DMA_BASE);
                        Ok((d.op, d.offset, d.len))
                    }
                    Record::Fence(f) => Err(f),
                    other => panic!("unexpected operation {other:?}"),
                })
                .collect::<Vec<_>>();
            assert_eq!(
                accesses,
                [
                    Ok((DmaOp::SyncForCpu, offset, FAILURE_BYTES)),
                    Err(Fence::DmaRead),
                    Ok((DmaOp::Read, offset, FAILURE_BYTES)),
                ]
            );
            c.stop(&s);
            assert!(c.view(item).is_err());
            Ok(())
        })
        .expect("bounded TCSR acquisition")
    }

    let plan = Removal::after(u64::MAX);
    session(&plan).unwrap();
    assert!(plan.accesses() > 2);
    println!("SMEM reason {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removed = Removal::after(k);
        match session(&removed) {
            Ok(()) => assert_eq!(removed.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
