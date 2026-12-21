//! Real QRTR service lookup and a listener ACK under surprise removal.
mod common;
use common::{SERVICE, domain, fast, listener, registry, world};
use hw::{Kind, time::ms};
use qcom_pdr::{Domain, Error, Event, Locator, Lookup, Receipt, Request, ServiceState};
use qcom_pdr_model::{Model, ModelConfig, Service, indication};
use qcom_qrtr_model::fixture::{self, kind, sweep};
use qmi::servreg::{self, notify};
#[test]
fn registry_service() {
    let total = sweep(&async |s, plan| {
        let mut server = registry(6, 2);
        let target = qrtr::Service::qmi(
            servreg::locator::SERVICE,
            servreg::VERSION,
            servreg::locator::APPS,
        )
        .unwrap();
        fixture::exercise(
            s,
            plan,
            target,
            move |bytes| {
                server.process(bytes).unwrap();
                server.queue.pop_front()
            },
            async |port| {
                let mut records = [Domain::EMPTY; 8];
                let mut client = Locator::new(
                    [0; servreg::locator::MAX_QUERY],
                    [0; 512],
                    &mut records,
                    fast().lookup,
                )
                .unwrap();
                client.start(s).unwrap();
                let entries = client.lookup(port, s, SERVICE).await.map_err(kind)?;
                assert_eq!(entries.len(), 6);
                assert_eq!(entries[5].instance, 6);
                client.stop(s).map_err(kind)
            },
        )
        .await
    });
    println!("locator QRTR {total}");
    assert!(total > 40);
}
#[test]
fn separate_indication_ack() {
    let total = sweep(&async |s, plan| {
        let mut server = Model::listener(domain());
        let target =
            qrtr::Service::qmi(notify::SERVICE, servreg::VERSION, domain().instance).unwrap();
        fixture::exercise(
            s,
            plan,
            target,
            move |bytes| {
                server.process(bytes).unwrap();
                server.queue.pop_front()
            },
            async |port| {
                let mut entries = [Receipt::EMPTY; 3];
                let mut c = listener(&mut entries);
                c.start(s).unwrap();
                c.execute(port, s, Request::Register(true), &mut |_| {})
                    .await
                    .map_err(kind)?;
                fixture::post(s, &indication(domain(), 55, ServiceState::Down));
                assert_eq!(
                    c.step(port, s, &mut |_| {}).map_err(kind)?,
                    Event::Update(55)
                );
                c.drain(port, s, &mut |_| {}).await.map_err(kind)?;
                assert_eq!(c.current(), ServiceState::Down);
                c.execute(port, s, Request::Register(false), &mut |_| {})
                    .await
                    .map_err(kind)?;
                c.stop(s).map_err(kind)
            },
        )
        .await
    });
    println!("listener QRTR {total}");
    assert!(total > 40);
}
fn direct(k: usize) -> (usize, Result<(), Error>) {
    let mut remote = Model::new(ModelConfig {
        service: Service::Notify(domain()),
        barrier: true,
        ..ModelConfig::default()
    });
    remote.vanish_at(k);
    let s = world();
    let result = s
        .run_within(ms(12), async {
            let mut entries = [Receipt::EMPTY; 4];
            let mut c = listener(&mut entries);
            c.start(&s)?;
            for command in [
                Request::Register(true),
                Request::Restart,
                Request::Query,
                Request::Register(false),
            ] {
                c.execute(&mut remote, &s, command, &mut |_| {}).await?;
            }
            c.stop(&s)
        })
        .expect("listener hung");
    (remote.accesses, result)
}
#[test]
fn restart_removal() {
    let (n, result) = direct(usize::MAX);
    result.unwrap();
    println!("restart {n}");
    assert!(n >= 14);
    for k in 1..=n {
        assert_eq!(direct(k).1, Err(Error::Gone), "access {k}");
    }
}
#[test]
fn lookup_removal() {
    let run = |k| {
        let s = world();
        let mut p = registry(12, 3);
        p.vanish_at(k);
        let mut records = [Domain::EMPTY; 12];
        let mut c = Locator::new(
            [0; servreg::locator::MAX_QUERY],
            [0; 512],
            &mut records,
            fast().lookup,
        )
        .unwrap();
        c.start(&s).unwrap();
        let result = s
            .run_within(ms(5), c.execute(&mut p, &s, Lookup::Resolve(SERVICE)))
            .expect("lookup hung");
        (p.accesses, result.map_err(|e| e.kind()))
    };
    let (total, result) = run(usize::MAX);
    result.unwrap();
    assert_eq!(total, 8);
    for k in 1..=total {
        assert_eq!(run(k).1, Err(Kind::Gone));
    }
}
