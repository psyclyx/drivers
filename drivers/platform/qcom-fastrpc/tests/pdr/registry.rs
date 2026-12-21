//! Real SERVREG discovery and restart listener with held acknowledgements.
use super::common::{Host, config};
use super::{AdspSensors, Audio, Service, SlpiSensors, attach_process, echo, run, service, wait};
use hw::{Kind, error::BusError, time::ms};
use qcom_fastrpc::{
    Event, Invalid, Phase, Value,
    pdr::ServiceState::{Down, EarlyDown, Up},
};
use qcom_fastrpc_model::Port;
use qcom_pdr::{Change, Domain, Locator, Notifier, Receipt, Request};
use qcom_pdr_model::{Model, ModelConfig, Service as Registry};
use qmi::servreg::locator::{self, Entry};

fn discover(s: &Host, svc: Service) -> Domain {
    let mut peer = Model::new(ModelConfig {
        page: 1,
        ..ModelConfig::default()
    });
    for (i, item) in [Audio, AdspSensors, SlpiSensors].into_iter().enumerate() {
        peer.add(
            item.lookup(),
            Entry {
                name: item.path(),
                instance: u32::try_from(i + 7).unwrap(),
                data: None,
            },
        );
    }
    let mut records = [Domain::EMPTY; 3];
    let mut l = Locator::new(
        [0; locator::MAX_REQUEST],
        [0; locator::MAX_RESPONSE],
        &mut records,
        config().timeouts.reply,
    )
    .unwrap();
    l.start(s).unwrap();
    let n = s
        .run_within(ms(5), l.lookup(&mut peer, s, svc.lookup()))
        .unwrap()
        .unwrap()
        .len();
    assert_eq!(n, if svc == Audio { 1 } else { 2 });
    let d = l.find(svc.path()).unwrap();
    assert_eq!(
        d.instance,
        match svc {
            Audio => 7,
            AdspSensors => 8,
            SlpiSensors => 9,
        }
    );
    l.stop(s).unwrap();
    d
}
fn session(svc: Service, vanish: usize) -> (usize, Result<(), Kind>) {
    let mut result = None;
    service(svc, |s, c| {
        let domain = discover(s, svc);
        let mut remote = Model::new(ModelConfig {
            service: Registry::Notify(domain),
            barrier: true,
            ..ModelConfig::default()
        });
        remote.vanish_at(vanish);
        let mut receipts = [Receipt::EMPTY; 4];
        let mut listener = Notifier::new(domain, &mut receipts, config().timeouts.reply).unwrap();
        let exchange = s
            .run_within(ms(10), async {
                listener.start(s)?;
                listener
                    .execute(&mut remote, s, Request::Register(true), &mut |v: Change| {
                        c.report(svc, v.current).unwrap();
                    })
                    .await?;
                assert!(c.status(svc).unwrap().accepting());
                run(s, c, 0, attach_process(svc));
                let old = echo(c, 1, b"old");
                assert!(c.try_send(&mut Port(s), s, old).unwrap());
                let mut changes = Vec::new();
                listener
                    .execute(&mut remote, s, Request::Restart, &mut |v| {
                        c.report(svc, v.current).unwrap();
                        changes.push(v.current);
                        if v.current == Down {
                            s.with_device(|m, _| m.reset_process((91, false)));
                        }
                    })
                    .await?;
                assert_eq!(changes, [EarlyDown, Down, Up]);
                assert_eq!(remote.acknowledgements, [1, 2, 3]);
                assert!(c.status(svc).unwrap().retiring);
                assert_eq!(c.phase(old), Ok(Phase::Sent));
                c.after_service_reset(s, svc, |t, p| assert_eq!((t, p), (old, Phase::Sent)))
                    .unwrap();
                assert_eq!(c.phase(old), Err(Invalid::Ticket.into()));
                let fresh = c.begin(1, 4, attach_process(svc)).unwrap();
                assert_ne!(fresh.context(), old.context());
                assert!(c.try_send(&mut Port(s), s, fresh).unwrap());
                assert_eq!(c.poll(&mut Port(s), s), Ok(Event::Stale(old.context())));
                assert_eq!(c.phase(fresh), Ok(Phase::Sent));
                assert!(matches!(wait(s, c, fresh), Value::Attached(_)));
                c.retire(fresh).unwrap();
                let live = echo(c, 1, b"new");
                assert_eq!(wait(s, c, live), Value::Done);
                let mut bytes = [0; 3];
                c.output(live, 0, &mut bytes).unwrap();
                assert_eq!(&bytes, b"new");
                c.retire(live).unwrap();
                run(s, c, 0, qcom_fastrpc::Operation::Release);
                listener
                    .execute(&mut remote, s, Request::Register(false), &mut |_| {})
                    .await?;
                listener.stop(s)
            })
            .unwrap();
        result = Some((remote.accesses, exchange.map_err(|e| e.bus_kind())));
        // The caller confirms a full, isolated processor reset before
        // reclaiming the static heap or a failed monitor exchange.
        c.after_reset(s);
    });
    result.unwrap()
}
#[test]
fn select_the_matching_domain_and_drop_late_fast_rpc_responses() {
    for svc in [Audio, AdspSensors, SlpiSensors] {
        assert_eq!(session(svc, usize::MAX).1, Ok(()));
    }
}
#[test]
fn monitor_removal_does_not_claim_a_domain_reset() {
    let (total, ok) = session(AdspSensors, usize::MAX);
    ok.unwrap();
    assert!(total >= 12);
    println!("PDR + FastRPC listener {total}");
    for i in 1..=total {
        let (n, outcome) = session(AdspSensors, i);
        assert_eq!(n, i);
        assert_eq!(outcome, Err(Kind::Gone), "at {i}");
    }
}
