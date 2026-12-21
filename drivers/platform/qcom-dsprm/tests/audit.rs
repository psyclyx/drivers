//! Real GLINK compute service, QRTR over GLINK vote and SMEM residency.
mod common;
use common::{config, fast, profile, table, world};
use hw::{Kind, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_dsprm::{
    Change, Command, Controller, Corner, Error, Profile, Result, Votes, Vtcm,
    stats::{self, Power},
    wire::{CHANNEL, Message},
};
use qcom_dsprm_model::{Host, Model, ModelConfig, feature, inbound};
use qcom_glink_model::fixture as glink;
use qcom_qrtr_model::fixture::{self as router, kind, sweep};
use qcom_smem::{Config as SmemConfig, Controller as Smem, Target, regs::TCSR};
use qcom_smem_model::{Model as Locks, firmware};
use sim::{DMA_BASE, Sim};
#[test]
fn compute_removal() {
    let n = sweep(&async |s, plan| {
        let mut m = Model::new(ModelConfig {
            version: None,
            ..ModelConfig::default()
        });
        s.with_device(|link, _| {
            link.peer.respond_with(move |_, raw| {
                m.process(raw).unwrap();
                m.queue.pop_front()
            });
        });
        glink::exercise(s, plan, CHANNEL, async |p| {
            let mut host = Host::default();
            glink::post(s, &inbound(Message::Version(2)));
            let mut c = Controller::new(config(), Profile::EMPTY).unwrap();
            c.start(p, s, &mut host).await.map_err(kind)?;
            c.execute(p, s, &mut host, Command::Partition(Vtcm::Set, table()))
                .await
                .map_err(kind)?;
            c.execute(p, s, &mut host, Command::Corner(Corner::Nominal))
                .await
                .map_err(kind)?;
            c.execute(p, s, &mut host, Command::Activity(true))
                .await
                .map_err(kind)?;
            assert!(c.profile().active);
            c.stop(s, &mut host).map_err(kind)
        })
        .await
    });
    println!("compute GLINK {n}");
    assert!(n > 40);
}
#[test]
fn vote_removal() {
    let n = sweep(&async |s, plan| {
        let mut m = Model::power();
        let service = qrtr::Service::qmi(qmi::pgs::SERVICE, qmi::pgs::VERSION, 0).unwrap();
        router::exercise(
            s,
            plan,
            service,
            move |raw| {
                m.process(raw).unwrap();
                m.queue.pop_front()
            },
            async |p| {
                let mut votes = Votes::new(fast().vote).unwrap();
                votes.adjust(p, s, Change::Acquire).await.map_err(kind)?;
                assert_eq!(votes.count(), 1);
                votes.adjust(p, s, Change::Release).await.map_err(kind)?;
                Ok(())
            },
        )
        .await
    });
    println!("votes QRTR {n}");
    assert!(n > 40);
}
fn direct(k: usize) -> (usize, Result<()>) {
    let mut p = Model::default();
    p.vanish_at(k);
    let s = world();
    let r = s
        .run_within(ms(5), async {
            let mut host = Host::default();
            let mut c = Controller::new(config(), profile()).unwrap();
            c.start(&mut p, &s, &mut host).await?;
            c.execute(&mut p, &s, &mut host, Command::Activity(false))
                .await?;
            c.execute(
                &mut p,
                &s,
                &mut host,
                Command::Partition(Vtcm::Remove, table()),
            )
            .await?;
            c.stop(&s, &mut host)
        })
        .expect("service hung");
    (p.accesses, r)
}
#[test]
fn resource_restoration_removal() {
    let (n, result) = direct(usize::MAX);
    result.unwrap();
    println!("CDSPRM {n}");
    assert!(n >= 20);
    for k in 1..=n {
        assert_eq!(direct(k).1, Err(Error::Gone), "access {k}");
    }
}
fn shared(plan: &Removal) -> (Sim<Locks>, core::result::Result<(), Kind>) {
    let s = Sim::new(Locks::default(), DMA_BASE);
    let mmio = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(500), async {
            let mut smem = Smem::new(mmio, s.alloc(32768, 4096), SmemConfig::APPS).unwrap();
            s.with_bus(|bus| firmware::partitioned(bus.region_mut(DMA_BASE), &[2], 650));
            smem.start(&s).await.map_err(kind)?;
            let item = smem
                .ensure(&s, Target::Remote(2), stats::ITEM, stats::BYTES)
                .await
                .map_err(kind)?;
            let value = Power {
                version: 1,
                clocks: [200; 8],
                active: [7; 8],
                collapse: 3,
                island: 99,
            };
            s.with_bus(|bus| bus.write(item.bus_addr(), &feature(value)));
            let got = stats::read(&s, &smem.view(item).map_err(kind)?, fast().stats)
                .await
                .map_err(kind)?;
            assert_eq!(got, value);
            smem.stop(&s);
            Ok(())
        })
        .expect("SMEM hung");
    (s, r)
}
#[test]
fn smem_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = shared(&plan);
    r.unwrap();
    let records = s.records();
    assert_eq!(audit::sync(&records, TCSR).count(), 0);
    assert_eq!(audit::fences(&records, TCSR).count(), 0);
    println!("SMEM {}", plan.accesses());
    assert!(plan.accesses() > 5);
    for k in 0..=plan.accesses() {
        let fault = Removal::after(k);
        match shared(&fault).1 {
            Err(e) => assert_eq!(e, Kind::Gone, "access {k}"),
            Ok(()) => assert_eq!(fault.lost_reads(), 0, "access {k}"),
        }
    }
}
