//! Votes over a real RSC and QoS registers, each with removal, and `Send`.
use cmd_db::Db;
use hw::{Kind, NopHal};
use interconnect::Bandwidth;
use probe::{Faulty, Removal, audit};
use qcom_icc_rpmh::{Arbiter, Arbitrated, Direct, Error, Noc, Scope, Voter, id, qos};
use qcom_icc_rpmh_model::{Window, database};
use qcom_rpmh_rsc_model::link;
use sim::{DMA_BASE, Sim};

#[test]
fn votes_and_removal() {
    let t = database(&[], None);
    link::sweep(&async |bus, s| {
        let run = async {
            let mut c = Direct::<2>::new(Voter::Apps);
            c.bind(0, id::MASTER_GFX3D, id::SLAVE_EBI1, Scope::ACTIVE)?;
            c.start(bus, s, &Db::new(t.as_slice()).unwrap()).await?;
            c.set(bus, s, 0, Bandwidth::kbps(2_000_000, 4_000_000))
                .await?;
            c.sync(bus, s).await?;
            c.restore(bus, s).await?;
            c.set(bus, s, 0, Bandwidth::ZERO).await
        };
        run.await.map_err(|e: Error| e.kind())
    });
}
#[test]
fn qos_and_removal() {
    let run = |plan: &Removal| {
        let s = Sim::new(Window::new(0x15_3080, true), DMA_BASE);
        let r = qos::apply(&Faulty::new(s.mmio(), plan), Noc::Gem);
        (s, r)
    };
    let full = Removal::after(u64::MAX);
    let (s, r) = run(&full);
    let ports = r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, qos::QOS).count(), 0);
    assert_eq!(audit::sync(&trace, qos::QOS).count(), 0);
    assert_eq!(full.accesses(), 3 * ports as u64);
    for k in 0..full.accesses() {
        assert_eq!(
            run(&Removal::after(k)).1.map_err(|e| e.kind()),
            Err(Kind::Gone)
        );
    }
}
#[test]
fn send() {
    let h = NopHal::new();
    let mut bus = rpmh_model::Model::default();
    let mut crm = rpmh_model::Crm::default();
    let mut c = Direct::<16>::new(Voter::Apps);
    let mut a = Arbitrated::<4>::new(Arbiter::Pcie).unwrap();
    println!("direct {}, arbitrated {}", size_of_val(&c), size_of_val(&a));
    {
        let f = c.set(&mut bus, &h, 0, Bandwidth::ZERO);
        hw::testing::assert_send(&f);
        println!("set {}", size_of_val(&f));
    }
    {
        let f = c.restore(&mut bus, &h);
        hw::testing::assert_send(&f);
        println!("restore {}", size_of_val(&f));
    }
    let f = a.set(&mut crm, &h, 0, Bandwidth::ZERO);
    hw::testing::assert_send(&f);
    println!("arbitrated set {}", size_of_val(&f));
}
