//! Removal on every register access of the phone's kind of adapter.
mod common;
use common::ADDRESS;
use probe::{Faulty, Removal, audit};
use qcom_geni as adapter;
use qcom_geni_model::GeniModel;
use sim::{DMA_BASE, Sim};
use wcd939x_usbss::{Cable, Config, Controller, Error, Mode, Orientation, Timeouts};
use wcd939x_usbss_model::{ModelConfig, Switch};

const ADAPTER: adapter::Config =
    adapter::Config::holi(adapter::Protocol::I2c { hz: 400_000 }, 19_200_000);

fn transport(e: adapter::Error) -> Error {
    assert_eq!(e, adapter::Error::Gone);
    Error::Gone
}

fn run(plan: &Removal) -> (Sim<GeniModel>, Result<(), Error>) {
    let mut dev = GeniModel::new(qcom_geni_model::ModelConfig::new(3));
    // The adapter model does not forward time to its targets. The timed
    // scenarios run on the ideal bus.
    dev.i2c = Switch::new(ModelConfig {
        wake: core::time::Duration::ZERO,
        ..ModelConfig::default()
    })
    .bus(ADDRESS);
    let s = Sim::new(dev, DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let cfg = Config {
        timeouts: Timeouts {
            polls: 2,
            ..Timeouts::LINUX
        },
        ..Config::new(ADDRESS)
    };
    let result = s
        .run_within(hw::time::ms(2000), async {
            let mut b = adapter::Controller::new(m, ADAPTER).map_err(transport)?;
            b.start(&s).await.map_err(transport)?;
            let mut c = Controller::new(cfg)?;
            c.start(&mut b, &s).await?;
            c.request(&mut b, &s, Mode::Standby).await?;
            c.attach(&mut b, &s, Cable::Aux(Orientation::Cc1)).await?;
            assert!(!c.check(&mut b, &s).await?);
            c.detach(&mut b, &s, Cable::Aux(Orientation::Cc1)).await?;
            c.stop(&mut b, &s).await?;
            b.stop(&s).await.map_err(transport)?;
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
    assert_eq!(audit::fences(&trace, adapter::regs::GENI).count(), 0);
    assert_eq!(audit::sync(&trace, adapter::regs::GENI).count(), 0);
    println!("{} accesses", plan.accesses());
    assert!(plan.accesses() > 100);
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
