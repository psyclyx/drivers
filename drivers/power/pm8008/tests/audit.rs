//! Register ordering and surprise removal on every access boundary.
use adapter::regs::GENI;
use pm8008::{Config, Controller, Error, Rail};
use pm8008_model::{ROUTING, bus};
use probe::{Faulty, Removal, audit};
use qcom_geni as adapter;
use qcom_geni_model::{GeniModel, ModelConfig};
use sim::{DMA_BASE, Sim};
const CFG: adapter::Config =
    adapter::Config::holi(adapter::Protocol::I2c { hz: 400_000 }, 19_200_000);
fn model() -> GeniModel {
    let mut dev = GeniModel::new(ModelConfig::new(3));
    dev.i2c = bus(pm8008_model::ModelConfig::default());
    dev
}
fn transport(e: adapter::Error) -> Error {
    assert_eq!(e, adapter::Error::Gone);
    Error::Gone
}

fn run(plan: &Removal) -> (Sim<GeniModel>, Result<(), Error>) {
    let s = Sim::new(model(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut b = adapter::Controller::new(m, CFG).map_err(transport)?;
            b.start(&s).await.map_err(transport)?;
            {
                let mut bridge = qcom_i2c_pmic::Controller::new(&mut b, ROUTING).unwrap();
                let mut ldos = Controller::new(Config::linux(0, 1))?;
                ldos.start(&mut bridge, &s).await?;
                ldos.set_voltage(&mut bridge, &s, Rail::L2, 1_000_000, 1_008_000)
                    .await?;
                ldos.set_load(&mut bridge, &s, Rail::L2, 5000).await?;
                ldos.set_enabled(&mut bridge, &s, Rail::L2, true).await?;
                ldos.status(&mut bridge, &s, Rail::L2).await?;
                ldos.set_enabled(&mut bridge, &s, Rail::L2, false).await?;
                ldos.stop(&s)?;
            }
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
    assert_eq!(audit::fences(&trace, GENI).count(), 0);
    assert_eq!(audit::sync(&trace, GENI).count(), 0);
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
