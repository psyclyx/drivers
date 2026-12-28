//! Register ordering and surprise removal on every access boundary.
use adapter::regs::GENI;
use probe::{Faulty, Removal, audit};
use qcom_geni as adapter;
use qcom_geni_model::{GeniModel, ModelConfig as Bus};
use sim::{DMA_BASE, Sim};
use tfa98xx::{Calibration, Container, Controller, Error};
use tfa98xx_model::{CONFIG, ModelConfig, builder, target};
const CFG: adapter::Config =
    adapter::Config::holi(adapter::Protocol::I2c { hz: 400_000 }, 19_200_000);
fn transport<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Error {
    assert_eq!(e.kind(), hw::Kind::Gone);
    Error::Gone
}
fn run(part: ModelConfig, plan: &Removal) -> (Sim<GeniModel>, Result<(), Error>) {
    let mut dev = GeniModel::new(Bus::new(3));
    dev.i2c = i2c_model::TargetBus::new().with(CONFIG.addr, target(part));
    let s = Sim::new(dev, DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let file = builder::example();
    let result = s
        .run_within(hw::time::ms(5000), async {
            let mut bus = adapter::Controller::new(m, CFG).map_err(transport)?;
            bus.start(&s).await.map_err(transport)?;
            let device = Container::parse(&file)?.device(CONFIG.addr).unwrap();
            let mut c = Controller::new(CONFIG)?;
            c.probe(&mut bus, &s).await?;
            c.start(&mut bus, &s, &device, 0).await?;
            if part != ModelConfig::TFA9865 {
                let value = Calibration {
                    resistance: 6000,
                    resonance: Some(800),
                };
                c.store(&mut bus, &s, value).await?;
            }
            c.select(&mut bus, &s, &device, 2, 0).await?;
            assert!(c.status(&mut bus, &s).await?.amplifier);
            c.stop(&mut bus, &s).await?;
            bus.stop(&s).await.map_err(transport)?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    for part in [ModelConfig::TFA9865, ModelConfig::TFA9874] {
        let plan = Removal::after(u64::MAX);
        let (s, r) = run(part, &plan);
        r.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, GENI).count(), 0);
        assert_eq!(audit::sync(&trace, GENI).count(), 0);
        println!("{} accesses", plan.accesses());
        for k in (0..=plan.accesses()).step_by(if cfg!(miri) { 97 } else { 1 }) {
            let removal = Removal::after(k);
            match run(part, &removal).1 {
                Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
                Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
            }
        }
    }
}
