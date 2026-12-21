//! Register ordering and surprise removal on every access boundary.
use adapter::regs::HSI2C;
use exynos_usi as adapter;
use exynos_usi_model::{ModelConfig, UsiModel};
use ln8411::{Controller, Error};
use ln8411_model::{CONFIG, Pump, TARGET, USB};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
const CFG: adapter::Config = exynos_usi_model::I2C_CONFIG;
fn model() -> UsiModel {
    let mut dev = UsiModel::new(ModelConfig {
        protocol: CFG.protocol,
    });
    dev.i2c = Pump::new(ln8411_model::ModelConfig::default()).bus();
    dev
}
fn transport(e: adapter::Error) -> Error {
    assert_eq!(e, adapter::Error::Gone);
    Error::Gone
}

fn run(plan: &Removal) -> (Sim<UsiModel>, Result<(), Error>) {
    let s = Sim::new(model(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(2000), async {
            let mut b = adapter::Controller::new(m, CFG).map_err(transport)?;
            b.start(&s).await.map_err(transport)?;
            let mut c = Controller::new(CONFIG)?;
            c.start(&mut b, &s).await?;
            c.insertion_irq(&mut b, &s, true).await?;
            let request = c.prepare(&mut b, &s, USB, TARGET).await?;
            c.enable(&mut b, &s, request).await?;
            c.tick(&mut b, &s, request).await?;
            c.insertion_irq(&mut b, &s, false).await?;
            c.stop(&mut b, &s).await?;
            b.stop(&s);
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
    assert_eq!(audit::fences(&trace, HSI2C).count(), 0);
    assert_eq!(audit::sync(&trace, HSI2C).count(), 0);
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
