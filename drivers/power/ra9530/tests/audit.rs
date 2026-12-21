//! Register ordering and surprise removal on every access boundary.
use adapter::regs::HSI2C;
use exynos_usi as adapter;
use exynos_usi_model::{ModelConfig, UsiModel};
use probe::{Faulty, Removal, audit};
use ra9530::{Controller, Error, channel::Kind};
use ra9530_model::{CONFIG, RECEIVER, Radio};
use sim::{DMA_BASE, Sim};
const CFG: adapter::Config = exynos_usi_model::I2C_CONFIG;
fn model() -> UsiModel {
    let mut dev = UsiModel::new(ModelConfig {
        protocol: CFG.protocol,
    });
    dev.i2c = Radio::new(ra9530_model::ModelConfig::default()).bus();
    dev
}
fn transport(e: adapter::Error) -> Error {
    assert_eq!(e, adapter::Error::Gone);
    Error::Gone
}

fn run(plan: &Removal, direct: bool) -> (Sim<UsiModel>, Result<(), Error>) {
    let s = Sim::new(model(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(2000), async {
            let mut b = adapter::Controller::new(m, CFG).map_err(transport)?;
            b.start(&s).await.map_err(transport)?;
            let mut c = Controller::new(CONFIG)?;
            c.start(&mut b, &s).await?;
            c.receive(&mut b, &s, RECEIVER).await?;
            c.negotiate(&mut b, &s, 15_000).await?;
            if direct {
                use charger::{Limits, Mode, Point, Source};
                use ra9530::supply::{Supply, Tables};
                let limits = Limits {
                    max_uv: 15_000_000,
                    max_ua: 1_500_000,
                    max_uw: 14_000_000,
                };
                let mut source =
                    Supply::bind(&mut c, &mut b, &s, limits, Tables::new(RECEIVER.fod, &[])?)
                        .await?;
                let point = Point {
                    uv: 10_400_000,
                    ua: 1_220_000,
                };
                let verified = source.set(&mut b, &s, Mode::Programmable(point)).await?;
                assert_eq!(verified, point);
                assert_eq!(source.check(&mut b, &s).await?, point);
            } else {
                c.firmware(&mut b, &s).await?;
                c.sample(&mut b, &s).await?;
                c.send(&mut b, &s, Kind::Data, &[1, 2, 3, 4]).await?;
            }
            c.stop(&mut b, &s).await?;
            b.stop(&s);
            Ok(())
        })
        .expect("hung");
    (s, result)
}
fn sweep(direct: bool) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, direct);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, HSI2C).count(), 0);
    assert_eq!(audit::sync(&trace, HSI2C).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, direct).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

#[test]
fn audit_and_removal() {
    sweep(false);
}
#[test]
fn direct_removal() {
    sweep(true);
}
