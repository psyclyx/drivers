//! Register ordering and surprise removal on every access boundary.
use adapter::regs::GENI;
use bq25600::{Controller, Error, parallel::Parallel};
use bq25600_model::{CONFIG, Charger};
use charger::{
    Load, Point,
    secondary::{Bus, Device, Feed, Grant, Role, Supply},
};
use probe::{Faulty, Removal, audit};
use qcom_geni as adapter;
use qcom_geni_model::{GeniModel, ModelConfig};
use sim::{DMA_BASE, Sim};
const CFG: adapter::Config =
    adapter::Config::holi(adapter::Protocol::I2c { hz: 400_000 }, 19_200_000);
fn model() -> GeniModel {
    let mut dev = GeniModel::new(ModelConfig::new(3));
    dev.i2c = i2c_model::TargetBus::new().with(CONFIG.addr, Charger::default());
    dev
}
fn transport(e: adapter::Error) -> Error {
    assert_eq!(e, adapter::Error::Gone);
    Error::Gone
}

fn run(plan: &Removal, parallel: bool) -> (Sim<GeniModel>, Result<(), Error>) {
    let s = Sim::new(model(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut b = adapter::Controller::new(m, CFG).map_err(transport)?;
            b.start(&s).await.map_err(transport)?;
            let mut c = Controller::new(CONFIG)?;
            if parallel {
                let mut pins = gpio_model::Model::<1>::new(gpio_model::ModelConfig {
                    levels: [true],
                    delay: hw::time::ms(1),
                });
                let grant = Grant::split(
                    Role::Parallel,
                    Feed {
                        supply: Supply::Usb,
                        point: Point {
                            uv: 5_000_000,
                            ua: 2_000_000,
                        },
                    },
                    Load {
                        float_uv: 4_200_000,
                        charge_ua: 2_000_000,
                        input_ua: 1_750_000,
                    },
                    Load {
                        float_uv: 4_200_000,
                        charge_ua: 1_000_000,
                        input_ua: 750_000,
                    },
                )
                .unwrap();
                let mut branch = Parallel {
                    controller: &mut c,
                    maximum: CONFIG.profile,
                    pins: &mut pins,
                    ce: gpio::Line {
                        pin: 0,
                        active_low: true,
                    },
                    readback: Some(hw::time::ms(1)),
                };
                let mut io = Bus {
                    control: &mut (),
                    device: &mut b,
                };
                branch.prepare(&mut io, &s, grant).await?;
                branch.enable(&mut io, &s, grant).await?;
                branch.check(&mut io, &s, grant).await?;
                branch.stop(&mut io, &s).await?;
            } else {
                c.start(&mut b, &s).await?;
                c.enable(&mut b, &s).await?;
                c.status(&mut b, &s).await?;
                c.kick(&mut b, &s).await?;
                c.stop(&mut b, &s).await?;
            }
            b.stop(&s).await.map_err(transport)?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    sweep(false);
}
#[test]
fn handoff_and_removal() {
    sweep(true);
}
fn sweep(parallel: bool) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, parallel);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GENI).count(), 0);
    assert_eq!(audit::sync(&trace, GENI).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, parallel).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
