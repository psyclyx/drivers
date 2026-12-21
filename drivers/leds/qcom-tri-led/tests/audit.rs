//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_lpg_model::{CONFIG, PAGES as PWM, bus};
use qcom_tri_led::{Controller, Error, Mode};
use qcom_tri_led_model::{DUAL, LED, PBS, attach};
use spmi::Peripheral;
const PAGES: [Peripheral; 6] = [LED, PBS, PWM[0], PWM[1], PWM[2], PWM[3]];
fn provider(e: qcom_lpg::Error) -> Error {
    assert_eq!(e, qcom_lpg::Error::Gone);
    Error::Gone
}
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, map, windows};
use sim::{DMA_BASE, Sim};

fn model() -> ArbModel {
    let mut dev = ArbModel::new(ModelConfig::default());
    for (i, page) in PAGES.into_iter().enumerate() {
        dev.assign(i as u16, page, 0, true);
    }
    dev.bus = bus();
    attach(&mut dev.bus, true);
    dev
}

fn run(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let s = Sim::new(model(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut b = Arb::new(
                windows(&m),
                ArbConfig {
                    channels: PAGES.len() as u16,
                    ..ArbConfig::HOLI
                },
            );
            b.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            let mut pwm = qcom_lpg::Controller::new(CONFIG).unwrap();
            pwm.start(&mut b, &s).await.map_err(provider)?;
            let mut c = Controller::new(DUAL)?;
            c.start(&mut b, &s).await?;
            c.set(&mut b, &mut pwm, &s, 0, Mode::Brightness(240))
                .await?;
            c.set(
                &mut b,
                &mut pwm,
                &s,
                1,
                Mode::Blink {
                    on_ms: 50,
                    off_ms: 150,
                },
            )
            .await?;
            c.stop(&mut b, &mut pwm, &s).await?;
            pwm.stop(&mut b, &s).await.map_err(provider)?;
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
    assert_eq!(audit::fences(&trace, map()).count(), 0);
    assert_eq!(audit::sync(&trace, map()).count(), 0);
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
