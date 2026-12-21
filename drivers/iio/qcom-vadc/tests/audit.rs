//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, map, windows};
use qcom_vadc::{
    Controller, Error,
    Generation::{Adc5, Adc7},
    Monitor, Timers,
};
use qcom_vadc_model::{PAGES, WINDOW, bus, channel, config};
use sim::{DMA_BASE, Sim};
fn model() -> ArbModel {
    let mut dev = ArbModel::new(ModelConfig::default());
    for (i, page) in PAGES.into_iter().enumerate() {
        dev.assign(i as u16, page, 0, true);
    }
    dev.bus = bus();
    dev
}

fn run(plan: &Removal, op: u8) -> (Sim<ArbModel>, Result<(), Error>) {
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
            match op {
                0 => {
                    for kind in [Adc5, Adc7] {
                        let mut adc = Controller::new(config(kind, false));
                        adc.start(&mut b, &s).await?;
                        adc.read(&mut b, &s, channel(kind)).await?;
                        adc.stop(&s);
                    }
                }
                1 => {
                    for kind in [Adc5, Adc7] {
                        let mut tm = Monitor::new(config(kind, true));
                        tm.start(&mut b, &s, (kind == Adc5).then_some(Timers::LINUX))
                            .await?;
                        tm.arm(&mut b, &s, 2, channel(kind), WINDOW).await?;
                        s.with_device(|d, _| {
                            d.bus
                                .target::<qcom_vadc_model::Page>(config(kind, true).page)
                                .unwrap()
                                .sample(2, 300);
                        });
                        tm.take_irq(&mut b, &s).await?;
                        tm.stop(&mut b, &s).await?;
                    }
                }
                2 => {
                    for kind in [Adc5, Adc7] {
                        let mut adc = Controller::new(config(kind, false));
                        adc.start(&mut b, &s).await?;
                        let ch = qcom_vadc::channel::Voltage {
                            channel: channel(kind),
                            divider: qcom_vadc::scale::Divider::new(1, 4).unwrap(),
                        };
                        let samples = adc::measure(
                            &mut adc,
                            &mut b,
                            &s,
                            ch,
                            core::num::NonZeroU8::new(2).unwrap(),
                        )
                        .await?;
                        assert_eq!(samples.mean, 3_750_000);
                        adc.stop(&s);
                    }
                }
                _ => unreachable!(),
            }
            Ok(())
        })
        .expect("hung");
    (s, result)
}
fn audit_and_removal(op: u8) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, op);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map()).count(), 0);
    assert_eq!(audit::sync(&trace, map()).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, op).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn conversions() {
    audit_and_removal(0);
}
#[test]
fn thresholds() {
    audit_and_removal(1);
}

#[test]
fn voltage() {
    audit_and_removal(2);
}
