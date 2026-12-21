//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_qg::{Controller, Error, Storage};
use qcom_qg_model::{CONFIG, PAGES, RECORD, SAMPLING, SDAM, SLEEP, bus};
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, map, windows};
use sim::{DMA_BASE, Sim};
fn model(op: u8) -> ArbModel {
    let mut dev = ArbModel::new(ModelConfig::default());
    for (i, page) in PAGES.into_iter().enumerate() {
        dev.assign(i as u16, page, 0, true);
    }
    dev.bus = bus();
    if op == 6 {
        let page = qcom_vadc_model::config(qcom_vadc::Generation::Adc5, false).page;
        dev.assign(PAGES.len() as u16, page, 0, true);
        dev.bus.attach(
            page,
            qcom_vadc_model::Page::new(
                qcom_vadc_model::ModelConfig::default(),
                qcom_vadc::Generation::Adc5,
                false,
            ),
        );
    }
    dev
}

fn run(plan: &Removal, op: u8) -> (Sim<ArbModel>, Result<(), Error>) {
    let s = Sim::new(model(op), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut b = Arb::new(
                windows(&m),
                ArbConfig {
                    channels: PAGES.len() as u16 + u16::from(op == 6),
                    ..ArbConfig::HOLI
                },
            );
            b.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            match op {
                0 => {
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s).await?;
                    c.snapshot(&mut b, &s).await?;
                    c.configure(&mut b, &s, SAMPLING, Some(SLEEP), true).await?;
                    c.thresholds(&mut b, &s, 3000, 3400).await?;
                    c.latest(&mut b, &s).await?;
                    c.stop(&mut b, &s).await?;
                }
                1 => {
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s).await?;
                    c.events(&mut b, &s).await?;
                    c.fifo(&mut b, &s).await?;
                    c.esr(&mut b, &s).await?;
                    c.set_soc(&mut b, &s, RECORD.percent).await?;
                }
                2 => {
                    let mut sd = Storage::new(SDAM);
                    sd.store(&mut b, &s, RECORD).await?;
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s).await?;
                    let sample = c.flash_supply(&mut b, &s, &sd, RECORD.seconds, 0).await?;
                    assert_eq!(sample.unwrap().load_ua, -305_176);
                }
                3 => {
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s).await?;
                    c.parallel(&mut b, &s, true).await?;
                    c.parallel(&mut b, &s, false).await?;
                    c.stop(&mut b, &s).await?;
                }
                4 => {
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s).await?;
                    c.setup_ocv(&mut b, &s).await?;
                    let cadence = qcom_qg::profile::Cadence {
                        sampling: SAMPLING,
                        qualify: 2,
                    };
                    c.suspend(&mut b, &s, false, Some(cadence)).await?;
                    c.resume(&mut b, &s).await?;
                    c.reset(&mut b, &s, qcom_qg::ctrl::Restart::LINUX).await?;
                    c.sleep_voltage(&mut b, &s).await?;
                    c.stop(&mut b, &s).await?;
                }
                5 => {
                    let mut sd = Storage::new(SDAM);
                    sd.clear_pack(&mut b, &s).await?;
                    sd.store_history(
                        &mut b,
                        &s,
                        qcom_qg::sdam::History {
                            learned_mah: 3210,
                            ..qcom_qg::sdam::History::default()
                        },
                    )
                    .await?;
                    sd.history(&mut b, &s).await?;
                }
                6 => {
                    use qcom_vadc::{Calibration, Generation::Adc5, channel::Bias};
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s).await?;
                    let mut adc = qcom_vadc::Controller::new(qcom_vadc_model::config(Adc5, false));
                    adc.start(&mut b, &s).await.map_err(|e| {
                        assert_eq!(e, qcom_vadc::Error::Gone);
                        Error::Gone
                    })?;
                    let mut ch = qcom_vadc_model::channel(Adc5);
                    ch.id = 0x4b;
                    ch.calibration = Calibration::Ratiometric;
                    let reading = c.battery_id(&mut b, &s, &mut Bias(&mut adc), ch).await?;
                    assert_eq!(reading.unwrap().ohms(), 99_900);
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
fn acquisition() {
    audit_and_removal(0);
}
#[test]
fn events() {
    audit_and_removal(1);
}
#[test]
fn memory() {
    audit_and_removal(2);
}

#[test]
fn shunt() {
    audit_and_removal(3);
}
#[test]
fn sleep() {
    audit_and_removal(4);
}
#[test]
fn retained_history() {
    audit_and_removal(5);
}

#[test]
fn identification() {
    audit_and_removal(6);
}
