//! Two independent BCL peripherals sharing an SPMI arbiter.
use hw::{irq::Trigger, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_bcl::{Config, Controller, CurrentTrip, Error, Input, Level, Measurement, Reading};
use qcom_bcl_model::{CONFIG, Model, PAGE};
use qcom_spmi::{Config as ArbConfig, Controller as Arb, Source};
use qcom_spmi_model::{ArbModel, ModelConfig, map, windows};
use sim::{DMA_BASE, Sim};
use spmi::Peripheral;

const OTHER: Peripheral = Peripheral::new(5, 0x38).unwrap();
const PAGES: [Peripheral; 2] = [PAGE, OTHER];
fn world() -> ArbModel {
    let mut dev = ArbModel::new(ModelConfig::default());
    for (i, page) in PAGES.into_iter().enumerate() {
        dev.assign(i as u16, page, 0, true);
        let mut target = Model::default();
        target.conversion(0, 127, 0);
        dev.bus.attach(page, target);
    }
    dev
}
fn bus(e: qcom_spmi::Error) -> Error {
    assert_eq!(e, qcom_spmi::Error::Gone);
    Error::Gone
}
fn run(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let s = Sim::new(world(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(ms(1000), async {
            let mut b = Arb::new(
                windows(&m),
                ArbConfig {
                    channels: 2,
                    ..ArbConfig::HOLI
                },
            );
            b.start(&s).map_err(bus)?;
            let mut banks = PAGES.map(|page| Controller::new(Config { page, ..CONFIG }));
            for (c, page) in banks.iter_mut().zip(PAGES) {
                c.start(&mut b, &s).await?;
                for bit in 0..3 {
                    b.enable(&s, Source { page, bit }, Trigger::Rising)
                        .await
                        .map_err(bus)?;
                }
            }
            let pic = b.pic::<2>().map_err(bus)?;
            let sample = |first, other| {
                s.with_device(|d, _| {
                    d.bus
                        .target::<Model>(PAGE)
                        .unwrap()
                        .conversion(70, 77, first);
                    d.bus
                        .target::<Model>(OTHER)
                        .unwrap()
                        .conversion(-35, 72, other);
                });
            };
            // Six shared edges. Two short pulses end before worker service.
            for (pulse, active) in [([7, 7], [5, 3]), ([6, 1], [6, 0])] {
                sample(0, 0);
                sample(pulse[0], pulse[1]);
                sample(active[0], active[1]);
                let mut captured = [0u8; 2];
                for event in pic.take_irq().map_err(bus)? {
                    let src = event.source();
                    let i = usize::from(src.page == OTHER);
                    assert_eq!(src.page, PAGES[i]);
                    assert_eq!(captured[i] & (1 << src.bit), 0);
                    captured[i] |= 1 << src.bit;
                    b.on_irq(&s, event).await.map_err(bus)?;
                }
                assert_eq!(captured, pulse);
                for i in 0..2 {
                    let event = banks[i].on_irq(&mut b, &s, captured[i]).await?;
                    assert_eq!(event.pending, active[i]);
                    let current =
                        CONFIG
                            .scale
                            .current(if i == 0 { 70 } else { (-35i8).cast_unsigned() });
                    assert_eq!(event.sample.current_ma, Reading::Fresh(current));
                    let status = banks[i]
                        .measure(&mut b, &s, Input::Alarm(Level::L2))
                        .await?;
                    assert_eq!(status, Measurement::Alarm(active[i] & 4));
                }
                assert!(pic.take_irq().map_err(bus)?.next().is_none());
            }
            for (c, page) in banks.iter_mut().zip(PAGES) {
                for bit in 0..3 {
                    b.disable(&s, Source { page, bit }).await.map_err(bus)?;
                }
                c.set_limit(&mut b, &s, CurrentTrip::Severe, Some(6100))
                    .await?;
                c.set_limit(&mut b, &s, CurrentTrip::High, Some(5100))
                    .await?;
                c.stop(&mut b, &s).await?;
            }
            b.stop(&s).map_err(bus)?;
            Ok(())
        })
        .expect("interrupt worker stalled");
    (s, result)
}
#[test]
fn both_banks() {
    let plan = Removal::after(u64::MAX);
    let (s, result) = run(&plan);
    result.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map()).count(), 0);
    assert_eq!(audit::sync(&trace, map()).count(), 0);
    assert!(!s.irq_asserted());
    println!("dual bank {} accesses", plan.accesses());
}
#[test]
fn every_access() {
    let plan = Removal::after(u64::MAX);
    run(&plan).1.unwrap();
    for index in 0..=plan.accesses() {
        let removed = Removal::after(index);
        match run(&removed).1 {
            Ok(()) => assert_eq!(removed.lost_reads(), 0, "index {index}"),
            Err(e) => assert_eq!(e, Error::Gone, "index {index}"),
        }
    }
}
