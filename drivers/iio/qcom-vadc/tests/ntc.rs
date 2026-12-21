//! Calibrated battery inputs and threshold transfers through real SPMI messages.
use proptest::prelude::*;
use qcom_vadc::{
    Calibration, Controller, Fault,
    Generation::{self, Adc5, Adc7},
    Invalid, Irq, Monitor, Timers, Window,
    channel::Thermometer,
    ntc::{Battery, Event, FINE, Scale, Trips},
    scale::{Divider, Temperature},
};
use qcom_vadc_model::{self as model, Fault as Inject, Page, channel, config};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{PauseAfter, TargetBus};
use thermal::Sensor as _;

fn test_trips(scale: Scale) -> Trips {
    Trips {
        scale,
        cold: Some(-10_000),
        hot: Some(60_000),
        interval: 1,
    }
}
fn input(g: Generation) -> qcom_vadc::Channel {
    qcom_vadc::Channel {
        calibration: Calibration::Ratiometric,
        id: if g == Adc5 { 0x4d } else { 0x244 },
        ..channel(g)
    }
}
#[test]
fn temperature_units() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = model::bus();
    for (g, code, table, t) in [
        (Adc5, 14_450, Scale::Tm5.input(), 25_000),
        (Adc5, 14_450, FINE, 25_043),
        (Adc5, 14_450, Temperature::Battery(Battery::K30), 52_500),
        (Adc5, 14_450, Temperature::Battery(Battery::K30Oplus), 2100),
        (Adc5, 14_450, Temperature::Battery(Battery::K100), 25_000),
        (Adc5, 14_450, Temperature::Battery(Battery::K400), -1500),
        (Adc5, 24_570, Temperature::Battery(Battery::K100), -7400),
        (Adc7, 8192, Scale::Tm7.input(), 25_000),
        (Adc7, 8192, Scale::Tm7Linux.input(), 25_600),
    ] {
        let cfg = config(g, false);
        let mut c = Controller::new(cfg);
        h.run(c.start(&mut b, &h)).unwrap();
        let mut sensor = Thermometer {
            adc: &mut c,
            channel: input(g),
            divider: Divider::UNITY,
            scale: table,
        };
        b.target::<Page>(cfg.page)
            .unwrap()
            .level(sensor.channel.id, code);
        assert_eq!(h.run(sensor.temperature(&mut b, &h)), Ok(t));
        if matches!(table, Temperature::Battery(_)) {
            sensor.channel.calibration = Calibration::Absolute;
            b.log.clear();
            assert_eq!(
                h.run(sensor.temperature(&mut b, &h)),
                Err(Invalid::Scale.into())
            );
            assert_eq!(b.log.len(), 0);
        }
        c.stop(&h);
    }
}

#[test]
fn inverse_and_forward() {
    for (scale, low, high, sample) in [
        (Scale::Tm5, 5240, 24_908, 24_977),
        (Scale::Tm7Linux, 3115, 14_096, -13_388),
    ] {
        let trips = test_trips(scale);
        let expected = Window {
            low: Some(low),
            high: Some(high),
            interval: 1,
        };
        assert_eq!(trips.window(), Ok(expected));
        assert_eq!(
            Trips {
                cold: None,
                ..trips
            }
            .window(),
            Ok(Window {
                high: None,
                ..expected
            })
        );
        assert_eq!(
            Trips { hot: None, ..trips }.window(),
            Ok(Window {
                low: None,
                ..expected
            })
        );
        assert_eq!(scale.temperature(14_450), Ok(sample));
        for (cold, hot) in [
            (None, None),
            (Some(-50_000), None),
            (None, Some(150_000)),
            (Some(0), Some(0)),
            (Some(2), Some(1)),
        ] {
            assert_eq!(
                Trips { hot, cold, ..trips }.window(),
                Err(Invalid::Window.into())
            );
        }
    }
    assert_eq!(Scale::Tm7.temperature(0x4000), Err(Invalid::Scale.into()));
    let mut irq = Irq {
        high: 0x80,
        ..Irq::default()
    };
    assert_eq!(Scale::Tm5.event(&irq, 8), Err(Invalid::Window.into()));
    assert_eq!(Scale::Tm5.event(&irq, 2), Ok(None));
    assert_eq!(Scale::Tm5.event(&irq, 7), Err(Fault::Data.into()));
    irq.codes[7] = Some(0x8000);
    assert_eq!(Scale::Tm5.event(&irq, 7), Err(Fault::Data.into()));
}
proptest! {
    #[test]
    fn quantized_trips(t in -40_000i32..=125_000){
        for scale in [Scale::Tm5,Scale::Tm7,Scale::Tm7Linux]{
            let trips=Trips{cold:Some(t),hot:None,..test_trips(scale)};
            let hi=trips.window().unwrap().high.unwrap();
            let lo=Trips{cold:None,hot:Some(t),..trips}.window().unwrap().low.unwrap();
            prop_assert!(lo<=hi&&hi-lo<=1);
            prop_assert!(scale.temperature(lo).unwrap()>=t);
            prop_assert!(scale.temperature(hi).unwrap()<=t);
        }
    }
}
fn setup(g: Generation) -> (Sim<FlatRegs>, TargetBus, Monitor, Scale) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = model::bus();
    let mut tm = Monitor::new(config(g, true));
    h.run(tm.start(&mut b, &h, (g == Adc5).then_some(Timers::LINUX)))
        .unwrap();
    let (scale, other) = if g == Adc5 {
        (Scale::Tm5, Scale::Tm7)
    } else {
        (Scale::Tm7, Scale::Tm5)
    };
    b.log.clear();
    assert_eq!(
        h.run(tm.arm_thermal(&mut b, &h, 0, channel(g), test_trips(scale))),
        Err(Invalid::Scale.into())
    );
    assert_eq!(
        h.run(tm.arm_thermal(&mut b, &h, 0, input(g), test_trips(other))),
        Err(Invalid::Scale.into())
    );
    assert_eq!(b.log.len(), 0);
    for slot in [1, 4, 7] {
        h.run(tm.arm_thermal(&mut b, &h, slot, input(g), test_trips(scale)))
            .unwrap();
    }
    let page = b.target::<Page>(config(g, true).page).unwrap();
    let window = test_trips(scale).window().unwrap();
    assert_eq!(page.slots[1], window.encode().unwrap());
    page.sample(1, 1000);
    page.sample(4, window.high.unwrap() + 1);
    page.sample(7, window.high.unwrap() + 2);
    page.sample(7, 500);
    b.log.clear();
    (h, b, tm, scale)
}
fn verify(irq: &Irq, scale: Scale) {
    assert_eq!((irq.low, irq.high), (0x82, 0x90));
    let high = test_trips(scale).window().unwrap().high.unwrap() + 1;
    for (slot, cold, hot, code) in [
        (1, false, true, 1000),
        (4, true, false, high),
        (7, true, true, 500),
    ] {
        assert_eq!(
            scale.event(irq, slot),
            Ok(Some(Event {
                cold,
                hot,
                temperature: scale.temperature(code).unwrap()
            }))
        );
    }
}

#[test]
fn cancelled_delivery() {
    for g in [Adc5, Adc7] {
        let (h, mut b, mut tm, scale) = setup(g);
        verify(&h.run(tm.take_irq(&mut b, &h)).unwrap(), scale);
        let count = b.log.len();
        assert!(count > 7);
        println!("{g:?} cancelled at {count} transfers");
        for nth in 1..=count {
            let (h, mut b, mut tm, scale) = setup(g);
            let mut stalled = PauseAfter::new(&mut b, nth);
            {
                let mut read = core::pin::pin!(tm.take_irq(&mut stalled, &h));
                assert!(hw::exec::step(read.as_mut()).is_pending());
            }
            if tm.pending() {
                assert_eq!(
                    h.run(tm.arm_thermal(&mut b, &h, 4, input(g), test_trips(scale))),
                    Err(Invalid::State.into())
                );
            }
            verify(&h.run(tm.take_irq(&mut b, &h)).unwrap(), scale);
            assert!(!tm.pending());
            assert_eq!(b.pending(config(g, true).page), 0);
            assert_eq!(h.run(tm.take_irq(&mut b, &h)).unwrap(), Irq::default());
            h.run(tm.stop(&mut b, &h)).unwrap();
        }
    }
}
#[test]
fn interrupted_teardown() {
    for g in [Adc5, Adc7] {
        let (h, mut b, mut tm, _) = setup(g);
        h.run(tm.take_irq(&mut b, &h)).unwrap();
        for nth in 1..=b.log.len() {
            let (h, mut b, mut tm, _) = setup(g);
            let mut stalled = PauseAfter::new(&mut b, nth);
            {
                let mut read = core::pin::pin!(tm.take_irq(&mut stalled, &h));
                assert!(hw::exec::step(read.as_mut()).is_pending());
            }
            h.run(tm.stop(&mut b, &h)).unwrap();
            assert!(!tm.pending());
            let p = config(g, true).page;
            assert_eq!(b.pending(p), 0);
            let page = b.target::<Page>(p).unwrap();
            assert_eq!(page.regs[0x48], 0);
            assert!(page.slots.iter().all(|v| v[4] == 0));
        }
    }
}
#[test]
fn failed_mask() {
    let (h, mut b, mut tm, scale) = setup(Adc5);
    let p = config(Adc5, true).page;
    b.target::<Page>(p)
        .unwrap()
        .inject(Some(Inject::Ignore(0x67 + 4 * 8)));
    assert_eq!(
        h.run(tm.take_irq(&mut b, &h)),
        Err(Fault::Comparator(4).into())
    );
    assert!(tm.pending());
    // New data must not replace the captured sample.
    b.target::<Page>(p).unwrap().sample(1, 8000);
    verify(&h.run(tm.take_irq(&mut b, &h)).unwrap(), scale);
    assert!(!tm.pending());
    assert_eq!(b.pending(p), 0);
    h.run(tm.arm_thermal(&mut b, &h, 7, input(Adc5), test_trips(scale)))
        .unwrap();
    b.target::<Page>(p).unwrap().sample(7, 600);
    assert_eq!(h.run(tm.take_irq(&mut b, &h)).unwrap().low, 128);
}
#[test]
fn new_event_after_partial_ack() {
    let (h, mut b, mut tm, scale) = setup(Adc7);
    let p = config(Adc7, true).page;
    b.target::<Page>(p).unwrap().inject(Some(Inject::Write(12)));
    assert!(h.run(tm.take_irq(&mut b, &h)).is_err());
    assert!(tm.pending());
    b.target::<Page>(p).unwrap().sample(1, 1234);
    b.log.clear();
    verify(&h.run(tm.take_irq(&mut b, &h)).unwrap(), scale);
    assert_eq!(b.log, [(p, 12, true, vec![0x90])]);
    assert!(!tm.pending());
    let next = h.run(tm.take_irq(&mut b, &h)).unwrap();
    assert_eq!(next.codes[1], Some(1234));
    assert_eq!((next.low, next.high), (2, 0));
}

#[test]
fn no_stale_sample() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = model::bus();
    for g in [Adc5, Adc7] {
        let cfg = config(g, false);
        let old = input(g);
        let next = qcom_vadc::Channel {
            id: old.id + 1,
            ..old
        };
        let mut c = Controller::new(cfg);
        h.run(c.start(&mut b, &h)).unwrap();
        let page = b.target::<Page>(cfg.page).unwrap();
        page.level(old.id, 1111);
        page.level(next.id, 2222);
        assert_eq!(h.run(c.read(&mut b, &h, old)), Ok(1111));
        b.target::<Page>(cfg.page)
            .unwrap()
            .inject(Some(Inject::Ignore(0x42)));
        assert_eq!(
            h.run(c.read(&mut b, &h, next)),
            Err(Fault::Settings(0x44).into())
        );
        assert_eq!(c.state(), qcom_vadc::State::Failed);
        h.run(c.start(&mut b, &h)).unwrap();
        assert_eq!(h.run(c.read(&mut b, &h, next)), Ok(2222));
        if g == Adc7 {
            let remote = qcom_vadc::Channel {
                id: next.id + 0x100,
                ..next
            };
            let page = b.target::<Page>(cfg.page).unwrap();
            page.level(remote.id, 3333);
            page.inject(Some(Inject::Ignore(0x40)));
            assert_eq!(
                h.run(c.read(&mut b, &h, remote)),
                Err(Fault::Settings(0x40).into())
            );
            h.run(c.start(&mut b, &h)).unwrap();
            assert_eq!(h.run(c.read(&mut b, &h, remote)), Ok(3333));
        }
    }
}

#[test]
fn dropped_setup() {
    for (g, scale, ignored, expected) in [
        (Adc5, Scale::Tm5, 0x70, 0x70),
        (Adc7, Scale::Tm7, 0x40, 0x40),
        (Adc7, Scale::Tm7, 0x49, 0x49),
    ] {
        let h = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut b = model::bus();
        let cfg = config(g, true);
        let mut tm = Monitor::new(cfg);
        h.run(tm.start(&mut b, &h, (g == Adc5).then_some(Timers::LINUX)))
            .unwrap();
        b.target::<Page>(cfg.page)
            .unwrap()
            .inject(Some(Inject::Ignore(ignored)));
        assert_eq!(
            h.run(tm.arm_thermal(&mut b, &h, 2, input(g), test_trips(scale))),
            Err(Fault::Settings(expected).into())
        );
        h.run(tm.stop(&mut b, &h)).unwrap();
        assert_eq!(b.target::<Page>(cfg.page).unwrap().slots[2][4], 0);
    }
}

#[test]
fn held_pair() {
    let (h, mut b, mut tm, scale) = setup(Adc7);
    let p = config(Adc7, true).page;
    b.target::<Page>(p)
        .unwrap()
        .inject(Some(Inject::Ignore(0x48)));
    assert_eq!(
        h.run(tm.take_irq(&mut b, &h)),
        Err(Fault::Settings(0x48).into())
    );
    assert!(tm.pending());
    // After acquisition but before the first sample is read, the device
    // measures another input. The held registers must be stable.
    h.run(tm.release(&mut b, &h)).unwrap();
    b.log.clear();
    let mut paused = PauseAfter::new(&mut b, 5);
    {
        let mut read = core::pin::pin!(tm.take_irq(&mut paused, &h));
        assert!(hw::exec::step(read.as_mut()).is_pending());
    }
    let dev = b.target::<Page>(p).unwrap();
    assert_eq!(dev.regs[0x48], 1);
    dev.sample(7, 1280);
    let mut data = [0; 2];
    h.run(p.read(&mut b, &h, 0xae, &mut data)).unwrap();
    assert_eq!(u16::from_le_bytes(data), 500);
    b.target::<Page>(p)
        .unwrap()
        .inject(Some(Inject::Ignore(0x48)));
    assert_eq!(
        h.run(tm.release(&mut b, &h)),
        Err(Fault::Settings(0x48).into())
    );
    assert!(tm.pending());
    h.run(tm.release(&mut b, &h)).unwrap();
    h.run(p.read(&mut b, &h, 0xae, &mut data)).unwrap();
    assert_eq!(u16::from_le_bytes(data), 1280);
    let event = h.run(tm.take_irq(&mut b, &h)).unwrap();
    assert_eq!(
        scale.event(&event, 7).unwrap().unwrap().temperature,
        scale.temperature(1280).unwrap()
    );
}
