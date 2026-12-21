//! Per-input reads and independent comparator ownership.
use hw::{NopHal, hal::block_on};
use qcom_bcl::{
    Controller,
    CurrentTrip::{High, Severe},
    Fault, Input, Invalid, Level, Measurement, Reading, State, VoltageTrip,
    regs::{BCL_IBAT_HIGH, BCL_IBAT_READ, BCL_IBAT_TOO_HIGH, BCL_IRQ_STATUS, BCL_VBAT_READ},
};
use qcom_bcl_model::{CONFIG, Injection, Model, ModelConfig, PAGE, bus};
use spmi_model::{PauseAfter, TargetBus};
fn run<T>(f: impl Future<Output = T>) -> T {
    block_on(f, || {})
}

#[test]
fn individual_consumers() {
    let mut b = bus();
    let h = NopHal::new();
    let mut c = Controller::new(CONFIG);
    run(c.start(&mut b, &h)).unwrap();
    let trips = run(c.voltage_trips(&mut b, &h)).unwrap().unwrap();
    assert_eq!(VoltageTrip::Adc.threshold(trips), 3388);
    assert_eq!(VoltageTrip::Low.threshold(trips), 3100);
    assert_eq!(VoltageTrip::Severe.threshold(trips), 2925);
    let dev = b.target::<Model>(PAGE).unwrap();
    dev.conversion(-24, 77, 5);
    let inputs = [
        Input::Current(High),
        Input::Current(Severe),
        Input::Voltage(VoltageTrip::Adc),
        Input::Voltage(VoltageTrip::Low),
        Input::Voltage(VoltageTrip::Severe),
        Input::Alarm(Level::L0),
        Input::Alarm(Level::L1),
        Input::Alarm(Level::L2),
    ];
    for (id, input) in inputs.into_iter().enumerate() {
        assert_eq!(Input::from_id(id as u32), Some(input));
        let (reg, expected) = match id {
            0 | 1 => (BCL_IBAT_READ, Measurement::Current(Reading::Fresh(-1875))),
            2..=4 => (BCL_VBAT_READ, Measurement::Voltage(Reading::Fresh(3836))),
            _ => (BCL_IRQ_STATUS, Measurement::Alarm([1, 0, 4][id - 5])),
        };
        b.log.clear();
        assert_eq!(run(c.measure(&mut b, &h, input)), Ok(expected));
        assert_eq!(b.log.len(), 1);
        assert_eq!(b.log[0].1, reg);
        assert!(!b.log[0].2);
    }
    assert_eq!(Input::from_id(8), None);
    b.target::<Model>(PAGE).unwrap().conversion(0, 127, 2);
    assert_eq!(
        run(c.measure(&mut b, &h, inputs[1])),
        Ok(Measurement::Current(Reading::Cached(-1875)))
    );
    assert_eq!(
        run(c.measure(&mut b, &h, inputs[2])),
        Ok(Measurement::Voltage(Reading::Cached(3836)))
    );
    c.invalidate();
    assert_eq!(
        run(c.measure(&mut b, &h, inputs[0])),
        Ok(Measurement::Current(Reading::Unavailable))
    );
    assert_eq!(
        run(c.measure(&mut b, &h, inputs[3])),
        Ok(Measurement::Voltage(Reading::Unavailable))
    );
}

#[test]
fn alarm_survives_adc_fault() {
    let h = NopHal::new();
    let mut b = TargetBus::default().with(
        PAGE,
        Model::new(ModelConfig {
            voltage: false,
            ..ModelConfig::default()
        }),
    );
    let mut c = Controller::new(CONFIG);
    run(c.start(&mut b, &h)).unwrap();
    b.log.clear();
    let value = run(c.measure(&mut b, &h, Input::Voltage(VoltageTrip::Low)));
    assert_eq!(value, Ok(Measurement::Voltage(Reading::Unavailable)));
    assert_eq!(b.log.len(), 0);
    let d = b.target::<Model>(PAGE).unwrap();
    d.inject(Injection::Fail(BCL_IBAT_READ));
    assert!(run(c.sample(&mut b, &h)).is_err());
    assert_eq!(
        run(c.measure(&mut b, &h, Input::Alarm(Level::L1))),
        Ok(Measurement::Alarm(2))
    );
}

#[test]
fn separate_limits() {
    let mut b = bus();
    let h = NopHal::new();
    let mut c = Controller::new(CONFIG);
    let old = run(c.start(&mut b, &h)).unwrap().thresholds;
    for (which, ma, register, expected) in [
        (Severe, Some(5800), BCL_IBAT_TOO_HIGH, [old[0], 148]),
        (High, Some(4800), BCL_IBAT_HIGH, [122, 148]),
        (High, None, BCL_IBAT_HIGH, [old[0], 148]),
        (Severe, None, BCL_IBAT_TOO_HIGH, old),
    ] {
        b.log.clear();
        run(c.set_limit(&mut b, &h, which, ma)).unwrap();
        assert_eq!(c.thresholds(), expected);
        assert_eq!(b.log.len(), 2);
        assert_eq!(
            b.log[0],
            (
                PAGE,
                register,
                true,
                vec![expected[usize::from(which == Severe)]]
            )
        );
        assert_eq!(b.log[1], (PAGE, BCL_IBAT_HIGH, false, expected.to_vec()));
        run(c.set_limit(&mut b, &h, which, ma)).unwrap();
        assert_eq!(b.log.len(), 2);
    }
    b.log.clear();
    assert_eq!(
        run(c.set_limit(&mut b, &h, High, Some(5000))),
        Err(Invalid::Order.into())
    );
    assert_eq!(b.log.len(), 0);
    b.target::<Model>(PAGE)
        .unwrap()
        .inject(Injection::Ignore(BCL_IBAT_TOO_HIGH));
    assert_eq!(
        run(c.set_limit(&mut b, &h, Severe, Some(5000))),
        Err(Fault::Threshold.into())
    );
    assert_eq!(c.thresholds(), old);
    assert_eq!(c.state(), State::Failed);
    run(c.restore(&mut b, &h)).unwrap();
    assert_eq!(c.state(), State::Running);
}

#[test]
fn cancel_every_transfer() {
    let h = NopHal::new();
    let mut seen = 0;
    for at in 1..=40 {
        let mut b = bus();
        let mut c = Controller::new(CONFIG);
        let mut stalled = PauseAfter::new(&mut b, at);
        let result = {
            let mut f = core::pin::pin!(async {
                c.start(&mut stalled, &h).await?;
                c.set_limit(&mut stalled, &h, Severe, Some(5900)).await?;
                c.set_limit(&mut stalled, &h, High, Some(4700)).await?;
                c.measure(&mut stalled, &h, Input::Current(High)).await?;
                c.measure(&mut stalled, &h, Input::Voltage(VoltageTrip::Adc))
                    .await?;
                c.measure(&mut stalled, &h, Input::Alarm(Level::L0)).await?;
                c.restore(&mut stalled, &h).await?;
                c.stop(&mut stalled, &h).await
            });
            hw::exec::step(f.as_mut())
        };
        if let core::task::Poll::Ready(r) = result {
            r.unwrap();
            assert_eq!(seen, b.log.len());
            break;
        }
        seen += 1;
        if c.detected().is_none() {
            run(c.start(&mut b, &h)).unwrap();
        }
        if c.state() == State::Updating {
            let previous = c.thresholds();
            run(c.restore(&mut b, &h)).unwrap();
            let page = b.target::<Model>(PAGE).unwrap();
            assert_eq!(
                [page.reg(BCL_IBAT_HIGH), page.reg(BCL_IBAT_TOO_HIGH)],
                previous
            );
        }
        run(c.stop(&mut b, &h)).unwrap();
        assert_eq!(c.state(), State::Stopped);
        let page = b.target::<Model>(PAGE).unwrap();
        assert_eq!(
            [page.reg(BCL_IBAT_HIGH), page.reg(BCL_IBAT_TOO_HIGH)],
            ModelConfig::default().thresholds
        );
        assert_eq!(
            page.reg(qcom_bcl::regs::BCL_MONITOR_EN),
            ModelConfig::default().control
        );
    }
    assert!((16..40).contains(&seen));
    println!("interrupted {seen} BCL transfers");
}
