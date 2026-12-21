//! Calibrated channels sharing an acquisition engine.
use adc::Voltage as _;
use qcom_vadc::{
    Calibration, Controller, Error, Fault,
    Generation::{Adc5, Adc7},
    Invalid, State,
    channel::Voltage,
    scale::Divider,
};
use qcom_vadc_model::{Page, bus, channel, config};
use sim::{DMA_BASE, FlatRegs, Sim};
#[test]
fn distinct_channels_and_bus_errors() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    for generation in [Adc5, Adc7] {
        let cfg = config(generation, false);
        let mut adc = Controller::new(cfg);
        h.run(adc.start(&mut b, &h)).unwrap();
        let a = Voltage {
            channel: channel(generation),
            divider: Divider::new(1, 4).unwrap(),
        };
        let mut other = a;
        other.channel.id ^= if generation == Adc5 { 3 } else { 0x100 };
        b.target::<Page>(cfg.page)
            .unwrap()
            .level(a.channel.id, 0x3872);
        b.target::<Page>(cfg.page)
            .unwrap()
            .level(other.channel.id, 0x70e4);
        assert_eq!(h.run(adc.microvolts(&mut b, &h, a)), Ok(3_750_000));
        assert_eq!(h.run(adc.microvolts(&mut b, &h, other)), Ok(7_500_000));
        let page = b.target::<Page>(cfg.page).unwrap();
        assert_eq!(page.conversions, [a.channel.id, other.channel.id]);
        page.level(a.channel.id, 0x8000);
        assert_eq!(
            h.run(adc.microvolts(&mut b, &h, a)),
            Err(Error::Device(Fault::Data))
        );
        assert_eq!(adc.state(), State::Failed);
    }
}
#[test]
fn absolute_only() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut adc = Controller::new(config(Adc7, false));
    h.run(adc.start(&mut b, &h)).unwrap();
    let mut ch = Voltage {
        channel: channel(Adc7),
        divider: Divider::UNITY,
    };
    assert_eq!(ch.scale(0x8000), Err(Fault::Data.into()));
    assert_eq!(ch.scale(0xffff), Ok(0));
    b.log.clear();
    for scale in [Calibration::Ratiometric, Calibration::None] {
        ch.channel.calibration = scale;
        assert_eq!(
            h.run(adc.microvolts(&mut b, &h, ch)),
            Err(Invalid::Scale.into())
        );
    }
    assert_eq!(b.log.len(), 0);
}
#[test]
fn send() {
    let mut b = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let h = hw::NopHal::new();
    let mut adc = Controller::new(config(Adc7, false));
    let ch = Voltage {
        channel: channel(Adc7),
        divider: Divider::UNITY,
    };
    let f = adc.microvolts(&mut b, &h, ch);
    hw::testing::assert_send(&f);
    println!("voltage {}", size_of_val(&f));
}

#[test]
fn calibrated_temperature() {
    use qcom_vadc::{
        channel::Thermometer,
        scale::{Curve, Temperature},
    };
    use thermal::Sensor as _;
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let cfg = config(Adc7, false);
    let mut adc = Controller::new(cfg);
    h.run(adc.start(&mut b, &h)).unwrap();
    let curve = Curve::new(&[(200_000, -25_000), (100_000, 25_000), (20_000, 65_000)]).unwrap();
    let mut sensor = Thermometer {
        adc: &mut adc,
        channel: channel(Adc7),
        divider: Divider::UNITY,
        scale: Temperature::Ratio(curve, 100_000),
    };
    b.log.clear();
    assert_eq!(
        h.run(sensor.temperature(&mut b, &h)),
        Err(Invalid::Scale.into())
    );
    sensor.channel.calibration = Calibration::Ratiometric;
    sensor.scale = Temperature::Ratio(curve, 0);
    assert_eq!(
        h.run(sensor.temperature(&mut b, &h)),
        Err(Invalid::Scale.into())
    );
    sensor.scale = Temperature::Die7;
    assert_eq!(
        h.run(sensor.temperature(&mut b, &h)),
        Err(Invalid::Scale.into())
    );
    assert_eq!(b.log.len(), 0);
    sensor.scale = Temperature::Ratio(curve, 100_000);
    b.target::<Page>(cfg.page)
        .unwrap()
        .level(sensor.channel.id, 8192);
    assert_eq!(h.run(sensor.temperature(&mut b, &h)), Ok(25_000));
    sensor.scale = Temperature::Thermistor(curve);
    assert_eq!(h.run(sensor.temperature(&mut b, &h)), Ok(65_000));
    sensor.channel.calibration = Calibration::Absolute;
    sensor.scale = Temperature::Die7;
    assert_eq!(
        h.run(sensor.temperature(&mut b, &h)),
        sensor.scale.convert(8192, sensor.divider)
    );
    let mut arb = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let f = sensor.temperature(&mut arb, &hw::NopHal);
    hw::testing::assert_send(&f);
    println!("temperature {}", size_of_val(&f));
}
