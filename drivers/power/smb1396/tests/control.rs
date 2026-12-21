//! Coupled pumps over I²C with a separately routed PMIC ADC.
mod common;
use common::{bring_up, vote, world, world_with};
use hw::{
    Bound, Kind,
    time::{ms, us},
};
use qcom_i2c_pmic::{Interrupts, Source, Trigger};
use qcom_vadc::{
    Generation::Adc5,
    scale::{Divider, Temperature},
};
use smb1396::{
    Config, Controller, Error, Fault, Invalid, Irq, Measurement, Path, Plan,
    Pump::{Primary, Secondary},
    Request, Sensor, State, Unsupported, Wait, regs,
};
use smb1396_model::{CONFIG, DOMAIN, Fault as Event, ModelConfig, ROUTING, inject, page};

#[test]
fn identify_before_writes() {
    let (s, mut b, mut c, probe) = world_with(ModelConfig {
        revisions: [2, 255],
        ..ModelConfig::default()
    });
    assert_eq!(
        s.run(c.start(&mut b, &s)),
        Err(Unsupported::Revision(255).into())
    );
    assert_eq!(probe.limits(), [] as [u32; 0]);
    assert_eq!(c.state(), State::New);
    let (s, mut b, mut c, probe) = world();
    let rev = s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!((rev.primary, rev.secondary), (3, Some(2)));
    let bus = &mut b.bus_mut().bus;
    assert_eq!(page(bus, Primary, true).get(regs::PERPH1_LOCK_SPARE), 0x40);
    assert_eq!(page(bus, Secondary, true).get(regs::PERPH1_LOCK_SPARE), 0);
    assert_eq!(
        page(bus, Primary, false).get(regs::PERPH0_SSUPPLY_CFG0),
        0x83
    );
    assert_eq!(
        page(bus, Secondary, false).get(regs::PERPH0_CFG_SDCDC),
        0x40
    );
    assert_eq!(page(bus, Secondary, false).get(regs::NOLOCK_SPARE), 0x20);
    assert_eq!(probe.sensor(), Some(Sensor::Temperature));
    assert!(probe.limits().iter().all(|&v| v == 0));
}
#[test]
fn single_path() {
    let (s, mut b, _, _) = world();
    assert!(
        Controller::new(Config {
            secondary: Some(CONFIG.primary),
            ..CONFIG
        })
        .is_err()
    );
    let mut c = Controller::new(Config {
        secondary: None,
        ..CONFIG
    })
    .unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(
        s.run(c.apply(&mut b, &s, vote(8_000_000))),
        Ok(Plan {
            primary_ua: 5_000_000,
            secondary_ua: 0
        })
    );
    assert_eq!(
        s.run(c.status(&mut b, &s, Secondary)),
        Err(Invalid::Secondary.into())
    );
    s.run(c.stop(&mut b, &s)).unwrap();
}

#[test]
fn live_transition() {
    let (s, mut b, mut c, probe) = bring_up();
    let bound = Bound::new(ms(1), us(50));
    let status = s.run(c.wait_switching(&mut b, &s, bound)).unwrap();
    assert!(status.paired() && status.switching());
    let single = Request::for_path(Path::QuickCharge3(4_000_000), 4_000_000);
    for req in [single, vote(4_000_000), single, vote(4_000_000)] {
        probe.clear();
        let new = s.run(c.apply(&mut b, &s, req)).unwrap();
        assert_eq!(new.dual(), req.allow_secondary);
        assert_eq!(probe.limits().last(), Some(&4_000_000));
        assert!(probe.limits().iter().all(|&n| n <= 4_000_000));
    }
    s.run(c.toggle(&mut b, &s)).unwrap();
    assert!(s.run(c.wait_switching(&mut b, &s, bound)).unwrap().paired());
    assert_eq!(
        page(&mut b.bus_mut().bus, Primary, false).get(regs::DIV2_CURRENT),
        7
    );
    assert_eq!(s.run(c.apply(&mut b, &s, vote(999_999))), Ok(Plan::OFF));
    assert_eq!(probe.limits().last(), Some(&0));
}
#[test]
fn converter_timeout_and_readback() {
    let (s, mut b, mut c, probe) = bring_up();
    inject(&mut b.bus_mut().bus, Secondary, Event::Stuck(true));
    let bound = Bound::new(us(120), us(40));
    let e = s.run(c.wait_switching(&mut b, &s, bound)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::Switching,
            ..
        }
    ));
    s.run(c.disable(&mut b, &s)).unwrap();
    inject(&mut b.bus_mut().bus, Secondary, Event::Stuck(false));
    inject(&mut b.bus_mut().bus, Secondary, Event::LoseLimit);
    assert_eq!(
        s.run(c.apply(&mut b, &s, vote(3_000_000))),
        Err(Fault::Readback(1).into())
    );
    assert_eq!(c.plan(), Some(Plan::OFF));
    assert_eq!(probe.limits().last(), Some(&0));
    inject(&mut b.bus_mut().bus, Primary, Event::Unplug);
    assert_eq!(
        s.run(c.apply(&mut b, &s, vote(3_000_000))),
        Err(Invalid::Source.into())
    );
    s.run(c.stop(&mut b, &s)).unwrap();
}
#[test]
fn parent_irq_and_suspend() {
    let (s, mut b, mut c, _) = bring_up();
    let mut irq = Interrupts::new(DOMAIN).unwrap();
    s.run(irq.start(&mut b, &s)).unwrap();
    let hot = Source {
        page: regs::PERPH0,
        bit: 1,
    };
    let limit = Source {
        page: regs::PERPH1,
        bit: 5,
    };
    for src in [hot, limit] {
        s.run(irq.configure(&mut b, &s, src, Trigger::Rising, true))
            .unwrap();
    }
    let last = s.run(c.status(&mut b, &s, Primary)).unwrap();
    c.suspend(&s).unwrap();
    assert_eq!(
        s.run(c.status(&mut b, &s, Primary)),
        Err(Invalid::State.into())
    );
    assert_eq!(c.cached(Primary), Some(last));
    let levels = Irq {
        first: 2,
        second: 0x20,
    };
    inject(&mut b.bus_mut().bus, Primary, Event::Lines(levels));
    c.resume(&s).unwrap();
    let [_, first, second] = s.run(irq.pending(&mut b, &s)).unwrap();
    c.on_irq(Irq { first, second });
    for src in [hot, limit] {
        s.run(irq.ack(&mut b, &s, src)).unwrap();
    }
    assert_eq!(c.take_irqs(), levels);
    assert_eq!(c.take_irqs(), Irq::default());
    let st = s.run(c.status(&mut b, &s, Primary)).unwrap();
    assert_eq!(st.lines, levels);
    assert_eq!(st.lines.summary(), 0x44);
    assert_eq!(
        s.run(c.apply(&mut b, &s, vote(4_000_000))),
        Err(Fault::Protection(2).into())
    );
    assert_eq!(c.state(), State::Idle);
    s.run(irq.stop(&mut b, &s)).unwrap();
}
#[test]
fn shared_pin_adc() {
    let (s, mut b, mut c, probe) = bring_up();
    let mut analog = qcom_vadc_model::bus();
    let config = qcom_vadc_model::config(Adc5, false);
    let mut adc = qcom_vadc::Controller::new(config);
    s.run(adc.start(&mut analog, &s)).unwrap();
    let mut channel = qcom_vadc_model::channel(Adc5);
    channel.id = 0x0e;
    for (sensor, raw) in [
        (Sensor::Current(Primary), 0x3872),
        (Sensor::Current(Secondary), 0x3000),
        (Sensor::Temperature, 0x3800),
    ] {
        analog
            .target::<qcom_vadc_model::Page>(config.page)
            .unwrap()
            .input(raw);
        let result = s
            .run(c.measure(&mut b, &s, sensor, async {
                assert_eq!(probe.sensor(), Some(sensor));
                let value = adc.read(&mut analog, &s, channel).await?;
                Temperature::Smb1398.convert(value, Divider::UNITY)
            }))
            .unwrap();
        let temp = (i64::from(raw) * 1_875_000 / 0x70e4 * 100 / 340 - 268_235) as i32;
        match sensor {
            Sensor::Temperature => assert_eq!(result, Measurement::MilliCelsius(temp)),
            Sensor::Current(_) => {
                assert_eq!(result, Measurement::Microamps(2_850_000 + temp * 340 / 32));
            }
        }
        assert_eq!(probe.sensor(), Some(Sensor::Temperature));
        assert!(!probe.contended());
    }
}
#[test]
fn adc_error_and_cancel() {
    let (s, mut b, mut c, probe) = bring_up();
    let sensor = Sensor::Current(Secondary);
    let e = s
        .run(c.measure(&mut b, &s, sensor, async { Err(Kind::Timeout) }))
        .unwrap_err();
    assert_eq!(e, Fault::Adc(Kind::Timeout).into());
    assert_eq!(probe.sensor(), Some(Sensor::Temperature));
    let sample = async { Ok::<_, Kind>(5) };
    assert!(
        s.run_within(us(5), c.measure(&mut b, &s, sensor, sample))
            .is_none()
    );
    assert_eq!(c.state(), State::Sensing);
    assert_eq!(probe.sensor(), Some(sensor));
    assert_eq!(s.run(c.disable(&mut b, &s)), Err(Invalid::State.into()));
    s.run(c.restore_sensor(&mut b, &s)).unwrap();
    assert_eq!(probe.sensor(), Some(Sensor::Temperature));
    assert!(!probe.contended());
    assert_eq!(
        page(&mut b.bus_mut().bus, Primary, false).get(regs::PERPH0_DIV2_SLAVE),
        0x81
    );
    let over = async { Ok::<_, Kind>(150_000) };
    assert_eq!(
        s.run(c.measure(&mut b, &s, Sensor::Temperature, over)),
        Err(Fault::Thermal(150_000).into())
    );
}
#[test]
fn abort_toggle() {
    let (s, mut b, mut c, probe) = bring_up();
    assert!(s.run_within(us(1), c.toggle(&mut b, &s)).is_none());
    assert_eq!(c.state(), State::Updating);
    assert!(c.plan().is_none());
    s.run(c.stop(&mut b, &s)).unwrap();
    assert_eq!(
        page(&mut b.bus_mut().bus, Primary, false).get(regs::DIV2_CURRENT),
        7
    );
    assert_eq!(probe.limits().last(), Some(&0));
    assert_eq!(c.state(), State::Stopped);
    s.run(c.start(&mut b, &s)).unwrap();
}
#[test]
fn send() {
    let hal = hw::NopHal::new();
    let mut b = qcom_geni::Controller::new(
        hw::testing::PresetMmio(&[
            (qcom_geni::regs::GENI_FW_REVISION_RO.offset, 0x300),
            (qcom_geni::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
            (qcom_geni::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000),
    )
    .unwrap();

    let mut b = qcom_i2c_pmic::Controller::new(&mut b, ROUTING).unwrap();
    let mut c = Controller::new(CONFIG).unwrap();
    {
        let f = c.start(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.apply(&mut b, &hal, vote(2_000_000));
        hw::testing::assert_send(&f);
        println!("apply {}", size_of_val(&f));
    }
    {
        let f = c.wait_switching(&mut b, &hal, Bound::new(ms(1), us(100)));
        hw::testing::assert_send(&f);
        println!("wait {}", size_of_val(&f));
    }
    {
        let f = c.measure(
            &mut b,
            &hal,
            Sensor::Current(Primary),
            core::future::ready(Ok::<i32, Kind>(0)),
        );
        hw::testing::assert_send(&f);
        println!("sample {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
