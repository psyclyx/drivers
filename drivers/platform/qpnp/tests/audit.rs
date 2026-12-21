//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, map, windows};
use qpnp::{
    Clock, Controller, Error, Pin, Timeouts, Vibrator,
    pins::{Function, Mode, Pad, Settings},
};
use qpnp_model::{MOTOR, PAGES, bus};
use sim::{DMA_BASE, Sim};
fn model() -> ArbModel {
    let mut dev = ArbModel::new(ModelConfig::default());
    for (i, page) in PAGES.into_iter().enumerate() {
        dev.assign(i as u16, page, 0, true);
    }
    dev.bus = bus();
    dev
}

fn run(plan: &Removal, thermal: bool) -> (Sim<ArbModel>, Result<(), Error>) {
    let mut dev = model();
    if thermal {
        let adc = qcom_vadc_model::config(qcom_vadc::Generation::Adc5, false).page;
        dev.assign(0, qpnp_model::THERMAL, 0, true);
        dev.assign(1, adc, 0, true);
        let mut bus = qcom_vadc_model::bus();
        let mut pmic = qpnp_model::Page::new(qpnp_model::THERMAL);
        pmic.set(0, 2);
        assert!(pmic.thermal_state(3));
        bus.attach(qpnp_model::THERMAL, pmic);
        bus.target::<qcom_vadc_model::Page>(adc)
            .unwrap()
            .input(0x1c39);
        dev.bus = bus;
    }
    let s = Sim::new(dev, DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut arb = Arb::new(
                windows(&m),
                ArbConfig {
                    channels: if thermal { 2 } else { 7 },
                    ..ArbConfig::HOLI
                },
            );
            arb.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            if thermal {
                use qcom_vadc::{
                    Controller as Adc,
                    Generation::Adc5,
                    channel::Thermometer,
                    scale::{Divider, Temperature},
                };
                use qpnp::{
                    TempAlarm,
                    alarm::{Config, Control, Source},
                };
                let mut adc = Adc::new(qcom_vadc_model::config(Adc5, false));
                if let Err(e) = adc.start(&mut arb, &s).await {
                    assert_eq!(e, qcom_vadc::Error::Gone);
                    return Err(Error::Gone);
                }
                let mut meter = Thermometer {
                    adc: &mut adc,
                    channel: qcom_vadc_model::channel(Adc5),
                    scale: Temperature::Die5,
                    divider: Divider::UNITY,
                };
                let mut alarm = TempAlarm::new(Config {
                    page: qpnp_model::THERMAL,
                    control: Control::Supervised,
                    critical: Some(115_000),
                    source: Source::Adc,
                });
                alarm.start(&mut arb, &s).await?;
                let t = alarm.sample_adc(&mut arb, &s, &mut meter).await?;
                assert_eq!(t.temperature, 115_000);
                alarm.set_critical(&mut arb, &s, Some(120_000)).await?;
                alarm.stop(&mut arb, &s).await?;
                adc.stop(&s);
                return Ok(());
            }
            let mut pon = Controller::new(qpnp_model::KEYS);
            pon.start(&mut arb, &s).await?;
            pon.keys(&mut arb, &s).await?;
            let mut reporter = pon.reporter(&mut arb, &s, None).await?;
            assert_eq!(
                reporter
                    .dispatch(&pon, &mut arb, &s, qpnp::input::Key::Power)
                    .await?,
                qpnp::input::Report::Tap
            );
            let mut key = Pin::probe(&mut arb, &s, qpnp_model::BANK, 2).await?;
            key.configure(
                &mut arb,
                &s,
                Mode::Input,
                Pad {
                    source: 0,
                    bias: gpio::Bias::Up,
                    buffer: qpnp::pins::Buffer::PushPull,
                    strength: 0,
                },
            )
            .await?;
            key.get(&mut arb, &s).await?;
            let snapshot = key.save(&mut arb, &s).await?;
            key.apply(
                &mut arb,
                &s,
                Settings {
                    function: Some(Function::Alternate(1)),
                    mode: Some(Mode::Output(false)),
                    strength: Some(2),
                    ..Settings::default()
                },
            )
            .await?;
            key.restore(&mut arb, &s, snapshot).await?;
            let mut rtc = Clock::new(qpnp_model::RTC, qpnp_model::ALARM, true);
            rtc.start(&mut arb, &s).await?;
            let now = rtc.time(&mut arb, &s).await?;
            rtc.set_alarm(
                &mut arb,
                &s,
                qpnp::Alarm {
                    time: rtc::RtcTime::from_secs(10),
                    enabled: true,
                },
            )
            .await?;
            rtc.set_time(&mut arb, &s, now).await?;
            rtc.alarm(&mut arb, &s).await?;
            rtc.ack(&mut arb, &s).await?;
            rtc.alarm_irq_enable(&mut arb, &s, false).await?;
            let mut motor = Vibrator::new(MOTOR, 3_000_000, Timeouts::LINUX);
            motor.start(&mut arb, &s, 2_400_000, 250).await?;
            motor.stop(&mut arb, &s).await?;
            pon.stop(&s);
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    for thermal in [false, true] {
        let plan = Removal::after(u64::MAX);
        let (s, r) = run(&plan, thermal);
        r.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, map()).count(), 0);
        assert_eq!(audit::sync(&trace, map()).count(), 0);
        assert!(plan.accesses() > 2);
        println!("thermal={thermal} {} accesses", plan.accesses());
        for k in 0..=plan.accesses() {
            let removal = Removal::after(k);
            match run(&removal, thermal).1 {
                Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
                Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
            }
        }
    }
}
