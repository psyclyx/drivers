//! Wired active-low parent, two clients, independent serial transports.
mod common;
use cirrus_dsp_model::Target;
use cs35l41::{Output, SpiPort};
use cs35l41_model as amp;
use cs40l26::{Effect, Event, I2cPort, Wave, irq::TRIGGER};
use cs40l26_model as haptic;
use exynos_pinctrl::{Controller, Group, Mode, Pin, regs::PINCTRL};
use exynos_pinctrl_model::PinModel;
use gpio::{Bias, Gpio};
use hw::{Kind, time::ms};
use i2c_model::SimI2c;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use spi_model::{SimSpi, TargetBus};

fn kind<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}
fn source(bus: &mut SimSpi) -> &mut amp::Amplifier {
    &mut bus
        .bus
        .target::<Target<amp::Amplifier>>(amp::CLIENT.cs)
        .unwrap()
        .device
}
fn wire(s: &Sim<PinModel>, pin: Pin, spi: &SimSpi, i2c: &SimI2c) {
    let active = spi.bus.irq_asserted(amp::CLIENT.cs) || i2c.bus.irq_asserted(haptic::CLIENT.addr);
    s.with_device(|m, _| m.input(pin, !active));
}

fn run(plan: &Removal) -> (Sim<PinModel>, Result<(), Kind>) {
    let group = Group::Peric0;
    let pin = group.named("gpp1", 0).unwrap();
    let s = Sim::new(PinModel::new(group), DMA_BASE);
    let mut pins = Controller::new(Faulty::new(s.mmio(), plan), group);
    let mut i2c = haptic::bus();
    let mut spi = SimSpi::new(TargetBus::default().with(amp::CLIENT.cs, amp::target()));
    let mut cfg = cs35l41::Config::new(amp::BOOST);
    let pad = cs35l41::ctrl::Pad {
        function: 2,
        output: true,
        inverted: false,
    };
    assert_eq!(cs35l41::irq::trigger(pad.function), Some(TRIGGER));
    cfg.options.pads[1] = Some(pad);
    let mut amplifier = cs35l41::Controller::new(cfg).unwrap();
    let mut firmware = common::Files::app();
    let mut actuator = cs40l26::Controller::new(common::config()).unwrap();
    let mut scratch = [0; 68];
    let result = s
        .run_within(ms(1000), async {
            wire(&s, pin, &spi, &i2c);
            pins.configure(pin, Mode::Input, Bias::Up, 1)
                .map_err(kind)?;
            pins.interrupt(pin, TRIGGER, None).map_err(kind)?;
            assert!(pins.get(pin).map_err(kind)?);
            {
                let mut output = SpiPort::new(&mut spi, amp::CLIENT, 32).unwrap();
                amplifier.start(&mut output, &s).await.unwrap();
                amplifier
                    .configure(&mut output, &s, amp::STREAM)
                    .await
                    .unwrap();
                amplifier.wait_lock(&mut output, &s).await.unwrap();
                amplifier
                    .play(&mut output, &s, Output::Direct, amp::LEVEL)
                    .await
                    .unwrap();
                let mut control = I2cPort::new(&mut i2c, haptic::CLIENT, &mut scratch).unwrap();
                actuator.start(&mut control, &s).await.unwrap();
                actuator
                    .boot(
                        &mut control,
                        &s,
                        common::input(&firmware.bytes),
                        &mut firmware.algorithms,
                        &mut [0; 512],
                    )
                    .await
                    .unwrap();
                actuator
                    .play(
                        &mut control,
                        &s,
                        Effect {
                            wave: Wave::Rom(2),
                            duration_ms: 20,
                            inverted: false,
                        },
                    )
                    .await
                    .unwrap();
            }
            source(&mut spi).inject(amp::Fault::Protection(cs35l41::irq::TEMP_ERR));
            i2c.bus
                .target_mut::<Target<haptic::Haptic>>(haptic::CLIENT.addr)
                .unwrap()
                .device
                .inject(haptic::Fault::Event(0x0100_0000));
            wire(&s, pin, &spi, &i2c);
            assert!(s.irq_asserted());
            assert!(pins.take_irq(pin).map_err(kind)?);
            pins.mask(pin).map_err(kind)?;
            assert!(!s.irq_asserted());
            {
                let mut output = SpiPort::new(&mut spi, amp::CLIENT, 32).unwrap();
                let report = amplifier
                    .service_irq(&mut output, &s)
                    .await
                    .unwrap()
                    .unwrap();
                assert_eq!(report.protection(), cs35l41::irq::TEMP_ERR);
            }
            assert!(!source(&mut spi).audible());
            wire(&s, pin, &spi, &i2c);
            assert!(!pins.get(pin).map_err(kind)?);
            {
                let mut control = I2cPort::new(&mut i2c, haptic::CLIENT, &mut scratch).unwrap();
                for (event, more) in [(Event::Triggered, true), (Event::Complete, false)] {
                    let report = actuator
                        .service_irq(&mut control, &s)
                        .await
                        .unwrap()
                        .unwrap();
                    assert_eq!((report.event, report.more), (Some(event), more));
                }
            }
            wire(&s, pin, &spi, &i2c);
            assert!(pins.get(pin).map_err(kind)?);

            // A new firmware event races the worker's return to level delivery.
            source(&mut spi).inject(amp::Fault::Event(0x0466));
            wire(&s, pin, &spi, &i2c);
            assert!(!s.irq_asserted());
            pins.interrupt(pin, TRIGGER, None).map_err(kind)?;
            assert!(!pins.get(pin).map_err(kind)?);
            assert!(s.irq_asserted());
            assert!(pins.take_irq(pin).map_err(kind)?);
            pins.mask(pin).map_err(kind)?;
            {
                let mut control = I2cPort::new(&mut i2c, haptic::CLIENT, &mut scratch).unwrap();
                assert!(
                    actuator
                        .service_irq(&mut control, &s)
                        .await
                        .unwrap()
                        .is_none()
                );
                let mut output = SpiPort::new(&mut spi, amp::CLIENT, 32).unwrap();
                let report = amplifier
                    .service_irq(&mut output, &s)
                    .await
                    .unwrap()
                    .unwrap();
                assert_eq!(report.event, Some(cs35l41::irq::Event::Speaker(4)));
            }
            assert!(!source(&mut spi).audible());
            wire(&s, pin, &spi, &i2c);
            pins.interrupt(pin, TRIGGER, None).map_err(kind)?;
            assert!(pins.get(pin).map_err(kind)?);
            assert!(!pins.take_irq(pin).map_err(kind)?);
            pins.mask(pin).map_err(kind)?;
            let mut control = I2cPort::new(&mut i2c, haptic::CLIENT, &mut scratch).unwrap();
            actuator.shutdown(&mut control, &s).await.unwrap();
            let mut output = SpiPort::new(&mut spi, amp::CLIENT, 32).unwrap();
            amplifier.stop(&mut output, &s).await.unwrap();
            amplifier.shutdown(&mut output, &s).await.unwrap();
            Ok(())
        })
        .expect("shared level did not drain");
    (s, result)
}
#[test]
fn active_low_shared_irq_and_every_pin_access() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let records = s.records();
    assert_eq!(audit::fences(&records, PINCTRL).next(), None);
    assert_eq!(audit::sync(&records, PINCTRL).next(), None);
    println!("Shared IRQ GPIO {} accesses", plan.accesses());
    for at in 0..=plan.accesses() {
        let next = Removal::after(at);
        match run(&next).1 {
            Ok(()) => assert_eq!(next.lost_reads(), 0, "at {at}"),
            Err(e) => assert_eq!(e, Kind::Gone, "at {at}"),
        }
    }
}
