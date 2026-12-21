//! Complete transaction path from the PMIC to ACPM firmware and back.
use gs_acpm_model::{CONFIG, Firmware, bind};
use i2c_acpm::{Config as BusConfig, Controller as Adapter};
use i2c_acpm_model::Speedy;
use s2mpg14::{
    Chip::{S2mpg14 as Main, S2mpg15 as Sub},
    Controller, Mode, Rail,
    bank::{METER, PM, TOP},
    calendar::Retained,
    meter::Rate,
    ntc::{Frequency, Thermistors},
    supply::Voltage,
};
use s2mpg14_model::{bank, bus, config};
use sim::{DMA_BASE, Sim};
const NTC: Thermistors = Thermistors {
    rate: Frequency::Hz2_5,
    enabled: 0x31,
    coefficients: [0x3a; 8],
};
const PORT: BusConfig = BusConfig { channel: 0 };
#[test]
fn separate_devices_one_channel() {
    let mut fw = Firmware::new(Speedy::default().with(0, bus(Main)).with(1, bus(Sub)));
    fw.add(2, gs_acpm::Kind::Queue, 8, 4, true);
    let sim = Sim::new(fw, DMA_BASE);
    let mut ipc = bind(sim.mmio(), CONFIG).unwrap();
    ipc.start(&sim).unwrap();
    let mut ch = ipc.channel::<4, _>(2, &sim).unwrap();
    let mut primary = Controller::new(config(Main));
    let mut secondary = Controller::new(config(Sub));
    let mut a = Adapter::new(&mut ch, PORT).unwrap();
    sim.run(primary.start(&mut a, &sim)).unwrap();
    sim.run(primary.power_controls(&mut a, &sim, &[0x44; 11]))
        .unwrap();
    let request = Voltage {
        min_uv: 601_000,
        max_uv: 625_000,
        rate: None,
    };
    sim.run(primary.set_voltage(&mut a, &sim, Rail::Buck(1), request))
        .unwrap();
    sim.run(primary.set_mode(&mut a, &sim, Rail::Buck(1), Mode::Mif))
        .unwrap();
    let mut b = Adapter::new(&mut ch, BusConfig { channel: 1 }).unwrap();
    sim.run(secondary.start(&mut b, &sim)).unwrap();
    sim.run(secondary.power_controls(&mut b, &sim, &[0xee; 10]))
        .unwrap();
    assert_eq!(
        sim.run(secondary.mode(&mut b, &sim, Rail::Buck(1))),
        Ok(Mode::Off)
    );
    sim.run(secondary.set_mode(&mut b, &sim, Rail::Boost, Mode::Normal))
        .unwrap();
    sim.run(secondary.configure_ntc(&mut b, &sim, NTC)).unwrap();
    sim.run(secondary.stop(&mut b, &sim)).unwrap();
    let mut a = Adapter::new(&mut ch, PORT).unwrap();
    assert_eq!(
        sim.run(primary.mode(&mut a, &sim, Rail::Buck(1))),
        Ok(Mode::Mif)
    );
    assert_eq!(
        sim.run(primary.voltage(&mut a, &sim, Rail::Buck(1)))
            .unwrap()
            .uv,
        606_250
    );
    sim.run(primary.stop(&mut a, &sim)).unwrap();
    ipc.stop(&sim).unwrap();
    sim.with_device(|fw, _| {
        let primary = fw.service.buses.get_mut(&0).unwrap();
        assert_eq!(&bank(primary, PM).reg[0x97..=0xa1], &[0x44; 11]);
        assert_eq!(bank(primary, TOP).reg[15], 0xf7);
        let secondary = fw.service.buses.get_mut(&1).unwrap();
        assert_eq!(&bank(secondary, PM).reg[0xa6..=0xaf], &[0xee; 10]);
        assert_eq!(bank(secondary, PM).reg[0x2d], 0xc0);
        assert_eq!(bank(secondary, TOP).reg[15], 0xf7);
    });
}
#[test]
fn retain_cleared_group_after_fault() {
    let mut p = Controller::new(config(Main));
    let h = hw::NopHal;
    let mut service = Speedy::default().with(0, bus(Main));
    hw::hal::block_on(
        async {
            let mut a = Adapter::new(&mut service, PORT).unwrap();
            p.start(&mut a, &h).await.unwrap();
            let target = service.buses.get_mut(&0).unwrap();
            bank(target, PM).reg[0] = 1;
            bank(target, METER).reg[0] = 4;
            service.failure = Some((service.commands.len() + 1, 1));
            let mut a = Adapter::new(&mut service, PORT).unwrap();
            assert!(p.events(&mut a, &h).await.is_err());
            let event = p.events(&mut a, &h).await.unwrap();
            assert_eq!(event.key, [Some(false), None]);
            assert_eq!(event.power_warnings(), 1);
            assert_eq!(p.events(&mut a, &h).await.unwrap().bits, 0);
        },
        || panic!("unexpected wait"),
    );
}
#[test]
fn futures() {
    gs_acpm_model::with_queue::<4>(|ch| {
        use regulator::Level;
        use s2mpg14::supply::{Levels, Power, Switch};
        let h = hw::NopHal;
        let mut b = Adapter::new(ch, PORT).unwrap();
        let mut p = Controller::new(config(Main));
        let curve = thermal::Curve::new(&[(3200, 1000), (64, 100_000)]).unwrap();
        {
            let f = p.watch_ntc(&mut b, &h, 0, curve, &[]);
            hw::testing::assert_send(&f);
            println!("watch {}", size_of_val(&f));
        }
        {
            let f = p.ntc_warnings(&mut b, &h, 0, curve, thermal::Window::default());
            hw::testing::assert_send(&f);
            println!("warnings {}", size_of_val(&f));
        }
        {
            let f = p.ntc_fault(&mut b, &h, 0, curve, 90_000);
            hw::testing::assert_send(&f);
            println!("fault {}", size_of_val(&f));
        }
        {
            let f = p.update_retained(&mut b, &h, Retained::OVERCURRENT, Retained::OVERCURRENT);
            hw::testing::assert_send(&f);
            println!("retained {}", size_of_val(&f));
        }
        {
            let f = p.configure_ntc(&mut b, &h, NTC);
            hw::testing::assert_send(&f);
            println!("ntc {}", size_of_val(&f));
        }
        {
            let f = p.start(&mut b, &h);
            hw::testing::assert_send(&f);
            println!("start {}", size_of_val(&f));
        }
        {
            let mut power = Power {
                pmic: &mut p,
                bus: &mut b,
            };
            let mut rail = Switch::new(Main, Rail::Buck(1), Mode::Normal).unwrap();
            let f = rail.level(&mut power, &h, 1);
            hw::testing::assert_send(&f);
            println!("level {}", size_of_val(&f));
        }
        {
            let mut power = Power {
                pmic: &mut p,
                bus: &mut b,
            };
            let rail = Switch::new(Main, Rail::Buck(1), Mode::Normal).unwrap();
            let table = [Voltage {
                min_uv: 601_000,
                max_uv: 625_000,
                rate: Some(1000),
            }];
            let mut provider = Levels::new(rail, &table).unwrap();
            let f = provider.level(&mut power, &h, 1);
            hw::testing::assert_send(&f);
            println!("voltage level {}", size_of_val(&f));
        }
        {
            let f = p.events(&mut b, &h);
            hw::testing::assert_send(&f);
            println!("events {}", size_of_val(&f));
        }
        {
            let f = p.time(&mut b, &h);
            hw::testing::assert_send(&f);
            println!("time {}", size_of_val(&f));
        }
        {
            let f = p.alarm_irq_enable(&mut b, &h, s2mpg14::calendar::Slot::A0, true);
            hw::testing::assert_send(&f);
            println!("alarm irq {}", size_of_val(&f));
        }
        {
            let f = p.set_alarm(
                &mut b,
                &h,
                s2mpg14::calendar::Slot::A0,
                rtc::RtcTime::new(2026, 1, 1, 0, 0, 0),
                127,
            );
            hw::testing::assert_send(&f);
            println!("set alarm {}", size_of_val(&f));
        }
        {
            let f = p.set_mode(&mut b, &h, Rail::Buck(1), Mode::Off);
            hw::testing::assert_send(&f);
            println!("mode {}", size_of_val(&f));
        }
        {
            let f = p.accumulate(&mut b, &h, Rate::Hz125.acquisition());
            hw::testing::assert_send(&f);
            println!("accumulate {}", size_of_val(&f));
        }
        {
            let f = p.stop(&mut b, &h);
            hw::testing::assert_send(&f);
            println!("stop {}", size_of_val(&f));
        }
    });
}

/// The mailbox transports commands to SPEEDY. The alarm is reported
/// by the PMIC interrupt group independently of mailbox completion.
#[test]
fn wake_via_acpm() {
    use hw::time::s;
    use rtc::RtcTime;
    use s2mpg14::{calendar::Slot, irq::main};
    let mut fw = Firmware::new(Speedy::default().with(0, bus(Main)));
    fw.add(2, gs_acpm::Kind::Queue, 8, 4, true);
    let sim = Sim::new(fw, DMA_BASE);
    let mut ipc = bind(sim.mmio(), CONFIG).unwrap();
    ipc.start(&sim).unwrap();
    let mut ch = ipc.channel::<4, _>(2, &sim).unwrap();
    let mut a = Adapter::new(&mut ch, PORT).unwrap();
    let mut cfg = config(Main);
    cfg.enabled = main::PWRONR;
    let mut p = Controller::new(cfg);
    let active = || sim.with_device(|m, _| m.service.buses[&0].irq_asserted(PM.addr));
    let t = RtcTime::new(2024, 2, 29, 23, 59, 57);
    let at = |n| RtcTime::from_secs(t.to_secs() + n);
    sim.run(p.start(&mut a, &sim)).unwrap();
    sim.run(p.init_rtc(&mut a, &sim, Some(t))).unwrap();
    sim.run(p.set_alarm(&mut a, &sim, Slot::A0, at(3), 0x7f))
        .unwrap();
    sim.run(p.set_alarm(&mut a, &sim, Slot::A1, at(6), 7))
        .unwrap();
    sim.run(p.alarm_irq_enable(&mut a, &sim, Slot::A0, true))
        .unwrap();
    assert_eq!(p.enabled(), main::PWRONR | main::RTCA0);
    sim.advance(s(2));
    assert!(!active());
    sim.advance(s(1));
    assert!(active());
    assert_eq!(sim.run(p.time(&mut a, &sim)), Ok(at(3)));
    assert!(sim.run(p.alarm(&mut a, &sim, Slot::A0)).unwrap().pending);
    assert_eq!(sim.run(p.events(&mut a, &sim)).unwrap().bits, main::RTCA0);
    assert!(!active());
    assert_eq!(sim.run(p.events(&mut a, &sim)).unwrap().bits, 0);
    sim.advance(s(3));
    assert!(!active());
    assert!(sim.run(p.alarm(&mut a, &sim, Slot::A1)).unwrap().pending);
    sim.run(p.alarm_irq_enable(&mut a, &sim, Slot::A1, true))
        .unwrap();
    assert!(active());
    assert_eq!(sim.run(p.events(&mut a, &sim)).unwrap().bits, main::RTCA1);
    sim.run(p.alarm_irq_enable(&mut a, &sim, Slot::A0, false))
        .unwrap();
    assert_eq!(p.enabled(), main::PWRONR | main::RTCA1);
    sim.advance(s(86_400));
    assert!(active());
    assert_eq!(sim.run(p.events(&mut a, &sim)).unwrap().bits, main::RTCA1);
    assert_eq!(sim.run(p.time(&mut a, &sim)), Ok(at(86_406)));
    sim.run(p.stop(&mut a, &sim)).unwrap();
}
