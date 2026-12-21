//! Key generation, GPIO variants, RTC rollover, thermal and motor controls.
use gpio::Bias;
use hw::{NopHal, testing::ZeroMmio, time::ms};
use proptest::prelude::*;
use qpnp::{
    Alarm, Clock, Controller, Error, Invalid, Keys, Pin, Timeouts, Unsupported, Vibrator,
    monitor::{Sdam, Thermal},
    pins::{Mode, Pad},
    wire,
};
use qpnp_model::{ALARM, Fault, KEY, MOTOR, PON, Page, RTC, SDAM, THERMAL, bus};
use rtc::RtcTime;
use sim::{DMA_BASE, FlatRegs, Sim};

fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}

#[test]
fn power_keys() {
    for (subtype, power, resin) in [(4, 1, 2), (5, 1, 2), (9, 128, 64)] {
        let sim = world();
        let mut bus = bus();
        bus.target::<Page>(PON).unwrap().set(5, subtype);
        let mut pon = Controller::new(qpnp_model::KEYS);
        sim.run(async {
            pon.start(&mut bus, &sim).await.unwrap();
            if subtype == 4 {
                let d = bus.target::<Page>(PON).unwrap();
                assert_eq!((d.reg(0x70), d.reg(0x71)), (3, 8));
            }
            for (v, keys) in [
                (
                    power,
                    Keys {
                        power: true,
                        resin: false,
                    },
                ),
                (
                    resin,
                    Keys {
                        power: false,
                        resin: true,
                    },
                ),
            ] {
                bus.target::<Page>(PON).unwrap().set(0x10, v);
                assert_eq!(pon.keys(&mut bus, &sim).await, Ok(keys));
            }
            pon.stop(&sim);
        });
    }
}
#[test]
fn gpio() {
    let sim = world();
    let mut bus = bus();
    sim.run(async {
        for subtype in [1, 5, 9, 13, 16, 17] {
            bus.target::<Page>(KEY).unwrap().set(5, subtype);
            let mut pin = Pin::probe(&mut bus, &sim, qpnp_model::BANK, 2)
                .await
                .unwrap();
            pin.configure(
                &mut bus,
                &sim,
                Mode::Input,
                Pad {
                    source: 0,
                    bias: gpio::Bias::Up,
                    buffer: qpnp::pins::Buffer::PushPull,
                    strength: 0,
                },
            )
            .await
            .unwrap();
            assert_eq!(
                pin.set(&mut bus, &sim, true).await,
                Err(Error::Invalid(Invalid::State))
            );
            pin.configure(
                &mut bus,
                &sim,
                Mode::Output(true),
                Pad {
                    bias: Bias::None,
                    strength: 2,
                    source: 0,
                    buffer: qpnp::pins::Buffer::PushPull,
                },
            )
            .await
            .unwrap();
            assert!(pin.get(&mut bus, &sim).await.unwrap());
            let line = gpio::Line {
                pin: (),
                active_low: true,
            };
            assert!(!line.sense(&mut pin, &mut bus, &sim).await.unwrap());
            line.drive(&mut pin, &mut bus, &sim, true).await.unwrap();
            assert!(line.sense(&mut pin, &mut bus, &sim).await.unwrap());
            assert!(!pin.get(&mut bus, &sim).await.unwrap());
            pin.disable(&mut bus, &sim).await.unwrap();
            assert_eq!(bus.target::<Page>(KEY).unwrap().reg(0x46), 0);
        }
    });
}
#[test]
fn clock_commit_and_alarm() {
    let sim = world();
    let mut bus = bus();
    let mut rtc = Clock::new(qpnp_model::RTC, qpnp_model::ALARM, false);
    sim.run(async {
        rtc.start(&mut bus, &sim).await.unwrap();
        let page = bus.target::<Page>(RTC).unwrap();
        page.clock(65_535);
        page.inject(Fault::Rollover);
        assert_eq!(rtc.time(&mut bus, &sim).await.unwrap().to_secs(), 65_536);
        let time = RtcTime::new(2026, 2, 14, 12, 30, 0);
        assert_eq!(
            rtc.set_time(&mut bus, &sim, time).await,
            Err(Error::Unsupported(Unsupported::ReadOnly))
        );
        let mut clock = Clock::new(qpnp_model::RTC, qpnp_model::ALARM, true);
        let alarm = Alarm {
            time: RtcTime::from_secs(time.to_secs() + 300),
            enabled: true,
        };
        clock.set_alarm(&mut bus, &sim, alarm).await.unwrap();
        clock.set_time(&mut bus, &sim, time).await.unwrap();
        assert_eq!(clock.time(&mut bus, &sim).await, Ok(time));
        assert_eq!(clock.alarm(&mut bus, &sim).await, Ok(alarm));
        bus.target::<Page>(ALARM).unwrap().set(0x10, 2);
        clock.ack(&mut bus, &sim).await.unwrap();
        assert_eq!(bus.target::<Page>(ALARM).unwrap().reg(0x10), 0);
        assert!(!clock.alarm(&mut bus, &sim).await.unwrap().enabled);
        assert_eq!(
            clock.set_time(&mut bus, &sim, RtcTime::from_secs(-1)).await,
            Err(Error::Invalid(Invalid::Time))
        );
    });
}
#[test]
fn motor() {
    let sim = world();
    let mut bus = bus();
    let mut v = Vibrator::new(MOTOR, 3_000_000, Timeouts::LINUX);
    sim.run_within(ms(5), async {
        assert_eq!(
            v.start(&mut bus, &sim, 3_001_000, 100).await,
            Err(Error::Invalid(Invalid::Drive))
        );
        let expiry = v.start(&mut bus, &sim, 2_999_900, 100).await.unwrap();
        assert_eq!(v.deadline(), Some(expiry));
        let page = bus.target::<Page>(MOTOR).unwrap();
        assert_eq!([page.reg(0x40), page.reg(0x41)], 3000u16.to_le_bytes());
        v.stop(&mut bus, &sim).await.unwrap();
        bus.target::<Page>(MOTOR).unwrap().inject(Fault::Stuck);
        assert!(matches!(
            v.start(&mut bus, &sim, 3_000_000, 250).await,
            Err(Error::Timeout { .. })
        ));
        assert_eq!(v.deadline(), None);
        assert_eq!(bus.target::<Page>(MOTOR).unwrap().reg(0x46), 0);
    })
    .unwrap();
}
#[test]
fn thermal_and_memory() {
    let sim = world();
    let mut bus = bus();
    sim.run(async {
        bus.target::<Page>(THERMAL).unwrap().set(8, 0x40);
        assert_eq!(
            Thermal::read(&mut bus, &sim, THERMAL).await,
            Ok(Thermal {
                stage: 2,
                trips: [90_000, 110_000, 140_000]
            })
        );
        let mut s = Sdam::probe(&mut bus, &sim, SDAM).await.unwrap();
        assert_eq!(s.size(), 128);
        let mut data = [0; 17];
        assert!(s.write(&mut bus, &sim, 0x42, &data).await.is_err());
        assert!(s.read(&mut bus, &sim, 0xb0, &mut data).await.is_err());
        s.write(&mut bus, &sim, 0xaf, &[88; 17]).await.unwrap();
        s.read(&mut bus, &sim, 0xaf, &mut data).await.unwrap();
        assert_eq!(data, [88; 17]);
    });
}
#[test]
fn futures() {
    let mut bus =
        qcom_spmi::Controller::new(qcom_spmi_model::windows(&ZeroMmio), qcom_spmi::Config::HOLI);
    let hal = NopHal::new();
    let mut pon = Controller::new(qpnp_model::KEYS);
    let mut motor = Vibrator::new(MOTOR, 3_000_000, Timeouts::LINUX);
    let mut clock = Clock::new(qpnp_model::RTC, qpnp_model::ALARM, true);
    {
        let f = pon.start(&mut bus, &hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = pon.keys(&mut bus, &hal);
        hw::testing::assert_send(&f);
        println!("keys {}", size_of_val(&f));
    }
    {
        let f = motor.start(&mut bus, &hal, 3_000_000, 100);
        hw::testing::assert_send(&f);
        println!("motor {}", size_of_val(&f));
    }
    {
        let f = clock.time(&mut bus, &hal);
        hw::testing::assert_send(&f);
        println!("clock {}", size_of_val(&f));
    }
    {
        let f = clock.set_time(&mut bus, &hal, RtcTime::UNIX_EPOCH);
        hw::testing::assert_send(&f);
        println!("set_time {}", size_of_val(&f));
    }
    {
        let f = clock.set_alarm(
            &mut bus,
            &hal,
            Alarm {
                time: RtcTime::UNIX_EPOCH,
                enabled: true,
            },
        );
        hw::testing::assert_send(&f);
        println!("set_alarm {}", size_of_val(&f));
    }
    {
        let f = clock.alarm_irq_enable(&mut bus, &hal, false);
        hw::testing::assert_send(&f);
        println!("alarm_irq_enable {}", size_of_val(&f));
    }
    {
        let f = clock.ack(&mut bus, &hal);
        hw::testing::assert_send(&f);
        println!("ack {}", size_of_val(&f));
    }
    {
        let f = Pin::probe(&mut bus, &hal, qpnp_model::BANK, 2);
        hw::testing::assert_send(&f);
        println!("gpio {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn fields(raw in 0..4_000_000u32,idx in any::<u8>(),off in any::<u8>(),len in 0usize..300){
        let us=u64::from(raw.clamp(62,250_000));
        prop_assert_eq!(wire::debounce(raw),(us*16384/1_000_000).ilog2()as u8);
        prop_assert_eq!(wire::ldo(raw),(1_504_000..=3_544_000).contains(&raw).then_some(((raw/8000+u32::from(!raw.is_multiple_of(8000)))*8)as u16));
        prop_assert_eq!(wire::range(idx,off,len),len>0&&off>=64&&usize::from(off)+len<=(64+usize::from(idx)).min(256));
        prop_assert_eq!(wire::stage(true,idx),((idx/16%8).div_ceil(2)).min(3));
        prop_assert_eq!(wire::thresholds(false,idx)[0],105_000+u32::from(idx%4)*5000);
    }
}

#[test]
fn typed_sdam_checks_kind_then_size_before_exposing_cells() {
    let sim = world();
    let mut bus = bus();
    let page = sim.run(Sdam::probe_typed(&mut bus, &sim, SDAM)).unwrap();
    assert_eq!(page.size(), 128);
    bus.target::<Page>(SDAM).unwrap().set(4, 0x10);
    bus.log.clear();
    assert!(matches!(
        sim.run(Sdam::probe_typed(&mut bus, &sim, SDAM)),
        Err(Error::Unsupported(Unsupported::Sdam(0x10)))
    ));
    assert_eq!(bus.log.len(), 1);
    assert_eq!(bus.log[0].1, 4);
    assert!(sim.run(Sdam::probe(&mut bus, &sim, SDAM)).is_ok());
    let target = bus.target::<Page>(SDAM).unwrap();
    target.set(4, 0x2e);
    target.set(0x44, 0);
    assert!(matches!(
        sim.run(Sdam::probe_typed(&mut bus, &sim, SDAM)),
        Err(Error::Device(qpnp::Fault::Size(0)))
    ));
    assert!(!bus.log.iter().any(|t| t.2));
}

#[test]
fn sdam_cell() {
    let sim = world();
    let mut bus = bus();
    sim.run(async {
        let mut page = Sdam::probe(&mut bus, &sim, SDAM).await.unwrap();
        let mut data = [0; 9];
        data[0] = 0x80;
        data[8] = 0x40;
        page.write(&mut bus, &sim, 0x70, &data).await.unwrap();
        let cell = nvmem::Cell::bits(0x70, 9, 7, 64).unwrap();
        assert_eq!(
            cell.read(&mut page, &mut bus, &sim).await,
            Ok((1u64 << 63) | 1)
        );
        cell.write(&mut page, &mut bus, &sim, 0x0123_4567_89ab_cdef)
            .await
            .unwrap();
        assert_eq!(
            cell.read(&mut page, &mut bus, &sim).await,
            Ok(0x0123_4567_89ab_cdef)
        );
        let protected = nvmem::Cell::bytes(0x44, 1).unwrap();
        assert_eq!(
            protected.write(&mut page, &mut bus, &sim, 5).await,
            Err(hw::Kind::Unsupported)
        );
        let invalid = nvmem::Cell::bytes(0x140, 1).unwrap();
        assert_eq!(
            invalid.read(&mut page, &mut bus, &sim).await,
            Err(Error::Invalid(Invalid::Range))
        );
    });
}
