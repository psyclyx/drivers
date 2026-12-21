//! SPMI brightness, calibration, fault containment and timed outputs.
use hw::time::ms;
use proptest::prelude::*;
use qcom_wled::{
    Battery, Controller, Error, Fault, Invalid, Light, Modulator, Source, State, Unsupported, Width,
};
use qcom_wled_model::{BATTERY, Boost, CONFIG, CONTROL, SINK, Sinks, bus};
use sim::{DMA_BASE, FlatRegs, Sim};

#[test]
fn setup_and_blank() {
    let mut b = bus();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    let control = b.target::<Boost>(CONTROL).unwrap();
    assert!(!control.enabled());
    assert_eq!(&control.page.0[0x4c..=0x4e], &[7, 4, 5]);
    let sink = b.target::<Sinks>(SINK).unwrap();
    assert_eq!(sink.strings(), 5);
    assert_eq!(sink.page.0[0x51], 2);
    assert_eq!(sink.page.0[0x72], 8);
    assert_eq!(sink.page.0[0x82], 0);
    assert_eq!(sink.page.0[0x92], 8);
    assert_eq!(sink.page.0[0xb5], 0x51);
    assert_eq!(s.run(c.brightness(&mut b, &s, 1)), Ok(4));
    assert!(b.target::<Boost>(CONTROL).unwrap().enabled());
    assert_eq!(b.target::<Sinks>(SINK).unwrap().levels, [4, 0]);
    let before = b.log.len();
    assert_eq!(
        s.run(c.brightness(&mut b, &s, 4096)),
        Err(Error::Invalid(Invalid::Level))
    );
    assert_eq!(b.log.len(), before);
    s.run(c.brightness(&mut b, &s, 4095)).unwrap();
    assert_eq!(b.target::<Sinks>(SINK).unwrap().levels[0], 4095);
    s.run(c.brightness(&mut b, &s, 0)).unwrap();
    assert!(!b.target::<Boost>(CONTROL).unwrap().enabled());
    s.run(c.stop(&mut b, &s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn low_level() {
    for rev in [5, 6] {
        let mut b = bus();
        b.target::<Boost>(CONTROL).unwrap().page.0[1] = rev;
        let s = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut cfg = CONFIG;
        cfg.path = Modulator::B;
        cfg.source = Source::None;
        cfg.width = Width::Bits15;
        let mut c = Controller::new(cfg).unwrap();
        s.run(c.start(&mut b, &s)).unwrap();
        let t = s.now();
        assert_eq!(s.run(c.brightness(&mut b, &s, 2)), Ok(32));
        assert_eq!(s.now().since(t), ms(15));
        assert_eq!(b.target::<Sinks>(SINK).unwrap().levels, [0, 32]);
        let page = &b.target::<Boost>(CONTROL).unwrap().page.0;
        if rev == 6 {
            assert_eq!(page[0x58], 1);
        } else {
            assert_eq!(page[0xe5], 32);
        }
    }
}
#[test]
fn boot() {
    let mut b = bus();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(CONFIG).unwrap();
    b.target::<Boost>(CONTROL).unwrap().page.0[0x46] = 128;
    b.target::<Sinks>(SINK).unwrap().page.0[0x53..=0x54].copy_from_slice(&[0xed, 0xb]);
    s.run(c.handoff(&mut b, &s)).unwrap();
    assert_eq!(c.level(), 0xbed);
    assert!(b.log.iter().all(|(_, _, write, _)| !*write));
}
#[test]
fn open_string() {
    let mut b = bus();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.brightness(&mut b, &s, 308)).unwrap();
    let m = b.target::<Boost>(CONTROL).unwrap();
    m.open = 4;
    m.fault = 2;
    for _ in 0..3 {
        s.run(c.on_irq(&mut b, &s)).unwrap();
    }
    assert_eq!((c.strings(), c.level()), (1, 308));
    let sink = b.target::<Sinks>(SINK).unwrap();
    assert_eq!(sink.levels[0], 308);
    assert_eq!(sink.strings(), 1);
    assert_eq!(sink.page.0[0xb1], 16);
    assert_eq!(sink.page.0[0x51], 2);
    assert_eq!(
        s.run(c.on_irq(&mut b, &s)),
        Err(Error::Device(Fault::Converter(2)))
    );
    assert!(!b.target::<Boost>(CONTROL).unwrap().enabled());
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn no_strings() {
    let mut b = bus();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(CONFIG).unwrap();
    let m = b.target::<Boost>(CONTROL).unwrap();
    m.open = 15;
    m.fault = 0x10;
    assert_eq!(
        s.run(c.start(&mut b, &s)),
        Err(Error::Device(Fault::Strings))
    );
    assert_eq!(c.strings(), 0);
    assert!(!b.target::<Boost>(CONTROL).unwrap().enabled());
    assert_eq!(b.target::<Sinks>(SINK).unwrap().strings(), 0);
}
#[test]
fn output_timers() {
    let mut b = bus();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(
        s.run(c.flash(&mut b, &s, Light::Flash, 94, BATTERY)),
        Ok(90)
    );
    let sink = b.target::<Sinks>(SINK).unwrap();
    assert_eq!((sink.flash_ma, sink.page.0[0xb0]), (45, 128));
    assert_eq!(
        s.run(c.brightness(&mut b, &s, 100)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(c.flash_off(&mut b, &s)).unwrap();
    assert_eq!(
        s.run(c.flash(&mut b, &s, Light::Torch, 64, BATTERY)),
        Err(Error::Invalid(Invalid::Level))
    );
    assert_eq!(
        s.run(c.flash(&mut b, &s, Light::Torch, 40, BATTERY)),
        Ok(40)
    );
    s.run(c.on_irq(&mut b, &s)).unwrap();
    assert_eq!(c.light(), None);
    assert_eq!(b.target::<Sinks>(SINK).unwrap().page.0[0xb0], 0);
}
#[test]
fn rollback() {
    let mut b = bus();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.brightness(&mut b, &s, 190)).unwrap();
    b.target::<Sinks>(SINK).unwrap().fail = Some(0x65);
    assert_eq!(
        s.run(c.brightness(&mut b, &s, 453)),
        Err(Error::Device(Fault::Bus(hw::Kind::Device)))
    );
    assert_eq!(c.state(), State::Failed);
    assert!(!b.target::<Boost>(CONTROL).unwrap().enabled());
    s.run(c.stop(&mut b, &s)).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
}
#[test]
fn limits() {
    let mut cfg = CONFIG;
    cfg.width = Width::Bits15;
    assert_eq!(cfg.validate(), Err(Error::Unsupported(Unsupported::Cabc)));
    cfg.source = Source::None;
    cfg.strings = 0;
    assert_eq!(cfg.validate(), Err(Error::Invalid(Invalid::Config)));
    cfg.strings = 1;
    cfg.boost_ma = 526;
    assert_eq!(cfg.validate(), Err(Error::Invalid(Invalid::Limit)));
    assert_eq!(
        Battery {
            ocv_mv: 300,
            ..BATTERY
        }
        .budget(6, 3, 50),
        0
    );
}
proptest! {
#[test]
fn budget(ocv_mv in any::<u16>(),load_ma in any::<u16>(),resistance_mohm in any::<u16>(),leds in any::<u8>(),n in 0u8..=5,ma in any::<u8>()){
let b=Battery{ocv_mv,load_ma,resistance_mohm};
let value=b.budget(leds,n,ma);
prop_assert!(value<=u16::from(n)*u16::from(ma.min(60)));
}
}
#[test]
fn futures() {
    let mut b = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let hal = hw::NopHal::new();
    let mut c = Controller::new(CONFIG).unwrap();
    {
        let f = c.handoff(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("handoff {}", size_of_val(&f));
    }
    {
        let f = c.start(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.brightness(&mut b, &hal, 515);
        hw::testing::assert_send(&f);
        println!("brightness {}", size_of_val(&f));
    }
    {
        let f = c.calibrate(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("calibrate {}", size_of_val(&f));
    }
    {
        let f = c.on_irq(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("irq {}", size_of_val(&f));
    }
    {
        let f = c.flash(&mut b, &hal, Light::Flash, 40, BATTERY);
        hw::testing::assert_send(&f);
        println!("flash {}", size_of_val(&f));
    }
}

#[test]
fn handoff_checks_electrical_limits_and_enabled_outputs() {
    use qcom_wled::regs::{
        CURRENT, FLASH_CTL, FLASH_FSC, FLASH_SINKS, ILIM, MOD_A, OVP, SELECT, SINKS, SWITCH, TIMER,
        WIDTH,
    };
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    for (page, reg, value) in [
        (CONTROL, ILIM, 6),
        (CONTROL, OVP, 0),
        (CONTROL, SWITCH, 0),
        (SINK, SINKS, 0x70),
        (SINK, CURRENT + 32, 9),
        (SINK, SELECT, 1),
        (SINK, WIDTH, 1),
        (SINK, MOD_A, 0),
        (SINK, TIMER, 0),
        (SINK, TIMER, 0xd1),
        (SINK, TIMER, 0x59),
        (SINK, FLASH_CTL, 192),
        (SINK, FLASH_SINKS, 0x20),
    ] {
        let mut b = bus();
        let mut c = Controller::new(CONFIG).unwrap();
        if page == CONTROL {
            b.target::<Boost>(CONTROL).unwrap().page.0[usize::from(reg)] = value;
        } else {
            b.target::<Sinks>(SINK).unwrap().page.0[usize::from(reg)] = value;
        }
        assert!(s.run(c.handoff(&mut b, &s)).is_err());
        assert_eq!(c.state(), State::Failed);
        assert!(b.log.iter().all(|(_, _, write, _)| !*write));
        s.run(c.stop(&mut b, &s)).unwrap();
        s.run(c.start(&mut b, &s)).unwrap();
        let mut next = Controller::new(CONFIG).unwrap();
        s.run(next.handoff(&mut b, &s)).unwrap();
    }
    let mut b = bus();
    let sinks = b.target::<Sinks>(SINK).unwrap();
    sinks.page.0[usize::from(FLASH_CTL)] = 64;
    sinks.page.0[usize::from(FLASH_FSC)] = 6;
    let mut c = Controller::new(CONFIG).unwrap();
    assert_eq!(
        s.run(c.handoff(&mut b, &s)),
        Err(Error::Invalid(Invalid::Limit))
    );
    b.target::<Sinks>(SINK).unwrap().page.0[usize::from(FLASH_FSC)] = 4;
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(c.handoff(&mut b, &s)).unwrap();
    assert_eq!(c.light(), Some(Light::Torch));
}

#[test]
fn interrupted_low_level_restores_hold() {
    use qcom_wled::regs::{HOLD, TEST4};
    for (rev, reg, mask) in [(5, TEST4, 32), (6, HOLD, 1)] {
        for second in [false, true] {
            let s = Sim::new(FlatRegs::new(0), DMA_BASE);
            let mut b = bus();
            let boost = b.target::<Boost>(CONTROL).unwrap();
            boost.page.0[1] = rev;
            boost.page.0[usize::from(reg)] = mask;
            let mut cfg = CONFIG;
            cfg.source = Source::None;
            cfg.timeouts.soft_start = ms(16);
            cfg.timeouts.hold = ms(9);
            let mut c = Controller::new(cfg).unwrap();
            s.run(c.start(&mut b, &s)).unwrap();
            {
                let mut future = core::pin::pin!(c.brightness(&mut b, &s, 1));
                assert!(hw::exec::step(future.as_mut()).is_pending());
                if second {
                    s.advance(ms(16));
                    assert!(hw::exec::step(future.as_mut()).is_pending());
                }
            }
            assert_eq!(c.state(), State::Busy);
            let boost = b.target::<Boost>(CONTROL).unwrap();
            assert_eq!(boost.page.0[usize::from(reg)], 0);
            boost.ignore = Some(reg);
            assert_eq!(
                s.run(c.stop(&mut b, &s)),
                Err(Error::Device(Fault::Latch(reg)))
            );
            let boost = b.target::<Boost>(CONTROL).unwrap();
            assert!(!boost.enabled());
            boost.ignore = None;
            s.run(c.stop(&mut b, &s)).unwrap();
            assert_eq!(
                b.target::<Boost>(CONTROL).unwrap().page.0[usize::from(reg)],
                mask
            );
            s.run(c.start(&mut b, &s)).unwrap();
            let before = s.now();
            s.run(c.brightness(&mut b, &s, 1)).unwrap();
            assert_eq!(s.now().since(before), ms(25));
        }
    }
}

#[test]
fn low_level_spmi_boundaries() {
    use qcom_wled::regs::HOLD;
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut cfg = CONFIG;
    cfg.source = Source::None;
    cfg.timeouts.soft_start = ms(0);
    cfg.timeouts.hold = ms(0);
    let mut count = 0;
    for nth in 0..64 {
        let mut adapter = bus();
        let mut controller = Controller::new(cfg).unwrap();
        s.run(controller.start(&mut adapter, &s)).unwrap();
        adapter.target::<Boost>(CONTROL).unwrap().page.0[usize::from(HOLD)] = 1;
        let mut paused = spmi_model::PauseAfter::new(adapter, nth);
        let finished = {
            let mut set = core::pin::pin!(controller.brightness(&mut paused, &s, 1));
            hw::exec::step(set.as_mut())
        };
        let mut adapter = paused.into_inner();
        if finished.is_ready() {
            assert_eq!(finished, core::task::Poll::Ready(Ok(4)));
            if nth > 0 {
                break;
            }
            continue;
        }
        count += 1;
        assert_eq!(controller.state(), State::Busy);
        s.run(controller.stop(&mut adapter, &s)).unwrap();
        let boost = adapter.target::<Boost>(CONTROL).unwrap();
        assert!(!boost.enabled());
        assert_eq!(boost.page.0[usize::from(HOLD)], 1);
    }
    println!("{count} SPMI cancellation points");
    assert!(count > 10 && count < 63);
}

proptest! {
    #[test]
    fn pulse_timers(a in 0usize..8,b in 0usize..8){
        let times=[50,100,200,400,600,800,1000,1200];
        let mut flash=CONFIG.flash.unwrap();
        flash.torch.timer_ms=times[a];
        flash.flash.timer_ms=times[b];
        prop_assert_eq!(flash.timers(),Ok((a as u8)<<4|b as u8));
        flash.torch.timer_ms+=1;
        prop_assert_eq!(flash.timers(),Err(Error::Invalid(Invalid::Timing)));
    }
}

#[test]
fn flash_current_and_timer_must_be_confirmed_before_enable() {
    use qcom_wled::regs::{FLASH_CTL, FLASH_FSC, FLASH_SINKS, TIMER};
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    for offset in [TIMER, FLASH_SINKS, FLASH_FSC] {
        let mut b = bus();
        let mut c = Controller::new(CONFIG).unwrap();
        let sink = b.target::<Sinks>(SINK).unwrap();
        sink.page.0[usize::from(offset)] = 0xff;
        sink.ignore = Some(offset);
        let result = s.run(c.start(&mut b, &s));
        if offset == FLASH_FSC {
            result.unwrap();
            assert!(
                s.run(c.flash(&mut b, &s, Light::Torch, 20, BATTERY))
                    .is_err()
            );
        } else {
            assert!(result.is_err(), "{offset:#x}");
        }
        assert_eq!(c.state(), State::Failed);
        let sink = b.target::<Sinks>(SINK).unwrap();
        assert_eq!(sink.page.0[usize::from(FLASH_CTL)], 0);
        assert_eq!(sink.flash_ma, 0);
        sink.ignore = None;
        s.run(c.stop(&mut b, &s)).unwrap();
        s.run(c.start(&mut b, &s)).unwrap();
        s.run(c.flash(&mut b, &s, Light::Torch, 20, BATTERY))
            .unwrap();
        assert_eq!(b.target::<Sinks>(SINK).unwrap().flash_ma, 10);
    }
}

#[test]
fn a_lost_flash_disable_blocks_power_release() {
    let mut b = bus();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.flash(&mut b, &s, Light::Flash, 90, BATTERY))
        .unwrap();
    b.target::<Sinks>(SINK).unwrap().ignore = Some(qcom_wled::regs::FLASH_CTL);
    assert!(s.run(c.stop(&mut b, &s)).is_err());
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.light(), Some(Light::Flash));
    b.target::<Sinks>(SINK).unwrap().ignore = None;
    s.run(c.stop(&mut b, &s)).unwrap();
    assert_eq!(c.light(), None);
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn failed_or_cancelled_irq_status_requires_shutdown() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    for (nth, offset) in [(1, qcom_wled::regs::RT), (2, qcom_wled::regs::STATUS)] {
        for pause in [false, true] {
            let mut c = Controller::new(CONFIG).unwrap();
            let mut b = bus();
            s.run(c.start(&mut b, &s)).unwrap();
            s.run(c.brightness(&mut b, &s, 400)).unwrap();
            let boost = b.target::<Boost>(CONTROL).unwrap();
            boost.fault = 4;
            if pause {
                let mut paused = spmi_model::PauseAfter::new(b, nth);
                assert!(hw::exec::step(core::pin::pin!(c.on_irq(&mut paused, &s))).is_pending());
                b = paused.into_inner();
                assert_eq!(c.state(), State::Busy);
            } else {
                boost.fail = Some(offset);
                assert_eq!(
                    s.run(c.on_irq(&mut b, &s)),
                    Err(Error::Device(Fault::Bus(hw::Kind::Device)))
                );
                assert_eq!(c.state(), State::Failed);
                assert!(!b.target::<Boost>(CONTROL).unwrap().enabled());
            }
            assert_eq!(
                s.run(c.brightness(&mut b, &s, 400)),
                Err(Error::Invalid(Invalid::State))
            );
            s.run(c.stop(&mut b, &s)).unwrap();
            assert!(!b.target::<Boost>(CONTROL).unwrap().enabled());
            b.target::<Boost>(CONTROL).unwrap().fault = 0;
            s.run(c.start(&mut b, &s)).unwrap();
        }
    }
}

#[test]
fn stale_configuration_must_not_drive_the_leds() {
    use qcom_wled::regs::{CURRENT, FEEDBACK, ILIM, OVP};
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    for offset in [OVP, ILIM, CURRENT, FEEDBACK] {
        let mut b = bus();
        let mut c = Controller::new(CONFIG).unwrap();
        if offset == CURRENT {
            let sink = b.target::<Sinks>(SINK).unwrap();
            sink.page.0[usize::from(offset)] = 15;
            sink.ignore = Some(offset);
        } else {
            let boost = b.target::<Boost>(CONTROL).unwrap();
            boost.page.0[usize::from(offset)] = 0;
            boost.ignore = Some(offset);
        }
        if offset == FEEDBACK {
            s.run(c.start(&mut b, &s)).unwrap();
            b.target::<Boost>(CONTROL).unwrap().open = 4;
            assert!(s.run(c.calibrate(&mut b, &s)).is_err());
        } else {
            assert!(s.run(c.start(&mut b, &s)).is_err());
        }
        assert_eq!(c.state(), State::Failed);
        assert!(!b.target::<Boost>(CONTROL).unwrap().enabled());
    }
}

#[test]
fn debounce_does_not_hide_an_overcurrent_trip() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut c = Controller::new(CONFIG).unwrap();
    let boost = b.target::<Boost>(CONTROL).unwrap();
    boost.fault = 2;
    boost.next_fault = Some(1);
    assert_eq!(
        s.run(c.start(&mut b, &s)),
        Err(Error::Device(Fault::Converter(1)))
    );
    assert_eq!(c.state(), State::Failed);
    assert!(!b.target::<Boost>(CONTROL).unwrap().enabled());
    let mut c = Controller::new(qcom_wled::Config {
        auto_calibrate: false,
        ..CONFIG
    })
    .unwrap();
    b.target::<Boost>(CONTROL).unwrap().fault = 2;
    assert_eq!(
        s.run(c.start(&mut b, &s)),
        Err(Error::Device(Fault::Converter(2)))
    );
}

#[test]
fn stale_timer_or_sink_mask_after_handoff_blocks_flash() {
    use qcom_wled::regs::{FLASH_CTL, FLASH_SINKS, TIMER};
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    for (reg, mask) in [(TIMER, 0x08), (TIMER, 0x80), (FLASH_SINKS, 0x20)] {
        let mut b = bus();
        let mut c = Controller::new(CONFIG).unwrap();
        s.run(c.handoff(&mut b, &s)).unwrap();
        b.target::<Sinks>(SINK).unwrap().page.0[usize::from(reg)] |= mask;
        assert!(
            s.run(c.flash(&mut b, &s, Light::Flash, 20, BATTERY))
                .is_err()
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(
            b.target::<Sinks>(SINK).unwrap().page.0[usize::from(FLASH_CTL)],
            0
        );
    }
}
