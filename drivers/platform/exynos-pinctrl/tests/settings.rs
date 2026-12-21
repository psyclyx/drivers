//! Firmware pin assignments can specify any subset of the pad fields.
use exynos_pinctrl::{Controller, Error, Group, Mode, Settings, SleepMode, Unsupported, regs};
use exynos_pinctrl_model::{Injection, PinModel};
use gpio::{Bias, Gpio, Trigger};
use probe::{Faulty, fault::DropWrites};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

#[test]
fn mux_and_bias_leave_the_latch_alone() {
    let g = Group::Peric0;
    let h = Sim::new(PinModel::new(g), DMA_BASE);
    let p = g.pin(0, 1).unwrap();
    let mut c = Controller::new(h.mmio(), g);
    c.configure(p, Mode::Output(true), Bias::None, 2).unwrap();
    c.configure(p, Mode::Input, Bias::None, 2).unwrap();
    assert!(!c.get(p).unwrap());
    c.apply(
        p,
        Settings {
            mode: Some(Mode::Latched),
            bias: Some(Bias::Down),
            ..Settings::default()
        },
    )
    .unwrap();
    assert!(c.get(p).unwrap());
    assert!(
        c.matches(
            p,
            Settings {
                mode: Some(Mode::Output(true)),
                drive: Some(2),
                ..Settings::default()
            }
        )
        .unwrap()
    );
}
#[test]
fn wake_mux_stays_masked_until_armed_and_keeps_pending() {
    let g = Group::FarAlive;
    let h = Sim::new(PinModel::new(g), DMA_BASE);
    let p = g.pin(0, 1).unwrap();
    let mut c = Controller::new(h.mmio(), g);
    let fields = Settings {
        mode: Some(Mode::Interrupt),
        bias: Some(Bias::Up),
        drive: Some(3),
        ..Settings::default()
    };
    let bad = Settings {
        sleep_bias: Some(Bias::Down),
        ..fields
    };
    assert_eq!(c.apply(p, bad), Err(Error::Unsupported(Unsupported::Sleep)));
    assert_eq!(
        c.matches(p, bad),
        Err(Error::Unsupported(Unsupported::Sleep))
    );
    assert!(
        c.apply(
            p,
            Settings {
                drive: Some(7),
                ..fields
            }
        )
        .is_err()
    );
    assert!(
        c.apply(
            p,
            Settings {
                mode: Some(Mode::Function(15)),
                ..fields
            }
        )
        .is_err()
    );
    assert_eq!(h.records().len(), 0);
    c.apply(p, fields).unwrap();
    h.with_device(|dev, _| dev.inject(Injection::Pending(p)));
    assert!(!h.irq_asserted());
    assert!(c.matches(p, fields).unwrap());
    assert!(c.take_irq(p).unwrap());
    c.interrupt(p, Trigger::Rising, None).unwrap();
    h.with_device(|dev, _| dev.inject(Injection::Input(p, true)));
    assert!(h.irq_asserted());
    let pull = Settings {
        bias: Some(Bias::Down),
        ..Settings::default()
    };
    c.apply(p, pull).unwrap();
    assert!(c.matches(p, pull).unwrap());
    assert!(h.irq_asserted());
    assert!(c.take_irq(p).unwrap());
    assert!(!h.irq_asserted());
}
#[test]
fn check_detects_ignored_writes() {
    let g = Group::Peric0;
    let p = g.pin(0, 0).unwrap();
    let all = Settings {
        mode: Some(Mode::Output(true)),
        bias: Some(Bias::Up),
        drive: Some(6),
        sleep: Some(SleepMode::High),
        sleep_bias: Some(Bias::Down),
    };
    for reg in [
        regs::CON,
        regs::DAT,
        regs::PUD,
        regs::DRV,
        regs::CON_PDN,
        regs::PUD_PDN,
    ] {
        let h = Sim::new(PinModel::new(g), DMA_BASE);
        let mut c = Controller::new(Faulty::new(h.mmio(), DropWrites { offset: reg.offset }), g);
        let result = c.apply(p, all);
        if reg.offset == regs::DAT.offset {
            // DAT reads the physical input before the mux changes.
            result.unwrap();
        } else {
            assert_eq!(
                result,
                Err(exynos_pinctrl::Fault::Readback(reg.offset).into())
            );
        }
        assert!(!c.matches(p, all).unwrap());
        let mut c = Controller::new(h.mmio(), g);
        c.apply(p, all).unwrap();
        assert!(c.matches(p, all).unwrap());
    }
}

proptest! {
    #[test]
    fn sparse_programming(mask in 0u8..32, bit in 0u8..4) {
        let g=Group::Peric0;
        let h=Sim::new(PinModel::new(g),DMA_BASE);
        let p=g.pin(0,bit).unwrap();
        let other=g.pin(0,bit^1).unwrap();
        let mut c=Controller::new(h.mmio(),g);
        for pad in [p,other] {
            c.configure(pad,Mode::Output(true),Bias::Down,4).unwrap();
            c.sleep(pad,SleepMode::Input,Bias::Up).unwrap();
        }
        let saved=c.save(other).unwrap();
        let change=Settings{
            mode:(mask&1!=0).then_some(Mode::Output(false)),
            bias:(mask&2!=0).then_some(Bias::Up),
            drive:(mask&4!=0).then_some(2),
            sleep:(mask&8!=0).then_some(SleepMode::Keep),
            sleep_bias:(mask&16!=0).then_some(Bias::None),
        };
        c.apply(p,change).unwrap();
        prop_assert!(c.matches(p,change).unwrap());
        let complete=Settings{
            mode:Some(change.mode.unwrap_or(Mode::Output(true))),
            bias:Some(change.bias.unwrap_or(Bias::Down)),
            drive:Some(change.drive.unwrap_or(4)),
            sleep:Some(change.sleep.unwrap_or(SleepMode::Input)),
            sleep_bias:Some(change.sleep_bias.unwrap_or(Bias::Up)),
        };
        prop_assert!(c.matches(p,complete).unwrap());
        prop_assert_eq!(c.save(other).unwrap(),saved);
    }
}
