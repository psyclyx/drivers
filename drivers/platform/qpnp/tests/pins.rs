//! Alternate PMIC GPIO sources, pin configuration and handoff.
use core::{pin::pin, task::Poll};
use gpio::Bias;
use hw::{NopHal, exec::step, testing::ZeroMmio};
use proptest::prelude::*;
use qpnp::{
    Error, Fault, Invalid, Pin,
    pins::{Buffer, Function, Mode, Pull, Settings},
};
use qpnp_model::{BANK, KEY, Page};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{Injection, PauseAfter, TargetBus};

fn setup(sub: u8) -> (Sim<FlatRegs>, TargetBus, Pin) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = TargetBus::default().with(KEY, Page::gpio(KEY, sub));
    let pin = h.run(Pin::probe(&mut b, &h, BANK, 2)).unwrap();
    (h, b, pin)
}
fn page(bus: &mut TargetBus) -> &mut Page {
    bus.target::<Page>(KEY).unwrap()
}

const OUTPUT: Settings = Settings {
    mode: Some(Mode::Output(false)),
    function: Some(Function::Alternate(1)),
    source: Some(1),
    pull: Some(Pull::Bias(Bias::None)),
    buffer: Some(Buffer::PushPull),
    strength: Some(2),
    test_buffer: Some(0),
    enabled: Some(true),
};

#[test]
fn alternate_source_is_distinct_from_software_output() {
    for sub in [1, 5, 9, 13, 17] {
        let (h, mut bus, mut pin) = setup(sub);
        h.run(async {
            let snap = pin.save(&mut bus, &h).await.unwrap();
            pin.apply(&mut bus, &h, OUTPUT).await.unwrap();
            let target = page(&mut bus);
            assert_eq!(target.reg(0x40), if sub == 17 { 1 } else { 0x14 });
            assert_eq!(target.reg(0x44), if sub == 17 { 2 } else { 0 });
            assert_eq!(target.reg(0x41), 1);
            assert_eq!(target.reg(0x42), 5);
            assert_eq!(target.reg(0x45), 2);
            assert_eq!(
                pin.set(&mut bus, &h, true).await,
                Err(Error::Invalid(Invalid::State))
            );
            page(&mut bus).signal(2, true);
            assert!(pin.get(&mut bus, &h).await.unwrap());
            pin.apply(
                &mut bus,
                &h,
                Settings {
                    mode: Some(Mode::Output(true)),
                    ..Settings::default()
                },
            )
            .await
            .unwrap();
            assert!(!pin.get(&mut bus, &h).await.unwrap());
            pin.disable(&mut bus, &h).await.unwrap();
            page(&mut bus).signal(0, true);
            assert!(pin.get(&mut bus, &h).await.unwrap());
            pin.restore(&mut bus, &h, snap).await.unwrap();
            assert_eq!(snap, pin.save(&mut bus, &h).await.unwrap());
        });
    }
}

#[test]
fn analog_and_digital_test_routing() {
    let (h, mut bus, mut pin) = setup(16);
    for n in 1..=4 {
        let request = Settings {
            mode: Some(Mode::Analog(n)),
            function: Some(Function::Alternate(n)),
            test_buffer: Some(n),
            ..Settings::default()
        };
        h.run(pin.apply(&mut bus, &h, request)).unwrap();
        let target = page(&mut bus);
        assert_eq!(target.reg(0x40), 3);
        assert_eq!(target.reg(0x43), 0x80 | (n - 1));
        assert_eq!(target.reg(0x44), 1 + n);
        assert_eq!(target.reg(0x4a), n - 1);
    }
    let s = h.run(pin.save(&mut bus, &h)).unwrap();
    let (_, mut bus, mut pin) = setup(5);
    bus.log.clear();
    for settings in [
        Settings {
            mode: Some(Mode::Analog(1)),
            ..OUTPUT
        },
        Settings {
            function: Some(Function::Alternate(3)),
            ..OUTPUT
        },
        Settings {
            buffer: Some(Buffer::OpenDrain),
            ..OUTPUT
        },
        Settings {
            source: Some(4),
            ..OUTPUT
        },
        Settings {
            test_buffer: Some(5),
            ..OUTPUT
        },
        Settings {
            strength: Some(4),
            ..OUTPUT
        },
    ] {
        assert_eq!(
            h.run(pin.apply(&mut bus, &h, settings)),
            Err(Error::Invalid(Invalid::Pad))
        );
    }
    assert_eq!(
        h.run(pin.restore(&mut bus, &h, s)),
        Err(Error::Invalid(Invalid::Pin))
    );
    assert_eq!(bus.log.len(), 0);
}

#[test]
fn release_and_locked_fields() {
    let (h, mut bus, mut pin) = setup(17);
    let released = Settings {
        mode: Some(Mode::Output(true)),
        function: Some(Function::Normal),
        buffer: Some(Buffer::OpenDrain),
        ..OUTPUT
    };
    page(&mut bus).inject(qpnp_model::Fault::Register(Injection::Ignore(0x44)));
    assert_eq!(
        h.run(pin.apply(&mut bus, &h, released)),
        Err(Error::Device(Fault::Pin(0x44)))
    );
    assert_eq!(page(&mut bus).reg(0x46), 0);
    h.run(pin.apply(&mut bus, &h, released)).unwrap();
    for high in [true, false] {
        page(&mut bus).signal(0, high);
        assert_eq!(h.run(pin.get(&mut bus, &h)).unwrap(), high);
    }
    page(&mut bus).signal(0, true);
    h.run(pin.set(&mut bus, &h, false)).unwrap();
    assert!(!h.run(pin.get(&mut bus, &h)).unwrap());
    h.run(pin.disable(&mut bus, &h)).unwrap();
    assert_eq!(
        h.run(pin.set(&mut bus, &h, true)),
        Err(Error::Invalid(Invalid::State))
    );
}

fn cut(at: usize) -> usize {
    let (h, mut bus, mut pin) = setup(17);
    let initial = h.run(pin.save(&mut bus, &h)).unwrap();
    bus.log.clear();
    let mut b = PauseAfter::new(bus, at);
    let result = step(pin!(async {
        pin.apply(&mut b, &h, OUTPUT).await.unwrap();
        pin.restore(&mut b, &h, initial).await.unwrap();
    }));
    let mut bus = b.into_inner();
    let count = bus.log.len();
    if at != 0 {
        assert_eq!(result, Poll::Pending);
        assert_eq!(count, at);
        h.run(pin.restore(&mut bus, &h, initial)).unwrap();
    } else {
        assert_eq!(result, Poll::Ready(()));
    }
    assert_eq!(h.run(pin.save(&mut bus, &h)).unwrap(), initial);
    count
}
#[test]
fn cancel_pin_handoff() {
    let n = cut(0);
    assert!(n > 10);
    println!("{n} GPIO transfers");
    for at in 1..=n {
        cut(at);
    }
}
#[test]
fn futures() {
    let (_, _, mut pin) = setup(17);
    let mut bus =
        qcom_spmi::Controller::new(qcom_spmi_model::windows(&ZeroMmio), qcom_spmi::Config::HOLI);
    let h = NopHal::new();
    let f = pin.apply(&mut bus, &h, OUTPUT);
    hw::testing::assert_send(&f);
    println!("pin apply {}", size_of_val(&f));
}

proptest! {
    #[test]
    fn preserve_unselected_fields(old in any::<u8>(), n in 1u8..=4, modern in any::<bool>()){
        let (h,mut bus,mut pin)=setup(if modern{17}else{1});
        for reg in [0x40,0x43,0x44,0x45]{page(&mut bus).set(reg,old);}
        let fields=Settings{function:Some(Function::Test(n)),test_buffer:Some(n),..Settings::default()};
        h.run(pin.apply(&mut bus,&h,fields)).unwrap();
        let t=page(&mut bus);
        prop_assert_eq!(t.reg(0x45),old);
        prop_assert_eq!(t.reg(0x40),if modern{old}else{(old&!0x0e)|((n+3)<<1)});
        prop_assert_eq!(t.reg(0x44),if modern{(old&0xf0)|(n+5)}else{old});
        prop_assert_eq!(t.reg(0x43),if modern{(old&0x78)|0x80|(n-1)}else{(old&0xf0)|(1<<(n-1))});
    }
}
