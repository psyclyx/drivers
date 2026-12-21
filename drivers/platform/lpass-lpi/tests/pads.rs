//! Pad ownership, glitch-free GPIO handoff and LPASS restart.
mod common;
use common::{GPIO, PADS, setup};
use gpio::Gpio;
use hw::{NopHal, testing::ZeroMmio, time::ms};
use lpass_lpi::{
    Config, Controller, Direction, Error, Fault, Invalid, Pad, Pull, Setting, Settings, Slew,
    State, Unsupported, wire,
};
use lpass_lpi_model::{Fault as Injection, ModelConfig};
use proptest::prelude::*;

#[test]
fn drive_and_snapshot() {
    let (s, mut ctl) = setup(ModelConfig::default());
    let boot = ctl.save(0).unwrap();
    assert_eq!(boot.pin(), 0);
    assert!(!boot.level());
    ctl.configure(0, GPIO).unwrap();
    assert_eq!(ctl.save(0).unwrap().settings(), GPIO);
    assert_eq!(ctl.get(0), Ok(true));
    ctl.set(0, false).unwrap();
    assert_eq!(ctl.get(0), Ok(false));
    ctl.restore(boot).unwrap();
    assert_eq!(ctl.save(0).unwrap(), boot);
    assert_eq!(ctl.set(0, true), Err(Error::Invalid(Invalid::Output)));
    s.with_device(|m, _| {
        assert_eq!(
            m.transitions,
            [(3, Some(true)), (3, Some(false)), (3, None)]
        );
        m.input(3, true);
    });
    assert_eq!(ctl.get(0), Ok(true));
}
#[test]
fn mux_preloads_external_level() {
    let (s, mut ctl) = setup(ModelConfig { inputs: 8, slew: 0 });
    let alt = Settings {
        mux: 2,
        direction: Direction::Output(false),
        ..GPIO
    };
    ctl.configure(0, alt).unwrap();
    let old = ctl.save(0).unwrap();
    assert!(old.level() && !old.latch());
    assert_eq!(ctl.set(0, false), Err(Error::Invalid(Invalid::Output)));
    ctl.select(0, 0).unwrap();
    assert!(ctl.save(0).unwrap().latch());
    s.with_device(|m, _| {
        assert_eq!(m.transitions, [(3, Some(true))]);
    });
    ctl.select(0, 2).unwrap();
    s.with_device(|m, _| {
        m.input(3, false);
    });
    ctl.select(0, 0).unwrap();
    assert!(!ctl.get(0).unwrap());
}
#[test]
fn shared_and_local_slew() {
    let (s, mut ctl) = setup(ModelConfig {
        inputs: 0,
        slew: u32::MAX,
    });
    let old = ctl.save(0).unwrap();
    let other = Settings {
        slew: Some(1),
        direction: Direction::Input,
        ..GPIO
    };
    ctl.apply(&[
        Setting {
            pin: 0,
            settings: GPIO,
        },
        Setting {
            pin: 1,
            settings: other,
        },
        Setting {
            pin: 2,
            settings: GPIO,
        },
    ])
    .unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.slew_word(3), 0x6fff_ffff);
        assert_eq!(m.config_word(12), 0x22c2);
    });
    ctl.restore(old).unwrap();
    assert_eq!(ctl.save(1).unwrap().settings(), other);
    s.with_device(|m, _| {
        assert_eq!(m.slew_word(3), 0x7fff_ffff);
    });
    ctl.configure(
        2,
        Settings {
            slew: None,
            pull: Pull::Up,
            ..GPIO
        },
    )
    .unwrap();
    assert_eq!(ctl.save(2).unwrap().settings().slew, Some(2));
}
#[test]
fn service_restart_and_stop() {
    let (s, mut ctl) = setup(ModelConfig::default());
    let boot = [ctl.save(0).unwrap(), ctl.save(2).unwrap()];
    for snapshot in boot {
        ctl.configure(snapshot.pin(), GPIO).unwrap();
    }
    let saved = [ctl.save(0).unwrap(), ctl.save(2).unwrap()];
    ctl.offline(&s);
    s.with_device(|m, _| {
        m.power(false);
    });
    let count = s.records().len();
    assert_eq!(ctl.save(2), Err(Error::Invalid(Invalid::State)));
    assert_eq!(ctl.set(0, false), Err(Error::Invalid(Invalid::State)));
    assert_eq!(s.records().len(), count);
    s.with_device(|m, _| {
        m.power(true);
    });
    let before = s.now();
    s.run(ctl.resume(&s, &saved)).unwrap();
    assert!(s.now().since(before) >= ms(100));
    assert_eq!(ctl.state(), State::Running);
    for snapshot in saved {
        assert_eq!(ctl.save(snapshot.pin()).unwrap(), snapshot);
    }
    ctl.stop(&s, &boot).unwrap();
    assert_eq!(ctl.state(), State::Stopped);
    ctl.start(&s).unwrap();
    for snapshot in boot {
        assert_eq!(ctl.save(snapshot.pin()).unwrap(), snapshot);
    }
}
#[test]
fn invalid_groups_leave_hardware_unchanged() {
    let (s, mut ctl) = setup(ModelConfig::default());
    let count = s.records().len();
    let valid = Setting {
        pin: 0,
        settings: GPIO,
    };
    for (pin, settings, error) in [
        (
            1,
            Settings { mux: 2, ..GPIO },
            Error::Unsupported(Unsupported::Function(2)),
        ),
        (
            2,
            Settings {
                drive_ma: 3,
                ..GPIO
            },
            Error::Invalid(Invalid::Drive(3)),
        ),
        (3, GPIO, Error::Unsupported(Unsupported::Slew)),
        (
            2,
            Settings {
                slew: Some(4),
                ..GPIO
            },
            Error::Invalid(Invalid::Slew(4)),
        ),
        (4, GPIO, Error::Invalid(Invalid::Pin(4))),
        (0, GPIO, Error::Invalid(Invalid::Duplicate)),
    ] {
        assert_eq!(ctl.apply(&[valid, Setting { pin, settings }]), Err(error));
    }
    assert_eq!(s.records().len(), count);
}
#[test]
fn malformed_tables_and_wrong_snapshot() {
    assert!(Controller::new(ZeroMmio, None, Config::new(&PADS)).is_err());
    let mut pads = PADS;
    for invalid in [
        Pad {
            slot: 32,
            ..pads[0]
        },
        Pad { slot: 3, ..pads[1] },
        Pad {
            slew: Some(Slew::Local(9)),
            ..pads[1]
        },
        Pad {
            slew: Some(Slew::Auxiliary { word: 3, shift: 29 }),
            ..pads[1]
        },
        Pad {
            slew: Some(Slew::Auxiliary {
                word: 1024,
                shift: 0,
            }),
            ..pads[1]
        },
    ] {
        pads[1] = invalid;
        assert!(matches!(
            Controller::new(ZeroMmio, Some(ZeroMmio), Config::new(&pads)),
            Err(Error::Invalid(Invalid::Layout))
        ));
    }
    let (_, ctl) = setup(ModelConfig::default());
    let snap = ctl.save(0).unwrap();
    pads = PADS;
    pads.swap(0, 1);
    let mut other = Controller::new(ZeroMmio, Some(ZeroMmio), Config::new(&pads)).unwrap();
    other.start(&NopHal).unwrap();
    assert_eq!(other.restore(snap), Err(Error::Invalid(Invalid::Snapshot)));
}
#[test]
fn readback_and_access_faults() {
    let (s, mut ctl) = setup(ModelConfig::default());
    s.with_device(|m, _| {
        m.inject(Some(Injection::Locked(3)));
    });
    assert_eq!(
        ctl.configure(0, GPIO),
        Err(Error::Device(Fault::Readback(0)))
    );
    s.with_device(|m, _| {
        m.inject(Some(Injection::Slew));
    });
    assert_eq!(
        ctl.configure(1, GPIO),
        Err(Error::Device(Fault::Readback(1)))
    );
    ctl.offline(&s);
    s.with_device(|m, _| {
        m.vanish();
    });
    assert_eq!(s.run(ctl.resume(&s, &[])), Err(Error::Gone));
    assert_eq!(ctl.state(), State::Failed);
}
#[test]
fn futures() {
    let mut ctl = Controller::new(ZeroMmio, Some(ZeroMmio), Config::new(&PADS)).unwrap();
    {
        let f = ctl.resume(&NopHal, &[]);
        hw::testing::assert_send(&f);
        println!("resume {}", size_of_val(&f));
    }
}
proptest! {
 #[test]
 fn preserve_other_rates(old in any::<u32>(),shift in 0u8..=30,value in 0u8..=3){
 let loc=Slew::Auxiliary{word:0,shift};
 let next=loc.insert(old,value).unwrap();
 prop_assert_eq!(next,(old&!(3<<shift))|(u32::from(value)<<shift));
 prop_assert_eq!(loc.extract(next),Ok(value));
 }
 #[test]
 fn encode_pad(old in any::<u32>(),ma in any::<u8>(),pull in any::<u8>(),mux in any::<u8>()){
 let encoded=Settings{mux,pull:Pull::decode(u32::from(pull)),drive_ma:ma,..GPIO}.control(old);
 prop_assert_eq!(encoded.is_ok(),mux<16&&(2..=16).contains(&ma)&&ma%2==0);
 if let Ok(value)=encoded{
 prop_assert_eq!(value&0x3ff,u32::from(pull&3)|(u32::from(mux)<<2)|(u32::from(ma/2-1)<<6)|0x200);
 prop_assert_eq!(value&!0x3ff,old&!0x3ff);
 }
 prop_assert_eq!(wire::drive(ma).is_ok(),(2..=16).contains(&ma)&&ma%2==0);
 }
}
