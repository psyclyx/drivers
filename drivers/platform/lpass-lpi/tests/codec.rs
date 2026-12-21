//! Audio pin votes, neighboring wake bits, failures and power loss.
mod common;
use common::{GPIO, PADS, setup};
use gpio::Gpio;
use hw::{Kind, Window, time::ms};
use lpass_lpi::{
    Config, Controller, Direction, Error, Fault, Invalid, Pull, Result, Setting, Settings,
    Unsupported,
    codec::{Group, Mode, Profiles, State, Wake},
    regs::{AUX as SLEW, LPI},
};
use lpass_lpi_model::{AUX, Fault as Inject, Model, ModelConfig};
use probe::{Faulty, Removal, audit};
use qcom_tlmm::{Controller as Tlmm, Pin, regs::TLMM};
use qcom_tlmm_model::{Injection, TlmmModel};
use sim::{DMA_BASE, Sim};

const ACTIVE: [Setting; 2] = [
    Setting {
        pin: 0,
        settings: Settings { mux: 2, ..GPIO },
    },
    Setting {
        pin: 1,
        settings: Settings {
            mux: 1,
            direction: Direction::Input,
            ..GPIO
        },
    },
];
const SLEEP: [Setting; 2] = [
    Setting {
        pin: 1,
        settings: Settings {
            direction: Direction::Input,
            pull: Pull::Down,
            slew: None,
            ..GPIO
        },
    },
    Setting {
        pin: 0,
        settings: Settings {
            direction: Direction::Input,
            pull: Pull::Down,
            slew: None,
            ..GPIO
        },
    },
];
const ALTERNATE: [Setting; 2] = [
    Setting {
        pin: 0,
        settings: Settings {
            slew: Some(3),
            ..GPIO
        },
    },
    Setting {
        pin: 1,
        settings: Settings {
            slew: Some(1),
            ..GPIO
        },
    },
];
const PROFILES: Profiles<'static, 2> = Profiles {
    active: &ACTIVE,
    sleep: &SLEEP,
    alternate: Some(&ALTERNATE),
};
fn gates() -> [Pin; 2] {
    [Pin::new(22).unwrap(), Pin::new(23).unwrap()]
}
fn unreachable_write(_: Pin, _: bool) -> core::result::Result<(), Kind> {
    panic!("unexpected write")
}

#[test]
fn first_on_last_off_and_conflicting_alternative() {
    let (s, mut pins) = setup(ModelConfig::default());
    let mut g = Group::bind(&pins, PROFILES, Wake::Sleep, gates(), |_| {
        Ok::<_, Kind>(false)
    })
    .unwrap();
    assert_eq!(g.state(), State::Bound);
    let mut write = |_, on: bool| {
        assert!(!on);
        Ok::<_, Kind>(())
    };
    g.vote(&mut pins, &mut write, 0, Mode::Active).unwrap();
    assert_eq!(g.mode(), Some(Mode::Active));
    assert_eq!(pins.save(0).unwrap().settings(), ACTIVE[0].settings);
    s.clear_trace();
    for id in [0, 30, 31, 30] {
        g.vote(&mut pins, unreachable_write, id, Mode::Active)
            .unwrap();
    }
    assert_eq!(g.users(), 0xc000_0001);
    assert_eq!(
        g.vote(&mut pins, unreachable_write, 32, Mode::Sleep),
        Err(Error::Invalid(Invalid::Client(32)))
    );
    assert_eq!(
        g.vote(&mut pins, unreachable_write, 0, Mode::Alternate),
        Err(Error::Invalid(Invalid::Conflict))
    );
    assert_eq!(
        g.release(&mut pins, unreachable_write),
        Err(Error::Invalid(Invalid::Conflict))
    );
    for id in [31, 31, 30] {
        g.vote(&mut pins, unreachable_write, id, Mode::Sleep)
            .unwrap();
    }
    assert_eq!(g.users(), 1);
    assert_eq!(s.records().len(), 0);
    g.vote(&mut pins, &mut write, 0, Mode::Alternate).unwrap();
    let mut order = vec![];
    g.vote(
        &mut pins,
        |p, on| {
            assert!(on);
            order.push(p);
            s.with_device(|m, _| assert_eq!(m.output(3), Some(true)));
            Ok::<_, Kind>(())
        },
        0,
        Mode::Sleep,
    )
    .unwrap();
    assert_eq!(order, gates());
    assert_eq!(g.users(), 0);
    assert_eq!(pins.save(0).unwrap().settings().direction, Direction::Input);
    g.vote(
        &mut pins,
        |_, on| {
            assert!(!on);
            s.with_device(|m, _| assert_eq!(m.config_word(3) >> 2 & 15, 2));
            Ok::<_, Kind>(())
        },
        1,
        Mode::Active,
    )
    .unwrap();
    assert_eq!(g.users(), 2);
}

#[test]
fn preflight_checks_every_state_and_gate() {
    let (s, mut pins) = setup(ModelConfig::default());
    s.clear_trace();
    let mut bad = ALTERNATE;
    bad[1].settings.drive_ma = 9;
    let mk = |p| {
        Group::bind(
            &pins,
            p,
            Wake::Disabled,
            gates(),
            |_| -> core::result::Result<_, Kind> { panic!("unexpected gate read") },
        )
    };
    assert!(matches!(
        mk(Profiles {
            alternate: Some(&bad),
            ..PROFILES
        }),
        Err(Error::Invalid(Invalid::Drive(9)))
    ));
    let different = [
        ACTIVE[0],
        Setting {
            pin: 2,
            ..ACTIVE[1]
        },
    ];
    assert!(matches!(
        mk(Profiles {
            sleep: &different,
            ..PROFILES
        }),
        Err(Error::Invalid(Invalid::Layout))
    ));
    let duplicate = [ACTIVE[0]; 2];
    assert!(matches!(
        mk(Profiles {
            active: &duplicate,
            ..PROFILES
        }),
        Err(Error::Invalid(Invalid::Duplicate))
    ));
    let [pin, _] = gates();
    assert!(matches!(
        Group::bind(
            &pins,
            PROFILES,
            Wake::Disabled,
            [pin, pin],
            |_| Ok::<_, Kind>(false)
        ),
        Err(Error::Invalid(Invalid::Layout))
    ));
    assert!(matches!(
        Group::bind(&pins, PROFILES, Wake::Sleep, gates(), |_| Err(
            Kind::Unsupported
        )),
        Err(Error::Unsupported(Unsupported::Wake(0)))
    ));
    assert_eq!(s.records().len(), 0);
    let mut group = Group::bind(
        &pins,
        Profiles {
            alternate: None,
            ..PROFILES
        },
        Wake::Disabled,
        gates(),
        |_| Ok::<_, Kind>(true),
    )
    .unwrap();
    s.clear_trace();
    assert_eq!(
        group.vote(&mut pins, unreachable_write, 0, Mode::Alternate),
        Err(Error::Unsupported(Unsupported::Alternate))
    );
    assert_eq!(group.state(), State::Bound);
    assert_eq!(s.records().len(), 0);
}

#[test]
fn disabled_policy_preserves_boot_mux_and_all_wake_bits() {
    let (s, mut pins) = setup(ModelConfig::default());
    pins.configure(0, GPIO).unwrap();
    let boot = [pins.save(0).unwrap(), pins.save(1).unwrap()];
    let initial = [true, false];
    let mut levels = initial;
    let mut g = Group::bind(&pins, PROFILES, Wake::Disabled, [0usize, 1], |i| {
        Ok::<_, Kind>(initial[i])
    })
    .unwrap();
    s.clear_trace();
    g.sync(&mut pins, |i, on| {
        levels[i] = on;
        Ok::<_, Kind>(())
    })
    .unwrap();
    assert_eq!(levels, [false, false]);
    assert_eq!(s.records().len(), 0);
    for mode in [Mode::Active, Mode::Sleep] {
        g.vote(
            &mut pins,
            |i, on| {
                levels[i] = on;
                Ok::<_, Kind>(())
            },
            0,
            mode,
        )
        .unwrap();
        assert_eq!(levels, [false, false]);
    }
    let mut failing = true;
    let mut restore = |i, on: bool| {
        if !on && failing {
            failing = false;
            return Err(Kind::Device);
        }
        levels[i] = on;
        Ok(())
    };
    assert_eq!(
        g.release(&mut pins, &mut restore),
        Err(Error::Device(Fault::Wake(1)))
    );
    assert_eq!(g.state(), State::Uncertain);
    g.release(&mut pins, &mut restore).unwrap();
    assert_eq!(g.state(), State::Released);
    assert_eq!(levels, initial);
    assert_eq!([pins.save(0).unwrap(), pins.save(1).unwrap()], boot);
    assert_eq!(
        g.release(&mut pins, |_, _| Ok::<_, Kind>(())),
        Err(Error::Invalid(Invalid::State))
    );
}

#[test]
fn interrupted_mux_changes_restore_latches_and_retained_slew() {
    let (s, mut pins) = setup(ModelConfig::default());
    let mut group = Group::bind(&pins, PROFILES, Wake::Sleep, [(); 0], |()| {
        Ok::<_, Kind>(false)
    })
    .unwrap();
    let no_gate = |(), _| -> core::result::Result<(), Kind> { panic!("no gates") };
    group.vote(&mut pins, no_gate, 0, Mode::Active).unwrap();
    group.vote(&mut pins, no_gate, 0, Mode::Sleep).unwrap();
    let saved = [pins.save(0).unwrap(), pins.save(1).unwrap()];
    assert_eq!(saved[0].settings().slew, Some(2));
    assert!(saved[0].latch());
    s.with_device(|d, _| d.inject(Some(Inject::Locked(0))));
    assert_eq!(
        group.vote(&mut pins, no_gate, 1, Mode::Alternate),
        Err(Error::Device(Fault::Readback(1)))
    );
    assert_eq!(group.state(), State::Uncertain);
    assert_eq!((group.mode(), group.users()), (Some(Mode::Sleep), 0));
    assert_eq!(pins.save(0).unwrap().settings().slew, Some(3));
    s.with_device(|d, _| d.inject(None));
    group.sync(&mut pins, no_gate).unwrap();
    assert_eq!([pins.save(0).unwrap(), pins.save(1).unwrap()], saved);
    group.offline();
    pins.offline(&s);
    s.with_device(|m, _| {
        m.power(false);
        m.power(true);
    });
    assert_eq!(
        group.sync(&mut pins, no_gate),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(pins.resume(&s, &[])).unwrap();
    group.sync(&mut pins, no_gate).unwrap();
    assert_eq!([pins.save(0).unwrap(), pins.save(1).unwrap()], saved);
}

#[test]
fn lost_tlmm_gate_write_requires_full_recovery() {
    let (_, mut pads) = setup(ModelConfig::default());
    let s = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut tl = Tlmm::new(s.mmio());
    let lines = gates();
    let mut group =
        Group::bind(&pads, PROFILES, Wake::Sleep, lines, |p| tl.wake_enabled(p)).unwrap();
    let mut write = |p, on| tl.wake_checked(p, on);
    group.vote(&mut pads, &mut write, 2, Mode::Active).unwrap();
    for (mode, was) in [(Mode::Sleep, Mode::Active), (Mode::Active, Mode::Sleep)] {
        s.with_device(|m, _| m.inject(Injection::DropWake(lines[1])));
        assert_eq!(
            group.vote(&mut pads, &mut write, 2, mode),
            Err(Error::Device(Fault::Wake(1)))
        );
        assert_eq!(group.state(), State::Uncertain);
        assert_eq!(group.mode(), Some(was));
        assert_eq!(group.users(), if was == Mode::Sleep { 0 } else { 4 });
        assert_eq!(
            group.vote(&mut pads, &mut write, 2, mode),
            Err(Error::Invalid(Invalid::State))
        );
        group.sync(&mut pads, &mut write).unwrap();
        assert_eq!(group.state(), State::Ready);
        assert_eq!(
            pads.save(0).unwrap().settings().mux,
            if was == Mode::Active { 2 } else { 0 }
        );
        let check = Tlmm::new(s.mmio());
        assert!(
            lines
                .iter()
                .all(|&p| check.wake_enabled(p) == Ok(was == Mode::Sleep))
        );
        group.vote(&mut pads, &mut write, 2, mode).unwrap();
    }
}

#[test]
fn latched_output_is_confirmed_before_enabling() {
    let (s, mut pads) = setup(ModelConfig::default());
    pins_fault(&s, true);
    assert_eq!(
        pads.configure(0, GPIO),
        Err(Error::Device(Fault::Readback(0)))
    );
    assert_eq!(s.with_device(|m, _| m.output(3)), None);
    pins_fault(&s, false);
    pads.configure(0, GPIO).unwrap();
    pins_fault(&s, true);
    assert_eq!(pads.set(0, false), Err(Error::Device(Fault::Readback(0))));
    assert_eq!(pads.get(0), Ok(true));
}
fn pins_fault(s: &Sim<Model>, on: bool) {
    s.with_device(|m, _| m.inject(on.then_some(Inject::Locked(3))));
}

fn run(plan: &Removal) -> (Sim<Model>, Sim<TlmmModel>, Result<()>) {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let tl = Sim::new(TlmmModel::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let mut lpi = Controller::new(
        Window::new(&m, 0),
        Some(Window::new(&m, AUX)),
        Config::new(&PADS),
    )
    .unwrap();
    let mut bank = Tlmm::new(Faulty::new(tl.mmio(), plan));
    let result = s
        .run_within(ms(300), async {
            lpi.start(&s)?;
            let mut group = Group::bind(&lpi, PROFILES, Wake::Sleep, gates(), |p| {
                bank.wake_enabled(p)
            })?;
            let mut write = |p, on| bank.wake_checked(p, on);
            group.vote(&mut lpi, &mut write, 0, Mode::Active)?;
            group.vote(&mut lpi, &mut write, 0, Mode::Sleep)?;
            group.offline();
            lpi.offline(&s);
            s.with_device(|d, _| {
                d.power(false);
                d.power(true);
            });
            lpi.resume(&s, &[]).await?;
            group.sync(&mut lpi, &mut write)?;
            group.vote(&mut lpi, &mut write, 1, Mode::Alternate)?;
            group.vote(&mut lpi, &mut write, 1, Mode::Sleep)?;
            group.release(&mut lpi, &mut write)?;
            lpi.stop(&s, &[])
        })
        .expect("pin restart deadline");
    (s, tl, result)
}

#[test]
fn audit_and_removal_with_tlmm() {
    let plan = Removal::after(u64::MAX);
    let (s, tl, result) = run(&plan);
    result.unwrap();
    for (trace, map) in [
        (s.records(), LPI),
        (s.records(), SLEW),
        (tl.records(), TLMM),
    ] {
        assert_eq!(audit::fences(&trace, map).count(), 0);
        assert_eq!(audit::sync(&trace, map).count(), 0);
    }
    println!("{} grouped accesses", plan.accesses());
    for k in 0..plan.accesses() {
        assert_eq!(run(&Removal::after(k)).2, Err(Error::Gone), "k={k}");
    }
}
