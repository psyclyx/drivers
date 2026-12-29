//! Identification, start, profile changes, alarms and recovery.
mod common;
use common::{PARTS, Rig, device};
use tfa98xx::{
    Controller, Error, Fault, Field, Invalid, State, Unsupported, Variant, Wait,
    ctrl::Alarms,
    regs::{self, AMPE, AUDFS, DUALCELL, LNM, MANSCONF, PWDN},
};
use tfa98xx_model::{
    CONFIG, ModelConfig, Outputs, RESET,
    builder::{self, GAIN},
};

#[test]
fn every_part_starts_and_stops() {
    let file = builder::example();
    let d = device(&file);
    for cfg in PARTS {
        let mut r = Rig::ready(cfg);
        let found = r.c.detected().unwrap();
        r.start(&d, 0).unwrap();
        assert_eq!(r.c.state(), State::Running);
        let a = r.amp();
        assert!(a.amplifying());
        assert!(a.key1());
        assert_eq!(a.denied, []);
        // The device's settings, the profile's and those of its first step.
        assert_eq!(a.regs[0x20] & 1, 1);
        assert_eq!(a.field(AUDFS), 8);
        assert_eq!(a.field(GAIN), 0x44);
        let map = found.variant.map();
        assert_eq!((a.field(map.profile), a.field(map.step)), (1, 1));
        // The recommended values that no profile touches.
        for (address, value) in tfa98xx::revision::settings(match found.variant {
            Variant::Tfa986x => 0x20_0b65,
            _ => u32::from(found.revision),
        }) {
            if !matches!(address, 0 | 2 | 0x52) {
                assert_eq!(a.regs[usize::from(address)], value, "{address:#x}");
            }
        }
        let status = r.status().unwrap();
        assert!(status.clocks && status.pll && status.amplifier);
        assert_eq!(status.alarms, Alarms::NONE);
        r.mute(true).unwrap();
        assert!(!r.amp().amplifying());
        r.mute(false).unwrap();
        assert!(r.amp().amplifying());
        r.stop().unwrap();
        assert_eq!(r.c.state(), State::Stopped);
        assert_eq!(r.amp().state(), 0);
        assert_eq!(r.amp().field(AMPE), 0);
    }
}
#[test]
fn revisions() {
    let cfg = |revision, version| ModelConfig {
        revision,
        version,
        ..ModelConfig::TFA9865
    };
    for (c, want) in [
        (cfg(0x9866, 0x0400), 0x0b66),
        (cfg(0x9866, 0x3000), 0x3a66),
        (cfg(0x0a74, 0), 0x0a74),
    ] {
        assert_eq!(Rig::ready(c).c.detected().unwrap().revision, want);
    }
    // A part with an internal DSP, and an empty bus.
    let mut r = Rig::new(cfg(0x2b94, 0));
    assert_eq!(
        r.s.run(r.c.probe(&mut r.bus, &r.s)),
        Err(Error::Unsupported(Unsupported::Revision(0x2b94)))
    );
    assert_eq!(r.c.state(), State::Attached);
    assert_eq!(r.amp().writes, []);
    let mut r = Rig::new(cfg(0xffff, 0));
    assert_eq!(r.s.run(r.c.probe(&mut r.bus, &r.s)), Err(Error::Gone));
    let mut r = Rig::new(ModelConfig::TFA9874);
    r.bus.vanish();
    assert_eq!(r.s.run(r.c.probe(&mut r.bus, &r.s)), Err(Error::Gone));
}
#[test]
fn reset_line_and_order() {
    let mut r = Rig::new(ModelConfig::TFA9865);
    let mut g = Outputs::default();
    r.s.run(r.c.reset(&mut g, &r.s, RESET)).unwrap();
    assert_eq!(g.trace, [(2, false), (2, true)]);
    g.reject = true;
    assert_eq!(
        r.s.run(r.c.reset(&mut g, &r.s, RESET)),
        Err(Error::Device(Fault::Gpio))
    );
    let file = builder::example();
    let d = device(&file);
    let state = Err(Error::Invalid(Invalid::State));
    assert_eq!(r.start(&d, 0), state);
    assert_eq!(r.stop(), state);
    assert_eq!(r.mute(true), state);
    assert_eq!(r.status(), Err(Error::Invalid(Invalid::State)));
    r.s.run(r.c.probe(&mut r.bus, &r.s)).unwrap();
    assert_eq!(r.select(&d, 0, 0), state);
    assert_eq!(
        r.s.run(r.c.probe(&mut r.bus, &r.s)),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(r.start(&d, 9), Err(Error::Invalid(Invalid::Profile(9))));
    let other = tfa98xx::Container::parse(&file)
        .unwrap()
        .device(i2c::Addr::new(0x35))
        .unwrap();
    assert_eq!(r.start(&other, 0), Err(Error::Invalid(Invalid::Device)));
    r.start(&d, 0).unwrap();
    assert_eq!(r.select(&d, 0, 2), Err(Error::Invalid(Invalid::Step(2))));
    assert_eq!(r.c.state(), State::Running);
    let ten = tfa98xx::Config::new(i2c::Addr::ten(0x134).unwrap());
    assert!(matches!(
        Controller::new(ten),
        Err(Error::Invalid(Invalid::Config))
    ));
}
#[test]
fn profiles_undo_each_other() {
    let file = builder::example();
    let d = device(&file);
    for cfg in PARTS {
        let mut r = Rig::ready(cfg);
        r.start(&d, 0).unwrap();
        // The same profile, one step on. No power cycle.
        r.amp().writes.clear();
        r.select(&d, 0, 1).unwrap();
        assert_eq!(r.amp().field(GAIN), 0x33);
        assert!(r.amp().writes.iter().all(|w| w.0 != 0));
        // To voice through power-down.
        r.select(&d, 2, 0).unwrap();
        assert_eq!(r.amp().field(Field(0x5f54)), 9);
        assert_eq!(r.amp().field(GAIN), 0x55);
        assert!(r.amp().amplifying());
        let down = r.amp().writes.iter().any(|w| w.0 == 0 && w.1 & 1 == 1);
        assert!(down);
        // Within the group without one.
        r.amp().writes.clear();
        r.select(&d, 3, 0).unwrap();
        assert_eq!(r.amp().field(Field(0x5f54)), 0);
        assert_eq!(r.amp().field(GAIN), 0x22);
        assert!(r.amp().writes.iter().all(|w| w.0 != 0));
        let m = r.c.detected().unwrap().variant.map();
        assert_eq!(r.amp().field(m.profile), 4);
        // A mute survives a change.
        r.mute(true).unwrap();
        r.select(&d, 1, 0).unwrap();
        assert!(!r.amp().amplifying());
        assert_eq!(r.amp().field(AUDFS), 7);
    }
}
#[test]
fn restart_keeps_the_settings() {
    let file = builder::example();
    let d = device(&file);
    let mut r = Rig::ready(ModelConfig::TFA9874);
    r.start(&d, 0).unwrap();
    r.stop().unwrap();
    r.amp().writes.clear();
    r.start(&d, 0).unwrap();
    assert!(r.amp().amplifying());
    assert!(r.amp().writes.iter().all(|w| w.0 == 0));
    // Another profile while down needs no second cycle.
    r.stop().unwrap();
    r.amp().writes.clear();
    r.start(&d, 2).unwrap();
    assert!(r.amp().amplifying());
    assert_eq!(r.amp().field(GAIN), 0x55);
    assert!(r.amp().writes.iter().all(|w| w.0 != 0 || w.1 & 1 == 0));
    // The supply went away in between.
    r.stop().unwrap();
    r.amp().clear();
    r.start(&d, 0).unwrap();
    assert!(r.amp().key1());
    assert_eq!(r.amp().field(GAIN), 0x44);
    // A loss while running shows at the next change.
    r.amp().clear();
    assert_eq!(r.select(&d, 1, 0), Err(Error::Invalid(Invalid::State)));
    assert_eq!(r.c.state(), State::Failed);
    r.start(&d, 1).unwrap();
}
#[test]
fn takes_over_a_running_part() {
    let file = builder::example();
    let d = device(&file);
    for cfg in PARTS {
        let mut r = Rig::ready(cfg);
        let a = r.amp();
        a.regs[0] = PWDN.set(AMPE.set(0, 1), 0);
        a.regs[1] = MANSCONF.set(0, 1);
        assert!(a.amplifying());
        r.start(&d, 0).unwrap();
        // It went down before the reset.
        let w = &r.amp().writes;
        let reset = w.iter().position(|w| *w == (0, 2)).unwrap();
        assert!(w[..reset].iter().any(|w| w.0 == 0 && w.1 & 1 == 1));
    }
}
#[test]
fn no_bit_clock() {
    let file = builder::example();
    let d = device(&file);
    for cfg in PARTS {
        let mut r = Rig::ready(cfg);
        r.amp().bit_clock = false;
        assert!(matches!(
            r.start(&d, 0),
            Err(Error::Timeout {
                waiting_for: Wait::Clocks,
                ..
            })
        ));
        assert_eq!(r.c.state(), State::Failed);
        assert_eq!(r.amp().state(), 0);
        r.amp().bit_clock = true;
        r.start(&d, 0).unwrap();
        // The clock stops first. There is nothing left to wait for.
        r.amp().bit_clock = false;
        r.stop().unwrap();
        assert_eq!(r.amp().field(PWDN), 1);
    }
}
#[test]
fn stuck_manager() {
    let file = builder::example();
    let d = device(&file);
    let mut r = Rig::ready(ModelConfig::TFA9874);
    r.start(&d, 0).unwrap();
    r.amp().stuck = true;
    for _ in 0..2 {
        assert!(matches!(
            r.stop(),
            Err(Error::Timeout {
                waiting_for: Wait::PowerDown,
                ..
            })
        ));
        assert_eq!(r.c.state(), State::Failed);
    }
    assert_eq!(r.amp().field(AMPE), 0);
}
#[test]
fn alarms_are_acknowledged() {
    let file = builder::example();
    let d = device(&file);
    for cfg in PARTS {
        let mut r = Rig::ready(cfg);
        r.start(&d, 0).unwrap();
        let m = r.c.detected().unwrap().variant.map();
        for (f, want) in [
            (m.temperature, Alarms::TEMPERATURE),
            (m.undervoltage, Alarms::UNDERVOLTAGE),
            (m.overcurrent, Alarms::OVERCURRENT),
            (m.no_clock, Alarms::NO_CLOCK),
        ] {
            r.amp().raise(f);
            assert_eq!(r.status().unwrap().alarms, want);
            assert_eq!(r.status().unwrap().alarms, Alarms::NONE);
        }
    }
}
#[test]
fn two_cell_supply() {
    // The tuning file states the supply, over the recommended settings.
    let file = builder::build(&[builder::Device {
        address: 0x34,
        entries: vec![builder::field(DUALCELL, 1)],
        profiles: vec![builder::Profile {
            name: "a",
            group: 0,
            entries: vec![],
        }],
    }]);
    let d = device(&file);
    let mut r = Rig::ready(ModelConfig::TFA9865);
    r.amp().regs[0xf0] = Field(0xf053).set(1, 13);
    r.start(&d, 0).unwrap();
    assert_eq!(r.amp().field(Field(0xf053)), 3);
    assert_eq!(r.amp().field(DUALCELL), 1);
    // The gain drops for the power-down only in the low-power mode, which
    // the model never enters.
    r.amp().writes.clear();
    r.stop().unwrap();
    assert!(r.amp().writes.iter().all(|w| w.0 != LNM.address()));
}
#[test]
fn no_init_keeps_registers() {
    let file = builder::build(&[builder::Device {
        address: 0x34,
        entries: vec![builder::no_init(), builder::field(GAIN, 7)],
        profiles: vec![builder::Profile {
            name: "a",
            group: 0,
            entries: vec![],
        }],
    }]);
    let d = device(&file);
    let mut r = Rig::ready(ModelConfig::TFA9873);
    // Something else opened the key.
    let seed = r.amp().regs[usize::from(regs::KEY1_SEED)];
    r.amp().regs[usize::from(regs::KEY1)] = seed ^ 0x5a;
    r.amp().regs[0x20] = 0xabcd;
    r.start(&d, 0).unwrap();
    assert_eq!(r.amp().regs[0x20], 0xabcd);
    assert_eq!(r.amp().field(GAIN), 7);
}
#[test]
fn futures_are_send() {
    let hal = hw::NopHal::new();
    let file = builder::example();
    let d = device(&file);
    let mut c = Controller::new(CONFIG).unwrap();
    let mut bus = qcom_geni::Controller::new(
        hw::testing::PresetMmio(&[
            (qcom_geni::regs::GENI_FW_REVISION_RO.offset, 0x300),
            (qcom_geni::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
            (qcom_geni::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000),
    )
    .unwrap();
    let mut gpio = Outputs::default();
    let mut sizes = Vec::new();
    let value = tfa98xx::Calibration {
        resistance: 6000,
        resonance: None,
    };
    macro_rules! check {
        ($($f:expr),*) => {$({
            let f = $f;
            hw::testing::assert_send(&f);
            sizes.push(size_of_val(&f));
        })*};
    }
    check!(
        c.reset(&mut gpio, &hal, RESET),
        c.probe(&mut bus, &hal),
        c.start(&mut bus, &hal, &d, 0),
        c.select(&mut bus, &hal, &d, 0, 0),
        c.mute(&mut bus, &hal, true),
        c.status(&mut bus, &hal),
        c.stop(&mut bus, &hal),
        c.calibration(&mut bus, &hal),
        c.store(&mut bus, &hal, value)
    );
    println!("future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096), "{sizes:?}");
    assert_eq!(CONFIG.addr, i2c::Addr::new(0x34));
}
/// Two amplifiers as the stock file of a phone pairs them: one index is one
/// use, and the second amplifier is off for the earpiece.
fn pair(group: u8) -> Vec<u8> {
    let profile = |name, entries| builder::Profile {
        name,
        group,
        entries,
    };
    builder::build(&[
        builder::Device {
            address: 0x35,
            entries: vec![],
            profiles: vec![
                profile("speaker", vec![]),
                profile("receiver", vec![]),
                profile("test", vec![]),
            ],
        },
        builder::Device {
            address: 0x34,
            entries: vec![builder::field(GAIN, 7)],
            profiles: vec![
                profile("speakerR", vec![builder::field(GAIN, 9)]),
                profile(
                    "powerdown.standby",
                    vec![builder::field(PWDN, 1), builder::defaults()],
                ),
                profile("testR", vec![]),
            ],
        },
    ])
}
#[test]
fn standby_profile_stays_down() {
    for (cfg, group) in PARTS.into_iter().flat_map(|c| [(c, 0), (c, 3)]) {
        let file = pair(group);
        let c = tfa98xx::Container::parse(&file).unwrap();
        let d = device(&file);
        let speaker = c.find(b"speaker", 48_000).unwrap();
        let receiver = c.find(b"receiver", 48_000).unwrap();
        assert_eq!((speaker, receiver), (0, 1));
        assert_eq!(d.find(b"receiver", 48_000), None);
        assert!(d.profile(receiver).unwrap().standby());
        assert!(!d.profile(speaker).unwrap().standby());
        let mut r = Rig::ready(cfg);
        // Cold, by a change, and warm.
        r.start(&d, receiver).unwrap();
        assert_eq!((r.c.state(), r.amp().state()), (State::Running, 0));
        // There is no output to resume.
        r.mute(true).unwrap();
        r.mute(false).unwrap();
        assert!(!r.amp().amplifying());
        assert_eq!(r.amp().field(AMPE), 0);
        r.select(&d, speaker, 0).unwrap();
        assert!(r.amp().amplifying());
        assert_eq!(r.amp().field(GAIN), 9);
        r.select(&d, receiver, 0).unwrap();
        assert_eq!(r.amp().state(), 0);
        r.stop().unwrap();
        r.start(&d, receiver).unwrap();
        assert_eq!(r.amp().state(), 0);
        r.stop().unwrap();
        r.start(&d, speaker).unwrap();
        assert!(r.amp().amplifying());
        r.stop().unwrap();
    }
}
#[test]
fn stock_part_gets_its_settings() {
    let file = pair(0);
    let d = device(&file);
    let mut r = Rig::ready(ModelConfig::TFA9865_MN1A3);
    assert_eq!(r.c.detected().unwrap().revision, 0x3a66);
    r.start(&d, 0).unwrap();
    assert_eq!(r.amp().denied, []);
    let writes = r.amp().writes.clone();
    // linux: tfa986x_specific, case 0x13a65. In its order, and without the
    // boost register that only a TFA9864 changes.
    let want: Vec<_> = tfa98xx::revision::settings(0x1_3a65).collect();
    assert_eq!(want.len(), 18);
    assert!(want.iter().all(|s| s.0 != 0x76));
    assert!(writes.windows(want.len()).any(|w| w == want));
    assert!(writes.iter().all(|w| w.0 != 0x76));
}
