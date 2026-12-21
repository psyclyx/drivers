//! Negotiation, topology, suspend and reset behavior.
use hw::{NopHal, time::us, wait::Bound};
use psci::{
    Affinity, Config, Controller, Cpu, Entry, Error, Fault, Format, Hardware, Invalid, Mode,
    Operation as Op, PowerState, Reset, Residency, State, Timeouts, Unsupported, Version, Wait,
};
use psci_model::{BOOT, Conduit, Injection, Model, ModelConfig, PEER};
use sim::{DMA_BASE, Sim};
use smccc::psci::Suspend;
fn world(cfg: ModelConfig) -> (Sim<Model>, Controller) {
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let c = Controller::new(Config {
        timeouts: Timeouts {
            affinity: Bound::new(us(400), us(50)),
        },
        ..Config::LINUX
    });
    (s, c)
}
fn entry() -> Entry {
    Entry::new(0xff_8000_0000, 0x9922_3344_5566_7788).unwrap()
}
fn returned(op: Op) -> Error {
    Error::Device(Fault::Returned(op.function().raw()))
}
#[test]
fn discovery() {
    let (s, mut c) = world(ModelConfig::default());
    let mut m = Conduit::new(&s, s.mmio());
    assert_eq!(c.state(), State::Attached);
    assert_eq!(c.affinity(&mut m, BOOT, 0), Err(Invalid::State.into()));
    s.with_device(|d, _| d.inject(Injection::Lose(Op::Features)));
    assert_eq!(c.start(&s, &mut m), Err(Error::Gone));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.detected(), None);
    let d = c.start(&s, &mut m).unwrap();
    assert_eq!(c.start(&s, &mut m), Err(Invalid::State.into()));
    assert_eq!(d.version, Version::V1_1);
    assert_eq!(d.smccc, Version { major: 1, minor: 2 });
    assert!(d.os_initiated);
    assert_eq!(d.format, Format::Extended);
    assert_eq!(c.features(&mut m, Op::CpuSuspend.function()), Ok(Some(3)));
    assert_eq!(c.features(&mut m, smccc::ARCH_FEATURES), Ok(None));
    s.with_device(|d, _| d.vanish());
    assert_eq!(c.hardware(&mut m, BOOT, 0), Err(Error::Gone));
}
#[test]
fn old_firmware() {
    let (s, mut c) = world(ModelConfig {
        version: Version { major: 0, minor: 2 },
        format: Format::Original,
        resident: Residency::Unavailable,
        ..ModelConfig::default()
    });
    let mut m = Conduit::new(&s, s.mmio());
    let d = c.start(&s, &mut m).unwrap();
    assert_eq!(s.with_device(|d, _| d.frames.len()), 1);
    assert_eq!(d.format, Format::Original);
    assert_eq!(d.smccc, Version::V1_0);
    assert_eq!(c.residency(&mut m), Ok(Residency::Unavailable));
    assert!(!d.os_initiated && !d.statistics());
    assert!(matches!(
        c.count(&mut m, BOOT, 1),
        Err(Error::Unsupported(_))
    ));
    assert!(matches!(
        c.system_suspend(&mut m, entry()),
        Err(Error::Unsupported(_))
    ));
    assert_eq!(c.set_mode(&mut m, Mode::Os), Err(Unsupported::Mode.into()));
    let state = PowerState::decode(d.format, 0x0301_1234).unwrap();
    c.suspend(&mut m, state, Some(entry())).unwrap();
    assert_eq!(
        s.with_device(|d, _| d.frames.last().unwrap()[1]),
        0x0301_1234
    );
    c.stop(&s, &mut m).unwrap();
    assert_eq!(c.state(), State::Stopped);
    c.start(&s, &mut m).unwrap();
}
#[test]
fn versions_and_optional() {
    for version in [
        Version { major: 0, minor: 1 },
        Version { major: 2, minor: 0 },
    ] {
        let (s, mut c) = world(ModelConfig {
            version,
            ..ModelConfig::default()
        });
        let mut m = Conduit::new(&s, s.mmio());
        assert!(matches!(
            c.start(&s, &mut m),
            Err(Error::Unsupported(Unsupported::Version(_)))
        ));
    }
    let (s, mut c) = world(ModelConfig {
        disabled: vec![
            Op::CpuSuspend,
            Op::StatCount,
            Op::StatResidency,
            Op::SystemReset2,
        ],
        ..ModelConfig::default()
    });
    let mut m = Conduit::new(&s, s.mmio());
    let d = c.start(&s, &mut m).unwrap();
    assert!(!d.statistics() && !d.os_initiated);
    assert!(matches!(
        c.system_reset2(&mut m, Reset::Warm),
        Err(Error::Unsupported(_))
    ));
    assert!(matches!(
        c.residency_us(&mut m, BOOT, 0),
        Err(Error::Unsupported(_))
    ));
    assert_eq!(s.with_device(|d, _| d.left), None);
}
#[test]
fn hotplug() {
    let (s, mut c) = world(ModelConfig::default());
    let mut m = Conduit::new(&s, s.mmio());
    c.start(&s, &mut m).unwrap();
    assert_eq!(
        c.cpu_on(&mut m, BOOT, entry()),
        Err(Fault::AlreadyOn.into())
    );
    let absent = Cpu::new([1, 0, 0, 0]);
    assert_eq!(
        c.cpu_on(&mut m, absent, entry()),
        Err(Fault::NotPresent.into())
    );
    assert_eq!(
        c.affinity(&mut m, absent, 0),
        Err(Invalid::Parameters.into())
    );
    assert_eq!(c.affinity(&mut m, PEER, 4), Err(Invalid::Level.into()));
    assert_eq!(c.affinity(&mut m, PEER, 1), Ok(Affinity::Off));
    s.with_device(|d, _| d.inject(Injection::Hold(true)));
    c.cpu_on(&mut m, PEER, entry()).unwrap();
    assert_eq!(
        c.cpu_on(&mut m, PEER, entry()),
        Err(Fault::OnPending.into())
    );
    let at = s.now();
    assert!(matches!(
        s.run(c.wait_for(&s, &mut m, PEER, Affinity::On)),
        Err(Error::Timeout {
            waiting_for: Wait::Affinity,
            ..
        })
    ));
    assert_eq!(s.now().since(at), us(400));
    s.with_device(|d, _| d.inject(Injection::Hold(false)));
    s.run(c.wait_for(&s, &mut m, PEER, Affinity::On)).unwrap();
    assert_eq!(c.affinity(&mut m, PEER, 3), Ok(Affinity::On));
    assert_eq!(c.system_suspend(&mut m, entry()), Err(Fault::Denied.into()));
    assert_eq!(c.cpu_off(&mut m), Err(returned(Op::CpuOff)));
    s.with_device(|d, _| d.caller(PEER));
    s.run(c.wait_for(&s, &mut m, BOOT, Affinity::Off)).unwrap();
    assert_eq!(c.hardware(&mut m, BOOT, 0), Ok(Hardware::Off));
    assert_eq!(c.freeze(&mut m), Err(returned(Op::CpuFreeze)));
}
#[test]
fn migration() {
    for migratable in [false, true] {
        let old = Residency::Single {
            cpu: BOOT,
            migratable,
        };
        let (s, mut c) = world(ModelConfig {
            resident: old,
            ..ModelConfig::default()
        });
        let mut m = Conduit::new(&s, s.mmio());
        c.start(&s, &mut m).unwrap();
        assert_eq!(c.residency(&mut m), Ok(old));
        assert_eq!(c.cpu_off(&mut m), Err(Fault::Denied.into()));
        c.cpu_on(&mut m, PEER, entry()).unwrap();
        s.run(c.wait_for(&s, &mut m, PEER, Affinity::On)).unwrap();
        if migratable {
            c.migrate(&mut m, PEER).unwrap();
            assert_eq!(
                c.residency(&mut m),
                Ok(Residency::Single {
                    cpu: PEER,
                    migratable
                })
            );
        } else {
            assert_eq!(c.migrate(&mut m, PEER), Err(Fault::Denied.into()));
        }
        s.with_device(|d, _| d.inject(Injection::Return(Op::MigrateInfoUpCpu, 1 << 24)));
        assert_eq!(c.residency(&mut m), Err(Fault::Reply(1 << 24).into()));
    }
}
#[test]
fn suspend() {
    let (s, mut c) = world(ModelConfig::default());
    let mut m = Conduit::new(&s, s.mmio());
    let caps = c.start(&s, &mut m).unwrap();
    let standby = PowerState::decode(caps.format, 3).unwrap();
    let down = PowerState::decode(caps.format, 0x4000_0004).unwrap();
    assert_eq!(
        c.cpu_suspend(&mut m, standby, Some(entry())),
        Err(Invalid::Entry.into())
    );
    assert_eq!(
        c.cpu_suspend(&mut m, down, None),
        Err(Invalid::Entry.into())
    );
    assert_eq!(
        c.cpu_suspend(&mut m, PowerState { level: 1, ..down }, Some(entry())),
        Err(Invalid::PowerState.into())
    );
    c.cpu_suspend(&mut m, standby, None).unwrap();
    assert_eq!(
        s.with_device(|d, _| *d.frames.last().unwrap()),
        [0xc400_0001, 3, 0, 0, 0, 0, 0, 0]
    );
    c.suspend(&mut m, down, Some(entry())).unwrap();
    assert_eq!(
        s.with_device(|d, _| *d.frames.last().unwrap()),
        [
            0xc400_0001,
            0x4000_0004,
            entry().address(),
            entry().context(),
            0,
            0,
            0,
            0
        ]
    );
    c.default_suspend(&mut m, entry()).unwrap();
    assert_eq!(
        c.system_suspend(&mut m, entry()),
        Err(returned(Op::SystemSuspend))
    );
    s.with_device(|d, _| d.stats(BOOT, 0xf0f0_f0f0, u64::MAX, u64::MAX - 1));
    assert_eq!(c.count(&mut m, BOOT, 0xf0f0_f0f0), Ok(u64::MAX));
    assert_eq!(c.residency_us(&mut m, BOOT, 0xf0f0_f0f0), Ok(u64::MAX - 1));
}
#[test]
fn lost_mode() {
    let (s, mut c) = world(ModelConfig::default());
    let mut m = Conduit::new(&s, s.mmio());
    c.start(&s, &mut m).unwrap();
    s.with_device(|d, _| {
        d.inject(Injection::Return(
            Op::SetSuspendMode,
            (-3i64).cast_unsigned(),
        ));
    });
    assert_eq!(c.set_mode(&mut m, Mode::Os), Err(Fault::Denied.into()));
    assert_eq!(c.mode(), Some(Mode::Platform));
    s.with_device(|d, _| d.inject(Injection::Lose(Op::SetSuspendMode)));
    assert_eq!(c.set_mode(&mut m, Mode::Os), Err(Error::Gone));
    assert_eq!(s.with_device(|d, _| d.mode), Mode::Os);
    assert_eq!(c.mode(), None);
    let state = PowerState::decode(Format::Extended, 0).unwrap();
    assert_eq!(c.suspend(&mut m, state, None), Err(Invalid::State.into()));
    c.stop(&s, &mut m).unwrap();
    assert_eq!(s.with_device(|d, _| d.mode), Mode::Platform);
}
#[test]
fn reset() {
    let (s, mut c) = world(ModelConfig::default());
    let mut m = Conduit::new(&s, s.mmio());
    c.start(&s, &mut m).unwrap();
    assert_eq!(c.protected_range(&mut m, 0, 0), Err(Invalid::Range.into()));
    assert_eq!(
        c.protected_range(&mut m, u64::MAX, 2),
        Err(Invalid::Range.into())
    );
    assert_eq!(
        c.protected_range(&mut m, 0x1000_0000, 0x0800_0000),
        Ok(true)
    );
    assert_eq!(
        c.protected_range(&mut m, 0x1000_0000, 0x0800_0001),
        Ok(false)
    );
    assert_eq!(c.mem_protect(&mut m, true), Ok(false));
    assert_eq!(c.mem_protect(&mut m, true), Ok(true));
    assert_eq!(
        c.system_reset2(&mut m, Reset::Warm),
        Err(returned(Op::SystemReset2))
    );
    let vendor = Reset::Vendor {
        kind: 23,
        cookie: u64::MAX,
    };
    assert_eq!(
        c.system_reset2(&mut m, vendor),
        Err(returned(Op::SystemReset2))
    );
    assert_eq!(
        s.with_device(|d, _| *d.frames.last().unwrap()),
        [0xc400_0012, 0x8000_0017, u64::MAX, 0, 0, 0, 0, 0]
    );
    assert_eq!(c.system_reset(&mut m), Err(returned(Op::SystemReset)));
    assert_eq!(c.system_off(&mut m), Err(returned(Op::SystemOff)));
}
#[test]
fn firmware_errors() {
    for (code, error) in [
        (
            -1i64,
            Error::Unsupported(Unsupported::Function(0xc400_0003)),
        ),
        (-2, Invalid::Parameters.into()),
        (-3, Fault::Denied.into()),
        (-4, Fault::AlreadyOn.into()),
        (-5, Fault::OnPending.into()),
        (-6, Fault::Internal.into()),
        (-7, Fault::NotPresent.into()),
        (-8, Fault::Disabled.into()),
        (-9, Invalid::Address.into()),
        (-100, Fault::Status(-100).into()),
    ] {
        assert_eq!(Op::CpuOn.status(code.cast_unsigned()), Err(error));
    }
    assert_eq!(Op::Features.status(0xaaaa_aaaa_0000_0003), Ok(3));
}
#[test]
fn send() {
    let c = Controller::new(Config::LINUX);
    let mut m = smccc_model::Model::default();
    let h = NopHal;
    {
        let f = c.wait_for(&h, &mut m, PEER, Affinity::On);
        hw::testing::assert_send(&f);
        println!("affinity {}", size_of_val(&f));
    }
}
