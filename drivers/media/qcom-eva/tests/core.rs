//! Boot, power, collapse and shutdown.
mod common;
use common::{
    FENCES, alloc, answered, bring_up, cfg, clean, frame, open, read, run, session, shared, world,
    world_with,
};
use hw::{Kind, time::ms};
use qcom_eva::{
    Buffers, Clock, Config, Controller, Domain, Error, Fault, Firmware, Invalid, Operation as Op,
    Phase, Policy, SCRATCH_WORDS, SHARED, Slice, SliceUser, State, Step, Unsupported, Vote, Wait,
    regs as r,
};
use qcom_eva_model::{Faults, Model, ModelConfig, Port as Provider, Power};
use sim::Sim;

macro_rules! provider {
    ($s:expr, $p:expr) => {
        &mut Provider {
            sim: &$s,
            power: &mut $p,
        }
    };
}
fn within<T>(s: &Sim<Model>, f: impl Future<Output = T>) -> T {
    s.run_within(ms(500), f).expect("bounded")
}

#[test]
fn start_follows_the_vendor_order_and_stop_undoes_it() {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    let mut power = Power::default();
    within(&s, bring_up(&s, &mut c, &mut power)).unwrap();
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.interface(), Some(0x0302_0100));
    assert_eq!(c.vote().level, 4);
    assert_eq!(
        power.calls,
        [
            Step::Bandwidth(4_000_000_000),
            Step::Domain(Domain::Controller, true),
            Step::Clock(Clock::Sleep, true),
            Step::Clock(Clock::CoreBus, true),
            Step::Clock(Clock::ControllerBus, true),
            Step::Clock(Clock::Controller, true),
            Step::Clock(Clock::ControllerFree, true),
            Step::Domain(Domain::Core, true),
            Step::Clock(Clock::Source, true),
            Step::Clock(Clock::Core, true),
            Step::Clock(Clock::CoreFree, true),
            Step::Rate(1_650_000_000),
            Step::Processor(Firmware::Boot),
            Step::FirmwareControl(true),
            Step::Cache(true),
        ]
    );
    s.with_device(|m, _| {
        for (reg, value) in [
            (r::INTR_MASK, 8),
            (r::SOC_VERSION, 0x2_0850),
            (r::SPARE_0, 0x2_0000),
            (r::CC_SPARE_1, 1),
            (r::MMAP_ADDR, FENCES),
            (r::QOSGEN_B, 1),
            (r::RCG_FORCE, 0),
            (r::BRIDGE_LPI, 7),
            (r::X2RPMH, 0),
        ] {
            assert_eq!(m.reg(reg), value, "{reg:?}");
        }
        let packets: Vec<_> = m.seen().map(<[u32]>::to_vec).collect();
        assert_eq!(
            packets,
            [
                vec![12, 0x0110_1001, 0],
                vec![16, 0x0110_1007, 1, 0xb],
                vec![24, 0x0110_1006, 1, 1, 0x1_0018, 1],
                vec![44, 0x0110_1003, 1, 2, 3, 1, 28, 2, 28, 0, 29],
                vec![56, 0x0110_1006, 1, 7, 40, 0, 7, 8, 32, 16, 0, 0, 0, 0],
                vec![20, 0x0110_1006, 1, 4, 1],
            ]
        );
    });
    // The version may follow the initialization.
    assert_eq!(c.poll(&s), Ok(None));
    assert!(c.version().unwrap().starts_with(b"cvp-firmware-85"));
    let boot = power.calls.len();
    within(&s, c.stop(&s, provider!(s, power))).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(
        power.calls[boot..],
        [
            Step::Processor(Firmware::Shutdown),
            Step::Cache(false),
            Step::FirmwareControl(false),
            Step::Domain(Domain::Core, false),
            Step::Clock(Clock::Core, false),
            Step::Clock(Clock::CoreFree, false),
            Step::Clock(Clock::ControllerFree, false),
            Step::Clock(Clock::Controller, false),
            Step::Clock(Clock::Sleep, false),
            Step::Domain(Domain::Controller, false),
            Step::Clock(Clock::CoreBus, false),
            Step::Clock(Clock::ControllerBus, false),
            Step::Clock(Clock::Source, false),
            Step::Bandwidth(0),
        ]
    );
    assert!(s.with_device(|m, _| m.unpowered()));
    clean(&s);
    // And once more from the start.
    within(&s, bring_up(&s, &mut c, &mut power)).unwrap();
    within(&s, c.stop(&s, provider!(s, power))).unwrap();
    clean(&s);
}

#[test]
fn a_failed_step_returns_every_grant() {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    let mut power = Power::default();
    within(&s, bring_up(&s, &mut c, &mut power)).unwrap();
    within(&s, c.stop(&s, provider!(s, power))).unwrap();
    for step in power.calls {
        let mut power = Power {
            failure: Some((step, Kind::Device)),
            ..Power::default()
        };
        let started = within(&s, bring_up(&s, &mut c, &mut power));
        let used = power.failure.is_none();
        let mut result = within(&s, c.stop(&s, provider!(s, power)));
        if result.is_err() {
            result = within(&s, c.stop(&s, provider!(s, power)));
        }
        assert!(result.is_ok(), "{step:?}: {result:?}");
        // The clock rate is a wish, everything else is needed.
        if used && !matches!(step, Step::Rate(_)) {
            let error = Error::Device(Fault::Power(Kind::Device));
            assert_eq!(started, Err(error), "{step:?}");
        }
        assert!(s.with_device(|m, _| m.unpowered()), "{step:?}");
        clean(&s);
    }
}

#[test]
fn a_cancelled_start_unwinds_with_stop() {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    for step in [
        Step::Domain(Domain::Controller, true),
        Step::Clock(Clock::Core, true),
        Step::Processor(Firmware::Boot),
        Step::FirmwareControl(true),
        Step::Cache(true),
    ] {
        let mut power = Power {
            stall: Some(step),
            ..Power::default()
        };
        let started = s.run_within(ms(5), bring_up(&s, &mut c, &mut power));
        assert_eq!(started, None);
        power.stall = None;
        within(&s, c.stop(&s, provider!(s, power))).unwrap();
        assert!(s.with_device(|m, _| m.unpowered()));
        clean(&s);
    }
}

#[test]
fn boot_faults_are_reported_and_leave_no_power() {
    let none = Faults::default();
    let cases = [
        (Faults { boot: true, ..none }, Err(Wait::Boot)),
        (
            Faults {
                boot_error: 4,
                ..none
            },
            Ok(Fault::Boot(4)),
        ),
        (
            Faults {
                drop: Some(0x0110_1001),
                ..none
            },
            Err(Wait::Init),
        ),
        (
            Faults {
                stall: true,
                ..none
            },
            Err(Wait::Init),
        ),
        (
            Faults {
                reject: Some((0x0110_1001, 4)),
                ..none
            },
            Ok(Fault::System(4)),
        ),
        (Faults { dark: true, ..none }, Ok(Fault::Supply(0))),
    ];
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    for (faults, expected) in cases {
        s.with_device(|m, _| m.inject(faults));
        let mut power = Power::default();
        let error = within(&s, bring_up(&s, &mut c, &mut power)).unwrap_err();
        match expected {
            Ok(fault) => assert_eq!(error, Error::Device(fault)),
            Err(wait) => assert_eq!(common::waited(&error), Some(wait)),
        }
        assert_eq!(c.last_error(), Some(error));
        assert!(s.with_device(|m, _| m.unpowered()));
        clean(&s);
        within(&s, c.stop(&s, provider!(s, power))).unwrap();
    }
}

#[test]
fn a_busy_or_dead_interconnect_does_not_stop_the_shutdown() {
    let none = Faults::default();
    for faults in [
        Faults { denials: 3, ..none },
        Faults { noc: true, ..none },
        none,
    ] {
        // The driver keeps the switch, or the hardware still holds it.
        for collapse in [false, true] {
            let s = world();
            let mut scratch = [0; SCRATCH_WORDS];
            let cfg = Config { collapse, ..cfg() };
            let mut c = open(&s, s.mmio(), &mut scratch, &cfg);
            let mut power = Power::default();
            within(&s, bring_up(&s, &mut c, &mut power)).unwrap();
            s.with_device(|m, _| {
                m.inject(faults);
                m.set(r::CORE_CLOCK, 1);
                m.set(r::BRIDGE_RESET, 0);
                m.set(r::CORE_GDSCR, r::SWITCH_ON | r::SWITCH_AUTO);
            });
            within(&s, c.stop(&s, provider!(s, power))).unwrap();
            s.with_device(|m, _| {
                assert!(m.unpowered());
                assert_eq!((m.reg(r::BRIDGE_RESET), m.reg(r::CORE_CLOCK)), (3, 1));
                assert_eq!(m.reg(r::NOC_RESET_SYNC), 0);
                assert_eq!(m.reg(r::NOC_ARCG), 1);
            });
            clean(&s);
        }
    }
}

#[test]
fn an_unexpected_interface_is_refused() {
    let s = world_with(ModelConfig {
        interface: 7,
        ..ModelConfig::default()
    });
    let mut scratch = [0; SCRATCH_WORDS];
    let cfg = Config {
        interface: Some(8),
        ..cfg()
    };
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg);
    let mut power = Power::default();
    let error = Error::Unsupported(Unsupported::Version(7));
    assert_eq!(within(&s, bring_up(&s, &mut c, &mut power)), Err(error));
    assert!(s.with_device(|m, _| m.unpowered()));
}

#[test]
fn sessions_survive_a_power_collapse() {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    let mut power = Power::default();
    within(&s, async {
        bring_up(&s, &mut c, &mut power).await.unwrap();
        let id = session(&s, &mut c).await.unwrap();
        run(&s, &mut c, id, Op::Start).await.unwrap();
        c.instance_mut(id).unwrap().write(&s, 0, &[1; 256]).unwrap();
        let job = frame(&s, &mut c, id, 0, 512).unwrap();
        // The frame is on its way.
        let busy = Err(Error::Invalid(Invalid::Busy));
        assert_eq!(c.suspend(&s, provider!(s, power)).await, busy);
        answered(&s, &mut c, id, job).await.unwrap();
        c.suspend(&s, provider!(s, power)).await.unwrap();
        assert_eq!(c.state(), State::Sleeping);
        assert!(s.with_device(|m, _| m.unpowered()));
        assert_eq!(c.poll(&s), Err(Error::Invalid(Invalid::State)));
        c.resume(&s, provider!(s, power)).await.unwrap();
        let count = |step| power.calls.iter().filter(|v| **v == step).count();
        assert_eq!(count(Step::Processor(Firmware::Boot)), 1);
        assert_eq!(count(Step::Processor(Firmware::Resume)), 1);
        let job = frame(&s, &mut c, id, 512, 1024).unwrap();
        answered(&s, &mut c, id, job).await.unwrap();
        assert_eq!(read(&s, &c, id, 1024, 256), [3; 256]);
        // The firmware may refuse, and the core goes on.
        s.with_device(|m, _| {
            m.inject(Faults {
                collapse: true,
                ..Faults::default()
            });
        });
        let error = c.suspend(&s, provider!(s, power)).await.unwrap_err();
        assert_eq!(common::waited(&error), Some(Wait::Collapse));
        assert_eq!(c.state(), State::Running);
        let job = frame(&s, &mut c, id, 0, 1024).unwrap();
        answered(&s, &mut c, id, job).await.unwrap();
        c.stop(&s, provider!(s, power)).await.unwrap();
        // The session is free for the next start.
        assert_eq!(c.instance(id).unwrap().phase(), Phase::Attached);
        s.with_device(|m, _| m.inject(Faults::default()));
        bring_up(&s, &mut c, &mut power).await.unwrap();
        run(&s, &mut c, id, Op::Open).await.unwrap();
        c.stop(&s, provider!(s, power)).await.unwrap();
        clean(&s);
    });
}

#[test]
fn the_clock_follows_the_vote() {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    let mut power = Power::default();
    within(&s, async {
        bring_up(&s, &mut c, &mut power).await.unwrap();
        let low = Vote {
            level: 0,
            bandwidth: 1_000_000,
        };
        let start = power.calls.len();
        c.scale(&s, provider!(s, power), low).await.unwrap();
        assert_eq!(c.vote(), low);
        assert_eq!(
            power.calls[start..],
            [Step::Rate(1_050_000_000), Step::Bandwidth(1_000_000)]
        );
        let high = c.config().policy.maximum();
        c.scale(&s, provider!(s, power), high).await.unwrap();
        assert_eq!(power.calls[start + 2], Step::Bandwidth(4_000_000_000));
        let wrong = Vote {
            level: 5,
            bandwidth: 1,
        };
        assert_eq!(
            c.scale(&s, provider!(s, power), wrong).await,
            Err(Error::Invalid(Invalid::Rate))
        );
        c.stop(&s, provider!(s, power)).await.unwrap();
    });
}

#[test]
fn wrong_configuration_and_memory_are_refused() {
    let s = world();
    let build = |cfg: Config<'static>, shared, words: usize| {
        let mut scratch = vec![0; words];
        let buffers = Buffers {
            shared,
            scratch: &mut scratch,
        };
        Controller::<_, _, 1, 4>::new(s.mmio(), buffers, cfg).err()
    };
    let config = Some(Error::Invalid(Invalid::Config));
    let mapping = Some(Error::Invalid(Invalid::Mapping));
    assert_eq!(build(cfg(), shared(&s), SCRATCH_WORDS), None);
    assert_eq!(build(cfg(), alloc(&s, 4096), SCRATCH_WORDS), mapping);
    assert_eq!(build(cfg(), shared(&s), SCRATCH_WORDS - 1), mapping);
    // Aligned to a page only.
    let _shift = alloc(&s, 4096);
    assert_eq!(build(cfg(), alloc(&s, SHARED), SCRATCH_WORDS), mapping);
    for levels in [&[][..], &[0], &[2, 2], &[u32::MAX / 2]] {
        let policy = Policy { levels, peak: 1 };
        let cfg = Config { policy, ..cfg() };
        assert_eq!(build(cfg, shared(&s), SCRATCH_WORDS), config);
    }
    let twice = Config {
        slices: &[Slice {
            user: SliceUser::Mpu,
            id: 1,
        }; 2],
        ..cfg()
    };
    assert_eq!(build(twice, shared(&s), SCRATCH_WORDS), config);
}
