//! Boot, power, collapse and shutdown.
mod common;
use common::{
    alloc, bring_up, cfg, clean, decoder, feed, header, instance, next, offer, open, run, world,
    world_with,
};
use hw::{Kind, time::ms};
use qcom_iris::{
    Buffers, Clock, Codec, Config, Controller, Domain, Error, Event, Fault, Firmware, Instance,
    Invalid, Operation as Op, Phase, Policy, Port, SCRATCH_WORDS, SHARED, Setup, State, Step,
    Storage, Unsupported, Vote, Wait, regs as r,
};
use qcom_iris_model::{Faults, Item, Model, ModelConfig, Port as Provider, Power};
use sim::Sim;
use vidc_hfi::gen2::id::{command, property as p};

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
    assert_eq!(c.product(), Some(0x4000_0000));
    assert_eq!(c.vote().level, 7);
    let at = |step| power.calls.iter().position(|v| *v == step).unwrap();
    let order = [
        Step::Bandwidth(8_000_000_000),
        Step::Domain(Domain::Controller, true),
        Step::Clock(Clock::ControllerBus, true),
        Step::Clock(Clock::ControllerFree, true),
        Step::Clock(Clock::Controller, true),
        Step::Domain(Domain::Codec, true),
        Step::Domain(Domain::Pipe(0), true),
        Step::Domain(Domain::Pipe(1), true),
        Step::Clock(Clock::CodecBus, true),
        Step::Clock(Clock::Codec, true),
        Step::Clock(Clock::Bitstream, true),
        Step::Clock(Clock::Pipe(1), true),
        Step::Domain(Domain::Apv, true),
        Step::Clock(Clock::Apv, true),
        Step::Processor(Firmware::Boot),
        Step::FirmwareControl(true),
        Step::Cache(true),
    ]
    .map(at);
    assert!(order.is_sorted());
    s.with_device(|m, _| {
        assert_eq!(m.reg(r::INTR_MASK), 0x10);
        assert_eq!(m.last(0, p::UBWC_HBB), Some(&[16][..]));
        assert_eq!(m.last(0, p::INTRA_FRAME_POWER_COLLAPSE), Some(&[1][..]));
        let slice = m.last(0, command::BUFFER).unwrap();
        assert_eq!(
            (slice[0], slice[1], slice[5], slice[11]),
            (4, 5, 1 << 20, 4)
        );
        let codes: Vec<_> = m.seen().take(8).map(|v| v.code).collect();
        assert_eq!(codes[0], command::INIT);
        assert!(codes[1..].iter().all(|c| c >> 24 == 3));
    });
    // The version may follow the initialization.
    assert_eq!(within(&s, async { c.poll(&s) }), Ok(None));
    assert!(c.version().unwrap().starts_with(b"video-firmware-4"));
    let boot = power.calls.len();
    within(&s, c.stop(&s, provider!(s, power))).unwrap();
    assert_eq!(c.state(), State::Stopped);
    let off = &power.calls[boot..];
    assert_eq!(off[0], Step::Processor(Firmware::Shutdown));
    let at = |step| off.iter().position(|v| *v == step).unwrap();
    assert!(at(Step::Domain(Domain::Apv, false)) < at(Step::Domain(Domain::Codec, false)));
    assert!(at(Step::Domain(Domain::Codec, false)) < at(Step::Domain(Domain::Controller, false)));
    assert_eq!(off.last(), Some(&Step::Bandwidth(0)));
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
    let mut steps = Vec::new();
    for step in power.calls {
        if !steps.contains(&step) {
            steps.push(step);
        }
    }
    for step in steps {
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
        if used && !matches!(step, Step::Rate(_) | Step::FirmwareControl(false)) {
            assert_eq!(
                started,
                Err(Error::Device(Fault::Power(Kind::Device))),
                "{step:?}"
            );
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
        Step::Clock(Clock::Codec, true),
        Step::Processor(Firmware::Boot),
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
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    for (faults, wait) in [
        (
            Faults {
                boot: true,
                ..Faults::default()
            },
            Some(Wait::Boot),
        ),
        (
            Faults {
                boot_error: 4,
                ..Faults::default()
            },
            None,
        ),
        (
            Faults {
                drop: Some(command::INIT),
                ..Faults::default()
            },
            Some(Wait::Init),
        ),
        (
            Faults {
                stall: true,
                ..Faults::default()
            },
            Some(Wait::Init),
        ),
    ] {
        s.with_device(|m, _| m.inject(faults));
        let mut power = Power::default();
        let error = within(&s, bring_up(&s, &mut c, &mut power)).unwrap_err();
        match wait {
            None => assert_eq!(error, Error::Device(Fault::Boot(4))),
            _ => assert_eq!(common::waited(&error), wait),
        }
        assert_eq!(c.last_error(), Some(error));
        assert!(s.with_device(|m, _| m.unpowered()));
        clean(&s);
        within(&s, c.stop(&s, provider!(s, power))).unwrap();
    }
}

#[test]
fn a_busy_or_dead_interconnect_does_not_stop_the_shutdown() {
    for faults in [
        Faults {
            denials: 3,
            ..Faults::default()
        },
        Faults {
            noc: true,
            ..Faults::default()
        },
    ] {
        let s = world();
        let mut scratch = [0; SCRATCH_WORDS];
        let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
        let mut power = Power::default();
        within(&s, bring_up(&s, &mut c, &mut power)).unwrap();
        s.with_device(|m, _| m.inject(faults));
        within(&s, c.stop(&s, provider!(s, power))).unwrap();
        assert!(s.with_device(|m, _| m.unpowered()));
        clean(&s);
    }
}

#[test]
fn fused_engines_get_no_power() {
    let s = world_with(ModelConfig {
        fuses: r::NO_APV | r::NO_PIPE0,
        ..ModelConfig::default()
    });
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    let mut power = Power::default();
    within(&s, bring_up(&s, &mut c, &mut power)).unwrap();
    within(&s, c.stop(&s, provider!(s, power))).unwrap();
    for step in [Domain::Apv, Domain::Pipe(0)] {
        assert!(!power.calls.contains(&Step::Domain(step, true)));
    }
    assert!(power.calls.contains(&Step::Domain(Domain::Pipe(1), true)));
    clean(&s);
}

#[test]
fn an_unexpected_wrapper_is_refused() {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let cfg = Config {
        product: Some(1),
        ..cfg()
    };
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg);
    let mut power = Power::default();
    let error = Error::Unsupported(Unsupported::Product(0x4000_0000));
    assert_eq!(within(&s, bring_up(&s, &mut c, &mut power)), Err(error));
    assert!(!power.calls.contains(&Step::Processor(Firmware::Boot)));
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
        let id = c
            .register(&mut Some(instance(&s, Setup::Decode(decoder(Codec::Hevc)))))
            .unwrap();
        run(&s, &mut c, id, Op::Open).await.unwrap();
        s.with_device(|m, _| m.script(id.raw(), Item::picture(b"one").header(header(320, 240))));
        run(&s, &mut c, id, Op::Start(Port::Input)).await.unwrap();
        feed(&s, &mut c, id, 0, b"one", 1).unwrap();
        // The answer is on its way.
        assert_eq!(
            c.suspend(&s, provider!(s, power)).await,
            Err(Error::Invalid(Invalid::Busy))
        );
        assert!(matches!(
            next(&s, &mut c, id).await.unwrap(),
            Event::Settings(Ok(_))
        ));
        c.suspend(&s, provider!(s, power)).await.unwrap();
        assert_eq!(c.state(), State::Sleeping);
        assert!(s.with_device(|m, _| m.unpowered()));
        assert_eq!(c.poll(&s), Err(Error::Invalid(Invalid::State)));
        c.resume(&s, provider!(s, power)).await.unwrap();
        let count = |step| power.calls.iter().filter(|v| **v == step).count();
        assert_eq!(count(Step::Processor(Firmware::Boot)), 1);
        assert_eq!(count(Step::Processor(Firmware::Resume)), 1);
        run(&s, &mut c, id, Op::Start(Port::Output)).await.unwrap();
        offer(&s, &mut c, id, 0).unwrap();
        assert!(matches!(
            next(&s, &mut c, id).await.unwrap(),
            Event::Input(_)
        ));
        assert!(matches!(
            next(&s, &mut c, id).await.unwrap(),
            Event::Output(_)
        ));
        // The firmware may refuse.
        s.with_device(|m, _| {
            m.inject(Faults {
                collapse: true,
                ..Faults::default()
            });
        });
        assert_eq!(
            common::waited(&c.suspend(&s, provider!(s, power)).await.unwrap_err()),
            Some(Wait::Collapse)
        );
        assert_eq!(c.state(), State::Failed);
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
        assert_eq!(power.calls[start..].len(), 2);
        assert_eq!(power.calls[start + 1], Step::Bandwidth(1_000_000));
        let high = c.config().policy.maximum();
        c.scale(&s, provider!(s, power), high).await.unwrap();
        assert_eq!(power.calls[start + 2], Step::Bandwidth(8_000_000_000));
        let wrong = Vote {
            level: 8,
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
    let build = |cfg: Config<'static>, bytes: usize, words: usize| {
        let mut scratch = vec![0; words];
        let shared = alloc(&s, bytes);
        Controller::<_, _, 1, 4>::new(
            s.mmio(),
            Buffers {
                shared,
                scratch: &mut scratch,
            },
            cfg,
        )
        .err()
    };
    let config = Some(Error::Invalid(Invalid::Config));
    let mapping = Some(Error::Invalid(Invalid::Mapping));
    assert_eq!(build(cfg(), SHARED, SCRATCH_WORDS), None);
    assert_eq!(build(cfg(), SHARED - 4096, SCRATCH_WORDS), mapping);
    assert_eq!(build(cfg(), SHARED, SCRATCH_WORDS - 1), mapping);
    assert_eq!(
        build(Config { pipes: 3, ..cfg() }, SHARED, SCRATCH_WORDS),
        config
    );
    let policy = Policy {
        levels: &[],
        peak: 1,
    };
    assert_eq!(
        build(Config { policy, ..cfg() }, SHARED, SCRATCH_WORDS),
        config
    );

    let setup = Setup::Decode(decoder(Codec::H264));
    let plan = setup.plan(2).unwrap();
    let storage = Storage {
        work: alloc(&s, plan.bytes() as usize - 4096),
        input: alloc(&s, 4096),
        output: alloc(&s, 4096),
    };
    let small: Result<Instance<_, 4>, _> = Instance::new(storage, setup, 2);
    assert_eq!(small.err(), Some(Error::Invalid(Invalid::Workspace)));
}

#[test]
fn a_refused_session_stays_with_the_caller() {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    let make = || instance(&s, Setup::Decode(decoder(Codec::H264)));
    c.register(&mut Some(make())).unwrap();
    c.register(&mut Some(make())).unwrap();
    let mut third = Some(make());
    assert_eq!(
        c.register(&mut third),
        Err(Error::Invalid(Invalid::Capacity))
    );
    assert!(third.is_some());
    assert_eq!(c.into_buffers().instances.iter().flatten().count(), 2);
}
