//! ETMv4 and ETE control, filtering, CPU PM and ownership.
use arm_sysreg_model::{ISB, Port, TSB};
use coresight::TraceId;
use coresight_etm::{
    Arch, Caps, Config, Context, Controller, Counter, Error, Events, Fault, Filter, Invalid, Match,
    Memory, Point, Range, Scope, Shot, State, System, Unsupported, Wait,
    regs::system,
    regs::{
        IDLE, OSLK, PMSTABLE, TA, TRCACATR, TRCACVR, TRCAUXCTLR, TRCCIDCCTLR0, TRCCIDCVR,
        TRCCONFIGR, TRCEXTINSELR, TRCPDCR, TRCPRGCTLR, TRCRSCTLR, TRCRSR, TRCSEQSTR, TRCSSCSR,
        TRCTRACEIDR, TRCTSCTLR, TRCVICTLR, TRCVIIECTLR, TRCVISSCTLR, TRCVMIDCVR,
    },
};
use coresight_etm_model::{CPU, Fault as Inject, Instruction, Level, Model, ModelConfig, Sample};
use coresight_link as link;
use coresight_link_model as fabric;
use hw::{Kind, Mmio, NopHal, testing::ZeroMmio};
use sim::{DMA_BASE, Sim};

fn trace() -> Config<'static> {
    Config::new(TraceId::new(11), Scope::User)
}
fn page(s: &Sim<Model>) -> Memory<impl Mmio, Port<impl Mmio>> {
    Memory::new(s.mmio(), Port(hw::Window::new(s.mmio(), CPU)))
}
fn cpu(s: &Sim<Model>) -> System<Port<impl Mmio>> {
    System::new(Port(hw::Window::new(s.mmio(), CPU)))
}
fn sim(cfg: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(cfg), DMA_BASE)
}
fn inject(s: &Sim<Model>, e: Inject) {
    s.with_device(|m, _| m.inject(e));
}
fn step(s: &Sim<Model>, pc: u64, level: Level, context: u64, vmid: u64) -> Option<Sample> {
    s.with_device(|m, _| {
        m.step(Instruction {
            pc,
            level,
            context,
            vmid,
        })
    })
}
fn input(s: &Sim<Model>, pc: u64) -> Option<Sample> {
    step(s, pc, Level::User, 0, 0)
}
fn assert_clear(s: &Sim<Model>) {
    s.with_device(|m, _| {
        let cfg = m.config();
        assert_eq!(m.word(TRCPRGCTLR), u32::from(cfg.busy));
        assert_eq!(m.word(TRCPDCR), cfg.power);
        assert_eq!(m.filter(), cfg.filter);
        assert_eq!(m.management().locked(), cfg.management.lock);
        assert_eq!(m.management().tags(), cfg.management.tags);
    });
}

#[test]
fn exynos_path_to_funnel() {
    let sink = Sim::new(fabric::Model::new(fabric::ModelConfig::funnel()), DMA_BASE);
    let mut link =
        link::Controller::new(sink.mmio(), link::Config::Funnel(link::Funnel::linux(0x1f)))
            .unwrap();
    link.start(&sink).unwrap();
    link.acquire(&sink, 3).unwrap();
    let s = sim(ModelConfig {
        power: 0x200,
        filter: 1 << 33,
        ..ModelConfig::default()
    });
    let mut c = Controller::new(
        page(&s),
        Config {
            request_power: true,
            ..Config::exynos(TraceId::new(0x35).unwrap(), Scope::Both)
        },
    );
    assert_eq!(c.state(), State::Attached);
    assert_eq!(s.run(c.resume(&s)), Err(Invalid::State.into()));
    assert_eq!(s.run(c.start(&s)).unwrap().arch, Arch::Etm(4));
    assert_eq!(s.run(c.start(&s)), Err(Invalid::State.into()));
    assert_eq!(c.configure(trace()), Err(Invalid::State.into()));
    s.with_device(|m, _| {
        assert_eq!(m.word(TRCCONFIGR), 0xc1);
        assert_eq!(m.word(TRCAUXCTLR), 2);
        assert_eq!(m.word(TRCPDCR), 0x208);
        assert_eq!(m.word(TRCVICTLR), 0x004f_0201);
        assert_eq!(m.filter(), (1 << 33) | 0x63);
        assert_eq!(m.management().tags(), 2);
        assert!(m.management().locked());
    });
    let one = step(&s, 0x1010, Level::Kernel, 45, 77).unwrap();
    assert_eq!(sink.with_device(|m, _| m.outputs(3)), 1);
    assert_eq!(
        one,
        Sample {
            pc: 0x1010,
            context: Some(45),
            vmid: Some(77),
            id: 0x35,
            timestamp: false
        }
    );
    assert!(step(&s, 0x1008, Level::Other, 0, 0).is_none());
    assert!(input(&s, 0x1020).is_some());
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.barriers().1), 1);
    assert_clear(&s);
    link.release(&sink, 3).unwrap();
    assert_eq!(sink.with_device(|m, _| m.outputs(3)), 0);
    link.stop(&sink).unwrap();
    c.configure(trace()).unwrap();
    s.run(c.start(&s)).unwrap();
    assert!(step(&s, 0, Level::Kernel, 0, 0).is_none());
    s.run(c.stop(&s)).unwrap();
    assert_clear(&s);
}

#[test]
fn qcom_legacy_without_filter_or_power_register() {
    let mut cfg = ModelConfig {
        dfr: 0,
        ..ModelConfig::default()
    };
    cfg.management.arch = 0;
    cfg.id[1] = 0x420;
    cfg.id[4] = 0;
    let s = sim(cfg);
    let mut c = Controller::new(page(&s), trace());
    let seen = s.run(c.start(&s)).unwrap();
    assert_eq!(seen.arch, Arch::Etm(2));
    assert_eq!(seen.resources.selectors, 2);
    assert!(!seen.filtering);
    assert!(input(&s, 0).is_some());
    assert!(step(&s, 0, Level::Kernel, 0, 0).is_none());
    s.run(c.stop(&s)).unwrap();
    assert_clear(&s);
}

const RANGES: [Range; 2] = [
    Range {
        start: 0x1_0000_1000,
        end: 0x1_0000_9000,
        context: Match::Both(0),
        exclude: false,
    },
    Range {
        start: 0x1_0000_2000,
        end: 0x1_0000_3000,
        context: Match::Any,
        exclude: true,
    },
];
fn qualified() -> Config<'static> {
    Config {
        filter: Filter::Ranges(&RANGES),
        contexts: &[Context {
            value: 0x44ff_1122,
            ignore: 4,
        }],
        vmids: &[Context {
            value: 0x99,
            ignore: 0,
        }],
        ..trace()
    }
}

#[test]
fn comparator_widths_ranges_and_qualifiers() {
    fn run(s: &Sim<Model>, mut c: Controller<'_, impl coresight_etm::Interface>) {
        s.run(c.start(s)).unwrap();
        let hit = |off: u64, ctx, vm| step(s, 0x1_0000_0000 + off, Level::User, ctx, vm).is_some();
        for (offset, ok) in [
            (0xffc, false),
            (0x1000, true),
            (0x1ffc, true),
            (0x2000, false),
            (0x2ffc, false),
            (0x3000, true),
            (0x8ffc, true),
            (0x9000, false),
        ] {
            assert_eq!(hit(offset, 0x44cc_1122, 0x99), ok);
            assert!(!hit(offset, 0x44ff_1121, 0x99));
            assert!(!hit(offset, 0x44ff_1122, 0x98));
        }
        assert!(step(s, 0x1000, Level::User, 0x44ff_1122, 0x99).is_none());
        s.run(c.stop(s)).unwrap();
        assert_clear(s);
    }
    for system in [false, true] {
        let mut cfg = ModelConfig::default();
        cfg.management.lock = !system;
        let s = sim(cfg);
        if system {
            run(&s, Controller::new(cpu(&s), qualified()));
        } else {
            run(&s, Controller::new(page(&s), qualified()));
        }
    }
}

#[test]
fn wrong_qualifier_or_scope_never_arms() {
    for reg in [
        TRCTRACEIDR.offset,
        TRCVICTLR.offset,
        TRCVIIECTLR.offset,
        TRCACVR.offset,
        TRCACVR.offset + 4,
        TRCACATR.offset,
        TRCCIDCVR.offset,
        TRCVMIDCVR.offset,
        TRCCIDCCTLR0.offset,
    ] {
        let s = sim(ModelConfig::default());
        inject(&s, Inject::Ignore(reg));
        let mut c = Controller::new(page(&s), qualified());
        assert_eq!(
            s.run(c.start(&s)),
            Err(Fault::Write(if reg == TRCACVR.offset + 4 {
                TRCACVR.offset
            } else {
                reg
            })
            .into()),
            "reg={reg:#x}"
        );
        assert!(input(&s, 0).is_none());
        s.run(c.stop(&s)).unwrap();
        assert_clear(&s);
    }
}

#[test]
fn ete_points_timestamp_resources_and_power_loss() {
    let s = sim(ModelConfig::ete());
    let cfg = Config {
        timestamp: Some(3),
        cycles: Some(5),
        returns: true,
        events: Events {
            counters: &[Counter {
                initial: 17,
                reload: 11,
                control: 0x1_0001,
            }],
            resources: &[0x4_0001],
            single: &[Shot { control: 1, pe: 0 }],
            sequence: &[0x0201, 0x0102],
            external: &[1, 3, 5, 6],
            enabled: 1,
            sources: [2, 0, 0, 0],
            trigger: true,
            ..Events::NONE
        },
        filter: Filter::Points {
            started: false,
            points: &[
                Point {
                    address: 0x2000,
                    context: Match::Any,
                    stop: false,
                },
                Point {
                    address: 0x8000,
                    context: Match::Any,
                    stop: true,
                },
            ],
        },
        ..Config::new(None, Scope::User)
    };
    let mut c = Controller::new(cpu(&s), cfg);
    assert_eq!(s.run(c.start(&s)).unwrap().arch, Arch::Ete(0));
    s.with_device(|m, _| {
        assert_eq!(m.word(TRCRSR), TA);
        assert_eq!(m.word(TRCTSCTLR), 3);
        assert_eq!(m.word(TRCRSCTLR.at(3, 4)), 0x2_0002);
        assert_eq!(m.word(TRCEXTINSELR), 0x0605_0301);
        assert_eq!(m.word(TRCVISSCTLR), 0x2_0001);
    });
    assert!(input(&s, 0x1800).is_none());
    assert!(!input(&s, 0x2000).unwrap().timestamp);
    s.with_device(|m, _| m.feedback(2, 1));
    s.run(c.suspend(&s)).unwrap();
    let snapshot = c.snapshot().unwrap();
    assert!(snapshot.started);
    assert_eq!(snapshot.sequence, 2);
    assert_eq!(snapshot.counters, [15, 1, 0, 0]);
    assert_eq!(snapshot.single[0], 0x8000_0008);
    assert_clear(&s);
    inject(&s, Inject::Reset);
    assert!(input(&s, 0x2050).is_none());
    s.run(c.resume(&s)).unwrap();
    assert_eq!(c.snapshot(), None);
    s.with_device(|m, _| {
        assert_eq!(m.word(TRCSEQSTR), 2);
        assert_eq!(m.word(TRCSSCSR), 0x8000_0008);
    });
    assert!(input(&s, 0x2100).unwrap().timestamp);
    assert!(input(&s, 0x8000).is_none());
    s.run(c.suspend(&s)).unwrap();
    assert!(!c.snapshot().unwrap().started);
    inject(&s, Inject::Reset);
    s.run(c.resume(&s)).unwrap();
    assert!(input(&s, 0x3000).is_none());
    assert!(input(&s, 0x2000).is_some());
    s.run(c.stop(&s)).unwrap();
    assert_clear(&s);
}

#[test]
fn probe_rejects_locks_traps_busy_and_ownership() {
    for (idx, error) in [
        (0, Unsupported::Access.into()),
        (1, Unsupported::Lock.into()),
        (2, Unsupported::Architecture.into()),
        (3, Unsupported::Size.into()),
        (4, Fault::Busy.into()),
        (5, Fault::Busy.into()),
        (
            6,
            Fault::Component(coresight::Fault::Claimed(4).into()).into(),
        ),
        (
            7,
            Fault::Component(coresight::Fault::Claimed(3).into()).into(),
        ),
    ] {
        let mut cfg = ModelConfig::default();
        match idx {
            0 => cfg.management.auth = 3,
            1 => cfg.os_lock = OSLK,
            2 => cfg.management.arch = 0x1234,
            3 => cfg.id[4] |= 15,
            4 => cfg.busy = true,
            5 => cfg.filter = 2,
            6 => cfg.management.tags = 4,
            _ => {}
        }
        let s = sim(cfg);
        if idx == 7 {
            inject(&s, Inject::Management(coresight_model::Fault::Race));
        }
        let mut c = Controller::new(page(&s), trace());
        assert_eq!(s.run(c.start(&s)), Err(error), "idx={idx}");
        assert_eq!(c.state(), State::Failed);
        s.run(c.stop(&s)).unwrap();
        if idx == 7 {
            assert_eq!(s.with_device(|m, _| m.management().tags()), 1);
        } else {
            assert_clear(&s);
        }
    }
    let s = sim(ModelConfig {
        dfr: 0,
        ..ModelConfig::ete()
    });
    assert_eq!(
        Controller::new(cpu(&s), Config::new(None, Scope::User)).identify(),
        Err(Unsupported::Architecture.into())
    );
}

#[test]
fn wrong_cpu_after_suspend() {
    let cfg = ModelConfig::default();
    let s = sim(cfg);
    let mut c = Controller::new(page(&s), trace());
    s.run(c.start(&s)).unwrap();
    s.run(c.suspend(&s)).unwrap();
    let mut other = cfg.id;
    other[4] ^= 1;
    inject(&s, Inject::Identity(other));
    assert_eq!(s.run(c.resume(&s)), Err(Fault::Changed.into()));
    s.run(c.stop(&s)).unwrap();
    assert_clear(&s);
}

#[test]
fn cpu_traps_leave_claim_retryable() {
    for cmd in [
        ISB,
        u32::from(system(TRCCONFIGR.offset).unwrap().encoding()) | arm_sysreg_model::WRITE,
        TSB,
    ] {
        let s = sim(ModelConfig::ete());
        let mut c = Controller::new(cpu(&s), Config::new(None, Scope::User));
        inject(&s, Inject::Trap(cmd));
        let failure = if cmd == TSB {
            s.run(c.start(&s)).unwrap();
            s.run(c.stop(&s))
        } else {
            s.run(c.start(&s)).map(drop)
        };
        assert_eq!(
            failure,
            if cmd == ISB {
                Err(Fault::Component(coresight::Fault::Transport(Kind::Device).into()).into())
            } else {
                Err(Fault::Bus(Kind::Device).into())
            }
        );
        s.run(c.stop(&s)).unwrap();
        assert_clear(&s);
    }
}

#[test]
fn bounded_transitions_and_stop_retry() {
    for (blocked, waiting_for) in [
        (0, Wait::Idle),
        (IDLE | PMSTABLE, Wait::Active),
        (0, Wait::Stable),
    ] {
        let s = sim(ModelConfig::default());
        let mut c = Controller::new(
            page(&s),
            Config {
                request_power: true,
                ..trace()
            },
        );
        if waiting_for == Wait::Stable {
            s.run(c.start(&s)).unwrap();
        }
        inject(&s, Inject::Status(Some(blocked)));
        let r = if waiting_for == Wait::Stable {
            s.run(c.stop(&s))
        } else {
            s.run(c.start(&s)).map(drop)
        };
        assert!(matches!(r,Err(Error::Timeout{waiting_for:w,..}) if w==waiting_for));
        inject(&s, Inject::Status(None));
        s.run(c.stop(&s)).unwrap();
        assert_clear(&s);
    }
}

#[test]
fn cancellation_in_both_directions() {
    use core::{
        pin::pin,
        task::{Context as Cx, Waker},
    };
    let s = sim(ModelConfig::default());
    let mut c = Controller::new(
        page(&s),
        Config {
            request_power: true,
            ..trace()
        },
    );
    {
        let mut start = pin!(c.start(&s));
        assert!(
            start
                .as_mut()
                .poll(&mut Cx::from_waker(Waker::noop()))
                .is_pending()
        );
    }
    assert_eq!(c.state(), State::Starting);
    s.run(c.stop(&s)).unwrap();
    assert_clear(&s);
    s.run(c.start(&s)).unwrap();
    {
        let mut suspend = pin!(c.suspend(&s));
        assert!(
            suspend
                .as_mut()
                .poll(&mut Cx::from_waker(Waker::noop()))
                .is_pending()
        );
    }
    assert_eq!(c.state(), State::Stopping);
    s.run(c.stop(&s)).unwrap();
    assert_clear(&s);
}

#[test]
fn optional_modes_and_reserved_bits() {
    use coresight_etm::QElements;
    let mut cfg = ModelConfig::default();
    cfg.id[0] |= 3 << 15;
    let s = sim(cfg);
    let mut c = Controller::new(
        page(&s),
        Config {
            branches: Some(0x101),
            conditional: 1,
            q: QElements::Both,
            trace_error: true,
            trace_reset: true,
            filter: Filter::Ranges(&[Range {
                start: 0,
                end: 0x2000,
                context: Match::Any,
                exclude: false,
            }]),
            ..trace()
        },
    );
    let cap = s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(TRCCONFIGR), 0x6108);
        assert_eq!(m.word(TRCVICTLR), 0x006f_0e01);
        assert_eq!(m.word(coresight_etm::regs::TRCBBCTLR), 0x101);
    });
    s.run(c.stop(&s)).unwrap();
    assert_clear(&s);
    for bad in [0x100, 0x201, 0x10] {
        assert_eq!(
            Config {
                branches: Some(bad),
                ..trace()
            }
            .plan(cap, false),
            Err(Invalid::Option.into())
        );
    }
    assert_eq!(
        Config {
            events: Events {
                resources: &[0, 1 << 21],
                ..Events::NONE
            },
            ..trace()
        }
        .plan(cap, false),
        Err(Invalid::Resource.into())
    );
}
#[test]
fn limits_before_claim() {
    let cfg = ModelConfig::default();
    let c = Caps::decode(cfg.management.arch, cfg.id, cfg.dfr, false).unwrap();
    for (v, e) in [
        (
            Config {
                timestamp: Some(0),
                ..trace()
            },
            Invalid::Interval,
        ),
        (
            Config {
                cycles: Some(3),
                ..trace()
            },
            Invalid::Interval,
        ),
        (
            Config {
                id: None,
                ..trace()
            },
            Invalid::Id,
        ),
        (
            Config {
                timestamp: Some(5),
                events: Events {
                    counters: &[Counter::OFF; 4],
                    ..Events::NONE
                },
                ..trace()
            },
            Invalid::Resource,
        ),
        (
            Config {
                events: Events {
                    external: &[16],
                    ..Events::NONE
                },
                ..trace()
            },
            Invalid::Resource,
        ),
        (Config { pe: 2, ..trace() }, Invalid::Option),
        (
            Config {
                contexts: &[],
                ..qualified()
            },
            Invalid::Context,
        ),
        (
            Config {
                filter: Filter::Ranges(&[]),
                ..trace()
            },
            Invalid::Filter,
        ),
    ] {
        assert_eq!(v.plan(c, false), Err(e.into()));
    }
}

#[test]
fn futures() {
    let mut c = Controller::new(Memory::new(ZeroMmio, Port(ZeroMmio)), trace());
    {
        let f = c.start(&NopHal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.suspend(&NopHal);
        hw::testing::assert_send(&f);
        println!("suspend {}", size_of_val(&f));
    }
    {
        let f = c.resume(&NopHal);
        hw::testing::assert_send(&f);
        println!("resume {}", size_of_val(&f));
    }
    {
        let f = c.stop(&NopHal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
