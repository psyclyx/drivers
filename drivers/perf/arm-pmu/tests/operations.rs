//! Native, short and chained counters, activity and CPU context loss.
use arm_pmu::{
    Config, Controller, Event, Fault, Filter, Invalid, State, Unit, Unsupported, Width,
    regs::{self, CPU_CYCLES, INST_RETIRED, L2D_CACHE_REFILL, STALL_BACKEND_MEM},
};
use arm_pmu_model::{Injection, Level, Model, ModelConfig, Port};
use core::num::NonZeroU64;
use hw::time::us;
use perf::{Activity, Group};
use sim::{DMA_BASE, Sim};
fn world(cfg: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(cfg), DMA_BASE)
}
fn periodic(code: u16, n: u64) -> Event {
    Event {
        period: NonZeroU64::new(n),
        ..Event::raw(code)
    }
}
#[test]
fn probe() {
    for version in [0, 1, 2, 4, 5, 6, 7, 8, 9, 15] {
        let h = world(ModelConfig {
            version,
            ..ModelConfig::default()
        });
        let mut ctl = Controller::new(Port(h.mmio()), Config::CORE);
        if !matches!(version, 1 | 4..=9) {
            assert_eq!(ctl.start(&h), Err(Unsupported::Version(version).into()));
            continue;
        }
        let d = ctl.start(&h).unwrap();
        assert_eq!(d.version, version);
        assert_eq!(d.long, version >= 6);
        assert_eq!(d.max_threshold(), if version >= 5 { 255 } else { 0 });
        assert_eq!(d.advertised(INST_RETIRED), Some(true));
        assert_eq!(d.advertised(STALL_BACKEND_MEM), Some(true));
        assert_eq!(d.advertised(0xa2), None);
        assert_eq!(d.mask(), 0x8000_003f);
        ctl.stop(&h).unwrap();
        assert_eq!(h.with_device(|d, _| d.invalid), 0);
    }
}
#[test]
fn cycle_clock() {
    let h = world(ModelConfig::default());
    let mut ctl = Controller::new(Port(h.mmio()), Config::CORE);
    ctl.start(&h).unwrap();
    let id = ctl.add(periodic(CPU_CYCLES, 10)).unwrap();
    let second = ctl.add(Event::raw(CPU_CYCLES)).unwrap();
    let irq = ctl.irq_handle().unwrap();
    assert_eq!(id.index(), 31);
    assert_eq!(second.index(), 0);
    assert_eq!(ctl.used(), 0x8000_0001);
    h.advance(us(9));
    assert!(!h.irq_asserted());
    assert_eq!(ctl.read(id), Ok(9));
    assert_eq!(h.with_device(|d, _| d.count(31)), u64::MAX);
    h.advance(us(4));
    assert!(h.irq_asserted());
    let pending = irq.take_irq().unwrap();
    assert!(!h.irq_asserted());
    let report = ctl.on_irq(pending).unwrap();
    assert_eq!(report.sampled, 1 << 31);
    assert_eq!(ctl.read(id), Ok(13));
    h.advance(us(6));
    assert!(!h.irq_asserted());
    h.advance(us(1));
    assert!(h.irq_asserted());
    assert_eq!(
        ctl.on_irq(irq.take_irq().unwrap()).unwrap().sampled,
        1 << 31
    );
    assert_eq!(ctl.read(second), Ok(20));
    assert_eq!(ctl.remove(id), Ok(20));
    assert_eq!(ctl.remove(second), Ok(20));
    let fresh = ctl.add(Event::raw(CPU_CYCLES)).unwrap();
    assert_eq!(ctl.read(id), Err(Invalid::Stale.into()));
    assert_eq!(ctl.remove(id), Err(Invalid::Stale.into()));
    assert_eq!(ctl.read(fresh), Ok(0));
    ctl.stop(&h).unwrap();
    assert_eq!(ctl.state(), State::Stopped);
    ctl.stop(&h).unwrap();
    h.with_device(|d, _| {
        assert_eq!(d.interrupts(), 0);
        assert_eq!(d.enabled(), 0);
    });
}
#[test]
fn chain() {
    let h = world(ModelConfig {
        version: 4,
        counters: 5,
        ..ModelConfig::default()
    });
    let mut ctl = Controller::new(Port(h.mmio()), Config::CORE);
    ctl.start(&h).unwrap();
    let first = ctl.add(Event::raw(0x42)).unwrap();
    let event = Event {
        width: Width::Long,
        ..Event::raw(L2D_CACHE_REFILL)
    };
    let id = ctl.add(event).unwrap();
    assert_eq!(id.index(), 3);
    assert_eq!(ctl.used(), 0b1101);
    assert_eq!(ctl.add(event), Err(Invalid::Full.into()));
    h.with_device(|d, _| {
        assert_eq!(d.event(3), 0x0800_001e);
        assert_eq!(d.interrupts(), 9);
        d.emit(L2D_CACHE_REFILL, (1 << 32) + 42, Level::User);
    });
    assert_eq!(ctl.read(id), Ok((1 << 32) + 42));
    assert!(!h.irq_asserted());
    h.with_device(|d, _| {
        d.inject(Some(Injection::Roll {
            index: 2,
            remaining: 1,
        }));
    });
    assert_eq!(ctl.read(id), Ok((2 << 32) - 1));
    h.with_device(|d, _| {
        d.inject(Some(Injection::Roll {
            index: 2,
            remaining: 3,
        }));
    });
    assert_eq!(ctl.read(id), Err(Fault::Unstable.into()));
    assert_eq!(ctl.read(id), Ok((5 << 32) - 1));
    ctl.remove(first).unwrap();
    assert_eq!(ctl.add(event).unwrap().index(), 1);
}
#[test]
fn chain_irq() {
    let h = world(ModelConfig {
        version: 4,
        ..ModelConfig::default()
    });
    let mut ctl = Controller::new(Port(h.mmio()), Config::CORE);
    ctl.start(&h).unwrap();
    let id = ctl
        .add(Event {
            width: Width::Long,
            ..periodic(INST_RETIRED, 5)
        })
        .unwrap();
    h.with_device(|d, _| d.emit(INST_RETIRED, 8, Level::User));
    let irq = ctl.irq_handle().unwrap().take_irq().unwrap();
    assert_eq!(irq.0, 3);
    assert_eq!(ctl.on_irq(irq).unwrap().sampled, 2);
    assert_eq!(ctl.read(id).unwrap(), 8);
    h.with_device(|d, _| d.emit(INST_RETIRED, 2, Level::Kernel));
    assert!(h.irq_asserted());
}
#[test]
fn bias() {
    let h = world(ModelConfig::default());
    let mut ctl = Controller::new(Port(h.mmio()), Config::CORE);
    ctl.start(&h).unwrap();
    let id = ctl
        .add(Event {
            width: Width::Short,
            ..periodic(regs::SW_INCR, 3)
        })
        .unwrap();
    assert_eq!(h.with_device(|d, _| d.count(0)), u64::MAX - 2);
    for _ in 0..3 {
        ctl.increment(id).unwrap();
    }
    assert!(h.irq_asserted());
    assert_eq!(ctl.read(id), Ok(3));
    let irq = ctl.irq_handle().unwrap().take_irq().unwrap();
    assert_eq!(ctl.on_irq(irq).unwrap().sampled, 1);
    assert_eq!(h.with_device(|d, _| d.count(0)), u64::MAX - 2);
    assert_eq!(
        ctl.add(Event {
            width: Width::Short,
            ..periodic(7, 1 << 31)
        }),
        Err(Invalid::Period.into())
    );
    assert_eq!(
        ctl.add(Event::raw(regs::CHAIN)),
        Err(Invalid::Reserved.into())
    );
}
#[test]
fn filtered() {
    let h = world(ModelConfig::default());
    let mut ctl = Controller::new(Port(h.mmio()), Config::CORE);
    ctl.start(&h).unwrap();
    let event = Event {
        threshold: 10,
        control: 5,
        filter: Filter {
            user: false,
            kernel: true,
            hypervisor: false,
        },
        ..Event::raw(0xa2)
    };
    let id = ctl.add(event).unwrap();
    h.with_device(|d, _| {
        assert_eq!(d.event(0), 0xa000_000a_4000_00a2);
        for level in [Level::User, Level::Kernel, Level::Hypervisor] {
            for n in [0, 9, 10, 11] {
                d.emit(0xa2, n, level);
            }
        }
    });
    assert_eq!(ctl.read(id), Ok(2));
    assert_eq!(ctl.increment(id), Err(Invalid::Increment.into()));
    assert_eq!(
        ctl.add(Event {
            threshold: 256,
            ..event
        }),
        Err(Invalid::Threshold.into())
    );
}
#[test]
fn cluster() {
    for cycles in [false, true] {
        for wide in [false, true] {
            let h = world(ModelConfig {
                unit: Unit::Dsu,
                dsu_long: wide,
                dsu_cycles: cycles,
                ..ModelConfig::default()
            });
            let mut ctl = Controller::new(Port(h.mmio()), Config::DSU);
            let caps = ctl.start(&h).unwrap();
            assert_eq!(caps.long, wide);
            assert_eq!(caps.cycle, cycles);
            assert_eq!(ctl.add(periodic(1, 10)), Err(Unsupported::Event.into()));
            let clock = ctl.add(Event::raw(CPU_CYCLES)).unwrap();
            let cache = ctl.add(Event::raw(0x2a)).unwrap();
            assert_eq!(clock.index() == 31, cycles);
            h.advance(us(32));
            h.with_device(|d, _| d.emit(0x2a, 0x8000_0000, Level::Kernel));
            assert_eq!(ctl.read(clock), Ok(32));
            assert_eq!(ctl.read(cache), Ok(0x8000_0000));
            assert_eq!(h.irq_asserted(), !wide);
            let irq = ctl.irq_handle().unwrap().take_irq().unwrap();
            assert_eq!(ctl.on_irq(irq).unwrap().sampled, 0);
            ctl.stop(&h).unwrap();
            assert_eq!(h.with_device(|d, _| d.invalid), 0);
        }
    }
}

#[test]
fn activity_group() {
    use perf::Event::{Activity as Amu, Raw};
    let h = world(ModelConfig::default());
    let mut ctl = Controller::new(Port(h.mmio()), Config::CORE);
    let caps = ctl.start(&h).unwrap();
    assert_eq!(caps.activity, 15);
    let mut group = Group::new([
        Some(Amu(Activity::Cycles)),
        Some(Amu(Activity::Instructions)),
        Some(Amu(Activity::MemoryStall)),
        Some(Raw(L2D_CACHE_REFILL)),
        Some(Raw(0xa2)),
        Some(Raw(L2D_CACHE_REFILL)),
        Some(Amu(Activity::Constant)),
    ]);
    group.start(&mut ctl).unwrap();
    assert_eq!(ctl.used(), 3);
    assert_eq!(group.sample(&mut ctl).unwrap(), Some([0; 7]));
    h.advance(us(100));
    h.with_device(|d, _| {
        d.emit(INST_RETIRED, 80, Level::Kernel);
        d.emit(STALL_BACKEND_MEM, 60, Level::Kernel);
        d.emit(L2D_CACHE_REFILL, 10, Level::Kernel);
        d.emit(0xa2, 5, Level::User);
    });
    assert_eq!(
        group.sample(&mut ctl).unwrap(),
        Some([100, 80, 60, 10, 5, 10, 2400])
    );
    group.stop(&mut ctl).unwrap();
    assert_eq!(ctl.used(), 0);
}
#[test]
fn context() {
    let h = world(ModelConfig::default());
    let mut ctl = Controller::new(Port(h.mmio()), Config::CORE);
    ctl.start(&h).unwrap();
    let id = ctl.add(periodic(CPU_CYCLES, 20)).unwrap();
    h.advance(us(12));
    ctl.pause(&h).unwrap();
    assert_eq!(ctl.read(id), Ok(12));
    assert_eq!(ctl.state(), State::Paused);
    h.with_device(|d, _| d.power_loss(d.config()));
    h.advance(us(400));
    ctl.resume(&h).unwrap();
    h.advance(us(8));
    assert!(h.irq_asserted());
    assert_eq!(ctl.read(id), Ok(20));
    let irq = ctl.irq_handle().unwrap().take_irq().unwrap();
    assert_eq!(ctl.on_irq(irq).unwrap().sampled, 1 << 31);
    ctl.pause(&h).unwrap();
    h.with_device(|d, _| {
        d.power_loss(ModelConfig {
            counters: 3,
            ..d.config()
        });
    });
    assert_eq!(ctl.resume(&h), Err(Fault::Changed.into()));
    assert_eq!(ctl.state(), State::Restoring);
    h.with_device(|d, _| d.power_loss(ModelConfig::default()));
    ctl.resume(&h).unwrap();
    assert_eq!(ctl.remove(id), Ok(20));
}
#[test]
fn reload_failure() {
    let h = world(ModelConfig::default());
    let mut ctl = Controller::new(Port(h.mmio()), Config::CORE);
    ctl.start(&h).unwrap();
    let a = ctl.add(periodic(L2D_CACHE_REFILL, 8)).unwrap();
    let b = ctl.add(periodic(INST_RETIRED, 6)).unwrap();
    h.with_device(|d, _| {
        d.emit(L2D_CACHE_REFILL, 20, Level::Kernel);
        d.emit(INST_RETIRED, 7, Level::Kernel);
    });
    let irq = ctl.irq_handle().unwrap().take_irq().unwrap();
    assert_eq!(irq.0, 3);
    h.with_device(|d, _| d.inject(Some(Injection::Reject(regs::pmevcntr(1).unwrap()))));
    assert_eq!(ctl.on_irq(irq), Err(Fault::Access(hw::Kind::Device).into()));
    assert_eq!(ctl.pause(&h), Err(Invalid::State.into()));
    assert_eq!(ctl.on_irq(arm_pmu::Irq(0)), Err(Invalid::State.into()));
    h.with_device(|d, _| d.inject(Some(Injection::RejectWrite(regs::pmevcntr(1).unwrap()))));
    assert_eq!(ctl.on_irq(irq), Err(Fault::Access(hw::Kind::Device).into()));
    assert_eq!(ctl.on_irq(irq).unwrap().sampled, 3);
    assert_eq!(ctl.read(a), Ok(20));
    assert_eq!(ctl.read(b), Ok(7));
    h.with_device(|d, _| {
        assert_eq!(d.count(0), u64::MAX - 3);
        assert_eq!(d.count(1), u64::MAX - 4);
    });
}
#[test]
fn rejection() {
    let h = world(ModelConfig::default());
    let mut ctl = Controller::new(Port(h.mmio()), Config::CORE);
    ctl.start(&h).unwrap();
    h.with_device(|d, _| d.inject(Some(Injection::Reject(regs::PMCNTENSET_EL0))));
    assert_eq!(
        ctl.add(Event::raw(2)),
        Err(Fault::Access(hw::Kind::Device).into())
    );
    assert_eq!(ctl.used(), 0);
    assert_eq!(h.with_device(|d, _| d.interrupts()), 0);
    let id = ctl.add(Event::raw(2)).unwrap();
    assert_eq!(id.index(), 0);
    h.with_device(|d, _| d.inject(Some(Injection::Reject(regs::PMINTENCLR_EL1))));
    assert!(ctl.remove(id).is_err());
    assert_eq!(ctl.remove(id), Ok(0));
    assert_eq!(ctl.used(), 0);
    h.with_device(|d, _| d.vanish());
    assert_eq!(ctl.stop(&h), Err(arm_pmu::Error::Gone));
}
#[test]
fn no_amu() {
    let h = world(ModelConfig {
        activity: 0,
        ..ModelConfig::default()
    });
    let mut ctl = Controller::new(
        Port(h.mmio()),
        Config {
            avoid_cycle: true,
            ..Config::CORE
        },
    );
    ctl.start(&h).unwrap();
    assert_eq!(
        ctl.activity(Activity::Cycles),
        Err(Invalid::Activity.into())
    );
    let id = ctl.add(Event::raw(CPU_CYCLES)).unwrap();
    assert_eq!(id.index(), 0);
    h.advance(us(23));
    assert_eq!(ctl.read(id), Ok(23));
}

#[test]
fn physical() {
    use perf::{Counters, Pinned};
    for version in [5, 8] {
        let s = world(ModelConfig {
            version,
            ..ModelConfig::default()
        });
        let mut c = Controller::new(Port(s.mmio()), Config::CORE);
        c.start(&s).unwrap();
        let instructions = c.open(perf::Event::Raw(INST_RETIRED)).unwrap();
        let cycles = c.open(perf::Event::Raw(CPU_CYCLES)).unwrap();
        assert!(c.physical(cycles).is_err());
        assert!(
            c.physical(arm_pmu::Id::Activity(Activity::Instructions))
                .is_err()
        );
        let first = c.physical(instructions).unwrap();
        assert!(first.index < 31);
        s.with_device(|d, _| d.emit(INST_RETIRED, 37, Level::User));
        let after = c.physical(instructions).unwrap();
        assert_eq!(after.index, first.index);
        assert_eq!(after.raw, first.raw.wrapping_add(37));
        assert_eq!(s.with_device(|d, _| d.count(first.index)), after.raw);
        assert_eq!(Counters::read(&mut c, instructions).unwrap(), 37);
        c.pause(&s).unwrap();
        assert!(c.physical(instructions).is_err());
        c.resume(&s).unwrap();
        assert_eq!(c.physical(instructions).unwrap().index, first.index);
        c.close(instructions).unwrap();
        assert!(c.physical(instructions).is_err());
        c.close(cycles).unwrap();
        c.stop(&s).unwrap();
    }
}
