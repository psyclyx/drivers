//! Early hard-lockup detector against the DBGC, Arm PMU and snapshot models.
use arm_pmu::{Config as PmuConfig, Controller as Pmu, Id, regs::INST_RETIRED};
use arm_pmu_model::{Level, Model, ModelConfig, Port};
use exynos_dbgc::{
    Controller, Error, Invalid,
    ehld::{
        Config, Monitor, State, Suspend,
        snapshot::{self as r, CPUS},
    },
    plugins::{Cause, ELD, Lockup},
};
use exynos_dbgc_model::{
    CONFIG, Firmware, Injection, Plugins,
    snapshot::{Injection as HeaderFault, Snapshot},
};
use hw::time::us;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim, SimMmio};

const POLICY: Config = Config {
    possible: 5,
    interval_ms: 120,
    warnings: 3,
};
type Service = Controller<SimMmio<Firmware>>;
type Observe = Monitor<SimMmio<Snapshot>, Id, 3>;
struct Rig {
    s: Sim<Firmware>,
    header: Sim<Snapshot>,
    pmu: Sim<Model>,
    c: Service,
    ch: exynos_dbgc::Channel,
    eld: Observe,
}
fn rig() -> Rig {
    let s = Sim::new(Firmware::default(), DMA_BASE);
    let header = Sim::new(Snapshot::default(), DMA_BASE);
    let pmu = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let mut c = Controller::new(s.mmio(), CONFIG).unwrap();
    s.run(c.start(&s)).unwrap();
    let ch = s.run(c.open(&s, ELD)).unwrap();
    let eld = Monitor::new(header.mmio(), ch, POLICY).unwrap();
    Rig {
        s,
        header,
        pmu,
        c,
        ch,
        eld,
    }
}

#[test]
fn progress_and_reporting() {
    let Rig {
        s,
        header,
        pmu,
        mut c,
        ch,
        mut eld,
    } = rig();
    let mut p = Pmu::new(Port(pmu.mmio()), PmuConfig::CORE);
    p.start(&pmu).unwrap();
    assert!(s.run(eld.start(&mut c, &s)).is_err());
    assert!(s.run(eld.online(&mut c, &s, 1, &mut p)).is_err());
    assert_eq!(p.used(), 0);
    s.run(eld.online(&mut c, &s, 2, &mut p)).unwrap();
    assert!(eld.sampler(2).is_err());
    s.run(eld.start(&mut c, &s)).unwrap();
    assert_eq!(eld.config(), POLICY);
    assert_eq!(eld.owned(), 4);
    assert!(eld.sampler(1).is_err());
    assert!(eld.irq_handle(16).is_err());
    s.with_device(|d, _| {
        assert!(d.service.enabled);
        assert_eq!(
            (d.service.interval, d.service.warnings, d.service.online),
            (120, 3, 4)
        );
        assert_eq!(d.service.counters[2], Some(p.used().trailing_zeros() as u8));
    });
    let mut local = eld.sampler(2).unwrap();
    let progress = || header.with_device(|d, _| d.words.progress[2]);
    let first = local.tick(&p).unwrap();
    pmu.with_device(|d, _| d.emit(INST_RETIRED, 0x1000, Level::Kernel));
    assert_eq!(local.tick(&p).unwrap(), first.wrapping_add(0x1000));
    assert_eq!(progress(), first.wrapping_add(0x1000));
    local.idle().unwrap();
    assert_eq!(progress(), r::PM_PREPARE);
    assert_eq!(local.tick(&p), Err(Error::Invalid(Invalid::State)));
    p.pause(&pmu).unwrap();
    local.inactive().unwrap();
    assert_eq!(progress(), r::PM);
    p.resume(&pmu).unwrap();
    local.wake(0x1_ffff_ffff).unwrap();
    assert_eq!(progress(), u32::MAX);
    assert_eq!(local.tick(&p).unwrap(), progress());
    let irq = eld.irq_handle(2).unwrap();
    assert_eq!(irq.take_irq().unwrap(), None);
    for (value, cause) in [
        (1, Some(Cause::Warning)),
        (2, Some(Cause::Software)),
        (3, Some(Cause::Hardware)),
        (17, None),
    ] {
        header.with_device(|d, _| d.inject(HeaderFault::Report(2, value)));
        if let Some(cause) = cause {
            s.with_device(|d, _| d.notify(ch.index(), &[7 + value, 2, 41, 0]));
            let msg = c.irq_handle().take_irq().unwrap().unwrap();
            c.on_irq(&s, msg).unwrap();
            let n = c.notice(ch).unwrap().unwrap();
            assert_eq!(
                Lockup::parse(n),
                Some(Lockup {
                    cause,
                    cpu: 2,
                    counter: 41
                })
            );
        }
        let status = irq.take_irq().unwrap().unwrap();
        assert_eq!((status.cause, status.raw), (cause, value));
        assert_eq!(irq.take_irq().unwrap(), None);
    }
    s.run(eld.stop(&mut c, &s)).unwrap();
    assert_eq!(eld.state(), State::Draining);
    s.run(eld.offline(&mut c, &s, 2, &mut p)).unwrap();
    assert_eq!(eld.state(), State::Stopped);
    assert_eq!(p.used(), 0);
    assert!(local.tick(&p).is_err());
    assert_eq!(progress(), r::PM);
    header.with_device(|d, _| {
        assert!(d.valid);
        assert_eq!(d.acknowledgements.len(), 4);
    });
    s.run(c.close(&s, ch)).unwrap();
    s.run(c.stop(&s)).unwrap();
    p.stop(&pmu).unwrap();
}

#[test]
fn two_cpus_and_suspend() {
    let Rig {
        s,
        header,
        pmu,
        mut c,
        mut eld,
        ..
    } = rig();
    let peer = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let mut p = Pmu::new(Port(pmu.mmio()), PmuConfig::CORE);
    let mut other = Pmu::new(Port(peer.mmio()), PmuConfig::CORE);
    p.start(&pmu).unwrap();
    other.start(&peer).unwrap();
    s.run(eld.online(&mut c, &s, 2, &mut p)).unwrap();
    s.run(eld.start(&mut c, &s)).unwrap();
    s.run(eld.online(&mut c, &s, 0, &mut other)).unwrap();
    assert_eq!(s.with_device(|d, _| d.service.online), 5);
    for (source, paused, enabled) in [
        (Suspend::Idle, true, false),
        (Suspend::System, true, false),
        (Suspend::Idle, false, false),
        (Suspend::System, false, true),
    ] {
        s.run(eld.suspend(&mut c, &s, source, paused)).unwrap();
        assert_eq!(s.with_device(|d, _| d.service.enabled), enabled);
        assert_eq!(eld.sampler(0).is_ok(), enabled);
    }
    header.with_device(|d, _| assert_eq!(&d.words.progress[..3], &[r::PM_POST, 0, r::PM_POST]));
    s.run(eld.offline(&mut c, &s, 0, &mut other)).unwrap();
    assert_eq!(s.with_device(|d, _| d.service.online), 4);
    s.run(eld.offline(&mut c, &s, 2, &mut p)).unwrap();
    s.run(eld.stop(&mut c, &s)).unwrap();
    assert_eq!(eld.state(), State::Stopped);
    assert_eq!(other.used() | p.used(), 0);
}

#[test]
fn cancellation_and_reset() {
    let Rig {
        s,
        header,
        pmu,
        mut c,
        ch,
        mut eld,
    } = rig();
    let mut p = Pmu::new(Port(pmu.mmio()), PmuConfig::CORE);
    p.start(&pmu).unwrap();
    s.with_device(|d, _| d.inject(Injection::Delay(us(30))));
    assert_eq!(s.run_within(us(3), eld.online(&mut c, &s, 2, &mut p)), None);
    assert_eq!(p.used().count_ones(), 1);
    assert!(c.pending(ch).unwrap().is_some());
    assert_eq!(s.run(eld.start(&mut c, &s)), Err(Invalid::Busy.into()));
    s.run(eld.online(&mut c, &s, 2, &mut p)).unwrap();
    assert_eq!(p.used().count_ones(), 1);
    s.with_device(|d, _| d.inject(Injection::Reject));
    assert!(s.run(eld.start(&mut c, &s)).is_err());
    assert_eq!(eld.state(), State::Starting);
    s.run(eld.start(&mut c, &s)).unwrap();
    let slot = s.with_device(|d, _| d.service.counters[2]).unwrap();
    s.with_device(|d, _| d.inject(Injection::Delay(us(30))));
    assert_eq!(
        s.run_within(us(3), eld.suspend(&mut c, &s, Suspend::System, true)),
        None
    );
    assert_eq!(eld.state(), State::Pausing);
    s.run(eld.suspend(&mut c, &s, Suspend::System, true))
        .unwrap();
    assert!(!s.with_device(|d, _| d.service.enabled));
    assert!(eld.after_reset(&s, ch).is_err());
    s.with_device(|d, _| {
        d.reset();
        d.service = Plugins::default();
    });
    c.after_reset(&s).unwrap();
    s.run(c.start(&s)).unwrap();
    let replacement = s.run(c.open(&s, ELD)).unwrap();
    eld.after_reset(&s, replacement).unwrap();
    s.run(eld.start(&mut c, &s)).unwrap();
    assert_eq!(eld.state(), State::Paused);
    s.with_device(|d, _| {
        assert!(!d.service.enabled);
        assert_eq!(d.service.counters[2], Some(slot));
    });
    s.run(eld.suspend(&mut c, &s, Suspend::System, false))
        .unwrap();
    assert!(s.with_device(|d, _| d.service.enabled));
    let irq = eld.irq_handle(2).unwrap();
    s.with_device(|d, _| d.inject(Injection::Reject));
    assert!(s.run(eld.offline(&mut c, &s, 2, &mut p)).is_err());
    assert!(eld.sampler(2).is_err());
    assert_eq!(p.used().count_ones(), 1);
    s.run(eld.offline(&mut c, &s, 2, &mut p)).unwrap();
    assert_eq!(p.used(), 0);
    header.with_device(|d, _| d.vanish());
    assert_eq!(irq.take_irq(), Err(Error::Gone));
    s.run(eld.stop(&mut c, &s)).unwrap();
    assert_eq!(eld.state(), State::Stopped);
}

proptest! {
    #[test]
    fn status_and_progress(raw: u32, shift: u32, count: u64) {
        prop_assert_eq!(r::shifted(count,shift), count.wrapping_add(u64::from(shift)) as u32);
        let observation = r::classify(raw);
        prop_assert_eq!(observation.is_some(),raw != 0 && raw & 128 == 0);
        if let Some(status) = observation {
            prop_assert_eq!(status.raw,raw);
            prop_assert_eq!(status.cause, match raw {
                1 => Some(Cause::Warning),
                2 => Some(Cause::Software),
                3 => Some(Cause::Hardware),
                _ => None,
            });
            prop_assert_eq!(r::classify(raw | r::HANDLED),None);
        }
    }
    #[test]
    fn config(n in 0..24usize, possible: u16, interval_ms: u32) {
        let cfg = Config { possible, interval_ms, ..POLICY };
        let slots = (u16::BITS - possible.leading_zeros()) as usize;
        prop_assert_eq!(cfg.valid(n), slots > 0 && slots <= n && n <= CPUS && interval_ms > 0);
    }
}

#[test]
fn futures() {
    use hw::{NopHal, testing::ZeroMmio};
    let Rig { ch, .. } = rig();
    let mut c = Controller::new(ZeroMmio, CONFIG).unwrap();
    let mut m = Monitor::<_, Id, 3>::new(ZeroMmio, ch, POLICY).unwrap();
    let mut pmu = Pmu::new(Port(ZeroMmio), PmuConfig::CORE);
    {
        let f = m.online(&mut c, &NopHal, 0, &mut pmu);
        hw::testing::assert_send(&f);
        println!("online {}", size_of_val(&f));
    }
    {
        let f = m.start(&mut c, &NopHal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = m.suspend(&mut c, &NopHal, Suspend::Idle, true);
        hw::testing::assert_send(&f);
        println!("suspend {}", size_of_val(&f));
    }
    {
        let f = m.stop(&mut c, &NopHal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
    {
        let f = m.offline(&mut c, &NopHal, 0, &mut pmu);
        hw::testing::assert_send(&f);
        println!("offline {}", size_of_val(&f));
    }
}
