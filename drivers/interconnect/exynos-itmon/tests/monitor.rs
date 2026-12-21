//! Power replay, live configuration, FIFO service and timeout RAM.
use exynos_itmon::{
    Cause, Config, Controller, Detection, Direction, Error, Fault, Group, Invalid, Path, Settings,
    State, Timeout, Unsupported,
    regs::{
        DBG_CTL, ERR_LOG_CLR, ERR_LOG_EN_NODE, ERR_LOG_POP, PRTCHK_M_CTL, PRTCHK_S_CTL,
        PRTCHK_START_END_ADDR_UPPER, TMOUT_CTL, TMOUT_FRZ_STAT, TMOUT_POINT_ADDR,
    },
    trace::{Access, Cpu, Origin},
    zuma::GROUPS,
};
use exynos_itmon_model::{Injection, Model, ModelConfig};
use probe::query as trace;
use sim::{DMA_BASE, Sim, SimMmio};

fn world(cfg: Config) -> (Sim<Model>, Controller<SimMmio<Model>>) {
    let s = Sim::new(
        Model::new(ModelConfig {
            freeze: cfg.freeze,
            ..ModelConfig::new(cfg.group)
        }),
        DMA_BASE,
    );
    let c = Controller::new(s.mmio(), cfg);
    assert_eq!(s.records().len(), 0);
    (s, c)
}
#[test]
fn controls() {
    for g in GROUPS {
        let cfg = Config::linux(g);
        let (s, mut c) = world(cfg);
        assert_eq!(c.state(), State::Attached);
        c.start(&s).unwrap();
        assert_eq!(c.state(), State::Running);
        s.with_device(|d, _| {
            assert_eq!(d.word(DBG_CTL), 47);
            assert_eq!(d.word(ERR_LOG_EN_NODE), g.mask());
            for node in g.nodes() {
                let reg = if node.initiator() {
                    PRTCHK_M_CTL
                } else {
                    PRTCHK_S_CTL
                };
                assert_eq!(d.word(reg.at(node.check.into(), 4)), 15);
                if let Some(i) = node.timeout {
                    assert_eq!(
                        d.word(TMOUT_CTL.at(i.into(), 4)),
                        if g.path() == Path::Config {
                            0x00ff_fff1
                        } else {
                            0
                        }
                    );
                }
            }
        });
        assert_eq!(c.start(&s), Err(Error::Invalid(Invalid::State)));
        assert_eq!(c.take_irq().unwrap().record, None);
        assert_eq!(
            c.frozen(1, Direction::Write, 0),
            Err(Error::Unsupported(Unsupported::Freeze))
        );
        assert_eq!(trace::reads(&s.records(), TMOUT_FRZ_STAT.offset).count(), 0);
        c.stop(&s).unwrap();
        assert_eq!(c.state(), State::Stopped);
        s.with_device(|d, _| {
            assert_eq!(d.word(DBG_CTL), 0);
            assert_eq!(d.word(ERR_LOG_EN_NODE), 0);
            for n in g.nodes() {
                if let Some(i) = n.timeout {
                    assert_eq!(d.word(TMOUT_CTL.at(i.into(), 4)), 0);
                }
            }
        });
    }
}
#[test]
fn cross_bank() {
    let (s, mut c) = world(Config::linux(Group::Nocl0Data));
    let irq = c.irq_handle();
    let first = [
        50 << 24 | 130 << 16 | 1 << 12 | 1,
        0xabba,
        u32::MAX,
        0xbaff_afe0,
        0xd,
        0x12 << 19,
        u32::MAX,
    ];
    let second = [
        2 << 24 | 128 << 16 | 8,
        0,
        0x0300_0000,
        0,
        0,
        1 << 25 | 15 << 20 | 2 << 27 | 1 << 29,
        0,
    ];
    s.with_device(|d, _| d.inject(Injection::Record(first)));
    c.start(&s).unwrap();
    s.with_device(|d, _| assert!(d.signal(second)));
    assert!(s.irq_asserted());
    let item = irq.take_irq().unwrap();
    let r = item.record.unwrap();
    assert_eq!((item.pending, item.frozen), (1, 0));
    assert_eq!(r.raw, first);
    assert_eq!(r.source().unwrap().group, Group::Nocl1bData);
    assert_eq!(r.source().unwrap().name, "GSA");
    assert_eq!(r.detector().unwrap().name, "NOCL0_DP");
    assert_eq!(r.client(), Some("DMA_GSACORE"));
    assert_eq!(
        (r.cause(), r.direction()),
        (Cause::Decode, Direction::Write)
    );
    let t = r.transfer();
    assert_eq!(t.address, 0xafe0_ffff_ffff);
    assert_eq!(t.id, 0xabba);
    assert_eq!(t.bytes(), 128);
    assert_eq!(t.user, 0xffff_ffff_0090_0000);
    assert_eq!(
        (t.burst, t.protection, t.shareable, r.cache(), r.qos()),
        (3, 1, true, 10, 15)
    );
    assert!(s.irq_asserted());
    assert_eq!(trace::writes(&s.records(), ERR_LOG_CLR.offset).count(), 0);
    let r = irq.take_irq().unwrap().record.unwrap();
    assert!(r.transfer().redirected());
    assert_eq!(r.cause(), Cause::ReadId);
    let Some(Cpu::Data(cpu)) = r.cpu() else {
        panic!("expected CPU metadata")
    };
    assert_eq!(cpu.origin, Origin::DirtyWriteback);
    assert_eq!(cpu.access, Access::Walk);
    assert!(cpu.prefetch);
    assert!(!s.irq_asserted());
    assert_eq!(trace::writes(&s.records(), ERR_LOG_POP.offset).count(), 2);
    assert_eq!(trace::writes(&s.records(), ERR_LOG_CLR.offset).count(), 1);
    s.with_device(|d, _| d.inject(Injection::Record([u32::MAX; 7])));
    let unknown = irq.take_irq().unwrap().record.unwrap();
    assert_eq!((unknown.source(), unknown.detector()), (None, None));
    assert_eq!(unknown.transfer().bytes(), 2048);
    assert_eq!(unknown.transfer().user, u64::MAX);
}
#[test]
fn replay() {
    let cfg = Config {
        interrupts: false,
        freeze: true,
        ..Config::linux(Group::Nocl2aaConfig)
    };
    let (s, mut c) = world(cfg);
    let t = Settings {
        report: true,
        protocol: 12,
        address: false,
        timeout: Some(Timeout {
            ticks: 99,
            freeze: true,
        }),
    };
    c.set(&s, 6, t).unwrap();
    assert_eq!(s.records().len(), 0);
    c.start(&s).unwrap();
    let timeout = [154 << 16 | 6, 17, 0, 0, 0, 8 << 3, 0];
    s.with_device(|d, _| assert!(d.signal(timeout)));
    assert!(!s.irq_asserted());
    let r = c.take_irq().unwrap().record.unwrap();
    assert_eq!(r.cpu(), Some(Cpu::Config(8)));
    assert_eq!(r.detector().unwrap().name, "MFC");
    c.suspend(&s).unwrap();
    s.with_device(|d, _| d.inject(Injection::Reset));
    let count = s.records().len();
    assert!(c.take_irq().is_err());
    c.set(&s, 1, Settings::OFF).unwrap();
    assert_eq!(s.records().len(), count);
    c.resume(&s).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.word(DBG_CTL), 46);
        assert_eq!(d.word(TMOUT_CTL), 0);
        assert_eq!(d.word(TMOUT_CTL.at(5, 4)), 99 << 4 | 3);
        assert_eq!(d.word(PRTCHK_S_CTL.at(5, 4)), 12);
        assert_eq!(d.word(ERR_LOG_EN_NODE), 0x1fd);
        d.inject(Injection::Ignore(TMOUT_CTL.at(5, 4)));
    });
    assert_eq!(
        c.set(&s, 6, Settings::OFF),
        Err(Error::Device(Fault::Node(6)))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.settings(6), Some(t));
    c.start(&s).unwrap();
    s.with_device(|d, _| assert!(d.signal(timeout)));
    c.set(&s, 6, Settings::OFF).unwrap();
    s.with_device(|d, _| assert!(!d.signal(timeout)));
    c.stop(&s).unwrap();
    c.configure(&s, true).unwrap();
    c.start(&s).unwrap();
    assert!(c.take_irq().unwrap().record.is_none());
}
#[test]
fn window() {
    let cfg = Config {
        detection: Some(Detection {
            start: 0x1000_7777_eeee,
            end: 0xabcd_aaaa_0000,
        }),
        ..Config::linux(Group::Nocl0Data)
    };
    let (s, mut c) = world(cfg);
    let settings = Settings {
        protocol: 1,
        report: true,
        address: true,
        timeout: None,
    };
    c.set(&s, 0, settings).unwrap();
    c.start(&s).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.word(PRTCHK_START_END_ADDR_UPPER), 0xabcd_1000);
        assert!(!d.signal([4, 0, 0x7777_eeed, 0x1000, 0, 0, 0]));
        assert!(d.signal([4, 0, 0x7777_eeee, 0x1000, 0, 0, 0]));
        assert!(d.signal([4, 0, 0xaaaa_0000, 0xabcd, 0, 0, 0]));
        assert!(!d.signal([4, 0, 0xaaaa_0001, 0xabcd, 0, 0, 0]));
        for cause in 8..=13 {
            assert_eq!(d.signal([cause, 0, 0, 0, 0, 0, 0]), cause == 8);
        }
    });
    for cause in [Cause::Address, Cause::Address, Cause::ReadId] {
        assert_eq!(c.take_irq().unwrap().record.unwrap().cause(), cause);
    }
}
#[test]
fn captures() {
    let cfg = Config {
        freeze: true,
        ..Config::linux(Group::Nocl1bConfig)
    };
    let (s, mut c) = world(cfg);
    c.start(&s).unwrap();
    let raw = [0, 0xc1, 0x1000_0022, u32::MAX, 0x000b_00f6, 0xabba_0002, 33];
    s.with_device(|d, _| {
        assert!(d.capture(1, Direction::Write, 63, raw));
        assert!(d.capture(1, Direction::Read, 127, [u32::MAX; 7]));
    });
    assert_eq!(c.take_irq().unwrap().frozen, 2);
    let w = c.frozen(1, Direction::Write, 63).unwrap().unwrap();
    assert_eq!(w.target().unwrap().name, "GSA");
    assert_eq!(w.port(), Some("BOOKER"));
    let cpu = w.cpu(9).unwrap();
    assert_eq!((cpu.core, cpu.el2, cpu.strong), (8, true, true));
    assert_eq!(w.progress(), 12);
    assert_eq!(w.transfer().bytes(), 128);
    assert_eq!(w.transfer().address, 0x0022_ffff_ffff);
    assert_eq!(w.transfer().user, 0xabba_0002_0000_0021);
    assert_eq!(
        c.frozen(1, Direction::Read, 127).unwrap().unwrap().raw,
        [u32::MAX; 7]
    );
    assert_eq!(c.frozen(1, Direction::Read, 63), Ok(None));
    assert_eq!(c.frozen(2, Direction::Read, 1), Ok(None));
    assert_eq!(
        c.frozen(1, Direction::Read, 128),
        Err(Error::Invalid(Invalid::Slot))
    );
    assert_eq!(
        c.frozen(1, Direction::Write, 64),
        Err(Error::Invalid(Invalid::Slot))
    );
    assert_eq!(
        c.frozen(6, Direction::Write, 0),
        Err(Error::Invalid(Invalid::Slot))
    );
    assert_eq!(
        trace::writes(&s.records(), TMOUT_POINT_ADDR.offset + 32)
            .next()
            .unwrap()
            .1,
        0x0001_003f
    );
}
#[test]
fn invalid() {
    let (s, mut c) = world(Config::linux(Group::Nocl0Config));
    let t = Settings {
        timeout: Some(Timeout::LINUX),
        ..Settings::OFF
    };
    assert_eq!(
        c.set(&s, 1, t),
        Err(Error::Unsupported(Unsupported::Timeout))
    );
    assert_eq!(
        c.set(
            &s,
            3,
            Settings {
                timeout: Some(Timeout {
                    ticks: 1,
                    freeze: true
                }),
                ..t
            }
        ),
        Err(Error::Unsupported(Unsupported::Freeze))
    );
    assert_eq!(
        c.set(&s, 3, Settings { address: true, ..t }),
        Err(Error::Invalid(Invalid::Window))
    );
    assert_eq!(
        c.set(&s, 3, Settings { protocol: 16, ..t }),
        Err(Error::Invalid(Invalid::Protocol))
    );
    assert_eq!(c.set(&s, 20, t), Err(Error::Invalid(Invalid::Node(20))));
    assert_eq!(s.records().len(), 0);
    c.configure(&s, false).unwrap();
    s.with_device(|d, _| d.inject(Injection::Ignore(DBG_CTL)));
    assert_eq!(c.start(&s), Err(Error::Device(Fault::Control)));
    c.start(&s).unwrap();
    s.with_device(|d, _| d.vanish());
    assert_eq!(c.irq_handle().take_irq(), Err(Error::Gone));
    assert_eq!(c.stop(&s), Err(Error::Gone));
}
