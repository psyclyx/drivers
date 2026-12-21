//! Discovery, summary routing, paired calls, readback and recovery.
use google_booker::{
    Config, Controller, Domain, Domains, Error, Fault, Interrupt, Invalid, Irq, Kind, Line,
    Resource, Slot, State, Unsupported, regs,
};
use google_booker_model::{BASE, CONFIG, Conduit, Injection, Model, ModelConfig, RESOURCES};
use hw::{BusAddr, Reg};
use sim::{DMA_BASE, Sim};
const IRQ: Interrupt = Interrupt {
    domain: Domain::NonSecure,
    line: Line::Error,
};
#[test]
fn discovery() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut fw = Conduit::new(&s, s.mmio());
    let mut c = Controller::new(RESOURCES, CONFIG).unwrap();
    assert_eq!(c.state(), State::Attached);
    assert_eq!(s.records().len(), 0);
    c.discover(&s, &mut fw).unwrap();
    let nodes = *c.nodes().unwrap();
    assert_eq!(
        nodes.map(google_booker::Node::kind),
        [
            Kind::Config,
            Kind::Xp,
            Kind::Hni,
            Kind::Hnf,
            Kind::Sbsx,
            Kind::Mtsx,
            Kind::Rnf
        ]
    );
    s.with_device(|d, _| {
        assert_eq!(d.frames.len(), 14);
        for (r, pair) in RESOURCES.iter().zip(d.frames.as_chunks::<2>().0) {
            let phys = u64::from(BASE + r.offset);
            assert_eq!(pair[0], [0x8200_0504, phys + 4, 0, 0, 0, 0, 0, 0]);
            assert_eq!(pair[1], [0x8200_0504, phys, 0, 0, 0, 0, 0, 0]);
        }
    });
    assert_eq!(c.inspect(&mut fw, 1, regs::INFO).unwrap(), nodes[1].info);
    for r in [regs::XP_LINK, regs::XP_LINK.at(3, 8), regs::XP_ERRMISC] {
        assert_eq!(c.inspect(&mut fw, 1, r), Ok(0));
    }
    for r in [
        regs::ERRMISC,
        regs::ERRADDR,
        Reg::new(0x3004),
        Reg::new(0x3030),
        Reg::new(usize::MAX),
    ] {
        assert_eq!(
            c.inspect(&mut fw, 1, r),
            Err(Error::Unsupported(Unsupported::Register))
        );
    }
    c.start(&s, &mut fw).unwrap();
    assert_eq!(c.state(), State::Running);
    assert!(c.needs_restore());
    s.with_device(|d, _| {
        for i in 1..6 {
            for j in 0..2 {
                let v = d.config().control[j];
                let ctrl = d.word(i, regs::ERRCTRL.at(j, 256));
                assert_eq!(ctrl, if matches!(i, 2 | 3 | 5) { v | 0x10f } else { v });
            }
        }
        let writes: Vec<_> = d.frames.iter().filter(|w| w[2] == 1).collect();
        assert_eq!(writes.len(), 12);
        assert_eq!(
            writes[0],
            &[
                0x8200_0504,
                u64::from(BASE + 0x2_3008),
                1,
                0x18f,
                0,
                0,
                0,
                0
            ]
        );
        assert_eq!(
            writes[1],
            &[
                0x8200_0504,
                u64::from(BASE + 0x2_300c),
                1,
                0x4310,
                0,
                0,
                0,
                0
            ]
        );
        assert!(d.valid);
    });
    c.stop(&s, &mut fw).unwrap();
    assert!(!c.needs_restore());
    s.with_device(|d, _| {
        for i in 1..6 {
            for j in 0..2 {
                assert_eq!(d.word(i, regs::ERRCTRL.at(j, 256)), d.config().control[j]);
            }
        }
    });
}
#[test]
fn all_lines() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut fw = Conduit::new(&s, s.mmio());
    let mut c = Controller::new(RESOURCES, CONFIG).unwrap();
    c.start(&s, &mut fw).unwrap();
    let handle = c.irq_handle().unwrap();
    for domain in [Domain::Secure, Domain::NonSecure] {
        for line in [Line::Error, Line::Fault] {
            let irq = Interrupt { domain, line };
            s.with_device(|d, _| {
                for i in 1..6 {
                    assert!(d.signal(
                        i,
                        irq,
                        0xed80_0000,
                        u64::MAX - i as u64,
                        (i as u64) << 32 | 1
                    ));
                }
            });
            assert!(s.irq_asserted());
            let mut pending = handle.pending(&mut fw, irq).unwrap();
            assert_eq!(
                *pending.words(),
                [1 << 63, 1 << 7, 1 << 4, 1 << 31, 0, 1 << 32]
            );
            for (i, res) in RESOURCES.iter().enumerate().take(6).skip(1) {
                assert_eq!(pending.remaining(), 6 - i as u32);
                let Some(Irq::Captured(r, Ok(()))) =
                    handle.take_irq(&mut fw, &mut pending).unwrap()
                else {
                    panic!("missing source")
                };
                assert_eq!(r.node.id, res.id);
                assert_eq!(r.interrupt, irq);
                assert_eq!(r.address, (i != 1).then_some(u64::MAX - i as u64));
                assert_eq!(r.misc, Some((i as u64) << 32 | 1));
                assert!(r.detail().is_some());
                let f = r.flags().unwrap();
                assert!(f.corrected && f.uncorrected && f.overflow && f.deferred);
            }
            assert_eq!(handle.take_irq(&mut fw, &mut pending), Ok(None));
            assert!(!s.irq_asserted());
        }
    }
}
#[test]
fn stale_and_unmapped() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut fw = Conduit::new(&s, s.mmio());
    let mut c = Controller::new(RESOURCES, CONFIG).unwrap();
    c.start(&s, &mut fw).unwrap();
    let handle = c.irq_handle().unwrap();
    s.with_device(|d, _| {
        assert!(d.signal(2, IRQ, 0x8400_0000, 123, 4));
        d.pending(IRQ, 4, 1 << 13);
    });
    let mut pending = handle.pending(&mut fw, IRQ).unwrap();
    let Some(Irq::Captured(r, Ok(()))) = handle.take_irq(&mut fw, &mut pending).unwrap() else {
        panic!()
    };
    assert!(!r.valid());
    assert_eq!((r.address, r.detail(), r.flags()), (None, None, None));
    let before = s.records().len();
    assert_eq!(
        handle.take_irq(&mut fw, &mut pending).unwrap(),
        Some(Irq::Unmapped(Slot { bank: 4, id: 13 }))
    );
    assert_eq!(s.records().len(), before);
    assert_eq!(pending.remaining(), 0);
    assert!(s.irq_asserted());
}
#[test]
fn recover() {
    for lane in [0, 4] {
        let s = Sim::new(Model::default(), DMA_BASE);
        let mut fw = Conduit::new(&s, s.mmio());
        let mut c = Controller::new(RESOURCES, CONFIG).unwrap();
        let addr = BASE + RESOURCES[3].offset + 0x3108;
        s.with_device(|d, _| d.inject(Injection::Deny(addr + lane, -2)));
        assert_eq!(
            c.start(&s, &mut fw),
            Err(Error::Device(Fault::Firmware(-2)))
        );
        assert!(c.needs_restore());
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.start(&s, &mut fw), Err(Error::Invalid(Invalid::State)));
        s.with_device(|d, _| d.inject(Injection::Deny(addr + 4, -5)));
        assert_eq!(
            c.restore(&s, &mut fw),
            Err(Error::Device(Fault::Firmware(-5)))
        );
        assert!(c.needs_restore());
        c.restore(&s, &mut fw).unwrap();
        assert!(!c.needs_restore());
        s.with_device(|d, _| {
            for i in [2, 3, 5] {
                assert_eq!(d.word(i, regs::ERRCTRL.at(1, 256)), d.config().control[1]);
            }
            d.inject(Injection::Ignore(addr));
        });
        assert_eq!(c.start(&s, &mut fw), Err(Error::Device(Fault::Control(10))));
        c.restore(&s, &mut fw).unwrap();
        c.start(&s, &mut fw).unwrap();
        let handle = c.irq_handle().unwrap();
        s.with_device(|d, _| {
            assert!(d.signal(3, IRQ, 0xc400_0000, 0x1234, 4));
            d.inject(Injection::Deny(addr + 8 + lane, -9));
        });
        let mut pending = handle.pending(&mut fw, IRQ).unwrap();
        let Some(Irq::Captured(r, ack)) = handle.take_irq(&mut fw, &mut pending).unwrap() else {
            panic!()
        };
        assert_eq!(r.address, Some(0x1234));
        assert_eq!(ack, Err(Error::Device(Fault::Firmware(-9))));
        assert_eq!(pending.remaining(), 0);
        assert_eq!(s.irq_asserted(), lane == 0);
        s.with_device(|d, _| d.vanish());
        assert_eq!(c.stop(&s, &mut fw), Err(Error::Gone));
        assert!(c.needs_restore());
    }
}
#[test]
fn domains() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut fw = Conduit::new(&s, s.mmio());
    let mut c = Controller::new(
        RESOURCES,
        Config {
            domains: Domains::One(Domain::NonSecure),
            ..CONFIG
        },
    )
    .unwrap();
    c.start(&s, &mut fw).unwrap();
    let handle = c.irq_handle().unwrap();
    let before = s.records().len();
    let secure = Interrupt {
        domain: Domain::Secure,
        ..IRQ
    };
    assert!(matches!(
        handle.pending(&mut fw, secure),
        Err(Error::Unsupported(Unsupported::Domain))
    ));
    for (i, r) in [
        (0, regs::ERRGSR),
        (0, regs::FAULTGSR),
        (0, regs::MPAM_S_ERR_INT_STATUS),
        (3, regs::ERRCTRL),
    ] {
        assert_eq!(
            c.inspect(&mut fw, i, r),
            Err(Error::Unsupported(Unsupported::Register))
        );
    }
    assert_eq!(s.records().len(), before);
    assert_eq!(
        c.inspect(&mut fw, 3, regs::ERRCTRL.at(1, 256)).unwrap() & 0x10f,
        0x10f
    );
    c.stop(&s, &mut fw).unwrap();
    s.with_device(|d, _| {
        assert!(
            !d.frames
                .iter()
                .any(|v| (0x3000..0x3100).contains(&(v[1] & 0x3fff)))
        );
    });
}
#[test]
fn resources() {
    let a = RESOURCES[0];
    assert!(matches!(
        Controller::new([a, a], CONFIG),
        Err(Error::Invalid(Invalid::Duplicate))
    ));
    assert!(matches!(
        Controller::new([RESOURCES[1]], CONFIG),
        Err(Error::Unsupported(Unsupported::Configuration))
    ));
    for offset in [1, 8, 0x2000, u32::MAX, 0xe000_0000] {
        assert!(matches!(
            Controller::new([a, Resource { id: 1, offset }], CONFIG),
            Err(Error::Invalid(Invalid::Window))
        ));
    }
    assert!(
        Controller::new(
            [a],
            Config {
                base: BusAddr(0xffff_c000),
                ..CONFIG
            }
        )
        .is_ok()
    );
    for (i, info, expect) in [
        (0, 1, Error::Unsupported(Unsupported::Configuration)),
        (
            3,
            64 << 32 | 5,
            Error::Unsupported(Unsupported::Logical(64)),
        ),
        (3, 7 << 32 | 4, Error::Device(Fault::Duplicate)),
        (3, u64::MAX, Error::Gone),
    ] {
        let mut cfg = ModelConfig::default();
        cfg.nodes[i].info = info;
        let s = Sim::new(Model::new(cfg), DMA_BASE);
        let mut fw = Conduit::new(&s, s.mmio());
        let mut c = Controller::new(RESOURCES, CONFIG).unwrap();
        assert_eq!(c.start(&s, &mut fw), Err(expect));
        assert!(!c.needs_restore());
        s.with_device(|d, _| assert!(d.frames.iter().all(|r| r[2] == 0)));
    }
}
