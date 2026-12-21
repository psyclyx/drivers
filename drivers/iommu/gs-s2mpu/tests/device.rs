//! Device-side walks, retained permissions, invalidation and recovery.
use gs_s2mpu::{
    Config, Controller, Domain, Error, Fault, Granule, Invalid, Permission, State, Unsupported,
    Wait, regs, sync_group, wire::REGION,
};
use gs_s2mpu_model::{Abort, Injection, Model, ModelConfig, REQUEST, Request, SYNC0, SYNC1};
use hw::{Bound, DmaBuffer, Mmio, NopHal, dma::HostDma, testing::ZeroMmio, time::us};
use iommu::{Access, Invalidate, Reason};
use sim::{DMA_BASE, Sim};
fn sim() -> Sim<Model> {
    Sim::new(Model::default(), DMA_BASE)
}
type Memory = HostDma<[u8; 1]>;
#[test]
fn validate_before_configuring() {
    for (version, contexts, expect) in [
        (0x2000_0000, 2, Unsupported::Version(0x2000_0000)),
        (0x9000_0000, 0, Unsupported::Contexts),
        (0x9000_0001, 9, Unsupported::Contexts),
    ] {
        let s = Sim::new(
            Model::new(ModelConfig {
                version,
                contexts,
                ..ModelConfig::default()
            }),
            DMA_BASE,
        );
        assert_eq!(
            Controller::new(s.mmio(), &[], Config::EMBEDDED).identify(),
            Err(Error::Unsupported(expect))
        );
    }
    let s = sim();
    for vids in [0, 7] {
        assert_eq!(
            Controller::new(
                s.mmio(),
                &[],
                Config {
                    vids: Some(vids),
                    ..Config::EMBEDDED
                }
            )
            .identify(),
            Err(Error::Invalid(Invalid::Vid))
        );
    }
    assert_eq!(
        Controller::new(s.mmio(), &[s.mmio()], Config::EMBEDDED).identify(),
        Err(Error::Invalid(Invalid::Sync))
    );
    s.with_device(|m, _| m.vanish());
    assert_eq!(
        Controller::new(s.mmio(), &[], Config::EXTERNAL).identify(),
        Err(Error::Gone)
    );
}

#[test]
fn external_barriers_delay_retry_and_recovery() {
    let s = Sim::new(
        Model::new(ModelConfig {
            sync_delay: 2,
            busy: 3,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let m = s.mmio();
    let ext = [m.window(SYNC0), m.window(SYNC1)];
    let mut cfg = Config::EXTERNAL;
    cfg.timeouts.idle = Bound::new(us(8), us(1));
    cfg.retries.sync = 1;
    let mut c = Controller::new(m.window(0), &ext, cfg);
    s.run(async {
        s.with_device(|model, _| model.inject(Injection::Lose(1)));
        c.start(&s).await.unwrap();
        assert_eq!(s.with_device(|model, _| model.commands()), 3);
        s.with_device(|model, _| model.inject(Injection::Lose(4)));
        assert!(matches!(
            c.detach(&s, 0).await,
            Err(Error::Timeout {
                waiting_for: Wait::Sync,
                ..
            })
        ));
        assert_eq!(c.state(), State::Failed);
        s.with_device(|model, _| model.inject(Injection::Busy));
        assert!(matches!(
            c.stop(&s).await,
            Err(Error::Timeout {
                waiting_for: Wait::Idle,
                ..
            })
        ));
        s.with_device(|model, _| model.inject(Injection::Clear));
        c.stop(&s).await.unwrap();
        assert_eq!(c.state(), State::Stopped);
    });
}
#[test]
fn cached_permissions_change_on_invalidation() {
    let s = sim();
    let mut c = Controller::new(
        s.mmio(),
        &[],
        Config {
            vids: Some(0x81),
            ..Config::EMBEDDED
        },
    );
    let mut domain = Domain::new(36, Granule::K4);
    let mut data = s.alloc(8192, 4096);
    let addr = data.bus_addr().0;
    data.write_u8(4095, 88);
    data.sync_for_device(0, 8192);
    assert!(domain.give(0, s.alloc(131_072, 131_072)).is_ok());
    let q = Request {
        pa: addr + 4095,
        vid: 7,
        ..REQUEST
    };
    s.run(async {
        assert_eq!(c.start(&s).await.unwrap().assignment, 0xf8);
        for vid in [0, 7] {
            c.attach(&s, vid, &domain).await.unwrap();
        }
        let irq = c.split_irq().unwrap();
        let flush = domain.protect(addr, 8192, Permission::Read).unwrap();
        c.invalidate(&s, &flush).await.unwrap();
        assert_eq!(c.begin(&s, &flush), Err(Error::Invalid(Invalid::Stale)));
        domain.complete(flush).unwrap();
        assert_eq!(s.mmio().read(regs::l1(regs::L1ENTRY_ATTR, 7, 0)), 1);
        let mut bytes = [0; 2];
        s.with_device(|m, cx| m.dma(cx, q, &mut bytes)).unwrap();
        assert_eq!(bytes[0], 88);
        let flush = domain
            .protect(addr + 4096, 4096, Permission::Write)
            .unwrap();
        assert_eq!(flush.changed(), 0);
        s.with_device(|m, cx| m.dma(cx, q, &mut bytes)).unwrap();
        c.begin(&s, &flush).unwrap();
        assert_eq!(c.state(), State::Syncing);
        assert!(c.detach(&s, 0).await.is_err());
        c.complete(&s).await.unwrap();
        domain.complete(flush).unwrap();
        assert_eq!(
            s.with_device(|m, cx| m.dma(cx, q, &mut bytes)),
            Err(Abort::Permission)
        );
        assert_eq!(
            s.with_device(|m, cx| m.check(
                cx,
                Request {
                    vid: 0,
                    write: true,
                    ..q
                }
            )),
            Err(Abort::Permission)
        );
        assert!(s.irq_asserted());
        for vid in [0, 7] {
            let event = irq.take_irq().unwrap().unwrap();
            assert_eq!((event.vid, event.pmmu(), event.sid()), (vid, 3, 42));
            let (id, fault) = c.on_irq(event).unwrap();
            assert_eq!(id, Some(36));
            assert_eq!(fault.reason, Reason::Permission);
            assert_eq!(
                fault.access,
                if vid == 0 {
                    Access::Write
                } else {
                    Access::Read
                }
            );
            assert_eq!(fault.iova, q.pa + u64::from(vid == 7));
        }
        assert!(!s.irq_asserted());
        assert_eq!(irq.take_irq(), Ok(None));
        let w = Request {
            vid: 0,
            pa: addr + 4096,
            write: true,
            ..q
        };
        s.with_device(|m, cx| m.dma(cx, w, &mut [9])).unwrap();
        data.sync_for_cpu(4096, 1);
        assert_eq!(data.read_u8(4096), 9);
        c.suspend(&s).await.unwrap();
        assert_eq!(
            s.with_device(|m, cx| m.check(cx, w)),
            Err(Abort::Permission)
        );
        s.with_device(|m, _| *m = Model::default());
        c.resume(&s).await.unwrap();
        assert_eq!(c.bound(7), Ok(None));
        assert_eq!(
            s.with_device(|m, cx| m.check(cx, w)),
            Err(Abort::Permission)
        );
        c.stop(&s).await.unwrap();
    });
}
#[test]
fn group_checks_all_targets_before_launch() {
    let s = sim();
    let other = sim();
    let mut units = [
        Controller::new(s.mmio(), &[], Config::EXTERNAL),
        Controller::new(other.mmio(), &[], Config::EMBEDDED),
    ];
    let mut domain = Domain::<Memory>::new(4, Granule::K64);
    let unrelated = Domain::<Memory>::new(12, Granule::K4);
    let q = Request {
        pa: (63 * REGION) + 0x1234,
        ..REQUEST
    };
    s.run(async {
        for c in &mut units {
            c.start(&s).await.unwrap();
        }
        units[0].attach(&s, 0, &domain).await.unwrap();
        units[1].attach(&s, 0, &unrelated).await.unwrap();
        let flush = domain
            .protect(63 * REGION, REGION, Permission::Read)
            .unwrap();
        assert_eq!(
            sync_group(&mut units, &s, &flush).await,
            Err(Error::Invalid(Invalid::Binding))
        );
        assert_eq!(units[0].state(), State::Ready);
        assert_eq!(
            units[1].attach(&s, 0, &domain).await,
            Err(Error::Invalid(Invalid::Pending))
        );
        units[0].invalidate(&s, &flush).await.unwrap();
        domain.complete(flush).unwrap();
        units[1].attach(&s, 0, &domain).await.unwrap();
        for unit in [&s, &other] {
            assert_eq!(unit.with_device(|m, cx| m.check(cx, q)), Ok(()));
        }
        let flush = domain
            .protect(63 * REGION, REGION, Permission::None)
            .unwrap();
        sync_group(&mut units, &s, &flush).await.unwrap();
        domain.complete(flush).unwrap();
        for unit in [&s, &other] {
            assert_eq!(
                unit.with_device(|m, cx| m.check(cx, q)),
                Err(Abort::Permission)
            );
        }
        for c in &mut units {
            let event = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
            assert_eq!(event.address, q.pa);
            c.stop(&s).await.unwrap();
        }
    });
}
#[test]
fn permanent_block_and_write_rejection() {
    let s = sim();
    let mut c = Controller::new(
        s.mmio(),
        &[],
        Config {
            deny_all: true,
            ..Config::EMBEDDED
        },
    );
    let domain = Domain::<Memory>::new(1, Granule::K64);
    s.run(async {
        let reg = regs::CONTEXT_CFG_VALID_VID.offset;
        s.with_device(|m, _| m.inject(Injection::Reject(reg)));
        assert_eq!(c.start(&s).await, Err(Fault::Write(reg).into()));
        assert_eq!(c.state(), State::Failed);
        c.stop(&s).await.unwrap();
        c.start(&s).await.unwrap();
        assert_eq!(
            c.attach(&s, 0, &domain).await,
            Err(Error::Invalid(Invalid::Denied))
        );
        assert_eq!(
            s.with_device(|m, cx| m.check(cx, REQUEST)),
            Err(Abort::Permission)
        );
        s.with_device(|m, _| m.set(regs::FAULT_INFO.offset, 1 << 24));
        assert_eq!(
            c.irq_handle().unwrap().take_irq(),
            Err(Fault::Syndrome.into())
        );
        assert!(s.irq_asserted());
        c.stop(&s).await.unwrap();
    });
}
#[test]
fn captured_faults_cannot_cross_a_vid_rebind_or_suspend() {
    let s = sim();
    let mut c = Controller::new(s.mmio(), &[], Config::EMBEDDED);
    let first = Domain::<Memory>::new(41, Granule::K64);
    let other = Domain::<Memory>::new(73, Granule::K64);
    let fault = || s.with_device(|m, _| m.fault(REQUEST, Abort::Permission));
    s.run(async {
        c.start(&s).await.unwrap();
        c.attach(&s, 0, &first).await.unwrap();
        fault();
        let old = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
        c.attach(&s, 1, &other).await.unwrap();
        assert_eq!(c.on_irq(old).unwrap().0, Some(41));
        c.attach(&s, 0, &other).await.unwrap();
        assert_eq!(c.on_irq(old), Err(Error::Invalid(Invalid::Stale)));
        c.detach(&s, 0).await.unwrap();
        c.attach(&s, 0, &first).await.unwrap();
        assert_eq!(c.on_irq(old), Err(Error::Invalid(Invalid::Stale)));
        fault();
        let queued = c.split_irq().unwrap().take_irq().unwrap().unwrap();
        c.suspend(&s).await.unwrap();
        c.resume(&s).await.unwrap();
        c.attach(&s, 0, &first).await.unwrap();
        assert_eq!(c.on_irq(queued), Err(Error::Invalid(Invalid::Stale)));
        fault();
        let fresh = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
        assert_eq!(c.on_irq(fresh).unwrap().0, Some(41));
    });
}

#[test]
fn a_latched_fault_blocks_only_its_vid_and_never_emergency_isolation() {
    let s = sim();
    let mut c = Controller::new(s.mmio(), &[], Config::EMBEDDED);
    let mut domain = Domain::<Memory>::new(3, Granule::K64);
    let flush = domain.protect(0, REGION, Permission::Read).unwrap();
    domain.complete(flush).unwrap();
    s.run(async {
        c.start(&s).await.unwrap();
        c.attach(&s, 0, &domain).await.unwrap();
        s.with_device(|m, _| m.fault(REQUEST, Abort::Permission));
        c.attach(&s, 1, &domain).await.unwrap();
        assert_eq!(
            c.detach(&s, 0).await,
            Err(Error::Invalid(Invalid::FaultPending(0)))
        );
        assert_eq!(c.bound(0), Ok(Some(3)));
        assert!(s.irq_asserted());
        let captured = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
        assert_eq!(c.on_irq(captured).unwrap().0, Some(3));
        c.detach(&s, 0).await.unwrap();
        assert_eq!(
            s.with_device(|m, cx| m.check(cx, REQUEST)),
            Err(Abort::Permission)
        );
        assert_eq!(
            c.attach(&s, 0, &domain).await,
            Err(Error::Invalid(Invalid::FaultPending(0)))
        );
        assert_eq!(c.bound(0), Ok(None));
        c.stop(&s).await.unwrap();
        assert_eq!(c.state(), State::Stopped);
        let q = Request { vid: 1, ..REQUEST };
        assert_eq!(
            s.with_device(|m, cx| m.check(cx, q)),
            Err(Abort::Permission)
        );
        assert_eq!(c.on_irq(captured), Err(Error::Invalid(Invalid::State)));
    });
}

#[test]
fn emergency_stop_after_partial_or_cancelled_binding() {
    for cancel in [false, true] {
        let s = Sim::new(
            Model::new(ModelConfig {
                sync_delay: 1,
                ..ModelConfig::default()
            }),
            DMA_BASE,
        );
        let mut c = Controller::new(s.mmio(), &[], Config::EMBEDDED);
        let mut domain = Domain::<Memory>::new(9, Granule::K64);
        let f = domain.protect(0, 2 * REGION, Permission::Read).unwrap();
        domain.complete(f).unwrap();
        s.run(c.start(&s)).unwrap();
        if cancel {
            assert!(s.run_within(us(0), c.attach(&s, 0, &domain)).is_none());
            assert_eq!(c.state(), State::Syncing);
        } else {
            let off = regs::l1(regs::L1ENTRY_ATTR, 0, 1).offset;
            s.with_device(|m, _| m.inject(Injection::Reject(off)));
            assert_eq!(
                s.run(c.attach(&s, 0, &domain)),
                Err(Fault::Write(off).into())
            );
            assert_eq!(c.state(), State::Failed);
        }
        assert_ne!(s.mmio().read(regs::l1(regs::L1ENTRY_ATTR, 0, 0)), 0);
        s.with_device(|m, _| m.fault(REQUEST, Abort::Permission));
        s.run(c.stop(&s)).unwrap();
        for pa in [0, REGION] {
            let r = Request { pa, ..REQUEST };
            assert_eq!(
                s.with_device(|m, cx| m.check(cx, r)),
                Err(Abort::Permission)
            );
        }
        s.run(c.start(&s)).unwrap();
        assert_eq!(c.bound(0), Ok(None));
        let old = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
        assert_eq!(c.on_irq(old).unwrap().0, None);
        s.run(c.attach(&s, 0, &domain)).unwrap();
        assert_eq!(c.on_irq(old), Err(Error::Invalid(Invalid::Stale)));
        assert_eq!(s.with_device(|m, cx| m.check(cx, REQUEST)), Ok(()));
    }
}

#[test]
fn send_futures() {
    let h = NopHal::new();
    let mut c = Controller::new(ZeroMmio, &[], Config::EMBEDDED);
    let mut domain = Domain::<Memory>::new(1, Granule::K4);
    {
        let f = c.start(&h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.attach(&h, 0, &domain);
        hw::testing::assert_send(&f);
        println!("attach {}", size_of_val(&f));
    }
    {
        let f = c.suspend(&h);
        hw::testing::assert_send(&f);
        println!("suspend {}", size_of_val(&f));
    }
    {
        let f = c.resume(&h);
        hw::testing::assert_send(&f);
        println!("resume {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
    let flush = domain.protect(0, REGION, Permission::Both).unwrap();
    {
        let f = c.invalidate(&h, &flush);
        hw::testing::assert_send(&f);
        println!("invalidate {}", size_of_val(&f));
    }
    {
        let f = c.complete(&h);
        hw::testing::assert_send(&f);
        println!("complete {}", size_of_val(&f));
    }
}
