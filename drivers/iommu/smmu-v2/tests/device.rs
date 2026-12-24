//! Live stream routing, DMA and recovery through the simulated register bus.
use hw::{
    BusAddr, DmaBuffer, Mmio, NopHal,
    dma::HostDma,
    testing::ZeroMmio,
    time::{ms, us},
};
use iommu::{Access, Attach, Invalidate, Prot, Reason};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use smmu_v2::{
    Actlr, Config, Controller, Domain, DomainConfig, Error, Fault, Ids, Invalid, Policy, Query,
    Resume, Route, State, Stream, Tbu, Unsupported, Wait, Walk,
    regs::{
        ACTLR, FSR, FSR_FAULT, HW_VERSION, S2CR, SCR0, SCTLR, SMR, TCR, TLBIASID, TTBR0, USFCFG,
    },
};
use smmu_v2_model::{Abort, BYTES, FIRST, IDS, Injection, LOCK_BASE, Model, TBU_BASE, TCU_BASE};

type Host = Controller<SimMmio<Model>>;
type Space = Domain<SimDma<Model>, 4>;
fn setup(model: Model, config: Config) -> (Sim<Model>, Host) {
    let sim = Sim::new(model, DMA_BASE);
    let mut c = Controller::new(sim.mmio(), config);
    sim.run(c.start(&sim)).unwrap();
    (sim, c)
}
fn tables(sim: &Sim<Model>, c: &Host, bank: u8) -> Space {
    let mut d = Domain::new(sim.alloc(4096, 4096), c.domain(bank).unwrap()).unwrap();
    for _ in 0..3 {
        assert!(d.give(sim.alloc(4096, 4096)).is_ok());
    }
    d
}
const STREAM: Stream = Stream {
    id: FIRST,
    mask: 15,
};
const QUERY: Query = Query {
    sid: FIRST + 5,
    iova: 0x1f00,
    access: Access::Read,
    privileged: false,
    instruction: false,
};
const POLICY: Policy = Policy {
    actlr: Some(0x15),
    walk: Walk::Llc,
    stall: true,
    hit_under_fault: true,
    ..Policy::DEFAULT
};
fn translate(sim: &Sim<Model>, q: Query) -> Result<u64, Abort> {
    sim.with_device(|m, cx| m.translate(cx, q))
}
#[test]
fn geometry() {
    let caps = IDS.decode(BYTES).unwrap();
    assert_eq!((caps.banks, caps.slots, caps.ias, caps.oas), (4, 8, 48, 40));
    assert_eq!(caps.domain(3, true, false).unwrap().ias, 39);
    assert_eq!(
        caps.domain(4, true, false),
        Err(Error::Invalid(Invalid::Bank))
    );
    assert_eq!(
        IDS.decode(BYTES - 1),
        Err(Error::Unsupported(Unsupported::Window))
    );
    for bad in [
        Ids { id1: 255, ..IDS },
        Ids { id2: 0, ..IDS },
        Ids { id0: 0, ..IDS },
        Ids {
            id0: IDS.id0 & !255,
            ..IDS
        },
        Ids {
            id1: IDS.id1 | 4 << 16,
            ..IDS
        },
    ] {
        assert!(bad.decode(BYTES).is_err());
    }
    let large = Ids {
        id1: 1 << 31 | 5 << 28 | 5 << 16 | 63,
        ..IDS
    }
    .decode(1 << 23)
    .unwrap();
    assert_eq!(large.bank(62), 126 * 65536);
    assert!(large.domain(4, false, true).is_err());
}
#[test]
fn handoff_and_reclaim() {
    let mut model = Model::default();
    model.firmware(4, STREAM, Route::Translate(2));
    model.firmware(6, Stream::exact(9), Route::Bypass);
    model.firmware(7, Stream::exact(10), Route::Translate(2));
    let (sim, mut c) = setup(model, Config::v500(BYTES));
    let d = tables(&sim, &c, 2);
    assert_ne!(sim.mmio().read(SCR0) & USFCFG, 0);
    assert!(c.mapping(4).unwrap().unwrap().firmware);
    assert_eq!(
        sim.run(c.attach(&sim, STREAM, &d, POLICY)),
        Err(Error::Invalid(Invalid::Firmware))
    );
    sim.run(c.release_firmware(&sim, 4)).unwrap();
    assert_eq!(
        sim.run(c.attach(&sim, STREAM, &d, POLICY)),
        Err(Error::Invalid(Invalid::Firmware))
    );
    sim.run(c.release_firmware(&sim, 7)).unwrap();
    sim.run(c.attach(&sim, STREAM, &d, POLICY)).unwrap();
    assert_eq!(
        c.lookup(QUERY.sid).unwrap().unwrap().1.route,
        Route::Translate(2)
    );
    assert_eq!(
        sim.run(c.release_firmware(&sim, 0)),
        Err(Error::Invalid(Invalid::Firmware))
    );
    sim.run(c.stop(&sim)).unwrap();
    sim.run(c.start(&sim)).unwrap();
    assert!(c.lookup(QUERY.sid).unwrap().is_none());
    assert_eq!(c.mapping(6).unwrap().unwrap().route, Route::Bypass);
}
/// The same life under a hypervisor that rewrites routes. A bypass must
/// never become visible, not even on the entry used to find out.
#[test]
fn a_running_master_never_loses_its_route() {
    for trapped in [false, true] {
        let mut model = Model::default();
        if trapped {
            model.trap();
        }
        model.firmware(4, STREAM, Route::Translate(2));
        model.firmware(7, Stream::exact(10), Route::Translate(3));
        let (sim, mut c) = setup(model, Config::v500(BYTES));
        // The firmware's context is off, so everything goes through.
        assert_eq!(translate(&sim, QUERY), Ok(QUERY.iova));
        let mut d = tables(&sim, &c, 1);
        d.map(&sim, 0x1000, 0x1000, 0x1000, Prot::READ).unwrap();
        // The other one is somebody else's.
        let taken = tables(&sim, &c, 3);
        assert_eq!(
            sim.run(c.take_over(&sim, 4, &taken, Policy::DEFAULT)),
            Err(Error::Invalid(Invalid::Overlap))
        );
        // Never invalid, and never another context.
        let moved = |start: usize, bank: u32| {
            let trace = sim.trace();
            let routes = trace[start..].iter().filter_map(|a| match a {
                sim::Access::Write { offset, value, .. }
                    if [S2CR.at(4, 4).offset, SMR.at(4, 4).offset].contains(offset) =>
                {
                    Some((*offset == SMR.at(4, 4).offset, *value as u32))
                }
                _ => None,
            });
            let routes: Vec<_> = routes.collect();
            assert!(routes.iter().any(|r| !r.0));
            for (key, value) in routes {
                if key {
                    assert_ne!(value >> 31, 0);
                } else {
                    assert_eq!((value >> 16 & 3, value & 0xff), (0, bank));
                }
            }
        };
        let start = sim.trace().len();
        sim.run(c.take_over(&sim, 4, &d, Policy::DEFAULT)).unwrap();
        moved(start, 1);
        assert_eq!(translate(&sim, QUERY), Ok(QUERY.iova));
        let outside = Query {
            iova: 0x2000,
            ..QUERY
        };
        assert_eq!(translate(&sim, outside), Err(Abort::Translation));
        // It is ours now, and only once.
        assert!(!c.mapping(4).unwrap().unwrap().firmware);
        assert_eq!(
            sim.run(c.take_over(&sim, 4, &d, Policy::DEFAULT)),
            Err(Error::Invalid(Invalid::Firmware))
        );
        // Whoever comes next finds it the way it was, also after a stop.
        let start = sim.trace().len();
        sim.run(c.give_back(&sim, 4, 2, 0)).unwrap();
        moved(start, 2);
        assert!(c.mapping(4).unwrap().unwrap().firmware);
        assert_eq!(
            sim.run(c.give_back(&sim, 4, 2, 0)),
            Err(Error::Invalid(Invalid::Firmware))
        );
        assert_eq!(translate(&sim, outside), Ok(outside.iova));
        sim.run(c.take_over(&sim, 4, &d, Policy::DEFAULT)).unwrap();
        sim.run(c.give_back(&sim, 4, 2, 0)).unwrap();
        let start = sim.trace().len();
        sim.run(c.stop(&sim)).unwrap();
        assert!(!sim.trace()[start..].iter().any(|a| matches!(a,
            sim::Access::Write { offset, .. } if *offset == S2CR.at(4, 4).offset)));
        assert_eq!(translate(&sim, outside), Ok(outside.iova));
        // Or it does not, if nobody gives it back.
        sim.run(c.start(&sim)).unwrap();
        sim.run(c.take_over(&sim, 4, &d, Policy::DEFAULT)).unwrap();
        sim.run(c.detach(&sim, STREAM)).unwrap();
        assert!(translate(&sim, QUERY).is_err());
    }
}

#[test]
fn trapped_routes() {
    for full in [false, true] {
        let mut model = Model::default();
        model.trap();
        model.firmware(2, STREAM, Route::Translate(1));
        for slot in (3..8).filter(|_| full) {
            model.firmware(slot, Stream::exact(slot.into()), Route::Translate(0));
        }
        let (sim, mut c) = setup(model, Config::v500(BYTES));
        assert_eq!(sim.mmio().read(SCR0) & 0x30, 0);
        let d = tables(&sim, &c, 2);
        assert_eq!(translate(&sim, QUERY), Ok(QUERY.iova));
        sim.run(c.release_firmware(&sim, 2)).unwrap();
        assert_eq!(translate(&sim, QUERY), Err(Abort::Stream));
        sim.run(c.attach(&sim, STREAM, &d, POLICY)).unwrap();
        assert_eq!(translate(&sim, QUERY), Err(Abort::Translation));
        // Sharing compares registers that do not read as written.
        if !full {
            let other = Stream::exact(81);
            sim.run(c.attach(&sim, other, &d, POLICY)).unwrap();
            sim.run(c.detach(&sim, other)).unwrap();
        }
        sim.run(c.stop(&sim)).unwrap();
        assert_eq!(translate(&sim, QUERY), Err(Abort::Stream));
    }
}

/// A hypervisor that keeps a stream to itself does not stop the others.
#[test]
fn a_refused_stream_leaves_the_rest_alone() {
    let mut model = Model::default();
    model.trap();
    let (sim, mut c) = setup(model, Config::v500(BYTES));
    let (d, more) = (tables(&sim, &c, 1), tables(&sim, &c, 2));
    let policy = Policy {
        stall: false,
        ..POLICY
    };
    sim.run(c.attach(&sim, STREAM, &d, policy)).unwrap();
    let other = Stream::exact(81);
    for d in [&more, &d] {
        let refuse = Injection::Reject(SMR.at(1, 4).offset);
        sim.with_device(|m, _| m.inject(refuse));
        let no = sim.run(c.attach(&sim, other, d, policy));
        let why = Fault::Readback(SMR.at(1, 4).offset);
        assert_eq!(no, Err(Error::Device(why)));
        // It still works, and still says who does what is not allowed.
        assert_eq!(translate(&sim, QUERY), Err(Abort::Translation));
        assert!(c.irq_handle().unwrap().take_irq(1).unwrap().is_some());
        assert_eq!(c.lookup(81), Ok(None));
    }
    sim.run(c.attach(&sim, other, &more, policy)).unwrap();
    sim.run(c.stop(&sim)).unwrap();
}

/// A master that cannot take a bus error is confined all the same.
#[test]
fn hidden_faults_still_confine_and_report() {
    let (sim, mut c) = setup(Model::default(), Config::v500(BYTES));
    let d = tables(&sim, &c, 1);
    let quiet = Policy {
        abort: false,
        ..Policy::DEFAULT
    };
    sim.run(c.attach(&sim, STREAM, &d, quiet)).unwrap();
    let mut secret = sim.alloc(4096, 4096);
    secret.write_bytes(0, &[7; 16]);
    let q = Query {
        iova: secret.bus_addr().0,
        ..QUERY
    };
    for access in [Access::Read, Access::Write] {
        let mut data = [9; 16];
        let done = sim.with_device(|m, cx| m.dma(cx, Query { access, ..q }, &mut data));
        assert_eq!(done, Ok(()));
        if access == Access::Read {
            assert_eq!(data, [0; 16]);
        }
        assert_eq!(secret.read_u8(0), 7);
        assert!(sim.irq_asserted());
        let e = c.irq_handle().unwrap().take_irq(1).unwrap().unwrap();
        assert_eq!(e.address, q.iova);
        c.on_irq(&sim, e, Resume::Terminate).unwrap();
        assert!(!sim.irq_asserted());
    }
}

/// Without the bits isolation rests on there is no point in going on.
#[test]
fn unmatched_streams_must_fault() {
    let mut model = Model::default();
    model.inject(Injection::Reject(SCR0.offset));
    let sim = Sim::new(model, DMA_BASE);
    let mut c = Controller::new(sim.mmio(), Config::v500(BYTES));
    assert_eq!(
        sim.run(c.start(&sim)),
        Err(Fault::Readback(SCR0.offset).into())
    );
}

#[test]
fn failed_firmware_reclaim_tracks_only_the_retiring_bank_until_stop() {
    for (shared, drop_control) in [(false, true), (false, false), (true, false)] {
        let mut model = Model::default();
        let other = if shared { 2 } else { 3 };
        model.firmware(4, STREAM, Route::Translate(2));
        model.firmware(7, Stream::exact(10), Route::Translate(other));
        let (sim, mut c) = setup(model, Config::v500(BYTES));
        let caps = c.caps().unwrap();
        let reg = caps.bank(2) + SCTLR.offset;
        let kept = caps.bank(other) + SCTLR.offset;
        let drop = if drop_control {
            reg
        } else {
            SMR.at(4, 4).offset
        };
        sim.with_device(|m, _| {
            m.set(reg, POLICY.control());
            m.set(kept, POLICY.control());
            m.inject(Injection::Reject(drop));
        });
        assert!(sim.run(c.release_firmware(&sim, 4)).is_err());
        assert_eq!(c.state(), State::Failed);
        if !shared {
            sim.with_device(|m, _| m.inject(Injection::Reject(reg)));
            assert!(sim.run(c.stop(&sim)).is_err());
            assert_eq!(c.state(), State::Failed);
        }
        sim.run(c.stop(&sim)).unwrap();
        sim.with_device(|m, _| {
            if !shared {
                assert_eq!(m.reg(reg), 0);
            }
            assert_eq!(m.reg(kept), POLICY.control());
        });
        sim.run(c.start(&sim)).unwrap();
        assert_eq!(c.mapping(4), Ok(None));
        assert_eq!(
            c.mapping(7).unwrap().unwrap().route,
            Route::Translate(other)
        );
    }
}

#[test]
fn cold_handoff_failure_retains_shutdown_ownership() {
    let mut model = Model::default();
    let bank = IDS.decode(BYTES).unwrap().bank(2) + SCTLR.offset;
    model.firmware(4, STREAM, Route::Translate(2));
    model.set(bank, POLICY.control());
    model.inject(Injection::Reject(SMR.at(4, 4).offset));
    let sim = Sim::new(model, DMA_BASE);
    let mut c = Controller::new(sim.mmio(), Config::cold(BYTES));
    assert!(sim.run(c.start(&sim)).is_err());
    sim.run(c.stop(&sim)).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.reg(SMR.at(4, 4).offset), 0);
        assert_eq!(m.reg(bank), 0);
    });
}

#[test]
fn overlapping_and_shared() {
    let (sim, mut c) = setup(Model::default(), Config::v500(BYTES));
    let first = tables(&sim, &c, 1);
    let second = tables(&sim, &c, 2);
    let other = Stream::exact(81);
    sim.run(c.attach(&sim, STREAM, &first, POLICY)).unwrap();
    sim.run(c.attach(&sim, STREAM, &first, POLICY)).unwrap();
    let base = c.caps().unwrap().bank(1);
    let mmio = sim.mmio();
    let cb = mmio.window(base);
    assert_eq!(cb.read(ACTLR), 0x15);
    assert_eq!(cb.read(TCR), 1 << 23 | 2 << 12 | 3 << 10 | 0x19);
    assert_eq!(cb.read(TTBR0), first.ttbr() | 2 << 48);
    assert_eq!(
        sim.run(c.attach(&sim, Stream::exact(FIRST + 3), &first, POLICY)),
        Err(Error::Invalid(Invalid::Overlap))
    );
    assert_eq!(
        sim.run(c.attach(&sim, other, &first, Policy::DEFAULT)),
        Err(Error::Invalid(Invalid::Policy))
    );
    sim.run(c.attach(&sim, other, &first, POLICY)).unwrap();
    sim.run(c.attach(&sim, STREAM, &second, POLICY)).unwrap();
    assert_ne!(cb.read(SCTLR), 0);
    assert_eq!(
        c.lookup(FIRST).unwrap().unwrap().1.route,
        Route::Translate(2)
    );
    sim.run(c.detach(&sim, other)).unwrap();
    assert_eq!(cb.read(SCTLR), 0);
    assert!(c.lookup(other.id).unwrap().is_none());
    assert_eq!(
        sim.run(c.detach(&sim, Stream::exact(FIRST))),
        Err(Error::Invalid(Invalid::Overlap))
    );
    sim.run(c.stop(&sim)).unwrap();
}

#[test]
fn extended_stream_matching_and_capacity() {
    let model = Model::new(Ids {
        id0: (IDS.id0 & !255) | 1 | 1 << 8,
        ..IDS
    });
    let (sim, mut c) = setup(model, Config::v500(BYTES));
    let d = tables(&sim, &c, 2);
    let wide = Stream {
        id: 0x8abc,
        mask: 0x8000,
    };
    sim.run(c.attach_device(&sim, &mut (), wide, &d)).unwrap();
    assert_eq!(
        c.lookup(0x0abc).unwrap().unwrap().1.stream,
        wide.normalized()
    );
    assert_eq!(c.lookup(0x0abc), c.lookup(0x8abc));
    assert_eq!(
        sim.run(c.attach_device(&sim, &mut (), STREAM, &d)),
        Err(Error::Invalid(Invalid::Full))
    );
    sim.run(<Host as Attach<Space, ()>>::detach_device(
        &mut c,
        &sim,
        &mut (),
        wide,
    ))
    .unwrap();
    assert!(c.mapping(0).unwrap().is_none());
}
#[test]
fn invalidation_reaches_the_cache() {
    let (sim, mut c) = setup(Model::default(), Config::cold(BYTES));
    let mut d = tables(&sim, &c, 0);
    d.map(&sim, 0x1000, 0x9000, 8192, Prot::READ | Prot::WRITE)
        .unwrap();
    sim.run(c.attach_device(&sim, &mut (), STREAM, &d)).unwrap();
    assert_eq!(translate(&sim, QUERY), Ok(0x9f00));
    assert_eq!(sim.run(c.translate(&sim, 0, 0x2029)), Ok(0xa029));
    let flush = d.unmap(0x1000, 8192).unwrap();
    assert_eq!(translate(&sim, QUERY), Ok(0x9f00));
    sim.run(c.invalidate(&sim, &flush)).unwrap();
    d.flushed(flush);
    assert!(matches!(
        sim.run(c.translate(&sim, 0, 0x2029)),
        Err(Error::Device(Fault::Translation(_)))
    ));
    assert_eq!(translate(&sim, QUERY), Err(Abort::Translation));
    sim.with_device(|m, _| assert_eq!(m.invalidations, [1 << 48 | 1, 1 << 48 | 2]));
}
#[test]
fn block_and_table_invalidation() {
    for retain in [false, true] {
        let (sim, mut c) = setup(
            Model::default(),
            Config {
                retention: retain,
                ..Config::v500(BYTES)
            },
        );
        let mut d = tables(&sim, &c, 3);
        d.map(&sim, 0, 0x1000, 1 << 21, Prot::READ).unwrap();
        sim.run(c.attach_device(&sim, &mut (), STREAM, &d)).unwrap();
        assert_eq!(translate(&sim, QUERY), Ok(QUERY.iova + 0x1000));
        let f = d.unmap(0, 1 << 21).unwrap();
        assert_ne!(f.stale_pages(), 0);
        sim.run(c.invalidate(&sim, &f)).unwrap();
        d.flushed(f);
        let page = c.caps().unwrap().bank(3);
        assert_eq!(
            sim.mmio().window(page).read(TLBIASID),
            if retain { 4 } else { 0 }
        );
        d.map(&sim, 0, 1 << 30, 1 << 30, Prot::READ).unwrap();
        assert_eq!(translate(&sim, QUERY), Ok(QUERY.iova + (1 << 30)));
    }
}
#[test]
fn retry_then_permission_then_global() {
    let (sim, mut c) = setup(Model::default(), Config::v500(BYTES));
    let mut d = tables(&sim, &c, 1);
    sim.run(c.attach(&sim, STREAM, &d, POLICY)).unwrap();
    let irq = c.split_irq().unwrap();
    assert_eq!(translate(&sim, QUERY), Err(Abort::Translation));
    assert!(sim.irq_asserted());
    let e = irq.take_irq(1).unwrap().unwrap();
    assert_eq!(e.sid(), QUERY.sid);
    assert_eq!(e.address, QUERY.iova);
    assert!(e.stalled());
    assert_eq!(translate(&sim, QUERY), Err(Abort::Stalled));
    d.map(&sim, 0, 0, 1 << 21, Prot::READ).unwrap();
    c.on_irq(&sim, e, Resume::Retry).unwrap();
    assert!(!sim.irq_asserted());
    assert_eq!(
        c.on_irq(&sim, e, Resume::Retry),
        Err(Error::Invalid(Invalid::Stale))
    );
    assert_eq!(translate(&sim, QUERY), Ok(QUERY.iova));
    let write = Query {
        access: Access::Write,
        ..QUERY
    };
    assert_eq!(translate(&sim, write), Err(Abort::Permission));
    let event = irq.take_irq(1).unwrap().unwrap();
    let fault = iommu::Fault::from(event);
    assert_eq!(
        (fault.reason, fault.access),
        (Reason::Permission, Access::Write)
    );
    c.on_irq(&sim, event, Resume::Terminate).unwrap();
    sim.with_device(|m, _| assert_eq!(m.resumed, [(1, false), (1, true)]));
    sim.run(c.detach(&sim, STREAM)).unwrap();
    assert_eq!(translate(&sim, QUERY), Err(Abort::Stream));
    assert!(sim.irq_asserted());
    let global = c.irq_handle().unwrap().take_global().unwrap().unwrap();
    assert_eq!(global.syndrome[1], u32::from(QUERY.sid));
    c.on_global(global).unwrap();
    assert!(!sim.irq_asserted());
    assert_eq!(c.on_global(global), Err(Error::Invalid(Invalid::Stale)));
}

#[test]
fn a_lost_fault_clear_never_releases_the_held_request() {
    let (sim, mut c) = setup(Model::default(), Config::v500(BYTES));
    let domain = tables(&sim, &c, 1);
    sim.run(c.attach(&sim, STREAM, &domain, POLICY)).unwrap();
    let irq = c.split_irq().unwrap();
    let reg = c.caps().unwrap().bank(1) + FSR.offset;
    assert_eq!(translate(&sim, QUERY), Err(Abort::Translation));
    let captured = irq.take_irq(1).unwrap().unwrap();
    for action in [Resume::Retry, Resume::Terminate] {
        sim.with_device(|m, _| m.inject(Injection::Reject(reg)));
        assert_eq!(
            c.on_irq(&sim, captured, action),
            Err(Fault::Readback(FSR.offset).into())
        );
        assert_eq!(translate(&sim, QUERY), Err(Abort::Stalled));
        assert_eq!(irq.take_irq(1).unwrap(), Some(captured));
        assert_eq!(sim.with_device(|m, _| m.resumed.len()), 0);
    }
    sim.with_device(|m, _| m.inject(Injection::Reject(reg)));
    assert_eq!(
        sim.run(c.detach(&sim, STREAM)),
        Err(Fault::Readback(FSR.offset).into())
    );
    assert_eq!(sim.with_device(|m, _| m.resumed.len()), 0);
    sim.run(c.stop(&sim)).unwrap();
    sim.with_device(|m, _| assert_eq!(m.resumed, [(1, true)]));
}

#[test]
fn same_syndrome_after_rebind_requires_fresh_capture() {
    let (sim, mut c) = setup(Model::default(), Config::v500(BYTES));
    let first = tables(&sim, &c, 1);
    let second = tables(&sim, &c, 1);
    let other = Query { sid: 10, ..QUERY };
    sim.run(c.attach(&sim, STREAM, &first, POLICY)).unwrap();
    assert_eq!(translate(&sim, QUERY), Err(Abort::Translation));
    let old = c.irq_handle().unwrap().take_irq(1).unwrap().unwrap();
    assert_eq!(translate(&sim, other), Err(Abort::Stream));
    let global = c.irq_handle().unwrap().take_global().unwrap().unwrap();
    c.on_global(global).unwrap();
    sim.run(c.detach(&sim, STREAM)).unwrap();
    sim.run(c.attach(&sim, STREAM, &second, POLICY)).unwrap();
    assert_eq!(translate(&sim, QUERY), Err(Abort::Translation));
    assert_eq!(translate(&sim, other), Err(Abort::Stream));
    assert_eq!(
        c.on_irq(&sim, old, Resume::Retry),
        Err(Invalid::Stale.into())
    );
    assert_eq!(c.on_global(global), Err(Invalid::Stale.into()));
    assert_eq!(translate(&sim, QUERY), Err(Abort::Stalled));
    let current = c.irq_handle().unwrap().take_irq(1).unwrap().unwrap();
    c.on_irq(&sim, current, Resume::Terminate).unwrap();
    let current = c.irq_handle().unwrap().take_global().unwrap().unwrap();
    c.on_global(current).unwrap();
    assert!(!sim.irq_asserted());
}

#[test]
fn ecats_retries_and_unwinds() {
    let (sim, mut c) = setup(Model::default(), Config::v500(BYTES));
    let mut d = tables(&sim, &c, 1);
    d.map(&sim, 0, 1 << 21, 1 << 21, Prot::READ).unwrap();
    sim.run(c.attach(&sim, STREAM, &d, POLICY)).unwrap();
    let mmio = sim.mmio();
    let mut tbu = Tbu::probe(
        mmio.window(TBU_BASE),
        mmio.window(LOCK_BASE),
        &mmio.window(TCU_BASE),
        FIRST,
        1024,
    )
    .unwrap();
    let cb = mmio.window(c.caps().unwrap().bank(1));
    sim.with_device(|model, _| model.inject(Injection::Stale));
    assert_eq!(
        sim.run(c.ecats(&sim, &mut tbu, QUERY)),
        Ok((1 << 21) + QUERY.iova)
    );
    sim.with_device(|model, _| assert_eq!(model.queries, 2));
    let write = Query {
        access: Access::Write,
        ..QUERY
    };
    assert!(matches!(
        sim.run(c.ecats(&sim, &mut tbu, write)),
        Err(Error::Device(Fault::Translation(_)))
    ));
    assert_eq!(cb.read(FSR) & FSR_FAULT, 0);
    assert_eq!(cb.read(SCTLR), POLICY.control());
    for (fault, wait) in [
        (Injection::Halt, Wait::Halt),
        (Injection::Lock, Wait::Lock),
        (Injection::Ecats, Wait::Ecats),
    ] {
        sim.with_device(|model, _| model.inject(fault));
        let result = sim
            .run_within(ms(2), c.ecats(&sim, &mut tbu, QUERY))
            .unwrap();
        assert!(matches!(result,Err(Error::Timeout{waiting_for,..}) if waiting_for==wait));
        assert_eq!(cb.read(SCTLR), POLICY.control());
        sim.with_device(|model, _| assert!(model.released()));
    }
    assert!(
        sim.run_within(us(5), c.ecats(&sim, &mut tbu, QUERY))
            .is_none()
    );
    sim.with_device(|model, _| assert!(model.released()));
    assert_eq!(cb.read(SCTLR), POLICY.control());
    sim.with_device(|model, _| {
        model.inject(Injection::Lock);
        model.set(TCU_BASE + HW_VERSION.offset, 0x0100_0000);
    });
    let mut first = Tbu::probe(
        mmio.window(TBU_BASE),
        mmio.window(LOCK_BASE),
        &mmio.window(TCU_BASE),
        FIRST,
        1024,
    )
    .unwrap();
    assert!(sim.run(c.ecats(&sim, &mut first, QUERY)).is_ok());
}
#[test]
fn stop_after_stuck_sync_or_ignored_route() {
    let (sim, mut c) = setup(Model::default(), Config::v500(BYTES));
    let d = tables(&sim, &c, 2);
    for fault in [Injection::Context, Injection::Reject(SMR.offset)] {
        sim.with_device(|m, _| m.inject(fault));
        let err = sim
            .run_within(ms(600), c.attach(&sim, STREAM, &d, POLICY))
            .unwrap()
            .unwrap_err();
        if fault == Injection::Context {
            assert!(matches!(
                err,
                Error::Timeout {
                    waiting_for: Wait::Context(2),
                    ..
                }
            ));
        } else {
            assert_eq!(err, Error::Device(Fault::Readback(SMR.offset)));
        }
        // Without the entry all is as before.
        let left = match fault {
            Injection::Context => State::Failed,
            _ => State::Ready,
        };
        assert_eq!(c.state(), left);
        sim.with_device(|m, _| m.repair());
        sim.run(c.stop(&sim)).unwrap();
        sim.run(c.start(&sim)).unwrap();
        assert!(c.lookup(FIRST).unwrap().is_none());
    }
    sim.with_device(|m, _| m.inject(Injection::Context));
    assert!(
        sim.run_within(us(12), c.attach(&sim, STREAM, &d, POLICY))
            .is_none()
    );
    assert_eq!(c.state(), State::Editing);
    sim.with_device(|m, _| m.repair());
    sim.run(c.stop(&sim)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
proptest! {
    #[test]
    fn wildcard_round_trip(id:u16,mask:u16,ext:bool){
        let caps=Ids{id0:IDS.id0|if ext{256}else{0},..IDS}.decode(BYTES).unwrap();
        let stream=Stream{id:id&caps.sid_mask,mask:mask&caps.sid_mask};
        let raw=stream.encode(ext);
        let mapping=smmu_v2::Mapping::decode(raw,if ext{1<<10}else{0},caps,false).unwrap().unwrap();
        prop_assert_eq!(mapping.stream,stream.normalized());
        prop_assert!(mapping.stream.overlaps(Stream::exact(stream.id)));
    }
}
#[test]
fn send() {
    let hal = NopHal::new();
    let mut c = Controller::new(ZeroMmio, Config::v500(BYTES));
    let mut d = Domain::<_, 1>::new(
        HostDma::new([0; 4096], BusAddr(4096)),
        DomainConfig {
            asid: 1,
            ias: 39,
            oas: 40,
            coherent_walk: false,
        },
    )
    .unwrap();
    d.map(&hal, 0, 0, 1 << 30, Prot::READ).unwrap();
    let flush = d.unmap(0, 1 << 30).unwrap();
    let mut tbu = Tbu::probe(ZeroMmio, ZeroMmio, &ZeroMmio, FIRST, 1024).unwrap();
    {
        let f = c.start(&hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.attach(&hal, STREAM, &d, POLICY);
        hw::testing::assert_send(&f);
        println!("attach {}", size_of_val(&f));
    }
    {
        let f = c.invalidate(&hal, &flush);
        hw::testing::assert_send(&f);
        println!("invalidate {}", size_of_val(&f));
    }
    {
        let f = c.ecats(&hal, &mut tbu, QUERY);
        hw::testing::assert_send(&f);
        println!("ecats {}", size_of_val(&f));
    }
    {
        let f = c.detach(&hal, STREAM);
        hw::testing::assert_send(&f);
        println!("detach {}", size_of_val(&f));
    }
    {
        let f = c.stop(&hal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}

#[test]
fn grouped_actlr() {
    let (sim, mut c) = setup(Model::default(), Config::v500(BYTES));
    let caps = c.caps().unwrap();
    let space = tables(&sim, &c, 1);
    let a = Stream {
        id: 0x822,
        mask: 0xf,
    };
    let b = Stream::exact(0xc05);
    let other = Stream::exact(12);
    let rules = [
        Actlr {
            stream: Stream {
                id: 0x800,
                mask: 0x3ff,
            },
            value: 0x103,
        },
        Actlr {
            stream: Stream {
                id: 0xc00,
                mask: 0x3ff,
            },
            value: 0x103,
        },
        Actlr {
            stream: Stream { id: 0, mask: 0x3ff },
            value: 1,
        },
    ];
    let base = Policy::DEFAULT;
    let before = sim.records().len();
    let resolved = base.for_group(caps, &[a, b], &rules).unwrap();
    assert_eq!(resolved.actlr, Some(0x103));
    assert_eq!(base.for_group(caps, &[STREAM], &rules), Ok(base));
    assert_eq!(
        resolved.for_group(caps, &[other], &rules),
        Err(Error::Invalid(Invalid::Policy))
    );
    assert_eq!(
        base.for_group(caps, &[a, other], &rules),
        Err(Error::Invalid(Invalid::Policy))
    );
    assert_eq!(
        base.for_group(caps, &[], &rules),
        Err(Error::Invalid(Invalid::Stream))
    );
    assert_eq!(
        base.for_group(caps, &[Stream::exact(0x2000)], &rules),
        Err(Error::Invalid(Invalid::Stream))
    );
    let reserved = Policy {
        actlr: Some(u32::MAX),
        ..base
    };
    assert_eq!(
        sim.run(c.attach(&sim, a, &space, reserved)),
        Err(Error::Invalid(Invalid::Policy))
    );
    assert_eq!(sim.records().len(), before);
    for stream in [a, b] {
        sim.run(c.attach(&sim, stream, &space, resolved)).unwrap();
    }
    let cb = sim.mmio();
    assert_eq!(cb.window(caps.bank(1)).read(ACTLR), 0x103);
    sim.run(c.stop(&sim)).unwrap();
}

proptest! {
    #[test]
    fn shared_controls_against_expansion(a:u8,mask:u8,b:u8,n:u8) {
        let caps=IDS.decode(BYTES).unwrap();
        let member=Stream{id:a.into(),mask:mask.into()};
        let key=Stream{id:b.into(),mask:n.into()};
        let rule=Actlr{stream:key,value:1};
        let found=(0..=u8::MAX).any(|i| (i^a) & !mask == 0 && (i^b)& !n == 0);
        let policy=Policy::DEFAULT.for_group(caps,&[member],&[rule]).unwrap();
        prop_assert_eq!(policy.actlr,found.then_some(1));
    }
}

#[test]
fn dma_snapshot_checks_physical_targets_and_direction_permissions() {
    use hw::Segment;
    use iommu::lease::Mapping;
    use sim::{DmaAccess, DmaFault};
    use smmu_v2_model::{CaptureError, WalkError, dma_pages};
    let (sim, mut c) = setup(Model::default(), Config::v500(BYTES));
    let mut d = tables(&sim, &c, 1);
    let ro = Mapping {
        iova: 0x3000,
        pa: 0x12000,
        len: 8192,
        prot: Prot::READ,
    };
    let rw = Mapping {
        iova: 0x5000,
        pa: 0x21000,
        len: 4096,
        prot: Prot::RW,
    };
    let wo = Mapping {
        iova: 0x6000,
        pa: 0x22000,
        len: 4096,
        prot: Prot::WRITE,
    };
    let maps = [ro, rw, wo];
    for m in maps {
        d.map(&sim, m.iova, m.pa, m.len, m.prot).unwrap();
    }
    sim.run(c.attach(&sim, STREAM, &d, POLICY)).unwrap();
    let sid = QUERY.sid;
    let pages = dma_pages(&sim, &mut c, sid, &maps).unwrap();
    let range = |a| Segment::new(BusAddr(a), 256);
    let short = |a| Segment::new(BusAddr(a), 16);
    assert_eq!(
        pages.lookup(range(0x3ff0), DmaAccess::Read),
        Some(short(0x12ff0))
    );
    assert_eq!(
        pages.lookup(range(0x4000), DmaAccess::Read),
        Some(range(0x13000))
    );
    assert_eq!(pages.lookup(range(0x4000), DmaAccess::Write), None);
    for dir in [DmaAccess::Read, DmaAccess::Write] {
        assert_eq!(pages.lookup(range(0x5000), dir), Some(range(0x21000)));
    }
    assert_eq!(pages.lookup(range(0x6000), DmaAccess::Read), None);
    assert_eq!(
        pages.lookup(range(0x6000), DmaAccess::Write),
        Some(range(0x22000))
    );
    assert!(sim.with_device(|m, _| m.released()));
    assert!(matches!(
        dma_pages(&sim, &mut c, sid, &[Mapping { pa: 0x17000, ..ro }]),
        Err(CaptureError::Address { .. })
    ));
    assert!(matches!(
        dma_pages(
            &sim,
            &mut c,
            sid,
            &[Mapping {
                prot: Prot::READ,
                ..rw
            }]
        ),
        Err(CaptureError::Walk(WalkError::Writable(0x5000)))
    ));
    assert!(matches!(
        dma_pages(
            &sim,
            &mut c,
            sid,
            &[Mapping {
                prot: Prot::RW,
                ..ro
            }]
        ),
        Err(CaptureError::Walk(WalkError::Driver(Error::Device(
            Fault::Translation(_)
        ))))
    ));
    assert!(matches!(
        dma_pages(&sim, &mut c, sid, &[ro, ro]),
        Err(CaptureError::Pages(DmaFault::Invalid(BusAddr(0x3000))))
    ));
    for bad in [
        Mapping { len: 4097, ..ro },
        Mapping {
            prot: Prot::READ | Prot::PRIV,
            ..ro
        },
        Mapping {
            prot: Prot::RW | Prot::MMIO,
            ..rw
        },
    ] {
        assert!(matches!(
            dma_pages(&sim, &mut c, sid, &[bad]),
            Err(CaptureError::Range(_))
        ));
    }
    assert_eq!(
        dma_pages(&sim, &mut c, sid, &[])
            .unwrap()
            .lookup(range(0x3000), DmaAccess::Read),
        None
    );
    sim.run(c.detach(&sim, STREAM)).unwrap();
    assert!(matches!(
        dma_pages(&sim, &mut c, sid, &[ro]),
        Err(CaptureError::Walk(WalkError::Driver(Error::Invalid(
            Invalid::Missing
        ))))
    ));
}
