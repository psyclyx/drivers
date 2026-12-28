//! Translation requests through a QTB500 and the SM8850 configuration.
use hw::{
    Mmio, NopHal,
    testing::ZeroMmio,
    time::{ms, us},
};
use iommu::{Access, Prot};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use smmu_v2::{
    Config, Controller, Domain, Error, Fault, Halt, Invalid, Policy, Qtb, Query, Stream, Unit,
    Unsupported, Wait,
    regs::{ACR, CACHE_LOCK, FENCE, FSR, FSR_FAULT, GR0, SCTLR, SNAPSHOT},
};
use smmu_v2_model::{BYTES, FIRST, Injection, Model, QTB_BASE};

const UNIT: Unit = Unit::CANOE_ANOC_2;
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
    stall: true,
    ..Policy::DEFAULT
};

#[test]
fn canoe_units_split_the_stream_space() {
    for (i, u) in Unit::CANOE.iter().enumerate() {
        assert!(Qtb::new(ZeroMmio, *u).is_ok());
        assert_eq!(usize::from(u.first), i * 0x400);
        for sid in [u.first, u.first + 0x3ff] {
            assert_eq!(Unit::CANOE.iter().filter(|u| u.contains(sid)).count(), 1);
        }
    }
    for bad in [
        Unit { count: 0, ..UNIT },
        Unit { first: 1, ..UNIT },
        Unit { width: 49, ..UNIT },
        Unit { ports: 3, ..UNIT },
    ] {
        assert!(Qtb::new(ZeroMmio, bad).is_err());
    }
}

#[test]
fn translate_retry_and_unwind() {
    let mut model = Model::default();
    model.set(ACR.offset, CACHE_LOCK | 3);
    let sim = Sim::new(model, DMA_BASE);
    let mut c = Controller::new(sim.mmio(), Config::canoe(BYTES));
    sim.run(c.start(&sim)).unwrap();
    assert_eq!(sim.mmio().read(ACR), 3);
    assert!(c.domain(1).unwrap().coherent_walk);
    let mut d = Domain::<_, 4>::new(sim.alloc(4096, 4096), c.domain(1).unwrap()).unwrap();
    for _ in 0..3 {
        assert!(d.give(sim.alloc(4096, 4096)).is_ok());
    }
    d.map(&sim, 0, 1 << 21, 1 << 21, Prot::READ).unwrap();
    sim.run(c.attach(&sim, STREAM, &d, POLICY)).unwrap();
    let mmio = sim.mmio();
    let m = mmio.window(QTB_BASE);
    let cb = mmio.window(c.caps().unwrap().bank(1));
    let mut qtb = Qtb::new(mmio.window(QTB_BASE), UNIT).unwrap();

    sim.with_device(|m, _| m.inject(Injection::Stale));
    let good = Ok((1 << 21) + QUERY.iova);
    assert_eq!(sim.run(c.ecats_qtb(&sim, &mut qtb, QUERY)), good);
    sim.with_device(|m, _| assert_eq!(m.queries, 2));

    // A write to a read-only page faults on every attempt, and none of the
    // faults is left for the interrupt handler.
    let write = Query {
        access: Access::Write,
        ..QUERY
    };
    assert!(matches!(
        sim.run(c.ecats_qtb(&sim, &mut qtb, write)),
        Err(Error::Device(Fault::Translation(_)))
    ));
    assert_eq!(cb.read(FSR) & FSR_FAULT, 0);
    assert_eq!(cb.read(SCTLR), POLICY.control());
    assert!(!sim.irq_asserted());

    for (fault, wait) in [
        (Injection::Halt, Wait::Halt),
        (Injection::Ecats, Wait::Ecats),
    ] {
        sim.with_device(|m, _| m.inject(fault));
        let r = sim.run_within(ms(2), c.ecats_qtb(&sim, &mut qtb, QUERY));
        assert!(matches!(r, Some(Err(Error::Timeout { waiting_for, .. })) if waiting_for == wait));
        let r = sim.run_within(us(5), c.ecats_qtb(&sim, &mut qtb, QUERY));
        assert!(r.is_none());
        assert_eq!(cb.read(SCTLR), POLICY.control());
        sim.with_device(|m, _| assert!(m.released()));
    }
    sim.with_device(|m, _| m.repair());

    // Without a halt the fence stays untouched, even one that is not ours.
    m.write(FENCE, 1);
    assert_eq!(
        sim.run(c.ecats_qtb(&sim, &mut qtb, QUERY)),
        Err(Error::Device(Fault::Active))
    );
    let mut live = Qtb::new(
        mmio.window(QTB_BASE),
        Unit {
            halt: Halt::Skip,
            ..UNIT
        },
    )
    .unwrap();
    assert_eq!(sim.run(c.ecats_qtb(&sim, &mut live, QUERY)), good);
    assert_eq!(m.read(FENCE), 1);
    let mut shut = Qtb::new(
        mmio.window(QTB_BASE),
        Unit {
            halt: Halt::Forbidden,
            ..UNIT
        },
    )
    .unwrap();
    assert_eq!(
        sim.run(c.ecats_qtb(&sim, &mut shut, QUERY)),
        Err(Error::Unsupported(Unsupported::Halt))
    );
    for (q, e) in [
        (Query { sid: 9, ..QUERY }, Invalid::Stream),
        (
            Query {
                sid: FIRST + 16,
                ..QUERY
            },
            Invalid::Missing,
        ),
        (
            Query {
                iova: 1 << UNIT.width,
                ..QUERY
            },
            Invalid::Address,
        ),
    ] {
        assert_eq!(
            sim.run(c.ecats_qtb(&sim, &mut live, q)),
            Err(Error::Invalid(e))
        );
    }
    m.write(SNAPSHOT.at(0, 0x10), 0x5_0000_0001);
    assert_eq!(qtb.outstanding(0), Ok(0x5_0000_0001));
    m.write(SNAPSHOT.at(0, 0x10), u64::MAX);
    assert_eq!(qtb.outstanding(0), Ok(u64::MAX));
    assert_eq!(qtb.outstanding(1), Err(Error::Invalid(Invalid::Index)));
}

#[test]
fn a_lock_held_by_the_secure_world_is_not_fatal() {
    let mut model = Model::default();
    model.set(ACR.offset, CACHE_LOCK);
    model.inject(Injection::Reject(ACR.offset));
    let sim = Sim::new(model, DMA_BASE);
    let mut c = Controller::new(sim.mmio(), Config::canoe(BYTES));
    sim.run(c.start(&sim)).unwrap();
    assert_eq!(sim.mmio().read(ACR), CACHE_LOCK);
}

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let mut model = Model::default();
    model.set(ACR.offset, CACHE_LOCK);
    let sim = Sim::new(model, DMA_BASE);
    let m = Faulty::new(sim.mmio(), plan);
    let r = sim
        .run_within(ms(1000), async {
            let mut c = Controller::new(m.window(0), Config::canoe(BYTES));
            c.start(&sim).await?;
            let mut d = Domain::<_, 3>::new(sim.alloc(4096, 4096), c.domain(1)?).unwrap();
            for _ in 0..2 {
                assert!(d.give(sim.alloc(4096, 4096)).is_ok());
            }
            d.map(&sim, 0, 1 << 21, 4096, Prot::READ).unwrap();
            c.attach(&sim, STREAM, &d, POLICY).await?;
            let mut qtb = Qtb::new(m.window(QTB_BASE), UNIT)?;
            let q = Query { iova: 8, ..QUERY };
            assert_eq!(c.ecats_qtb(&sim, &mut qtb, q).await?, (1 << 21) + 8);
            qtb.outstanding(0)?;
            c.detach(&sim, STREAM).await?;
            c.stop(&sim).await
        })
        .expect("hung");
    (sim, r)
}

#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GR0).count(), 0);
    assert_eq!(audit::sync(&trace, GR0).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

#[test]
fn send() {
    let hal = NopHal::new();
    let mut c = Controller::new(ZeroMmio, Config::canoe(BYTES));
    let mut qtb = Qtb::new(ZeroMmio, UNIT).unwrap();
    let f = c.ecats_qtb(&hal, &mut qtb, QUERY);
    hw::testing::assert_send(&f);
    println!("ecats_qtb {}", size_of_val(&f));
}
