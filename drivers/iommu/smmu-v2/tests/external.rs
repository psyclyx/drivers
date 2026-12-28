//! A bank whose table base the bus master switches by itself, as the
//! Adreno command processor does.
use hw::{
    BusAddr, DmaBuffer, NopHal,
    dma::HostDma,
    testing::{ZeroMmio, assert_send},
    time::{ms, us},
};
use iommu::{Access, Invalidate, Prot, arm::Request, inv};
use probe::{Dir, Faulty, Removal, audit};
use proptest::prelude::*;
use sim::{Bus, Ctx, DMA_BASE, Device, Sim, SimDma, SimMmio, Width};
use smmu_v2::{
    Bank, Config, Controller, Domain, DomainConfig, Error, External, Faults, Flush, ImplDef,
    Invalid, Policy, Query, Resume, Root, Route, Setup, Stall, State, Stream, Tlbi, Unsupported,
    Wait,
    regs::{
        CACHE_LOCK, CFCFG, CFIE, CLIENTPD, EXIDENABLE, FAULT, FSR, GR0, HUPCF, LOCAL_HALT_REQ,
        RESUME, S2CR, SACR, SCR0, SCTLR, TLBIALL, TLBIASID, USFCFG,
    },
};
use smmu_v2_model::{
    Abort, BYTES, FIRST, GPU_BYTES, GPU_IDS, Injection, Model, Refusal, Transaction,
};

type Host = Controller<SimMmio<Model>>;
type Space = Domain<SimDma<Model>, 4>;

const GPU: Stream = Stream::exact(0);
const IOVA: u64 = 0x1_0000_0000;
const READ: Query = Query {
    sid: 0,
    iova: IOVA + 0x40,
    access: Access::Read,
    privileged: false,
    instruction: false,
};
const HALT: usize = 0x6000;
/// The empty table: the first page [`unit`] takes.
const UPPER: u64 = DMA_BASE.0;
const NONE: [(usize, u64); 0] = [];

fn unit() -> (Sim<Model>, Host) {
    let sim = Sim::new(Model::new(GPU_IDS), DMA_BASE);
    assert_eq!(sim.alloc(4096, 4096).bus_addr().0, UPPER);
    let mut c = Controller::new(sim.mmio(), Config::holi_gpu(GPU_BYTES));
    sim.run(c.start(&sim)).unwrap();
    (sim, c)
}
/// A process: its tables and one page of memory at [`IOVA`].
fn process(sim: &Sim<Model>, c: &Host, asid: u16, fill: u8) -> (Space, SimDma<Model>) {
    let cfg = DomainConfig {
        asid,
        ..c.domain(0).unwrap()
    };
    let mut d = Domain::new(sim.alloc(4096, 4096), cfg).unwrap();
    for _ in 0..3 {
        assert!(d.give(sim.alloc(4096, 4096)).is_ok());
    }
    let page = page(sim, fill);
    d.map(sim, IOVA, page.bus_addr().0, 4096, Prot::RW).unwrap();
    (d, page)
}
fn page(sim: &Sim<Model>, fill: u8) -> SimDma<Model> {
    let mut page = sim.alloc(4096, 4096);
    page.write_bytes(0, &[fill; 4096]);
    page.sync_for_device(0, 4096);
    page
}
fn root<D: DmaBuffer, const N: usize>(d: &Domain<D, N>) -> Root {
    Root::new(d.ttbr(), d.config().asid, d.tcr())
}
fn external(d: &Space) -> External {
    External {
        stream: GPU,
        bank: 0,
        root: root(d),
        policy: Config::holi_gpu(0).policy,
        upper: UPPER,
    }
}
fn switch(sim: &Sim<Model>, d: &Space, tag: u32) {
    sim.with_device(|m, _| m.switch_table(0, root(d).ttbr0, tag));
}
fn transact(sim: &Sim<Model>, q: Query) -> Result<u64, Refusal> {
    sim.with_device(|m, cx| m.transact(cx, q.into()))
}
/// The byte the shader sees.
fn fetch(sim: &Sim<Model>, q: Query) -> Result<u8, Refusal> {
    let mut byte = [0];
    sim.with_device(|m, cx| m.transfer(cx.bus(), q.into(), &mut byte))
        .map_err(|e| e.why)?;
    Ok(byte[0])
}
fn flush(sim: &Sim<Model>, c: &mut Host, r: &Request) {
    sim.run(c.bank(0).unwrap().invalidate(sim, r)).unwrap();
}
/// Register writes since the last call, as offset and value.
fn writes(sim: &Sim<Model>) -> Vec<(usize, u64)> {
    let w = sim
        .records()
        .iter()
        .filter_map(|s| s.record.io())
        .filter(|io| io.dir == Dir::Write)
        .map(|io| (io.offset, io.value))
        .collect();
    sim.clear_trace();
    w
}
fn bank_reg(sim: &Sim<Model>, reg: usize) -> u32 {
    sim.with_device(|m, _| m.reg(0x8000 + reg))
}

#[test]
fn every_start_writes_the_implementation_defined_lists_in_order() {
    let (sim, mut c) = unit();
    let expected: Vec<(usize, u64)> = [(HALT, 4)]
        .into_iter()
        .chain([
            (0x6000, 0x2378),
            (0x6060, 0x1055),
            (0x678c, 0x8),
            (0x6794, 0x28),
            (0x6800, 0x6),
            (0x6900, 0x3ff),
            (0x6924, 0x204),
            (0x6928, 0x11000),
            (0x6930, 0x800),
            (0x6960, 0xffff_ffff),
            (0x6b64, 0x1a_5551),
            (0x6b68, 0x9a82_a382),
            // Released.
            (HALT, 0x2378 & !8),
            // After sCR0, with the hazard check replaced.
            (0x6800, 2),
            (0x64a0, 1),
        ])
        .collect();
    let list = |all: &[(usize, u64)]| -> Vec<_> {
        let page = |w: &&(usize, u64)| (0x6000..0x7000).contains(&w.0);
        all.iter().filter(page).copied().collect()
    };
    let all = writes(&sim);
    assert_eq!(list(&all), expected);
    let at = |o| all.iter().rposition(|w| w.0 == o).unwrap();
    assert!(at(HALT) < at(0) && at(0) < at(0x64a0));

    let (d, _page) = process(&sim, &c, 20, 1);
    let ext = external(&d);
    sim.with_device(|m, _| m.collapse());
    sim.run(c.restart(&sim, &ext)).unwrap();
    assert_eq!(list(&writes(&sim))[1..], expected[1..]);
    sim.with_device(|m, _| assert_eq!((m.reg(0x6800), m.reg(0x64a0)), (2, 1)));

    // Nothing of the kind on other units.
    let sim = Sim::new(Model::new(GPU_IDS), DMA_BASE);
    let mut c = Controller::new(sim.mmio(), Config::cold(GPU_BYTES));
    sim.run(c.start(&sim)).unwrap();
    assert_eq!(list(&writes(&sim)), NONE);
}

#[test]
fn a_halt_that_never_comes_is_reported_and_released() {
    let sim = Sim::new(Model::new(GPU_IDS), DMA_BASE);
    let mut c = Controller::new(sim.mmio(), Config::holi_gpu(GPU_BYTES));
    sim.with_device(|m, _| m.inject(Injection::LocalHalt));
    assert!(sim.run_within(us(100), c.start(&sim)).is_none());
    assert_eq!(c.state(), State::Starting);
    assert_eq!(sim.with_device(|m, _| m.reg(HALT)) & LOCAL_HALT_REQ, 0);
    sim.run(c.stop(&sim)).unwrap();
    // Linux drops the result and carries on.
    sim.run_within(ms(40), c.start(&sim)).unwrap().unwrap();
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("Halted") && e.contains("ignored")),
        "{:?}",
        sim.events()
    );
    assert_eq!(sim.with_device(|m, _| m.reg(0x64a0)), 1);
}

#[test]
fn a_list_cannot_reach_routes_or_banks() {
    static STRAY: [[ImplDef; 1]; 4] = [
        [ImplDef {
            offset: 0x0c00,
            value: 0,
        }],
        [ImplDef {
            offset: 0x1000,
            value: 0,
        }],
        [ImplDef {
            offset: 0x8020,
            value: 0,
        }],
        [ImplDef {
            offset: 0x6001,
            value: 0,
        }],
    ];
    for list in &STRAY {
        for setup in [
            Setup {
                halted: list,
                ..Setup::NONE
            },
            Setup {
                started: list,
                ..Setup::NONE
            },
        ] {
            let sim = Sim::new(Model::new(GPU_IDS), DMA_BASE);
            let cfg = Config {
                setup,
                ..Config::holi_gpu(GPU_BYTES)
            };
            let mut c = Controller::new(sim.mmio(), cfg);
            assert_eq!(
                sim.run(c.start(&sim)),
                Err(Error::Unsupported(Unsupported::Setup))
            );
            assert_eq!(c.state(), State::New);
            assert_eq!(writes(&sim), NONE);
        }
    }
    // A unit with four global pages has no sixth.
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(sim.mmio(), Config::holi_gpu(BYTES));
    assert_eq!(
        sim.run(c.start(&sim)),
        Err(Error::Unsupported(Unsupported::Setup))
    );
}

#[test]
fn the_bank_is_exactly_the_one_asked_for() {
    let (sim, mut c) = unit();
    let (d, _page) = process(&sim, &c, 20, 1);
    let ext = external(&d);
    writes(&sim);
    let mut refuse = |ext: External, why: Invalid| {
        assert_eq!(sim.run(c.attach_external(&sim, &ext)), Err(why.into()));
        assert_eq!(writes(&sim), NONE);
        assert_eq!(c.state(), State::Ready);
    };
    let with = |root| External { root, ..ext };
    refuse(External { bank: 8, ..ext }, Invalid::Bank);
    refuse(
        External {
            stream: Stream::exact(0x4000),
            ..ext
        },
        Invalid::Stream,
    );
    // Statically owned by bank 1, and wider than eight bits.
    for asid in [2, 8, 0x100] {
        refuse(with(Root::new(d.ttbr(), asid, d.tcr())), Invalid::Asid);
    }
    refuse(
        with(Root::new(d.ttbr() + 8, 20, d.tcr())),
        Invalid::Geometry,
    );
    refuse(with(Root::new(1 << 41, 20, d.tcr())), Invalid::Geometry);
    for tsz in [16, 40] {
        let tcr = iommu::arm::Tcr { tsz, ..d.tcr() };
        refuse(with(Root::new(d.ttbr(), 20, tcr)), Invalid::Geometry);
    }

    sim.run(c.attach_external(&sim, &ext)).unwrap();
    sim.with_device(|m, _| assert_eq!(m.route(0), Route::Translate(0)));
    assert_eq!(bank_reg(&sim, 4), 0x7000_0000);
    writes(&sim);
    for again in [
        ext,
        External {
            stream: Stream::exact(1),
            ..ext
        },
    ] {
        assert_eq!(
            sim.run(c.attach_external(&sim, &again)),
            Err(Invalid::InUse.into())
        );
    }
    assert_eq!(
        sim.run(c.attach_external(&sim, &External { bank: 1, ..ext })),
        Err(Invalid::Overlap.into())
    );
    // Nor does an ordinary attachment share it.
    let own = Domain::<_, 1>::new(sim.alloc(4096, 4096), c.domain(0).unwrap()).unwrap();
    assert_eq!(
        sim.run(c.attach(&sim, Stream::exact(2), &own, ext.policy)),
        Err(Invalid::External.into())
    );
    assert_eq!(writes(&sim), NONE);
    sim.run(c.detach(&sim, GPU)).unwrap();
    assert_eq!(transact(&sim, READ), Err(Refusal::Fault(Abort::Stream)));
    sim.run(c.attach(&sim, Stream::exact(2), &own, ext.policy))
        .unwrap();
    assert_eq!(
        sim.run(c.attach_external(&sim, &ext)),
        Err(Invalid::InUse.into())
    );
}

#[test]
fn a_firmware_route_to_the_bank_refuses_it() {
    let mut model = Model::new(GPU_IDS);
    model.firmware(3, Stream::exact(9), Route::Translate(0));
    let sim = Sim::new(model, DMA_BASE);
    let cfg = Config {
        preserve: true,
        ..Config::holi_gpu(GPU_BYTES)
    };
    let mut c = Controller::new(sim.mmio(), cfg);
    sim.run(c.start(&sim)).unwrap();
    let (d, _page) = process(&sim, &c, 20, 1);
    assert_eq!(
        sim.run(c.attach_external(&sim, &external(&d))),
        Err(Invalid::Firmware.into())
    );
    // Once power is lost there is no firmware route to preserve.
    sim.with_device(|m, _| m.collapse());
    sim.run(c.restart(&sim, &external(&d))).unwrap();
    assert!(c.lookup(9).unwrap().is_none());
    assert_eq!(fetch(&sim, READ), Ok(1));
}

#[test]
fn the_driver_never_touches_a_switched_table_base() {
    let (sim, mut c) = unit();
    let (a, _pa) = process(&sim, &c, 20, 1);
    let (mut b, _pb) = process(&sim, &c, 21, 2);
    sim.run(c.attach_external(&sim, &external(&a))).unwrap();
    assert_eq!(fetch(&sim, READ), Ok(1));
    switch(&sim, &b, 77);
    assert_eq!(fetch(&sim, READ), Ok(2));

    writes(&sim);
    let owed = b.unmap(IOVA, 4096).unwrap();
    let mut pending = Some(owed);
    sim.run(inv::complete(
        &sim,
        &mut b,
        &mut c.bank(0).unwrap(),
        &mut pending,
    ))
    .unwrap();
    assert_eq!(pending, None);
    assert_eq!(fetch(&sim, READ), Err(Refusal::Fault(Abort::Translation)));
    let e = c.irq_handle().unwrap().take_irq(0).unwrap().unwrap();
    assert_eq!((e.ttbr0, e.contextidr, e.asid()), (root(&b).ttbr0, 77, 21));
    // The command processor moves on before the worker runs.
    switch(&sim, &a, 78);
    c.on_irq(&sim, e, Resume::Terminate).unwrap();
    c.set_faults(&sim, 0, Faults::STALL).unwrap();
    c.set_faults(&sim, 0, Faults::TERMINATE).unwrap();
    assert_eq!(c.terminate_stall(&sim, 0), Ok(Stall::None));
    sim.run(c.flush_bank(&sim, 0)).unwrap();
    let other = Domain::<_, 1>::new(sim.alloc(4096, 4096), c.domain(3).unwrap()).unwrap();
    sim.run(c.attach(&sim, Stream::exact(2), &other, Policy::DEFAULT))
        .unwrap();
    sim.run(c.detach(&sim, Stream::exact(2))).unwrap();
    for (o, _) in writes(&sim) {
        assert!(!(0x8020..0x8038).contains(&o), "wrote {o:#x}");
    }
    sim.with_device(|m, _| assert_eq!(m.table(0), (root(&a).ttbr0, 78)));
    assert_eq!(fetch(&sim, READ), Ok(1));
}

/// Instead of the master, the owner switches. What the first table left in
/// the TLB does not survive, even under the same ASID.
#[test]
fn an_owner_can_switch_instead_of_the_master() {
    let (sim, mut c) = unit();
    let (a, _pa) = process(&sim, &c, 20, 1);
    let (b, _pb) = process(&sim, &c, 20, 2);
    let to = |d| Root {
        contextidr: 7,
        ..root(d)
    };
    assert_eq!(
        sim.run(c.switch(&sim, 0, &to(&b))),
        Err(Error::Invalid(Invalid::Bank))
    );
    sim.run(c.attach_external(&sim, &external(&a))).unwrap();
    assert_eq!(fetch(&sim, READ), Ok(1));
    writes(&sim);
    sim.run(c.switch(&sim, 0, &to(&b))).unwrap();
    // The route and the control register stay as they are.
    for (o, _) in writes(&sim) {
        assert!((0x8020..0x8038).contains(&o) || o >= 0x8600, "wrote {o:#x}");
    }
    assert_eq!(fetch(&sim, READ), Ok(2));
    assert_eq!(c.current(0), Ok((root(&b).ttbr0, 7)));

    // A master that switches another bank changes nothing here, and is seen.
    sim.with_device(|m, _| m.switch_table(7, root(&a).ttbr0, 9));
    assert_eq!(c.current(7), Ok((root(&a).ttbr0, 9)));
    assert_eq!(c.current(0), Ok((root(&b).ttbr0, 7)));
    assert_eq!(fetch(&sim, READ), Ok(2));
    assert_eq!(c.current(8), Err(Error::Invalid(Invalid::Bank)));

    let bad = |root| Root {
        ttbr0: root,
        ..to(&a)
    };
    assert_eq!(
        sim.run(c.switch(&sim, 0, &bad(20 << 48 | 8))),
        Err(Error::Invalid(Invalid::Geometry))
    );
    // Bank 3's own.
    let taken = bad(4 << 48 | root(&a).ttbr0 & 0xffff_ffff_f000);
    assert_eq!(
        sim.run(c.switch(&sim, 0, &taken)),
        Err(Error::Invalid(Invalid::Asid))
    );
    assert_eq!(c.current(0), Ok((root(&b).ttbr0, 7)));
}

#[test]
fn unmapped_memory_stays_reachable_until_the_flush() {
    let (sim, mut c) = unit();
    let (mut d, old) = process(&sim, &c, 20, 0xaa);
    sim.run(c.attach_external(&sim, &external(&d))).unwrap();
    assert_eq!(fetch(&sim, READ), Ok(0xaa));
    let owed = d.unmap(IOVA, 4096).unwrap();
    let new = page(&sim, 0xbb);
    d.map(&sim, IOVA, new.bus_addr().0, 4096, Prot::RW).unwrap();
    // The TLB still leads to the old page.
    assert_eq!(fetch(&sim, READ), Ok(0xaa));
    let write = Query {
        access: Access::Write,
        ..READ
    };
    let hit = sim.with_device(|m, cx| m.transfer(cx.bus(), write.into(), &mut [0xee]));
    assert_eq!(hit, Ok(()));
    assert_eq!(old.read_u8(0x40), 0xee);

    writes(&sim);
    flush(&sim, &mut c, &owed.request);
    // One TLBIVAL and the synchronization.
    let w = writes(&sim);
    assert_eq!(w[0], (0x8620, 20 << 48 | IOVA >> 12));
    assert_eq!(w.len(), 2);
    d.flushed(owed);
    assert_eq!(fetch(&sim, READ), Ok(0xbb));
    let owed = d.unmap(IOVA, 4096).unwrap();
    flush(&sim, &mut c, &owed.request);
    assert_eq!(fetch(&sim, READ), Err(Refusal::Fault(Abort::Translation)));
}

#[test]
fn a_wrong_asid_leaves_the_stale_entry() {
    let (sim, mut c) = unit();
    let (mut a, _pa) = process(&sim, &c, 20, 1);
    let (b, _pb) = process(&sim, &c, 21, 2);
    sim.run(c.attach_external(&sim, &external(&a))).unwrap();
    assert_eq!(fetch(&sim, READ), Ok(1));
    switch(&sim, &b, 0);
    assert_eq!(fetch(&sim, READ), Ok(2));

    let owed = a.unmap(IOVA, 4096).unwrap();
    for leaf in [true, false] {
        flush(
            &sim,
            &mut c,
            &Request {
                asid: 21,
                leaf,
                ..owed.request
            },
        );
    }
    switch(&sim, &a, 0);
    assert_eq!(fetch(&sim, READ), Ok(1));
    // The right one works while another table is live.
    switch(&sim, &b, 0);
    flush(&sim, &mut c, &owed.request);
    switch(&sim, &a, 0);
    assert_eq!(fetch(&sim, READ), Err(Refusal::Fault(Abort::Translation)));

    for asid in [2, 8, 0x100, u16::MAX] {
        let r = Request {
            asid,
            ..owed.request
        };
        assert_eq!(
            sim.run(c.bank(0).unwrap().invalidate(&sim, &r)),
            Err(Invalid::Asid.into())
        );
    }
    assert!(matches!(c.bank(1), Err(Error::Invalid(Invalid::Bank))));
}

#[test]
fn two_tables_under_one_asid_are_confused() {
    let (sim, mut c) = unit();
    let (a, _pa) = process(&sim, &c, 20, 1);
    let (b, _pb) = process(&sim, &c, 20, 2);
    sim.run(c.attach_external(&sim, &external(&a))).unwrap();
    assert_eq!(fetch(&sim, READ), Ok(1));
    switch(&sim, &b, 0);
    assert_eq!(fetch(&sim, READ), Ok(1));
    sim.run(c.flush_bank(&sim, 0)).unwrap();
    assert_eq!(fetch(&sim, READ), Ok(2));
}

#[test]
fn an_unlinked_table_needs_the_whole_address_space() {
    let (sim, mut c) = unit();
    let (mut d, _old) = process(&sim, &c, 20, 1);
    sim.run(c.attach_external(&sim, &external(&d))).unwrap();
    assert_eq!(fetch(&sim, READ), Ok(1));
    let near = Query {
        iova: IOVA + 0x1000,
        ..READ
    };
    // Unlink the last level by unmapping its whole 2 MiB.
    let rest = d.iova_to_phys(IOVA).unwrap().0;
    d.map(&sim, IOVA + 0x1000, rest, (1 << 21) - 4096, Prot::READ)
        .unwrap();
    let owed = d.unmap(IOVA, 1 << 21).unwrap();
    assert!(!owed.request.leaf);
    let forged = Request {
        leaf: true,
        uniform: true,
        leaf_size: 4096,
        ..owed.request
    };
    flush(&sim, &mut c, &forged);
    // The leaves are gone. The way to the freed table is still cached and
    // its old entries are believed.
    assert_eq!(fetch(&sim, near), Ok(1));
    writes(&sim);
    flush(&sim, &mut c, &owed.request);
    assert_eq!(writes(&sim)[0], (0x8000 + TLBIASID.offset, 20));
    assert_eq!(fetch(&sim, near), Err(Refusal::Fault(Abort::Translation)));
}

fn held(r: Result<u64, Refusal>) -> smmu_v2_model::Held {
    match r {
        Err(Refusal::Held(h)) => h,
        other => panic!("not held: {other:?}"),
    }
}
fn outcome(sim: &Sim<Model>, h: smmu_v2_model::Held) -> Option<Resume> {
    sim.with_device(|m, _| m.outcome(h))
}

#[test]
fn a_stalled_fault_is_attributed_and_released_before_the_bus_halt() {
    let (sim, mut c) = unit();
    let (d, _page) = process(&sim, &c, 20, 1);
    sim.run(c.attach_external(&sim, &external(&d))).unwrap();
    c.set_faults(&sim, 0, Faults::STALL).unwrap();
    switch(&sim, &d, 5);
    let bad = Query {
        iova: 0x5000,
        access: Access::Write,
        ..READ
    };
    let first = held(sim.with_device(|m, cx| {
        m.transact(
            cx,
            Transaction {
                query: bad,
                client: 0x0302,
            },
        )
    }));
    // Even a mapped access queues behind it.
    let second = held(transact(&sim, READ));
    assert!(sim.irq_asserted());
    let e = c.irq_handle().unwrap().take_irq(0).unwrap().unwrap();
    assert!(e.stalled());
    assert_eq!((e.status, e.address), (1 << 30 | 2, 0x5000));
    assert_eq!((e.syndrome, e.master), ([16, 0x0302], 0));
    assert_eq!((e.ttbr0, e.contextidr), (root(&d).ttbr0, 5));
    // The record stays for the recovery, so only the line is masked.
    c.set_faults(&sim, 0, Faults::STALL.masked()).unwrap();
    assert!(!sim.irq_asserted());
    assert_eq!(bank_reg(&sim, SCTLR.offset) & (CFCFG | HUPCF | CFIE), CFCFG);
    assert_eq!((outcome(&sim, first), outcome(&sim, second)), (None, None));

    let control = u64::from(bank_reg(&sim, SCTLR.offset) & !(CFCFG | HUPCF));
    writes(&sim);
    assert_eq!(c.terminate_stall(&sim, 0), Ok(Stall::Ended));
    assert_eq!(
        writes(&sim),
        [
            (0x8000 + SCTLR.offset, control),
            (0x8000 + FSR.offset, 0xffff_ffff),
            (0x8000 + RESUME.offset, 1),
        ]
    );
    assert_eq!(outcome(&sim, first), Some(Resume::Terminate));
    assert_eq!(outcome(&sim, second), Some(Resume::Retry));
    assert!(sim.with_device(|m, _| !m.stalling(0)));
    // The rest of a runaway client drains without stalling again. The
    // interrupt stays masked and everything behind a fault terminates.
    assert_eq!(transact(&sim, bad), Err(Refusal::Fault(Abort::Translation)));
    assert_eq!(transact(&sim, READ), Err(Refusal::UnderFault));
    assert!(!sim.irq_asserted());
    assert_eq!(c.terminate_stall(&sim, 0), Ok(Stall::None));
    c.set_faults(&sim, 0, Faults::TERMINATE).unwrap();
    assert_eq!(fetch(&sim, READ), Ok(1));
}

#[test]
fn the_recovery_sequence_is_fenced_between_its_writes() {
    let (sim, mut c) = unit();
    let (d, _page) = process(&sim, &c, 20, 1);
    let mut ext = external(&d);
    ext.policy.stall = true;
    ext.policy.hit_under_fault = false;
    sim.run(c.attach_external(&sim, &ext)).unwrap();
    held(transact(&sim, Query { iova: 0, ..READ }));
    sim.clear_trace();
    c.terminate_stall(&sim, 0).unwrap();
    let write = |reg: usize| move |r: &probe::Record| r.is_write_to(0x8000 + reg);
    let fence = |r: &probe::Record| r.is_write_fence();
    assert!(probe::query::in_order(
        &sim.records(),
        &[
            &write(SCTLR.offset),
            &fence,
            &write(FSR.offset),
            &fence,
            &write(RESUME.offset),
            &fence,
        ]
    ));
}

#[test]
fn a_stall_is_released_after_a_cancelled_or_failed_command() {
    for limit in [us(5), ms(600)] {
        let (sim, mut c) = unit();
        let (d, _page) = process(&sim, &c, 20, 1);
        sim.run(c.attach_external(&sim, &external(&d))).unwrap();
        c.set_faults(&sim, 0, Faults::STALL).unwrap();
        let h = held(transact(&sim, Query { iova: 0, ..READ }));
        sim.with_device(|m, _| m.inject(Injection::Context));
        let r = sim.run_within(limit, c.flush_bank(&sim, 0));
        assert!(!matches!(r, Some(Ok(()))));
        assert_ne!(c.state(), State::Ready);
        assert_eq!(c.terminate_stall(&sim, 0), Ok(Stall::Ended));
        assert_eq!(outcome(&sim, h), Some(Resume::Terminate));
        sim.with_device(|m, _| m.collapse());
        sim.with_device(|m, _| m.repair());
        sim.run(c.restart(&sim, &external(&d))).unwrap();
        assert_eq!(fetch(&sim, READ), Ok(1));
    }
    let (sim, mut c) = unit();
    assert_eq!(c.terminate_stall(&sim, 0), Err(Invalid::Bank.into()));
    sim.run(c.stop(&sim)).unwrap();
    assert_eq!(c.terminate_stall(&sim, 0), Err(Invalid::Bank.into()));
}

#[test]
fn a_resume_that_does_not_take_is_reported() {
    let (sim, mut c) = unit();
    let (d, _page) = process(&sim, &c, 20, 1);
    sim.run(c.attach_external(&sim, &external(&d))).unwrap();
    c.set_faults(&sim, 0, Faults::STALL).unwrap();
    let h = held(transact(&sim, Query { iova: 0, ..READ }));
    sim.with_device(|m, _| m.inject(Injection::Reject(0x8000 + RESUME.offset)));
    assert_eq!(c.terminate_stall(&sim, 0), Ok(Stall::Remains));
    assert_eq!(outcome(&sim, h), None);
    assert_eq!(c.terminate_stall(&sim, 0), Ok(Stall::Ended));
    assert_eq!(outcome(&sim, h), Some(Resume::Terminate));
}

#[test]
fn a_repaired_fault_can_be_retried() {
    let (sim, mut c) = unit();
    let (mut d, _page) = process(&sim, &c, 20, 1);
    sim.run(c.attach_external(&sim, &external(&d))).unwrap();
    c.set_faults(&sim, 0, Faults::STALL).unwrap();
    let miss = Query {
        iova: IOVA + 0x3000,
        ..READ
    };
    let h = held(transact(&sim, miss));
    let e = c.irq_handle().unwrap().take_irq(0).unwrap().unwrap();
    let late = page(&sim, 7);
    d.map(&sim, miss.iova, late.bus_addr().0, 4096, Prot::READ)
        .unwrap();
    c.on_irq(&sim, e, Resume::Retry).unwrap();
    assert_eq!(outcome(&sim, h), Some(Resume::Retry));
    assert_eq!(fetch(&sim, miss), Ok(7));
}

#[test]
fn power_loss_restarts_from_the_first_root() {
    let (sim, mut c) = unit();
    let (a, _pa) = process(&sim, &c, 20, 1);
    let (mut b, _pb) = process(&sim, &c, 21, 2);
    let ext = External {
        root: Root {
            contextidr: 9,
            ..root(&a)
        },
        ..external(&a)
    };
    sim.run(c.attach_external(&sim, &ext)).unwrap();
    switch(&sim, &b, 10);
    assert_eq!(fetch(&sim, READ), Ok(2));
    c.set_faults(&sim, 0, Faults::STALL).unwrap();
    let h = held(transact(&sim, Query { iova: 0, ..READ }));
    let stale = c.irq_handle().unwrap().take_irq(0).unwrap().unwrap();
    // An unmap while the power is off owes no invalidation.
    let owed = b.unmap(IOVA, 4096).unwrap();

    sim.with_device(|m, _| m.collapse());
    // Until the restart everything passes through untranslated.
    assert_eq!(transact(&sim, READ), Ok(READ.iova));
    assert_eq!(outcome(&sim, h), Some(Resume::Terminate));
    writes(&sim);
    c.power_lost(&sim);
    assert_eq!(writes(&sim), NONE);
    assert_eq!(c.state(), State::Stopped);
    assert!(c.bank(0).is_err() && c.irq_handle().is_err());
    sim.run(c.restart(&sim, &ext)).unwrap();
    b.flushed(owed);
    sim.with_device(|m, _| assert_eq!(m.table(0), (ext.root.ttbr0, 9)));
    assert_eq!(fetch(&sim, READ), Ok(1));
    // The policy is the attachment's again and old records are refused.
    assert_eq!(bank_reg(&sim, SCTLR.offset) & (CFCFG | HUPCF), HUPCF);
    let bad = Query { iova: 0, ..READ };
    assert_eq!(transact(&sim, bad), Err(Refusal::Fault(Abort::Translation)));
    assert_eq!(
        c.on_irq(&sim, stale, Resume::Terminate),
        Err(Invalid::Stale.into())
    );
    // Nothing of the undefined stream entries is left.
    for sid in 1..8 {
        assert!(c.lookup(sid).unwrap().is_none());
    }
    switch(&sim, &b, 10);
    assert_eq!(fetch(&sim, READ), Err(Refusal::Fault(Abort::Translation)));
}

#[test]
fn power_loss_forgets_a_preserved_firmware_too() {
    let mut model = Model::default();
    model.firmware(4, Stream::exact(FIRST), Route::Bypass);
    let sim = Sim::new(model, DMA_BASE);
    let mut c = Controller::new(sim.mmio(), Config::v500(BYTES));
    c.power_lost(&sim);
    assert_eq!(c.state(), State::New);
    sim.run(c.start(&sim)).unwrap();
    assert!(c.lookup(FIRST).unwrap().is_some());
    sim.with_device(|m, _| m.collapse());
    c.power_lost(&sim);
    sim.run(c.start(&sim)).unwrap();
    for slot in 0..8 {
        assert_eq!(c.mapping(slot), Ok(None));
    }
    // Later starts preserve again.
    sim.run(c.stop(&sim)).unwrap();
    sim.with_device(|m, _| m.firmware(4, Stream::exact(FIRST), Route::Bypass));
    sim.run(c.start(&sim)).unwrap();
    assert!(c.lookup(FIRST).unwrap().is_some());
}

/// Drop `f` at each microsecond of its run. Every await of the driver is a
/// sleep of at least one, so each of them is hit.
fn cut_everywhere<T>(run: impl Fn(core::time::Duration) -> Option<T>) -> u64 {
    (0..1000)
        .find(|&t| run(us(t)).is_some())
        .expect("never ends")
}

#[test]
fn a_start_attach_or_restart_can_be_dropped_at_every_await() {
    // Halt, global synchronization, bank synchronization.
    let whole = |limit| {
        let sim = Sim::new(Model::new(GPU_IDS), DMA_BASE);
        sim.with_device(|m, _| m.delay(2));
        let mut c = Controller::new(sim.mmio(), Config::holi_gpu(GPU_BYTES));
        let done = sim.run_within(limit, c.start(&sim));
        assert_eq!(sim.with_device(|m, _| m.reg(HALT)) & LOCAL_HALT_REQ, 0);
        if done.is_none() {
            assert_eq!(c.state(), State::Starting);
            sim.run(c.stop(&sim)).unwrap();
            sim.run(c.start(&sim)).unwrap();
        }
        let (d, _page) = process(&sim, &c, 20, 1);
        let ext = external(&d);
        let attached = sim.run_within(limit, c.attach_external(&sim, &ext));
        if attached.is_none() {
            assert_eq!(c.state(), State::Editing);
            // The stream has no route to the half programmed bank.
            assert_eq!(transact(&sim, READ), Err(Refusal::Fault(Abort::Stream)));
            sim.run(c.stop(&sim)).unwrap();
            sim.run(c.start(&sim)).unwrap();
            sim.run(c.attach_external(&sim, &ext)).unwrap();
        }
        assert_eq!(fetch(&sim, READ), Ok(1));
        sim.with_device(|m, _| m.collapse());
        let again = sim.run_within(limit, c.restart(&sim, &ext));
        if again.is_none() {
            sim.run(c.restart(&sim, &ext)).unwrap();
        }
        assert_eq!(fetch(&sim, READ), Ok(1));
        again.map(Result::unwrap)
    };
    // The halt, global and bank waits are each cut at every sleep.
    assert_eq!(cut_everywhere(whole), 8);
}

#[test]
fn a_dropped_invalidation_is_still_owed_and_repeatable() {
    let cuts = cut_everywhere(|limit| {
        let (sim, mut c) = unit();
        let (mut d, _old) = process(&sim, &c, 20, 1);
        sim.run(c.attach_external(&sim, &external(&d))).unwrap();
        assert_eq!(fetch(&sim, READ), Ok(1));
        sim.with_device(|m, _| m.delay(3));
        let mut pending = Some(d.unmap(IOVA, 4096).unwrap());
        let done = {
            let mut bank = c.bank(0).unwrap();
            sim.run_within(limit, inv::complete(&sim, &mut d, &mut bank, &mut pending))
        };
        assert_eq!(done.is_none(), pending.is_some());
        assert_eq!(c.state(), State::Ready);
        let mut bank = c.bank(0).unwrap();
        sim.run(inv::complete(&sim, &mut d, &mut bank, &mut pending))
            .unwrap();
        assert_eq!(pending, None);
        assert_eq!(fetch(&sim, READ), Err(Refusal::Fault(Abort::Translation)));
        done
    });
    assert!(cuts >= 3);
    // A synchronization that never ends reports so and keeps the unit.
    let (sim, mut c) = unit();
    let (mut d, _page) = process(&sim, &c, 20, 1);
    sim.run(c.attach_external(&sim, &external(&d))).unwrap();
    let owed = d.unmap(IOVA, 4096).unwrap();
    sim.with_device(|m, _| m.inject(Injection::Context));
    let r = sim.run(c.bank(0).unwrap().invalidate(&sim, &owed));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Context(0),
            ..
        })
    ));
    sim.with_device(|m, _| m.repair());
    flush(&sim, &mut c, &owed.request);
}

fn everything(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let sim = Sim::new(Model::new(GPU_IDS), DMA_BASE);
    let unit = Faulty::new(sim.mmio(), plan);
    let result = sim
        .run_within(ms(1000), async {
            let mut c = Controller::new(&unit, Config::holi_gpu(GPU_BYTES));
            c.start(&sim).await?;
            let cfg = DomainConfig {
                asid: 20,
                ..c.domain(0)?
            };
            let mut space = Domain::<_, 4>::new(sim.alloc(4096, 4096), cfg).unwrap();
            for _ in 0..3 {
                assert!(space.give(sim.alloc(4096, 4096)).is_ok());
            }
            let memory = page(&sim, 3);
            let ext = External {
                root: root(&space),
                stream: GPU,
                bank: 0,
                policy: Config::holi_gpu(0).policy,
                upper: UPPER,
            };
            for round in 0..2 {
                if round == 0 {
                    c.attach_external(&sim, &ext).await?;
                } else {
                    sim.with_device(|unit, _| unit.collapse());
                    c.restart(&sim, &ext).await?;
                }
                space
                    .map(&sim, IOVA, memory.bus_addr().0, 4096, Prot::READ)
                    .unwrap();
                assert_eq!(fetch(&sim, READ), Ok(3));
                let owed = space.unmap(IOVA, 4096).unwrap();
                c.bank(0)?.invalidate(&sim, &owed).await?;
                space.flushed(owed);
                c.set_faults(&sim, 0, Faults::STALL)?;
                let waiting = held(transact(&sim, READ));
                let event = c.irq_handle()?.take_irq(0)?.unwrap();
                assert!(event.stalled());
                c.set_faults(&sim, 0, Faults::STALL.masked())?;
                assert_eq!(c.terminate_stall(&sim, 0)?, Stall::Ended);
                assert_eq!(outcome(&sim, waiting), Some(Resume::Terminate));
            }
            c.detach(&sim, GPU).await?;
            c.stop(&sim).await
        })
        .expect("hung");
    (sim, result)
}

#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = everything(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GR0).count(), 0);
    assert_eq!(audit::sync(&trace, GR0).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match everything(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

/// The model needs a bus and register writes, not a simulation.
#[test]
fn the_model_embeds_in_another_device() {
    let mut cx = Ctx::new(BusAddr(0x1000));
    let mut m = Model::new(GPU_IDS);
    let table = |bus: &mut Bus, pa: u64| {
        let level = [0; 3].map(|_| bus.alloc(4096, 4096));
        bus.write_u64_le(level[0], level[1].0 | 3);
        bus.write_u64_le(level[1], level[2].0 | 3);
        bus.write_u64_le(level[2], pa | 1 << 11 | 1 << 10 | 1 << 6 | 3);
        (level[0].0, level[2])
    };
    let data = [0; 2].map(|_| cx.alloc(4096, 4096));
    cx.write(data[0], b"old");
    cx.write(data[1], b"new");
    let (base, last) = table(&mut cx, data[0].0);
    let cb = 0x8000;
    for (reg, v) in [
        (cb + 0x30, 25),
        (cb + SCTLR.offset, 0x65),
        (0xc00, 0),
        (0x800, 1 << 31),
        (0, 1 << 10),
    ] {
        m.mmio_write(&mut cx, reg, Width::W32, v);
    }
    m.switch_table(0, base | 9 << 48, 1);
    let q = Query { iova: 0, ..READ };
    let mut word = [0; 3];
    m.transfer(cx.bus(), q.into(), &mut word).unwrap();
    assert_eq!(&word, b"old");
    cx.write_u64_le(last, data[1].0 | 1 << 11 | 1 << 10 | 1 << 6 | 3);
    m.transfer(cx.bus(), q.into(), &mut word).unwrap();
    assert_eq!(&word, b"old");
    m.mmio_write(&mut cx, cb + TLBIASID.offset, Width::W32, 9);
    m.transfer(cx.bus(), q.into(), &mut word).unwrap();
    assert_eq!(&word, b"new");
    // The next page faults, after the first part has moved.
    let q = Query { iova: 0xffe, ..q };
    let e = m.transfer(cx.bus(), q.into(), &mut word).unwrap_err();
    assert_eq!((e.done, e.why), (2, Refusal::Fault(Abort::Translation)));
}

/// Holds by compiling. A bank needs an attached unit to exist.
#[allow(dead_code)]
fn a_bank_invalidation_is_send(b: &mut Bank<'_, ZeroMmio>, h: NopHal, r: &Request) {
    assert_send(&b.invalidate(&h, r));
}

#[test]
fn control_futures_are_send() {
    let hal = NopHal::new();
    let mut c = Controller::new(ZeroMmio, Config::holi_gpu(GPU_BYTES));
    let cfg = DomainConfig {
        asid: 1,
        ias: 39,
        oas: 40,
        coherent_walk: false,
    };
    let d = Domain::<_, 1>::new(HostDma::new([0; 4096], BusAddr(4096)), cfg).unwrap();
    let ext = External {
        stream: GPU,
        bank: 0,
        root: root(&d),
        policy: Policy::DEFAULT,
        upper: UPPER,
    };
    {
        let future = c.attach_external(&hal, &ext);
        assert_send(&future);
        println!("attach_external {}", size_of_val(&future));
    }
    {
        let future = c.restart(&hal, &ext);
        assert_send(&future);
        println!("restart {}", size_of_val(&future));
    }
}

fn request() -> impl Strategy<Value = Request> {
    let leaf_size = prop_oneof![
        Just(4096_u64),
        Just(1 << 21),
        Just(1 << 30),
        Just(0),
        any::<u64>()
    ];
    let count = prop_oneof![0_u64..1024, any::<u64>()];
    let iova = prop_oneof![(0_u64..1 << 27).prop_map(|p| p << 12), any::<u64>()];
    (
        any::<u16>(),
        iova,
        count,
        leaf_size,
        any::<bool>(),
        any::<bool>(),
    )
        .prop_map(|(asid, iova, count, leaf_size, leaf, uniform)| Request {
            asid,
            iova,
            size: count.wrapping_mul(leaf_size),
            leaf_size,
            leaf,
            uniform,
        })
}

/// What a process maps in each of its pages, and what a TLB might know.
#[derive(Clone, Copy, Debug)]
enum Op {
    Map(usize, u64, usize),
    Unmap(usize, u64),
    Switch(usize),
    Fetch(u64),
}

proptest! {
    #[test]
    fn a_plan_covers_the_request(r in request()) {
        match Tlbi::plan(&r, 39) {
            Tlbi::Leaves { asid, iova, step, count } => {
                prop_assert!(r.leaf && r.uniform);
                prop_assert_eq!((asid, iova, step), (r.asid, r.iova, r.leaf_size));
                prop_assert_eq!(u64::from(count) * step, r.size);
                prop_assert!((1..=512).contains(&count) && iova + r.size <= 1 << 39);
            }
            plan => prop_assert_eq!(plan, Tlbi::Asid(r.asid)),
        }
    }

    /// With every unmap flushed the shader sees the live table and nothing
    /// else, in whatever order the tables switch.
    #[test]
    fn flushed_tables_and_tlb_agree(ops in prop::collection::vec(
        prop_oneof![
            (0..3_usize, 0..4_u64, 0..4_usize).prop_map(|(t, i, p)| Op::Map(t, i, p)),
            (0..3_usize, 0..4_u64).prop_map(|(t, i)| Op::Unmap(t, i)),
            (0..3_usize).prop_map(Op::Switch),
            (0..4_u64).prop_map(Op::Fetch),
        ], 1..60)) {
        let (sim, mut c) = unit();
        let mut spaces = [20, 21, 0].map(|asid| process(&sim, &c, asid, 0).0);
        for d in &mut spaces {
            let owed = d.unmap(IOVA, 4096).unwrap();
            d.flushed(owed);
        }
        let pages = [10, 11, 12, 13].map(|fill| page(&sim, fill));
        sim.run(c.attach_external(&sim, &external(&spaces[0]))).unwrap();
        let mut oracle = [[None; 4]; 3];
        let mut live = 0;
        let at = |i: u64| IOVA + i * 4096;
        for op in ops {
            match op {
                Op::Map(t, i, p) => {
                    let r = spaces[t].map(&sim, at(i), pages[p].bus_addr().0, 4096, Prot::READ);
                    let slot = &mut oracle[t][i as usize];
                    prop_assert_eq!(r.is_ok(), slot.is_none());
                    slot.get_or_insert(10 + p as u8);
                }
                Op::Unmap(t, i) => {
                    let owed: Result<Flush, _> = spaces[t].unmap(at(i), 4096);
                    prop_assert_eq!(owed.is_ok(), oracle[t][i as usize].take().is_some());
                    if let Ok(owed) = owed {
                        sim.run(c.bank(0).unwrap().invalidate(&sim, &owed)).unwrap();
                        spaces[t].flushed(owed);
                    }
                }
                Op::Switch(t) => {
                    live = t;
                    switch(&sim, &spaces[t], t as u32);
                }
                Op::Fetch(i) => {
                    let got = fetch(&sim, Query { iova: at(i), ..READ });
                    let want = oracle[live][i as usize]
                        .ok_or(Refusal::Fault(Abort::Translation));
                    prop_assert_eq!(got, want);
                }
            }
        }
    }
}

#[test]
fn a_bank_starts_with_an_empty_tlb() {
    // Entries under any ASID may be left from before.
    let (sim, mut c) = unit();
    let (a, _pa) = process(&sim, &c, 20, 1);
    sim.run(c.attach_external(&sim, &external(&a))).unwrap();
    assert_eq!(fetch(&sim, READ), Ok(1));
    writes(&sim);
    sim.run(c.detach(&sim, GPU)).unwrap();
    let all = writes(&sim);
    assert!(all.contains(&(0x8000 + TLBIALL.offset, 0)));
    let (b, _pb) = process(&sim, &c, 20, 2);
    sim.run(c.attach_external(&sim, &external(&b))).unwrap();
    assert_eq!(fetch(&sim, READ), Ok(2));
}

/// Silicon may leave out whatever is a hint or an attribute. Linux checks
/// none of these registers, so their absence must not fail the attach.
#[test]
fn unimplemented_optional_bits_are_accepted() {
    const CB: usize = 0x8000;
    let mut model = Model::new(GPU_IDS);
    let lists = Setup::HOLI_GPU.halted.iter().chain(Setup::HOLI_GPU.started);
    for w in lists.filter(|w| w.offset != HALT) {
        model.omit(w.offset, u32::MAX);
    }
    // Everything of sCR0 but translation on, unmatched faults and the
    // stream format, and the shareability of every stream entry.
    model.omit(SCR0.offset, !(CLIENTPD | USFCFG | EXIDENABLE));
    for slot in 0..128 {
        model.omit(S2CR.at(slot, 4).offset, 3 << 8);
    }
    // Shareability and memory type of the bypassed second stage.
    model.omit(0x1000, 0xff00);
    // ACTLR, the sign extension and wide ASIDs, walk attributes.
    model.omit(CB + 0x04, u32::MAX);
    model.omit(CB + 0x10, 7 << 15 | 1 << 4);
    model.omit(CB + 0x30, 0x3f00);
    // CONTEXTIDR and MAIR.
    for reg in [0x34, 0x38, 0x3c] {
        model.omit(CB + reg, u32::MAX);
    }
    // Everything of SCTLR but the enable, fault report and interrupt.
    model.omit(CB + SCTLR.offset, !(1 | 1 << 5 | CFIE));
    let sim = Sim::new(model, DMA_BASE);
    let mut c = Controller::new(sim.mmio(), Config::holi_gpu(GPU_BYTES));
    sim.run(c.start(&sim)).unwrap();
    let (d, _page) = process(&sim, &c, 20, 1);
    let mut ext = external(&d);
    ext.root.contextidr = u32::MAX;
    sim.run(c.attach_external(&sim, &ext)).unwrap();
    assert_eq!(fetch(&sim, READ), Ok(1));
    // Stalls do not exist here, which the caller is told.
    let got = c.set_faults(&sim, 0, Faults::STALL).unwrap();
    assert_eq!(
        got,
        Faults {
            stall: false,
            ..Faults::STALL
        }
    );
    let bad = Query { iova: 0, ..READ };
    assert_eq!(transact(&sim, bad), Err(Refusal::Fault(Abort::Translation)));
    assert_eq!(c.terminate_stall(&sim, 0), Ok(Stall::None));
    sim.with_device(|m, _| m.collapse());
    sim.run(c.restart(&sim, &ext)).unwrap();
    assert_eq!(fetch(&sim, READ), Ok(1));
    sim.run(c.detach(&sim, GPU)).unwrap();
    sim.run(c.stop(&sim)).unwrap();
}

/// Without these the bank would walk the wrong table, or none.
#[test]
fn bits_the_translation_depends_on_are_required() {
    const CB: usize = 0x8000;
    for (reg, bit) in [
        (0x1800, 1),            // CBA2R.VA64
        (0x1000, 1 << 16),      // CBAR stage 1
        (CB + 0x10, 2),         // TCR2.PASize
        (CB + 0x30, 1 << 23),   // TCR.EPD1
        (CB + 0x30, 1 << 3),    // TCR.T0SZ
        (CB + 0x20, 1 << 14),   // TTBR0 base
        (CB + 0x24, 1 << 18),   // TTBR0 ASID
        (CB + SCTLR.offset, 1), // SCTLR.M
    ] {
        let (sim, mut c) = unit();
        // A base with every bit under test set.
        let (d, _page) = process(&sim, &c, 20, 1);
        let root = Root::new(d.ttbr() | 1 << 14, 20, d.tcr());
        sim.with_device(|m, _| m.omit(reg, bit));
        let r = sim.run(c.attach_external(
            &sim,
            &External {
                root,
                ..external(&d)
            },
        ));
        assert!(
            matches!(r, Err(Error::Device(smmu_v2::Fault::Readback(_)))),
            "{reg:#x} {bit:#x}: {r:?}"
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(transact(&sim, READ), Err(Refusal::Fault(Abort::Stream)));
    }
}

/// Without these a stream nobody attached would get through.
#[test]
fn bits_the_isolation_depends_on_are_required() {
    for (reg, bit) in [(SCR0.offset, USFCFG), (S2CR.at(3, 4).offset, FAULT)] {
        let sim = Sim::new(Model::new(GPU_IDS), DMA_BASE);
        let mut c = Controller::new(sim.mmio(), Config::holi_gpu(GPU_BYTES));
        sim.with_device(|m, _| m.omit(reg, bit));
        assert_eq!(
            sim.run(c.start(&sim)),
            Err(Error::Device(smmu_v2::Fault::Readback(reg)))
        );
        assert_eq!(c.state(), State::Failed);
    }
}

/// The command processor turns the upper half on. Nothing is there, and
/// nothing else in memory is mistaken for its table.
#[test]
fn the_upper_half_is_empty_after_a_switch() {
    let (sim, mut c) = unit();
    let (a, _page) = process(&sim, &c, 20, 1);
    let ext = external(&a);
    for upper in [0, UPPER + 8, 1 << 40] {
        let bad = External { upper, ..ext };
        let r = sim.run(c.attach_external(&sim, &bad));
        assert_eq!(r, Err(Invalid::Geometry.into()));
    }
    sim.run(c.attach_external(&sim, &ext)).unwrap();
    let ends = [0xffff_ff80_0000_0000, 0xffff_ffc0_1234_5000, u64::MAX - 7];
    let missing = Err(Refusal::Fault(Abort::Translation));
    for switched in [false, true] {
        if switched {
            switch(&sim, &a, 1);
        }
        for iova in ends {
            assert_eq!(transact(&sim, Query { iova, ..READ }), missing);
        }
        assert_eq!(fetch(&sim, READ), Ok(1));
    }
    // An entry in that page would be found: it is the table that is used.
    let bank = 0x8000;
    let (base, tcr) = sim.with_device(|m, _| {
        let half = |o| u64::from(m.reg(bank + o));
        (half(0x28) | half(0x2c) << 32, m.reg(bank + 0x30))
    });
    assert_eq!(base & 0xffff_ffff_f000, UPPER);
    // T1SZ, IRGN1, ORGN1 and SH1 like the lower half, TG1 for 4 KiB.
    assert_eq!((tcr >> 16) & 0x3f3f, tcr & 0x3f3f);
    assert_eq!(tcr >> 30, 2);
}

/// The Adreno 840's unit: walks snoop, `ACTLR` is the board's and only takes
/// once the cache lock is gone, and tables switch as on the other.
#[test]
fn the_gpu_of_canoe() {
    let cfg = Config::canoe_gpu(GPU_BYTES);
    let sim = Sim::new(Model::new(GPU_IDS), DMA_BASE);
    // The other bits belong to the firmware.
    sim.with_device(|m, _| {
        m.lock_actlr();
        m.set(SACR.offset, m.reg(SACR.offset) | 0x105);
    });
    assert_eq!(sim.alloc(4096, 4096).bus_addr().0, UPPER);
    let mut c = Controller::new(sim.mmio(), cfg);
    sim.run(c.start(&sim)).unwrap();
    let all = writes(&sim);
    let at = |o| all.iter().position(|w| w.0 == o).unwrap();
    assert_eq!(all[at(SACR.offset)].1, 0x105);
    assert!(all.iter().all(|w| w.0 < 0x2000 || w.0 >= 0x8000));
    assert!(c.state() == State::Ready && sim.events().iter().all(|e| !e.contains("ignored")));
    assert!(c.domain(0).unwrap().coherent_walk);
    let (a, _a) = process(&sim, &c, 20, 1);
    let (b, _b) = process(&sim, &c, 21, 2);
    let bank = External {
        policy: cfg.policy,
        ..external(&a)
    };
    sim.run(c.attach_external(&sim, &bank)).unwrap();
    assert_eq!(fetch(&sim, READ), Ok(1));
    switch(&sim, &b, 21);
    assert_eq!(fetch(&sim, READ), Ok(2));
    assert_eq!(bank_reg(&sim, 4), 0x32b);
    let sctlr = bank_reg(&sim, SCTLR.offset);
    assert_eq!((sctlr & CFCFG, sctlr & HUPCF), (0, HUPCF));
}

/// The registers go with the power, so a restart has to unlock again.
#[test]
fn canoe_unlocks_the_banks_on_every_start() {
    let sim = Sim::new(Model::new(GPU_IDS), DMA_BASE);
    sim.with_device(|m, _| m.lock_actlr());
    let cfg = Config::canoe_gpu(GPU_BYTES);
    let mut c = Controller::new(sim.mmio(), cfg);
    sim.run(c.start(&sim)).unwrap();
    let (a, _a) = process(&sim, &c, 20, 1);
    let bank = External {
        policy: cfg.policy,
        ..external(&a)
    };
    sim.run(c.attach_external(&sim, &bank)).unwrap();
    sim.with_device(|m, _| m.collapse());
    assert_eq!(sim.with_device(|m, _| m.reg(SACR.offset)), CACHE_LOCK);
    sim.run(c.restart(&sim, &bank)).unwrap();
    assert_eq!(bank_reg(&sim, 4), 0x32b);
    assert_eq!(fetch(&sim, READ), Ok(1));
}

/// Secure firmware may forbid it. Linux warns and carries on, with whatever
/// `ACTLR` was there.
#[test]
fn a_lock_that_stays_is_reported() {
    let sim = Sim::new(Model::new(GPU_IDS), DMA_BASE);
    sim.with_device(|m, _| {
        m.lock_actlr();
        m.inject(Injection::Reject(SACR.offset));
    });
    let cfg = Config::canoe_gpu(GPU_BYTES);
    let mut c = Controller::new(sim.mmio(), cfg);
    sim.run(c.start(&sim)).unwrap();
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("Unlock") && e.contains("ignored")),
        "{:?}",
        sim.events()
    );
    let (a, _a) = process(&sim, &c, 20, 1);
    let bank = External {
        policy: cfg.policy,
        ..external(&a)
    };
    sim.run(c.attach_external(&sim, &bank)).unwrap();
    assert_eq!(bank_reg(&sim, 4), 0);
    assert_eq!(fetch(&sim, READ), Ok(1));
}

/// The lock belongs to the MMU-500 of canoe. The other units keep the
/// register as firmware left it.
#[test]
fn the_other_units_keep_the_lock() {
    for cfg in [Config::holi_gpu(GPU_BYTES), Config::cold(GPU_BYTES)] {
        let sim = Sim::new(Model::new(GPU_IDS), DMA_BASE);
        sim.with_device(|m, _| m.lock_actlr());
        let mut c = Controller::new(sim.mmio(), cfg);
        sim.run(c.start(&sim)).unwrap();
        assert!(writes(&sim).iter().all(|w| w.0 != SACR.offset));
        assert_eq!(sim.with_device(|m, _| m.reg(SACR.offset)), CACHE_LOCK);
    }
}
