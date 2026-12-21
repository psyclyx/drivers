//! Register ordering and surprise removal on every access boundary.
use hw::{DmaBuffer, Mmio};
use iommu::{Access, Invalidate, Prot};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use smmu_v2::{Config, Controller, Domain, Error, Policy, Query, Resume, Stream, Tbu, regs::GR0};
use smmu_v2_model::{BYTES, FIRST, LOCK_BASE, Model, TBU_BASE, TCU_BASE};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(m.window(0), Config::v500(BYTES));
            c.start(&s).await?;
            let mut domain = Domain::<_, 3>::new(s.alloc(4096, 4096), c.domain(1)?).unwrap();
            for _ in 0..2 {
                assert!(domain.give(s.alloc(4096, 4096)).is_ok());
            }
            let mut data = s.alloc(4096, 4096);
            data.write_u8(9, 67);
            data.sync_for_device(9, 1);
            domain
                .map(&s, 0x2000, data.bus_addr().0, 4096, Prot::READ)
                .unwrap();
            let stream = Stream { id: FIRST, mask: 7 };
            c.attach(
                &s,
                stream,
                &domain,
                Policy {
                    stall: true,
                    actlr: Some(3),
                    ..Policy::DEFAULT
                },
            )
            .await?;
            let mut tbu = Tbu::probe(
                m.window(TBU_BASE),
                m.window(LOCK_BASE),
                &m.window(TCU_BASE),
                FIRST,
                1024,
            )?;
            let q = Query {
                sid: FIRST + 1,
                iova: 0x2009,
                access: Access::Read,
                privileged: false,
                instruction: false,
            };
            let address = c.ecats(&s, &mut tbu, q).await?;
            assert_eq!(address, data.bus_addr().0 + 9);
            let mut byte = [0];
            s.with_device(|model, cx| model.dma(cx, q, &mut byte))
                .unwrap();
            assert_eq!(byte, [67]);
            let flush = domain.unmap(0x2000, 4096).unwrap();
            c.invalidate(&s, &flush).await?;
            domain.flushed(flush);
            assert!(s.with_device(|d, cx| d.translate(cx, q)).is_err());
            let event = c.irq_handle()?.take_irq(1)?.unwrap();
            c.on_irq(&s, event, Resume::Terminate)?;
            c.detach(&s, stream).await?;
            c.stop(&s).await?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GR0).count(), 0);
    assert_eq!(audit::sync(&trace, GR0).count(), 0);
    assert!(plan.accesses() > 2);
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
fn empty_root_published_before_first_mapping() {
    let s = Sim::new(Model::default(), DMA_BASE);
    s.run_within(hw::time::ms(1000), async {
        let mut c = Controller::new(s.mmio(), Config::v500(BYTES));
        c.start(&s).await.unwrap();
        let domain = Domain::<_, 1>::new(s.alloc(4096, 4096), c.domain(1).unwrap()).unwrap();
        let stream = Stream::exact(FIRST);
        c.attach(&s, stream, &domain, Policy::DEFAULT)
            .await
            .unwrap();
        c.detach(&s, stream).await.unwrap();
        c.stop(&s).await.unwrap();
    })
    .expect("empty domain attach hung");
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GR0).count(), 0);
    assert_eq!(audit::sync(&trace, GR0).count(), 0);
}
