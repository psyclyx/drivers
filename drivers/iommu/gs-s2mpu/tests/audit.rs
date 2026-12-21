//! Register ordering and surprise removal on every access boundary.
use gs_s2mpu::{Config, Controller, Domain, Error, Granule, Permission, regs::S2MPU, wire::REGION};
use gs_s2mpu_model::{Model, REQUEST};
use hw::dma::HostDma;
use iommu::Invalidate;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(
                m,
                &[],
                Config {
                    vids: Some(1),
                    ..Config::EMBEDDED
                },
            );
            let mut domain = Domain::<HostDma<[u8; 1]>>::new(5, Granule::K4);
            c.start(&s).await?;
            c.attach(&s, 0, &domain).await?;
            let flush = domain.protect(0, REGION, Permission::Both)?;
            c.invalidate(&s, &flush).await?;
            domain.complete(flush)?;
            s.with_device(|model, cx| model.check(cx, REQUEST)).unwrap();
            c.detach(&s, 0).await?;
            assert!(s.with_device(|model, cx| model.check(cx, REQUEST)).is_err());
            if let Some(e) = c.irq_handle()?.take_irq()? {
                c.on_irq(e)?;
            }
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
    assert_eq!(audit::fences(&trace, S2MPU).count(), 0);
    assert_eq!(audit::sync(&trace, S2MPU).count(), 0);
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
