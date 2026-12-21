//! MMIO removal at every boundary with one shared, immutable mapping.
use hw::{BusAddr, DmaBuffer};
use iommu::Prot;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim, SimDma};
use sysmmu_v9::{
    Block, Config, Controller, Domain, Error, Flush, Geometry, Mode,
    regs::SYSMMU,
    wire::{ROOT, TABLE},
};
use sysmmu_v9_model::{Abort, Model, REQUEST, STREAMS};

fn run(
    s: &Sim<Model>,
    block: &Block<SimDma<Model>>,
    domain: &Domain<SimDma<Model>, 2>,
    flush: &Flush,
    plan: &Removal,
) -> Result<(), Error> {
    s.with_device(|m, _| *m = Model::default());
    let m = Faulty::new(s.mmio(), plan);
    let mut c = Controller::new(
        m,
        block,
        Config {
            vids: 3,
            streams: &STREAMS,
            mode: Mode::Pcie,
            qos: Some(10),
            retain: false,
        },
    );
    c.start(s)?;
    c.attach(s, 3, domain)?;
    c.sync(s, flush)?;
    let mut byte = [0];
    s.with_device(|model, cx| model.dma(cx, REQUEST, &mut byte))
        .unwrap();
    assert_eq!(byte, [45]);
    c.block(s, 2)?;
    assert_eq!(
        s.with_device(|m, cx| m.translate(cx, REQUEST)),
        Err(Abort::Page)
    );
    let event = c.irq_handle()?.take_irq()?.unwrap();
    c.on_irq(event)?;
    c.suspend(s)?;
    c.resume(s)?;
    c.stop(s)
}
#[test]
fn audit_and_removal() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let block = Block::new(s.alloc(ROOT, 4096)).unwrap();
    let mut domain = Domain::<_, 2>::new(
        s.alloc(ROOT, 4096),
        s.alloc(TABLE * 2, 1024),
        Geometry::PCIE,
    )
    .unwrap();
    // Start the publication trace before installing any live descriptor.
    s.clear_trace();
    let mut data = s.alloc(4096, 4096);
    data.write_u8(49, 45);
    data.sync_for_device(49, 1);
    let BusAddr(pa) = data.bus_addr();
    let flush = domain
        .map(&s, REQUEST.address & !4095, pa, 4096, Prot::READ)
        .unwrap()
        .unwrap();
    let plan = Removal::after(u64::MAX);
    run(&s, &block, &domain, &flush, &plan).unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, SYSMMU).count(), 0);
    assert_eq!(audit::sync(&trace, SYSMMU).count(), 0);
    assert!(plan.accesses() > 50);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        s.clear_trace();
        let removal = Removal::after(k);
        match run(&s, &block, &domain, &flush, &removal) {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
    domain.flushed(flush);
}
