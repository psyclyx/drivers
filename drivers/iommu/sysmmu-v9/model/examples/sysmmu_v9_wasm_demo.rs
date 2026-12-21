//! Demonstrate a 36-bit VM mapping, then block it.
use hw::DmaBuffer;
use iommu::Prot;
use sim::{DMA_BASE, Sim};
use sysmmu_v9::{
    Block, Config, Controller, Domain, Geometry,
    wire::{ROOT, TABLE},
};
use sysmmu_v9_model::{Abort, Model, REQUEST, STREAMS};

fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let block = Block::new(s.alloc(ROOT, 4096)).unwrap();
    let mut c = Controller::new(
        s.mmio(),
        &block,
        Config {
            vids: 2,
            streams: &STREAMS,
            ..Config::SYSTEM
        },
    );
    c.start(&s).unwrap();
    let mut d =
        Domain::<_, 1>::new(s.alloc(ROOT, 4096), s.alloc(TABLE, 1024), Geometry::SYSTEM).unwrap();
    let mut data = s.alloc(4096, 4096);
    data.write_u8(49, 27);
    data.sync_for_device(49, 1);
    assert!(
        d.map(
            &s,
            REQUEST.address & !4095,
            data.bus_addr().0,
            4096,
            Prot::READ
        )
        .unwrap()
        .is_none()
    );
    c.attach(&s, 2, &d).unwrap();
    let mut byte = [0];
    s.with_device(|m, cx| m.dma(cx, REQUEST, &mut byte))
        .unwrap();
    assert_eq!(byte, [27]);
    c.block(&s, 2).unwrap();
    assert_eq!(
        s.with_device(|m, cx| m.translate(cx, REQUEST)),
        Err(Abort::Page)
    );
    let e = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
    c.on_irq(e).unwrap();
    println!(
        "VID {} read {}, then faulted at {:#x}",
        e.vid,
        byte[0],
        e.address()
    );
    c.stop(&s).unwrap();
}
