//! Allocate and look up a private SMEM item.
use hw::DmaBuffer;
use qcom_smem::{Config, Controller, Target};
use qcom_smem_model::{Model, firmware};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), s.alloc(16384, 4096), Config::APPS).unwrap();
    let offsets = s.with_bus(|bus| firmware::partitioned(bus.region_mut(DMA_BASE), &[2], 512));
    s.run(c.start(&s)).unwrap();
    let host = Target::Private(2);
    let item = s.run(c.ensure(&s, host, 478, 32)).unwrap();
    let mut view = c.view(item).unwrap();
    view.write_u32_le(0, 16);
    view.sync_for_device(0, 4);
    assert_eq!(s.run(c.get(&s, host, 478)), Ok(Some(item)));
    s.with_bus(|bus| {
        let items = firmware::unpack(bus.region(DMA_BASE), offsets[1]);
        assert_eq!(items[0].0, 478);
        assert_eq!(items[0].1[0], 16);
    });
    c.stop(&s);
    println!("TCSR arbitration, private allocation and remote lookup passed");
}
