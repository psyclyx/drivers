//! Trace bridge with an external USB transfer chain.
use exynos_etr_miu::{Config, Controller, Function};
use exynos_etr_miu_model::{Model, resources};
use hw::{BusAddr, Segment};
use sim::{DMA_BASE, Sim};
use usb::Speed;
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(
        s.mmio(),
        Config::gs101(
            Segment::new(BusAddr(0x000c_1000_0000), 0x1_0000),
            Function {
                interface: 3,
                endpoint: 2,
            },
        ),
    )
    .unwrap();
    let mut op = resources(&s);
    s.run(c.bind(&s, &mut op)).unwrap();
    s.run(c.set_alt(&s, &mut op, 3, 1, Speed::Super)).unwrap();
    let link = s.with_device(|m, _| m.endpoint().unwrap());
    assert_eq!(link.physical, 5);
    println!(
        "MIU sends {} bytes per packet on EP {}",
        link.max_packet, link.physical
    );
    s.run(c.stop(&s, &mut op)).unwrap();
    s.with_device(|m, _| assert!(m.released() && m.valid() && m.pulses() == 2));
}
