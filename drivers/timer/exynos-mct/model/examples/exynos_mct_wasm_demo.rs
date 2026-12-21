//! Schedule a local timer and consume the interrupt.
use exynos_mct::{Config, Controller};
use exynos_mct_model::Model;
use hw::time::ms;
use sim::{DMA_BASE, Sim};
fn main() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::v3(24_000_000, 0xe00, 0x801)).unwrap();
    h.run(c.start(&h)).unwrap();
    let clock = c.counter().unwrap();
    let mut cmp = c.comparators().unwrap()[11].take().unwrap();
    let irq = cmp.irq_handle();
    h.run(cmp.set_periodic(&h, 1000)).unwrap();
    for _ in 0..3 {
        h.advance(ms(1));
        assert_eq!(irq.take_irq(), Ok(Some(11)));
        println!(
            "CPU timer {} at {} ns",
            cmp.number(),
            clock.now_ns().unwrap()
        );
    }
    h.run(c.stop(&h)).unwrap();
}
