//! Resolve a cross-bank timeout.
use exynos_itmon::{Cause, Config, Controller, Group};
use exynos_itmon_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};
fn main() {
    let g = Group::Nocl2aaConfig;
    let s = Sim::new(Model::new(ModelConfig::new(g)), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Config::linux(g));
    c.start(&s).unwrap();
    s.with_device(|d, _| assert!(d.signal([154 << 16 | 6, 0, 0x1000, 0x2001_0000, 0, 32, 0])));
    let r = c.irq_handle().take_irq().unwrap().record.unwrap();
    assert_eq!(r.cause(), Cause::Timeout);
    assert_eq!(r.source().unwrap().name, "BOOKER");
    assert_eq!(r.detector().unwrap().name, "MFC");
    println!(
        "{} -> {} {:?}, {} bytes",
        r.source().unwrap().name,
        r.detector().unwrap().name,
        r.cause(),
        r.transfer().bytes()
    );
    c.stop(&s).unwrap();
}
