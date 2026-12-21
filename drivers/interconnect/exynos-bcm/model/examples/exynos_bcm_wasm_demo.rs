//! Read two events in the same firmware snapshot.
use exynos_bcm::{Config, Controller, Event, Group};
use exynos_bcm_model::{BCM, ModelConfig, firmware};
use exynos_dbgc::Controller as Dbgc;
use exynos_dbgc_model::CONFIG;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(firmware(ModelConfig::default()), DMA_BASE);
    let mut c = Dbgc::new(s.mmio(), CONFIG).unwrap();
    s.run(c.start(&s)).unwrap();
    let ch = s.run(c.open(&s, BCM)).unwrap();
    let mut service = c.port(&s, ch).unwrap();
    let cfg = Config::perf(4);
    let mut bcm = Controller::new(s.alloc(cfg.required(), 8), cfg).unwrap();
    let mut group = Group::EMPTY;
    let [read, latency] = group.extend([Event::RD_REQ, Event::MAX_RD_LAT]).unwrap();
    s.run(bcm.configure(&s, &mut service)).unwrap();
    s.run(bcm.group(&s, &mut service, 2, &group)).unwrap();
    s.run(bcm.start(&s, &mut service)).unwrap();
    s.with_device(|d, _| d.service.add(2, 1000, 500, [90, 0, 15, 0, 0, 0, 0, 0]));
    let capture = s.run(bcm.snapshot(&s, &mut service)).unwrap();
    let row = capture.row(2).unwrap().unwrap();
    assert_eq!((read.read(&row), latency.read(&row)), (90, 15));
    println!(
        "{} requests, {} peak read latency",
        read.read(&row),
        latency.read(&row)
    );
    s.run(bcm.stop(&s, &mut service)).unwrap();
    s.run(c.stop(&s)).unwrap();
}
