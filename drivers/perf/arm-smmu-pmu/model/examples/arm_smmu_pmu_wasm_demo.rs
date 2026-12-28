//! Count accesses of one unit and the hit rate of the main TLB.
use arm_smmu_pmu::{Controller, Stat, Statistics, event};
use arm_smmu_pmu_model::{BASE, Model, Monitor, SECOND};
use hw::mmio::Window;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::new(16, 4, 32), DMA_BASE);
    let mut c = Controller::new(s.mmio(), 0x2000, false).unwrap();
    c.start(&s).unwrap();
    let id = c.open(event::ACCESS, 2, None).unwrap();
    s.with_device(|m, _| m.count(2, event::ACCESS, 0x800, 1234));
    assert_eq!(c.close(id), Ok(1234));
    let mut fw = Monitor::new(&s);
    let mut t = Statistics::new(Window::new(s.mmio(), SECOND), 0x1000, BASE).unwrap();
    s.run(t.start(&s, &mut fw)).unwrap();
    s.with_device(|m, _| {
        m.count_stat(Stat::MainLookup, 200);
        m.count_stat(Stat::MainHit, 150);
    });
    t.sample().unwrap();
    s.run(t.stop(&s, &mut fw)).unwrap();
    let (hit, all) = (t.total(Stat::MainHit), t.total(Stat::MainLookup));
    assert_eq!((hit, all), (150, 200));
    println!("1234 accesses, {hit} of {all} lookups hit");
}
