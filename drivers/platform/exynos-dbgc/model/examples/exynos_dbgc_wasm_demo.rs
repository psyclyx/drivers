//! Dynamic firmware channels and split notification delivery.
use arm_pmu::{Controller as Pmu, Id, regs::INST_RETIRED};
use arm_pmu_model::{Level, Model, ModelConfig, Port};
use exynos_dbgc::{
    Controller,
    ehld::{Config, Monitor},
    plugins::{ELD, Lockup},
};
use exynos_dbgc_model::snapshot::{Injection, Snapshot};
use exynos_dbgc_model::{CONFIG, Firmware};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Firmware::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), CONFIG).unwrap();
    s.run(c.start(&s)).unwrap();
    let ch = s.run(c.open(&s, ELD)).unwrap();
    let header = Sim::new(Snapshot::default(), DMA_BASE);
    let pmu = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let mut p = Pmu::new(Port(pmu.mmio()), arm_pmu::Config::CORE);
    p.start(&pmu).unwrap();
    let cfg = Config {
        possible: 8,
        interval_ms: 500,
        warnings: 3,
    };
    let mut monitor = Monitor::<_, Id, 4>::new(header.mmio(), ch, cfg).unwrap();
    s.run(monitor.online(&mut c, &s, 3, &mut p)).unwrap();
    s.run(monitor.start(&mut c, &s)).unwrap();
    let sampler = monitor.sampler(3).unwrap();
    pmu.with_device(|d, _| d.emit(INST_RETIRED, 0x202, Level::User));
    let value = sampler.tick(&p).unwrap();
    header.with_device(|d, _| d.inject(Injection::Report(3, 1)));
    s.with_device(|d, _| d.notify(ch.index(), &[8, 3, value, 0]));
    let irq = c.irq_handle().take_irq().unwrap().unwrap();
    c.on_irq(&s, irq).unwrap();
    let event = Lockup::parse(c.notice(ch).unwrap().unwrap()).unwrap();
    assert_eq!(event.cpu, 3);
    let reader = monitor.irq_handle(event.cpu).unwrap();
    assert_eq!(reader.take_irq().unwrap().unwrap().cause, Some(event.cause));
    s.run(monitor.stop(&mut c, &s)).unwrap();
    s.run(monitor.offline(&mut c, &s, 3, &mut p)).unwrap();
    p.stop(&pmu).unwrap();
    s.run(c.stop(&s)).unwrap();
    println!(
        "DBGC channel {} reported {:?} on CPU {}",
        ch.index(),
        event.cause,
        event.cpu
    );
}
