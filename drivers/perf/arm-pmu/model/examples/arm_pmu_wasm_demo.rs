//! Pin a sample event, dispatch one overflow and read accumulated work.
use arm_pmu::{Config, Controller, Event, regs::INST_RETIRED};
use arm_pmu_model::{Level, Model, ModelConfig, Port};
use core::num::NonZeroU64;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let mut c = Controller::new(Port(s.mmio()), Config::CORE);
    let d = c.start(&s).unwrap();
    let id = c
        .add(Event {
            period: NonZeroU64::new(1000),
            ..Event::raw(INST_RETIRED)
        })
        .unwrap();
    s.with_device(|m, _| m.emit(INST_RETIRED, 1010, Level::User));
    let irq = c.irq_handle().unwrap().take_irq().unwrap();
    assert_eq!(c.on_irq(irq).unwrap().sampled, 1 << id.index());
    let count = c.remove(id).unwrap();
    assert_eq!(count, 1010);
    c.stop(&s).unwrap();
    println!(
        "PMUVer {} with {} programmable counters, {count} instructions",
        d.version, d.counters
    );
}
