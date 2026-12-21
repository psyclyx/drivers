//! Capture a private cache error and restore the control registers.
use arm_ras::{Config, Controller, Kryo, Source, Unit};
use arm_ras_model::{Model, ModelConfig};
use arm_sysreg_model::Port;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let mut c = Controller::new(
        Port(s.mmio()),
        Config::Kryo {
            cpu: Kryo::Gold,
            shared: true,
        },
    );
    c.start(&s).unwrap();
    s.with_device(|d, _| d.raise(0, 6, 0, [0x3000_0004, 0]));
    let mut out = [None];
    c.irq_handle()
        .unwrap()
        .take_irq(Source::Local, &mut out)
        .unwrap();
    let report = out[0].unwrap();
    assert_eq!(report.decoded.unit, Unit::Data);
    println!(
        "Cache {:?} way {:?}",
        report.decoded.unit, report.decoded.way
    );
    c.stop(&s).unwrap();
}
