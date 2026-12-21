//! Report a rising thermal trip and the measured temperature.
use hw::Mmio;
use qcom_tsens::{Config, Controller, Trips};
use qcom_tsens_model::{Model, ROOT};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = s.mmio();
    let mut c = Controller::new(m.window(ROOT), m.window(0), Config::V26);
    c.start(&s).unwrap();
    c.set_trips(
        &s,
        2,
        Trips {
            low: None,
            high: Some(80_000),
        },
    )
    .unwrap();
    s.with_device(|d, _| d.temperature(2, 82_400));
    let irq = c.irq_handle().unwrap().take_irq().unwrap();
    let events = c.on_irq(irq).unwrap();
    let v = s.run(c.sample(&s, 2)).unwrap();
    println!("upper trips {:#x}, {} mC", events.upper, v.milli);
    c.stop(&s).unwrap();
}
