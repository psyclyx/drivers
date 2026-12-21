//! Simulated firmware route adoption, cable event and return to USB.
use qcom_eud::{Config, Controller, Route};
use qcom_eud_model::{Model, ModelConfig, Monitor, clock};
use sim::{DMA_BASE, Sim};

fn main() {
    let config = Config {
        clock: true,
        manager: Some(0x1000),
        check: Some(0x2000),
        ..Config::DIRECT
    };
    let s = Sim::new(
        Model::new(ModelConfig {
            config,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(s.mmio(), config).unwrap();
    let mut monitor = Monitor(&s);
    let mut clk = clock(&s);
    let initial = s.run(c.start(&s, &mut monitor, &mut clk)).unwrap();
    println!("Initial route {initial:?}");
    s.with_device(|m, _| m.signal(Some(false), Some(false), true));
    let event = c.irq_handle().unwrap().take_irq().unwrap();
    println!("Cable update {:?}", c.on_irq(event).unwrap());
    s.run(c.service(&s)).unwrap();
    assert!(!s.irq_asserted());
    s.run(c.release(&s, &mut monitor)).unwrap();
    assert_eq!(c.route(), Some(Route::Usb));
    s.run(c.stop(&s, &mut clk)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.violations(), 0);
        println!("Recovery interval {:?}", m.pulse().unwrap());
    });
}
