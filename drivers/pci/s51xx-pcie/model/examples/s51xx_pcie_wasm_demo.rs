//! Exercise MSI routing and retained D3 over the simulator.
use s51xx_pcie::{Controller, Restore, Source};
use s51xx_pcie_model::{Function, Model, ModelConfig};
use sim::Sim;

fn main() {
    let s = Sim::new(Model::default(), sim::DMA_BASE);
    let f = Function(s.clone());
    let mut link = Controller::new(s.mmio(), ModelConfig::default().driver()).unwrap();
    s.run(link.start(&s, &f)).unwrap();
    link.ring(&s, &f, 2).unwrap();
    let mut power = async |target| s.with_device(|m, _| m.power(target));
    s.run(link.suspend(&s, &f, &mut power)).unwrap();
    s.run(link.resume(&s, &f, Restore::Runtime, &mut power))
        .unwrap();
    let msg = s.with_device(|m, _| m.message(1)).unwrap();
    let irq = link.irq_handle().unwrap().take_irq(msg).unwrap();
    assert_eq!(link.on_irq(irq), Ok(Source::Status));
    s.run(link.send(&s, &f, 7)).unwrap();
    link.stop(&s, &f).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.violations(), 0);
        assert_eq!(m.delivered(), [2, 7]);
        println!(
            "S51xx retained BAR0 and MSI, notifications {:?}",
            m.delivered()
        );
    });
}
