//! ICE startup, capability selection, IRQ and shutdown on WASI.
use hw::Mmio;
use qcom_ice::{Config, Context, Engine, Irq, Profile};
use qcom_ice_model::{Fault, HOST, IceModel, ModelConfig};
use sim::{DMA_BASE, Sim};

fn main() {
    let s = Sim::new(IceModel::new(ModelConfig::default()), DMA_BASE);
    let profile = Profile::discover(&s.mmio().window(HOST)).unwrap();
    let mut ice = Engine::new(s.mmio(), Config::LINUX);
    s.run(ice.start(&s)).unwrap();
    let binding = profile.binding(1, 4096).unwrap();
    let context = Context {
        slot: binding.slot,
        data_unit: 4096,
        dun: 33,
    };
    profile.check_io(context, 8192, u64::MAX).unwrap();
    s.with_device(|m, _| m.inject(Fault::Irq(4)));
    assert!(s.irq_asserted());
    assert_eq!(ice.irq_handle().take_irq().unwrap(), Irq(4));
    assert!(!s.irq_asserted());
    ice.stop(&s).unwrap();
    println!(
        "ICE {:?}, {} slots, {:?}",
        ice.version().unwrap(),
        profile.slots(),
        binding
    );
}
