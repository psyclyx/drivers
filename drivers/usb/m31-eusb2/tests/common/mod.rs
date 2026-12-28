//! Shared worlds.
#![allow(dead_code, unreachable_pub)]
use hw::time::ms;
use m31_eusb2::{Config, Controller, Reference, Role, Write};
use m31_eusb2_model::{M31Model, ModelConfig, resources};
use sim::{DMA_BASE, Sim, SimMmio};

pub type S = Sim<M31Model>;
pub type Phy = Controller<'static, SimMmio<M31Model>>;

/// Synthetic board data in device tree order.
pub const BOARD: &[Write] = &[Write::new(0x3c, 0x16c), Write::new(0x42, 0x80)];

pub fn config() -> Config<'static> {
    Config {
        overrides: BOARD,
        ..Config::new(Reference::Mhz19_2)
    }
}
pub fn sim(reference: Reference) -> S {
    Sim::new(
        M31Model::new(ModelConfig {
            reference,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    )
}
pub fn world() -> (S, Phy) {
    let s = sim(Reference::Mhz19_2);
    let phy = Controller::new(s.mmio(), config()).unwrap();
    (s, phy)
}
/// Run a control call with a bound on virtual time.
pub fn bounded<T>(s: &S, f: impl Future<Output = T>) -> T {
    s.run_within(ms(100), f).expect("bounded")
}
pub fn bring_up(s: &S, phy: &mut Phy, role: Role) {
    bounded(s, phy.start(s, &mut resources(s), role, false)).unwrap();
    s.with_device(|m, _| assert!(m.operational()));
}
pub fn clean(s: &S) {
    s.with_device(|m, _| assert_eq!(m.violations(), [""; 0]));
}
