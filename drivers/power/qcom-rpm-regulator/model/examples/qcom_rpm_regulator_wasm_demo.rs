//! Two consumers sharing an RPM level.
use qcom_rpm_regulator::{Controller, Key, Parameters, Request, Scope};
use qcom_rpm_regulator_model::{Model, SWITCHER};
use rpm::Set;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut service = Model::new(SWITCHER);
    let mut rail = Controller::<2>::new(SWITCHER);
    for (idx, scope, level) in [(0, Scope::Both, 64), (1, Scope::Active, 256)] {
        let params = Parameters::EMPTY
            .with(SWITCHER.ty, Key::Level, level)
            .unwrap();
        rail.stage(idx, Some(Request { scope, params })).unwrap();
    }
    s.run(rail.start(&mut service, &s)).unwrap();
    for set in [Set::Active, Set::Sleep] {
        println!("{set:?} level {}", service.value(set, Key::Level).unwrap());
    }
    s.run(rail.stop(&mut service, &s)).unwrap();
}
