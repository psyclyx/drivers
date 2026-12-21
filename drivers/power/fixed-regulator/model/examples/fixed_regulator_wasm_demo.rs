//! Two consumers sharing one active-low enable.
use fixed_regulator::{Controller, Timing};
use fixed_regulator_model::{Model, ModelConfig};
use hw::time::ms;
use regulator::{Level, Manager};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut pins = Model::new(ModelConfig {
        active_low: true,
        initial: false,
        latency: ms(1),
        timing: Timing {
            startup: ms(5),
            off_on: ms(2),
        },
    });
    let mut supply = Controller::new(pins.resource()).unwrap();
    let mut manager = Manager::<2>::new();
    s.run(supply.start(&mut pins, &mut (), &s)).unwrap();
    for (client, level) in [(0, 1), (1, 1), (0, 0), (1, 0)] {
        let mut port = supply.port(&mut pins);
        let mut user = manager.port(&mut port, client).unwrap();
        s.run(user.level(&mut (), &s, level)).unwrap();
        assert_eq!(pins.ready(s.now()), manager.demand() != 0);
    }
    assert_eq!(pins.transitions.len(), 2);
    assert_eq!(pins.violations, 0);
    println!("two users, one enable and one disable");
}
