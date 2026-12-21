//! Cold boot, retained runtime sleep, host wake and stop.
use s51xx_power::{Boot, Config, Controller, Operation, Resources, Signal};
use s51xx_power_model::{Model, ModelConfig};
use sim::{FlatRegs, Sim};

fn main() {
    let s = Sim::new(FlatRegs::new(0), sim::DMA_BASE);
    let mut m = Model::new(s.clone(), ModelConfig::default());
    let mut host = Controller::new(Config::new(m.config().pins())).unwrap();
    host.configure(&mut m).unwrap();
    let mut provider = m.provider();
    for op in [
        Operation::Start,
        Operation::Rom,
        Operation::Boot(Boot::Normal),
    ] {
        s.run(host.apply(&s, &mut m, &mut provider, op)).unwrap();
    }
    m.signal(Signal::PeerActive, true);
    host.online(&s, &m).unwrap();
    m.signal(Signal::PeerWake, false);
    assert!(
        s.run(host.idle(&s, &mut m, &mut provider, || false))
            .unwrap()
    );
    assert!(host.request_wake(&mut m).unwrap());
    s.run(host.apply(&s, &mut m, &mut provider, Operation::Wake))
        .unwrap();
    s.run(host.stop(&s, &mut m, &mut provider)).unwrap();
    assert_eq!(m.violations(), 0);
    assert_eq!(host.resources(), Resources::default());
    println!(
        "S51xx boot, sleep, wake and shutdown, {} transitions",
        m.log().len()
    );
}
