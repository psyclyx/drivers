//! Voice playback beside FM stereo capture.
use btfm_slim::{Addresses, Channels, Config, Controller, Dai, Params, Variant};
use btfm_slim_model::{Model, ModelConfig};
use sim::{DMA_BASE, FlatRegs, Sim};
use slimbus::{Elemental, Logical};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let addresses = Addresses {
        pgd: Elemental::new(0x1277, 0x45, 1, 1),
        ifd: Elemental::new(0x1277, 0x45, 0, 1),
    };
    let config = Config::new(
        addresses,
        Variant::Cherokee3,
        Channels {
            rx: [129, 130],
            tx: [188, 189, 190],
        },
    );
    let mut m = Model::new(ModelConfig::new(
        config,
        Logical::new(6).unwrap(),
        Logical::new(8).unwrap(),
    ));
    let mut c = Controller::new(config).unwrap();
    let b = s.run(c.start(&mut m, &s)).unwrap();
    s.run(c.open(&mut m, &s, Params::new(Dai::ScoA2dpRx, 16_000)))
        .unwrap();
    s.run(c.open(&mut m, &s, Params::new(Dai::FmTx, 48_000)))
        .unwrap();
    println!(
        "Radio rev {}.{}, {} occupied slots",
        b.revision.major,
        b.revision.minor,
        m.bus.used()
    );
    s.run(c.suspend(&mut m, &s)).unwrap();
    s.run(c.wake(&mut m, &s)).unwrap();
    s.run(c.stop(&mut m, &s)).unwrap();
    assert_eq!(m.bus.used(), 0);
}
