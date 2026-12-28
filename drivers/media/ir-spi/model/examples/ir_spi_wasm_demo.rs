//! Send one NEC key and decode it from the light.
use ir_spi::{Blaster, DUTY, Modulator};
use ir_spi_model::{Receiver, decode, nec};
use spi_model::{SimSpi, TargetBus};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut spi = SimSpi::new(TargetBus::default().with(0, Receiver::default()));
    let m = Modulator::new(5_000_000, 38_000, DUTY).unwrap();
    let pattern = nec(4, 8);
    let mut buffer = vec![0; m.size(&pattern).unwrap()];
    let burst = m.encode(&pattern, &mut buffer).unwrap();
    let mut ir = Blaster::new(spi::Client {
        cs: 0,
        max_hz: 5_000_000,
        mode: spi::Mode::Mode0,
    });
    s.run(ir.send(&mut spi, &s, burst)).unwrap();
    let marks = spi.bus.target::<Receiver>(0).unwrap().marks(5_000_000);
    let key = decode(&marks, 5_000_000).unwrap();
    assert_eq!(key, (4, 8));
    println!("NEC {key:?} in {} bytes", burst.bytes().len());
}
