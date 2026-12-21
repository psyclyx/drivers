//! Enumerate a simulated peripheral and configure its data port.
use qcom_swr::{Clock, Config, Controller, Cpu};
use qcom_swr_model::{Model, ModelConfig};
use soundwire::{Client, Direction, Endpoint, Id, Number, Path, Port, Protocol, Timing};
use soundwire_model::{Memory, Peripheral};
fn main() {
    let cfg = Config::new(Clock::Mhz9p6, Cpu::Primary);
    let mut model = Model::new(ModelConfig::default());
    let id = Id::from_raw(0x1390_f181_3701).unwrap();
    model.attach(Peripheral::new(
        Number::new(3).unwrap(),
        id,
        Memory::default(),
    ));
    let s = sim::Sim::new(model, sim::DMA_BASE);
    let mut c = Controller::<_, 4>::new(s.mmio(), None, cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    let p = s.run(c.discover(&s, id)).unwrap();
    assert_eq!(s.run(Client(p.number).identify(&mut c, &s)), Ok(id));
    let ep = Endpoint {
        port: Port::new(1).unwrap(),
        channels: 1,
        timing: Timing::new(4, 2),
    };
    let path = Path {
        device: p.number,
        manager: ep,
        peripheral: ep,
        protocol: Protocol::Pdm,
        direction: Direction::Capture,
        prepare: false,
    };
    let paths = [path];
    s.run(c.configure(&s, cfg.clock.schedule(9_600_000, &paths).unwrap()))
        .unwrap();
    println!(
        "Capturing peripheral {} in bank {:?}",
        p.number.get(),
        c.bank()
    );
    s.run(c.disable(&s)).unwrap();
    s.run(c.stop(&s)).unwrap();
}
