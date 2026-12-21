//! Cyclic playback using the simulated PL330.
use dma::{Channel, Cyclic, Direction, Peripheral};
use hw::{BusAddr, DmaBuffer, Segment};
use pl330::{Config, Controller, Quirks};
use pl330_model::{ModelConfig, Pl330Model, windows};
use sim::Sim;
fn main() {
    let s = Sim::new(
        Pl330Model::new(ModelConfig::default()),
        BusAddr(0x0001_2000_0000),
    );
    let (m, ext) = windows(s.mmio());
    let cfg = Config {
        quirks: Quirks::SAMSUNG,
        ..Config::new(512)
    };
    let mut c = Controller::new(m, Some(ext), s.alloc(4096, 64), cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    let token = c.allocate(Some(5)).unwrap();
    let fifo = Peripheral {
        addr: BusAddr(0x800),
        width: 4,
        burst: 2,
    };
    let mut memory = s.alloc(128, 64);
    memory.write_bytes(0, &[0xaa; 128]);
    memory.sync_for_device(0, 128);
    let ring = Cyclic {
        buffer: Segment::new(memory.bus_addr(), 128),
        period: 32,
    };
    s.with_device(|m, _| m.connect(5, fifo, &[]));
    s.run(
        c.channel(token)
            .unwrap()
            .start_cyclic(&s, Direction::ToDevice, fifo, ring),
    )
    .unwrap();
    for _ in 0..5 {
        s.with_device(|m, _| m.request(5, 4));
        let notice = s.run(c.wait(&s, token)).unwrap();
        assert_eq!(notice.periods, 1);
        println!(
            "completed {:?}",
            ring.completed(c.position(token).unwrap()).unwrap()
        );
    }
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.output(5), [0xaa; 160]);
        assert!(m.violations().is_empty(), "{:?}", m.violations());
    });
}
