//! Observe a cyclic cursor at wrapped period boundaries.
use dma::{Channel, Cyclic, Direction, Peripheral};
use dma_model::Model;
use hw::{BusAddr, Segment};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut channel = Model::default();
    let fifo = Peripheral {
        addr: BusAddr(0x800),
        width: 4,
        burst: 2,
    };
    let ring = Cyclic {
        buffer: Segment::new(BusAddr(0x1000), 1024),
        period: 256,
    };
    s.run(channel.start_cyclic(&s, Direction::ToDevice, fifo, ring))
        .unwrap();
    for _ in 0..5 {
        assert_eq!(channel.advance(256), Ok(1));
        let done = ring.completed(channel.position().unwrap()).unwrap();
        println!("complete {done:?}");
    }
    s.run(channel.stop(&s)).unwrap();
}
